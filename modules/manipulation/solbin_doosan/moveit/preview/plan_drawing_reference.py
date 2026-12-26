from copy import deepcopy
import json
import math
from pathlib import Path
import time

import numpy as np
import rclpy
from moveit_msgs.msg import DisplayTrajectory, PlanningSceneComponents
from moveit_msgs.srv import GetCartesianPath, GetPlanningScene, GetPositionFK, GetPositionIK, GetStateValidity
from rclpy.qos import DurabilityPolicy, QoSProfile

PROJECT = Path(__file__).resolve().parents[2]
FLOOR_Z = -0.03
CAD_TRAY_HEIGHT = 0.055
CAD_TCP_HEIGHT = 0.07303
CAD_REACH = 0.1209367
CAD_PAD_GAP = 0.084
MIN_TCP_HEIGHT = 0.075
REQUIRED_CLEARANCE = MIN_TCP_HEIGHT
NAMESPACE = '/e0509_sim/'


def xyz(point):
    return np.array([point.x, point.y, point.z])


def rotation(q):
    vector = np.array([q.x, q.y, q.z])
    return np.array([basis + 2 * np.cross(vector, np.cross(vector, basis) + q.w * basis)
                     for basis in np.eye(3)]).T


def set_xyz(pose, target):
    pose.position.x, pose.position.y, pose.position.z = map(float, target)


def run(node):
    clients = {}

    def call(name, kind, request):
        if name not in clients:
            client = node.create_client(kind, NAMESPACE + name)
            if not client.wait_for_service(timeout_sec=5):
                raise RuntimeError(f'Service not available: {name}')
            clients[name] = client
        future = clients[name].call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=12)
        if not future.done():
            raise RuntimeError(f'Service timed out: {name}')
        return future.result()

    def fk(state):
        request = GetPositionFK.Request(robot_state=state, fk_link_names=['link_6', 'rh_p12_rn_base'])
        request.header.frame_id = 'base_link'
        answer = call('compute_fk', GetPositionFK, request)
        if answer.error_code.val != 1:
            raise RuntimeError(f'FK failed: {answer.error_code.val}')
        return {name: value.pose for name, value in zip(answer.fk_link_names, answer.pose_stamped)}

    settings = json.loads((PROJECT / 'config/settings.json').read_text())['tool_mount']
    half_box = np.array(settings['gripper_collision_box_m']) / 2
    box_center = np.array(settings['gripper_collision_center_m'])
    adapter_length = settings['measured_adapter_mm'] / 1000
    adapter_radius = settings['adapter_collision_radius_m']

    def lower_point(flange, gripper):
        rot = rotation(gripper.orientation)
        box_minimum = xyz(gripper.position)[2] + (rot @ box_center)[2] - abs(rot[2]) @ half_box
        axis_z = float(np.clip(rotation(flange.orientation)[2, 2], -1, 1))
        adapter_minimum = flange.position.z + min(0, axis_z * adapter_length) - adapter_radius * math.sqrt(1 - axis_z ** 2)
        return min(box_minimum, adapter_minimum)

    query = GetPlanningScene.Request()
    query.components.components = PlanningSceneComponents.ROBOT_STATE | PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
    scene = call('get_planning_scene', GetPlanningScene, query).scene
    cup = next(item for item in scene.world.collision_objects if item.id == 'pet_cup')
    tray = next(item for item in scene.world.collision_objects if item.id == 'pinky_cup_holder')
    tray_top = tray.pose.position.z + max(vertex.z for vertex in tray.meshes[0].vertices)
    reference_height = max(MIN_TCP_HEIGHT, (tray_top - FLOOR_Z) + (CAD_TCP_HEIGHT - CAD_TRAY_HEIGHT))
    assert reference_height >= REQUIRED_CLEARANCE
    state = scene.robot_state
    validity = call('check_state_validity', GetStateValidity, GetStateValidity.Request(robot_state=state))
    if not validity.valid:
        raise RuntimeError('Current start state is in collision')
    current = fk(state)
    flange = current['link_6']
    gripper = current['rh_p12_rn_base']
    forward = rotation(gripper.orientation)[:, 2]
    forward[2] = 0
    forward /= np.linalg.norm(forward)
    # Position the front of the open-gripper envelope behind the cup at the
    # staging point. Leave at least 50 mm between it and the inflated cup edge.
    stage_xy = xyz(cup.pose.position)[:2] - forward[:2] * (adapter_length + 2 * half_box[2] + .045 + .05)
    tool_low_offset = lower_point(flange, gripper) - flange.position.z
    staging_z = .20 - tool_low_offset
    cup_position = xyz(cup.pose.position)
    start_position = xyz(flange.position)
    candidates = [
        ('far-side staging', np.array([*stage_xy, staging_z])),
        ('lower near-side staging', np.array([cup_position[0], cup_position[1] + .090, staging_z])),
        ('near-side staging', np.array([cup_position[0], cup_position[1] + .090, .42])),
        ('high stand-off', np.array([cup_position[0], cup_position[1] + .125, .49])),
    ]
    for label, goal in candidates:
        at_height = deepcopy(flange)
        set_xyz(at_height, [*goal[:2], start_position[2]])
        staged = deepcopy(flange)
        set_xyz(staged, goal)
        request = GetCartesianPath.Request(group_name='manipulator', link_name='link_6', start_state=state,
                                           max_step=.004, avoid_collisions=True,
                                           jump_threshold=4.0, revolute_jump_threshold=.12,
                                           max_velocity_scaling_factor=.08, max_acceleration_scaling_factor=.08)
        request.header.frame_id = 'base_link'
        request.waypoints = [at_height, staged]
        plan = call('compute_cartesian_path', GetCartesianPath, request)
        trajectory = plan.solution.joint_trajectory
        print(label, 'Cartesian result:', plan.error_code.val, 'fraction:', plan.fraction,
              'points:', len(trajectory.points), flush=True)
        if plan.error_code.val == 1 and plan.fraction >= .9999:
            break
    else:
        raise RuntimeError('MoveIt did not solve an entire pre-grasp stand-off path')
    if len(trajectory.points) < 2:
        raise RuntimeError('Trajectory contains no movement')

    min_clearance = float('inf')
    max_gripper_tilt = 0.0
    sample_state = deepcopy(state)
    points = [np.array(p.positions) for p in trajectory.points]
    previous = points[0]
    for idx, positions in enumerate(points):
        turns = max(abs(positions - previous))
        assert turns <= .12, (idx, turns)
        # Independently check trajectory points and 2 interpolated points
        # between them. This is a geometric preview, not a controller bound.
        for fraction in ((1.0,) if idx == 0 else (1/3, 2/3, 1)):
            sample_state.joint_state.name = trajectory.joint_names
            sample_state.joint_state.position = list(previous + fraction * (positions - previous))
            answer = fk(sample_state)
            lowest = lower_point(answer['link_6'], answer['rh_p12_rn_base']) - FLOOR_Z
            min_clearance = min(min_clearance, lowest)
            z_axis = rotation(answer['rh_p12_rn_base'].orientation)[2,2]
            max_gripper_tilt = max(max_gripper_tilt, abs(math.degrees(math.asin(float(np.clip(z_axis,-1,1))))))
        previous = positions
    if min_clearance < REQUIRED_CLEARANCE:
        raise RuntimeError(f'Modeled tool clearance dropped to {1000 * min_clearance:.1f} mm')

    publisher = node.create_publisher(DisplayTrajectory, '/display_planned_path',
                                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    display = DisplayTrajectory(model_id='e0509_rh_p12_rn_a', trajectory_start=plan.start_state,
                                trajectory=[plan.solution])
    until = time.monotonic() + 3
    while publisher.get_subscription_count() == 0 and time.monotonic() < until:
        rclpy.spin_once(node, timeout_sec=.1)
    subscribers = publisher.get_subscription_count()
    publisher.publish(display)
    for _ in range(6):
        rclpy.spin_once(node, timeout_sec=.12)
    result = {'stage':label,'stage_flange_mm': list(np.round(1000*xyz(staged.position),1)),
              'fraction':plan.fraction,'points':len(points),
              'minimum_modeled_tool_clearance_mm':round(1000*min_clearance,1),
              'maximum_gripper_axis_tilt_deg':round(max_gripper_tilt,2),
              'sampled_states':3*len(points)-2,
              'display_subscribers':subscribers}
    # Diagnostic-only interpretation: the measured 120.9367 mm lies on
    # local flange Z. The drawing does not certify this flange reference.
    flange_to_proxy = rotation(flange.orientation) @ np.array([0., 0., CAD_REACH])
    trial_proxy = np.array([cup.pose.position.x, cup.pose.position.y, FLOOR_Z + reference_height])
    target = deepcopy(flange)
    set_xyz(target, trial_proxy - flange_to_proxy)
    staged_state = deepcopy(state)
    staged_state.joint_state.name = trajectory.joint_names
    staged_state.joint_state.position = list(trajectory.points[-1].positions)

    def target_ik(avoid_collisions):
        req = GetPositionIK.Request()
        req.ik_request.group_name = 'manipulator'
        req.ik_request.ik_link_name = 'link_6'
        req.ik_request.robot_state = staged_state
        req.ik_request.avoid_collisions = avoid_collisions
        req.ik_request.pose_stamped.header.frame_id = 'base_link'
        req.ik_request.pose_stamped.pose = target
        req.ik_request.timeout.sec = 2
        return call('compute_ik', GetPositionIK, req)

    checked = target_ik(True)
    result['drawing_pad_gap_mm'] = 1000 * CAD_PAD_GAP
    result['assumed_axial_offset_mm'] = 1000 * CAD_REACH
    result['contact_goal_proxy_height_mm'] = round(1000 * reference_height, 3)
    result['candidate_flange_xyz_mm'] = list(np.round(1000 * xyz(target.position), 2))
    result['contact_ik_collision_checked'] = checked.error_code.val
    diagnostic = target_ik(False)
    result['contact_ik_geometry_only'] = diagnostic.error_code.val
    if diagnostic.error_code.val == 1:
        valid = call('check_state_validity', GetStateValidity,
                     GetStateValidity.Request(robot_state=diagnostic.solution))
        result['contact_goal_state_valid'] = valid.valid
        result['contact_goal_contacts'] = sorted({tuple(sorted((c.contact_body_1,c.contact_body_2)))
                                                 for c in valid.contacts})

    final = GetCartesianPath.Request(group_name='manipulator', link_name='link_6',
                                     start_state=staged_state, max_step=.003, avoid_collisions=True,
                                     jump_threshold=4., revolute_jump_threshold=.12,
                                     max_velocity_scaling_factor=.05, max_acceleration_scaling_factor=.05)
    final.header.frame_id = 'base_link'
    final.waypoints = [target]
    contact_plan = call('compute_cartesian_path', GetCartesianPath, final)
    result['contact_approach_fraction'] = contact_plan.fraction
    result['contact_approach_error_code'] = contact_plan.error_code.val
    Path('logs/drawing-reference-75mm-summary.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result),flush=True)


if __name__ == '__main__':
    import os
    if os.environ.get('ROS_DOMAIN_ID') != '49':
        raise SystemExit('Preview requires isolated ROS domain 49')
    Path('logs').mkdir(exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('cup_clearance_plan_preview')
    try:
        run(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

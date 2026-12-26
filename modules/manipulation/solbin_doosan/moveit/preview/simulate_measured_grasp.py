"""MoveIt plan and RViz preview only. No action clients or real robot commands."""
from copy import deepcopy
import json
import math
import os
from pathlib import Path
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import (
    Constraints,
    DisplayTrajectory, JointConstraint, PlanningSceneComponents, RobotTrajectory,
)
from moveit_msgs.srv import (
    GetCartesianPath, GetMotionPlan, GetPlanningScene, GetPositionFK,
    GetPositionIK, GetStateValidity,
)
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.duration import Duration
from scipy.spatial.transform import Rotation
from trajectory_msgs.msg import JointTrajectoryPoint

NS = '/e0509_sim/'
# TCP center above the work surface. Keep a small IK rounding allowance.
MIN_TCP_HEIGHT = 75.0 / 1000
HEIGHT = MIN_TCP_HEIGHT + 0.00003
# Only a preview assumption: the CAD axial dimension is measured from the gripper body, plus the 25 mm mount.
AXIAL = .1459367
FINGER = 'rh_r1_joint'
TIPS = {'rh_p12_rn_l2', 'rh_p12_rn_r2'}


def xyz(point):
    return np.array([point.x, point.y, point.z])


def orient(q):
    return Rotation.from_quat([q.x, q.y, q.z, q.w])


def pose(position, rotation):
    p = Pose()
    p.position.x, p.position.y, p.position.z = map(float, position)
    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = map(float, rotation.as_quat())
    return p


def set_positions(state, names, values):
    joints = dict(zip(state.joint_state.name, state.joint_state.position))
    joints.update(zip(names, map(float, values)))
    state.joint_state.name = list(joints)
    state.joint_state.position = list(joints.values())
    state.joint_state.velocity = []
    state.joint_state.effort = []


def valid_contacts(answer):
    return sorted({tuple(sorted((c.contact_body_1, c.contact_body_2))) for c in answer.contacts})


def main(node):
    clients = {}

    def call(name, kind, request, timeout=9):
        if name not in clients:
            client = node.create_client(kind, NS + name)
            if not client.wait_for_service(timeout_sec=5):
                raise RuntimeError(f'Missing isolated service {name}')
            clients[name] = client
        future = clients[name].call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if not future.done():
            raise RuntimeError(f'Timed out: {name}')
        return future.result()

    def current_scene(parts):
        req = GetPlanningScene.Request()
        req.components.components = parts
        return call('get_planning_scene', GetPlanningScene, req).scene

    def validity(state):
        return call('check_state_validity', GetStateValidity, GetStateValidity.Request(robot_state=state))

    def fk(state):
        req = GetPositionFK.Request(robot_state=state, fk_link_names=['link_6'])
        req.header.frame_id = 'base_link'
        result = call('compute_fk', GetPositionFK, req)
        if result.error_code.val != 1:
            raise RuntimeError(f'FK failed: {result.error_code.val}')
        return result.pose_stamped[0].pose

    def ik(goal, seed, collision=True):
        req = GetPositionIK.Request()
        req.ik_request.group_name = 'manipulator'
        req.ik_request.ik_link_name = 'link_6'
        req.ik_request.robot_state = seed
        req.ik_request.avoid_collisions = collision
        req.ik_request.pose_stamped.header.frame_id = 'base_link'
        req.ik_request.pose_stamped.pose = goal
        req.ik_request.timeout.nanosec = 400_000_000
        return call('compute_ik', GetPositionIK, req)

    def cartesian(start, waypoints):
        req = GetCartesianPath.Request(start_state=start, group_name='manipulator', link_name='link_6',
                                       waypoints=waypoints, max_step=.003, avoid_collisions=True,
                                       jump_threshold=4.0, revolute_jump_threshold=.13,
                                       max_velocity_scaling_factor=.06, max_acceleration_scaling_factor=.06)
        req.header.frame_id = 'base_link'
        return call('compute_cartesian_path', GetCartesianPath, req)

    def plan_free(target, start):
        req = GetMotionPlan.Request()
        req.motion_plan_request.group_name = 'manipulator'
        req.motion_plan_request.start_state = start
        req.motion_plan_request.allowed_planning_time = 3.0
        req.motion_plan_request.num_planning_attempts = 2
        req.motion_plan_request.max_velocity_scaling_factor = .08
        req.motion_plan_request.max_acceleration_scaling_factor = .08
        positions = dict(zip(target.joint_state.name, target.joint_state.position))
        req.motion_plan_request.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=name, position=positions[name], tolerance_above=.002,
                            tolerance_below=.002, weight=1.) for name in (f'joint_{i}' for i in range(1,7))])]
        return call('plan_kinematic_path', GetMotionPlan, req).motion_plan_response

    def last_state(state, trajectory):
        result = deepcopy(state)
        set_positions(result, trajectory.joint_trajectory.joint_names,
                      trajectory.joint_trajectory.points[-1].positions)
        return result

    def check_height(start, trajectory, horizontal=False):
        current = deepcopy(start)
        joints = trajectory.joint_trajectory
        previous = joints.points[0].positions
        minimum, tilt = float('inf'), 0.
        for point in joints.points:
            for fraction in (0., 1/3, 2/3, 1.):
                values = np.asarray(previous) + fraction*(np.asarray(point.positions)-previous)
                set_positions(current, joints.joint_names, values)
                flange = fk(current)
                forward = orient(flange.orientation).apply([0,0,1])
                tcp_z = flange.position.z + AXIAL*forward[2]
                minimum = min(minimum,tcp_z-floor_z)
                tilt = max(tilt,abs(math.degrees(math.asin(np.clip(forward[2],-1,1)))))
            previous = point.positions
        return minimum, tilt, minimum >= MIN_TCP_HEIGHT and (not horizontal or tilt < .25)

    p = PlanningSceneComponents
    scene = current_scene(p.ROBOT_STATE | p.WORLD_OBJECT_GEOMETRY | p.ALLOWED_COLLISION_MATRIX)
    start = scene.robot_state
    set_positions(start, [FINGER], [0.])
    cup = next(object_ for object_ in scene.world.collision_objects if object_.id=='pet_cup')
    # The scene's world_fixed transform is identity. Measure from the top
    # of the work surface, not the tray, its pocket or the stand.
    surface = next(item for item in scene.world.collision_objects if item.id == 'cup_test_surface')
    for obj in (cup, surface):
        if obj.header.frame_id.lstrip('/') not in ('base_link', 'world'):
            raise RuntimeError('Expected the work surface and cup in world or base_link')
    floor_z = surface.pose.position.z + surface.primitives[0].dimensions[2] / 2
    if not math.isfinite(floor_z):
        raise ValueError('Invalid work surface height')
    initial_check = validity(start)
    if not initial_check.valid:
        raise RuntimeError(f'Invalid start state: {valid_contacts(initial_check)}')
    start_pose=fk(start)
    angles = [90, 0, 180, 270, 45, 135, 225, 315]
    probes = []
    possible = []
    for degrees in angles:
        angle = math.radians(degrees)
        forward = np.array([math.cos(angle),math.sin(angle),0.])
        up = np.array([0.,0.,1.])
        rotation = Rotation.from_matrix(np.column_stack((np.cross(up,forward),up,forward)))
        grasp_center = np.array([cup.pose.position.x,cup.pose.position.y,floor_z+HEIGHT])
        goal = pose(grasp_center-AXIAL*forward, rotation)
        end_ik = ik(goal,start)
        probe = {'heading_deg':degrees,'open_goal_ik':end_ik.error_code.val}
        if end_ik.error_code.val != 1:
            unrestricted = ik(goal,start,False)
            if unrestricted.error_code.val == 1:
                probe['contacts'] = valid_contacts(validity(unrestricted.solution))
        else:
            possible.append((degrees,forward,rotation,goal,end_ik.solution))
        probes.append(probe)
        print('Target:',probe,flush=True)
    result={'minimum_tcp_height_mm':1000*MIN_TCP_HEIGHT,'cup_xy_m':[cup.pose.position.x,cup.pose.position.y],'requested_height_mm':1000*HEIGHT,
            'axial_assumption_mm':1000*AXIAL,'probes':probes}
    output=Path('logs/preview-75mm-summary.json')
    output.write_text(json.dumps(result,indent=2)+'\n')

    for degrees,forward,rotation,goal,at_goal in possible:
        # Plan the short segment backward first to get a consistent IK seed
        # for the arm-only free-motion approach to this exact pre-grasp.
        pre = pose(xyz(goal.position)-.07*forward,rotation)
        backward = cartesian(at_goal,[pre])
        if backward.error_code.val != 1 or backward.fraction < .9999:
            print('Incomplete retreat probe:',degrees,backward.fraction,flush=True)
            continue
        pre_state=last_state(at_goal,backward.solution)
        upper=pose(xyz(pre.position)+[0,0,.09],rotation)
        reverse_vertical=cartesian(pre_state,[upper])
        if reverse_vertical.error_code.val != 1 or reverse_vertical.fraction < .9999:
            print('Incomplete vertical probe:',degrees,reverse_vertical.fraction,flush=True)
            continue
        upper_state=last_state(pre_state,reverse_vertical.solution)
        free=plan_free(upper_state,start)
        if free.error_code.val != 1:
            print('No collision-free transit:',degrees,free.error_code.val,flush=True)
            continue
        reached_upper=last_state(start,free.trajectory)
        approach=cartesian(reached_upper,[upper,pre,goal])
        if approach.error_code.val != 1 or approach.fraction < .9999:
            print('Incomplete forward approach:',degrees,approach.fraction,flush=True)
            continue
        h1,_,ok1=check_height(start,free.trajectory)
        h2,tilt,ok2=check_height(reached_upper,approach.solution,True)
        if not ok1 or not ok2:
            print('Path constraint rejected:',degrees,h1,h2,tilt,flush=True)
            continue
        result.update({'approach_fraction':approach.fraction,'approach_heading_deg':degrees,'min_approach_height_mm':1000*h2,
                       'min_transit_height_mm':1000*h1,'horizontal_error_deg':tilt,
                       'simulated_grasp':False})
        output.write_text(json.dumps(result,indent=2)+'\n')
        print('Forward approach verified:',degrees,h1,h2,tilt,flush=True)
        final_state=last_state(reached_upper,approach.solution)
        closure_state=deepcopy(final_state)
        closing_contacts=[]
        contact_angle=None
        for jaw in np.linspace(0.,1.13514578304,46):
            set_positions(closure_state,[FINGER],[jaw])
            check=validity(closure_state)
            contacts=valid_contacts(check)
            if not check.valid and not contacts:
                break
            if any('pet_cup' not in pair or not any(link in TIPS for link in pair) for pair in contacts):
                closing_contacts=contacts
                break
            touching = {link for pair in contacts for link in pair if link in TIPS}
            if touching==TIPS:
                contact_angle=float(jaw)
                closing_contacts=contacts
                break
            if touching:
                closing_contacts=contacts
        result['closing_contacts']=closing_contacts
        result['two_sided_contact_angle']=contact_angle
        if contact_angle is not None:
            result['simulated_grasp'] = True
            # A single display-only timeline keeps the six arm axes stationary
            # while the hand closes, then holds the grasp long enough to see.
            preview=node.create_publisher(DisplayTrajectory,'/display_planned_path',
                        QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
            track=RobotTrajectory()
            joints=track.joint_trajectory
            arm=[f'joint_{i}' for i in range(1,7)]
            joints.joint_names=arm+[FINGER]
            def append_frame(arm_positions,angle):
                point=JointTrajectoryPoint(positions=[*arm_positions,float(angle)])
                ns=len(joints.points)*70_000_000
                point.time_from_start.sec,point.time_from_start.nanosec=divmod(ns,1_000_000_000)
                joints.points.append(point)
            for segment in (free.trajectory, approach.solution):
                part=segment.joint_trajectory
                order=[part.joint_names.index(axis) for axis in arm]
                for q in part.points:
                    last_arm=[q.positions[i] for i in order]
                    append_frame(last_arm,0.)
            for angle in np.linspace(0.,contact_angle,21):
                append_frame(last_arm,angle)
            for _ in range(33):
                append_frame(last_arm,contact_angle)
            animation=DisplayTrajectory(model_id='e0509_rh_p12_rn_a',trajectory_start=start,
                                        trajectory=[track])
            until=time.monotonic()+10
            while preview.get_subscription_count()==0 and time.monotonic()<until:
                rclpy.spin_once(node,timeout_sec=.1)
            if not preview.get_subscription_count():
                raise RuntimeError('No RViz trajectory subscriber')
            preview.publish(animation)
            preview.wait_for_all_acked(timeout=Duration(seconds=3))
            result['display_frames']=len(joints.points)
            result['display_subscribers']=preview.get_subscription_count()
            result['preview_seconds']=round(.07*len(joints.points),2)
            for _ in range(8):
                rclpy.spin_once(node,timeout_sec=.1)
        output.write_text(json.dumps(result,indent=2)+'\n')
        print(json.dumps(result),flush=True)
        if contact_angle is not None:
            return
    raise RuntimeError('No complete approach with bilateral finger contact')


if __name__ == '__main__':
    if os.environ.get('ROS_DOMAIN_ID') != '49':
        raise SystemExit('Must run in isolated ROS domain 49')
    Path('logs').mkdir(exist_ok=True)
    rclpy.init()
    node=rclpy.create_node('isolated_grasp_test')
    try:
        main(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

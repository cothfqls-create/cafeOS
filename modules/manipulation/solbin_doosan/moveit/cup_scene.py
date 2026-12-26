"""PET Cup V7 planning-scene fixtures and reproducible XY offsets."""

import math
from pathlib import Path
import random
import struct

import rclpy
from geometry_msgs.msg import Point, Pose, PoseStamped
from moveit_msgs.msg import AllowedCollisionEntry, CollisionObject, ObjectColor, PlanningSceneComponents
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from shape_msgs.msg import Mesh, MeshTriangle, SolidPrimitive
from std_srvs.srv import Trigger


STAND_DIMENSIONS = (0.18, 0.225, 0.03)
STAND_ID = 'e0509_steel_stand'
FLOOR_Z = -STAND_DIMENSIONS[2]
FLOOR_THICKNESS = 0.03
TRAY_ID = 'pinky_cup_holder'
# The source seat is 7.5 mm above the plastic bottom. Apply the same Z scale
# as the 81.5 mm original shell when reducing its height to 60 mm.
TRAY_CUP_SEAT = 0.0075 * 60 / 81.5
TRAY_MESH_PATH = Path(__file__).resolve().parent / 'meshes' / 'pinky_cup_holder_60mm.stl'


def box_at_surface(object_id, x, y, top_z, width, depth, thickness):
    box = CollisionObject(id=object_id, operation=CollisionObject.ADD)
    box.header.frame_id = 'base_link'
    box.pose.position = Point(x=x, y=y, z=top_z - thickness / 2)
    box.pose.orientation.w = 1.0
    box.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[width, depth, thickness])]
    shape_pose = Pose()
    shape_pose.orientation.w = 1.0
    box.primitive_poses = [shape_pose]
    return box


def allow_stand_mount(matrix):
    # The fixed mounting interface is intentional contact. Preserve all
    # existing entries and leave stand collisions enabled for other links.
    for name in ('base_link', STAND_ID):
        if name not in matrix.entry_names:
            matrix.entry_names.append(name)
            for entry in matrix.entry_values:
                entry.enabled.append(False)
            matrix.entry_values.append(AllowedCollisionEntry(enabled=[False] * len(matrix.entry_names)))
    base = matrix.entry_names.index('base_link')
    stand = matrix.entry_names.index(STAND_ID)
    matrix.entry_values[base].enabled[stand] = True
    matrix.entry_values[stand].enabled[base] = True


def cup_mesh():
    # Radius and height in mm, sampled from the STEP surface profile. The
    # underside details and rolled rim are reduced to a few straight segments.
    profile = ((26.5, 0), (27.0, 5.7), (37.32, 90), (39.05, 94),
               (42.0, 107.3), (45.0, 108.7), (44.0, 110), (42.7, 110),
               (41.75, 107.3), (38.80, 94), (37.07, 90), (26.75, 5.7),
               (26.25, 1.8))
    sides = 24
    angles = [math.tau * index / sides for index in range(sides)]
    vertices = [Point(x=radius * math.cos(angle) / 1000,
                      y=radius * math.sin(angle) / 1000, z=height / 1000)
                for radius, height in profile for angle in angles]
    triangles = []
    for ring in range(len(profile) - 1):
        for index in range(sides):
            first = ring * sides + index
            second = ring * sides + (index + 1) % sides
            triangles.extend((MeshTriangle(vertex_indices=[first, second, second + sides]),
                              MeshTriangle(vertex_indices=[first, second + sides, first + sides])))
    bottom, inside = len(vertices), len(vertices) + 1
    vertices.extend((Point(), Point(z=profile[-1][1] / 1000)))
    last = (len(profile) - 1) * sides
    for index in range(sides):
        following = (index + 1) % sides
        triangles.extend((MeshTriangle(vertex_indices=[bottom, following, index]),
                          MeshTriangle(vertex_indices=[inside, last + index, last + following])))
    return Mesh(vertices=vertices, triangles=triangles)


def load_tray_mesh():
    data = TRAY_MESH_PATH.read_bytes()
    count, = struct.unpack_from('<I', data, 80)
    if len(data) != 84 + count * 50:
        raise ValueError('Expected a binary STL tray mesh')
    vertices = []
    triangles = []
    indices = {}
    for *coordinates, _ in struct.iter_unpack('<12fH', data[84:]):
        triangle = []
        for offset in (3, 6, 9):
            vertex = tuple(coordinates[offset:offset+3])
            if vertex not in indices:
                indices[vertex] = len(vertices)
                vertices.append(Point(x=vertex[0]/1000, y=vertex[1]/1000, z=vertex[2]/1000))
            triangle.append(indices[vertex])
        triangles.append(MeshTriangle(vertex_indices=triangle))
    return Mesh(vertices=vertices, triangles=triangles)


class CupScene(Node):
    def __init__(self):
        super().__init__('cup_scene')
        self.x = self.declare_parameter('cup_x', 0.40).value
        self.y = self.declare_parameter('cup_y', 0.0).value
        with_tray = self.declare_parameter('cup_tray', False).value
        self.seat_height = TRAY_CUP_SEAT if with_tray else 0.0
        self.z = self.declare_parameter('cup_z', FLOOR_Z + self.seat_height).value
        self.xy_range = self.declare_parameter('xy_range', 0.03).value
        if not all(map(math.isfinite, (self.x, self.y, self.z, self.xy_range))) or not 0 <= self.xy_range <= 0.12:
            raise ValueError('Use finite cup coordinates and an XY range between 0 and 0.12 m')
        self.support_z = self.z - self.seat_height
        if self.support_z < FLOOR_Z - 1e-9:
            raise ValueError('Cup base and tray must be on or above the work surface')
        self.random = random.Random(self.declare_parameter('seed', 42).value)
        self.mesh = cup_mesh()
        self.tray_mesh = load_tray_mesh() if with_tray else None
        self.apply_scene = self.create_client(ApplyPlanningScene, 'apply_planning_scene',
                                              callback_group=ReentrantCallbackGroup())
        self.get_scene = self.create_client(GetPlanningScene, 'get_planning_scene')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.truth = self.create_publisher(PoseStamped, '~/ground_truth', qos)

    def request(self, x, y, include_fixtures=False):
        request = ApplyPlanningScene.Request()
        request.scene.is_diff = True
        request.scene.robot_state.is_diff = True
        cup = CollisionObject(id='pet_cup', operation=CollisionObject.ADD)
        cup.header.frame_id = 'base_link'
        cup.pose.position = Point(x=x, y=y, z=self.z)
        cup.pose.orientation.w = 1.0
        cup.meshes = [self.mesh]
        cup.mesh_poses = [Pose()]
        cup.mesh_poses[0].orientation.w = 1.0
        request.scene.world.collision_objects = [cup]
        color = ObjectColor(id=cup.id)
        color.color.r, color.color.g, color.color.b, color.color.a = 0.2, 0.8, 0.9, 1.0
        request.scene.object_colors = [color]
        if self.tray_mesh is not None:
            tray = CollisionObject(id=TRAY_ID, operation=CollisionObject.ADD)
            tray.header.frame_id = cup.header.frame_id
            tray.pose.position = Point(x=x, y=y, z=self.support_z)
            tray.pose.orientation.w = 1.0
            tray.meshes = [self.tray_mesh]
            tray.mesh_poses = [cup.mesh_poses[0]]
            request.scene.world.collision_objects.append(tray)
            tray_color = ObjectColor(id=TRAY_ID)
            tray_color.color.r, tray_color.color.g, tray_color.color.b, tray_color.color.a = 0.24, 0.26, 0.30, 1.0
            request.scene.object_colors.append(tray_color)
        if include_fixtures:
            # The connector points along -Y in the vendor base model. Center
            # the stand on base_link, with its 225 mm side along that axis.
            stand = box_at_surface(STAND_ID, 0.0, 0.0, 0.0, *STAND_DIMENSIONS)
            # Include the stand and the whole cup offset range on one floor.
            margin = 0.18
            floor = box_at_surface('cup_test_surface', self.x / 2, self.y / 2, FLOOR_Z,
                                   abs(self.x) + 2 * margin, abs(self.y) + 2 * margin, FLOOR_THICKNESS)
            fixtures = [floor, stand]
            if self.support_z > FLOOR_Z + 1e-9:
                riser = box_at_surface('cup_riser', self.x, self.y, self.support_z,
                                       2 * margin, 2 * margin, self.support_z - FLOOR_Z)
                fixtures.append(riser)
            request.scene.world.collision_objects.extend(fixtures)
            for fixture in fixtures:
                color = ObjectColor(id=fixture.id)
                shade = 0.62 if fixture.id == stand.id else 0.37
                color.color.r, color.color.g, color.color.b, color.color.a = shade, shade + 0.03, shade + 0.07, 1.0
                request.scene.object_colors.append(color)
        return request, cup

    def publish_truth(self, cup):
        message = PoseStamped(header=cup.header, pose=cup.pose)
        message.header.stamp = self.get_clock().now().to_msg()
        self.truth.publish(message)

    def start(self):
        for client in (self.apply_scene, self.get_scene):
            if not client.wait_for_service(timeout_sec=30.0):
                raise RuntimeError(f'MoveIt service is unavailable: {client.srv_name}')
        query = GetPlanningScene.Request()
        query.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        future = self.get_scene.call_async(query)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        if not future.done():
            raise RuntimeError('MoveIt did not return the allowed collision matrix')
        matrix = future.result().scene.allowed_collision_matrix
        allow_stand_mount(matrix)
        request, cup = self.request(self.x, self.y, include_fixtures=True)
        request.scene.allowed_collision_matrix = matrix
        future = self.apply_scene.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        if not future.done() or not future.result().success:
            raise RuntimeError('MoveIt did not accept the initial cup scene')
        self.publish_truth(cup)
        self.create_service(Trigger, '~/randomize', self.randomize)
        self.create_service(Trigger, '~/reset', self.reset)
        self.get_logger().info('PET cup loaded. Use ~/randomize or ~/reset to change the layout.')

    async def randomize(self, _request, response):
        x = self.x + self.random.uniform(-self.xy_range, self.xy_range)
        y = self.y + self.random.uniform(-self.xy_range, self.xy_range)
        return await self.update(x, y, response)

    async def reset(self, _request, response):
        return await self.update(self.x, self.y, response)

    async def update(self, x, y, response):
        if not self.apply_scene.service_is_ready():
            response.message = 'MoveIt apply_planning_scene service is unavailable'
            return response
        request, cup = self.request(x, y)
        result = await self.apply_scene.call_async(request)
        response.success = result.success
        if result.success:
            self.publish_truth(cup)
            response.message = f'Cup base (m): x={x:.4f}, y={y:.4f}, z={self.z:.4f}'
        else:
            response.message = 'MoveIt rejected the cup scene update'
        return response


def main():
    rclpy.init()
    scene = CupScene()
    try:
        scene.start()
        rclpy.spin(scene)
    except KeyboardInterrupt:
        pass
    finally:
        scene.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

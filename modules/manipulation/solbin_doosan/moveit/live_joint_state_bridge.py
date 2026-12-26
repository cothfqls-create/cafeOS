"""Relay six measured joint positions into the isolated cup planning scene."""

import argparse
import math
import os

import rclpy
from rclpy.context import Context
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


AXES = tuple(f'joint_{axis}' for axis in range(1, 7))
SCENE_DOMAIN = 49


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-domain', type=int, default=0)
    parser.add_argument('--source-topic', default='/dsr01/joint_states')
    parser.add_argument('--preview-gripper', action='store_true',
                        help='Add the open-jaw starting position to the isolated preview only')
    args = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != str(SCENE_DOMAIN) or args.source_domain == SCENE_DOMAIN:
        parser.error('Expected different ROS domains for the real joints and the isolated scene')

    source_context, scene_context = Context(), Context()
    rclpy.init(args=[], context=source_context, domain_id=args.source_domain)
    rclpy.init(args=[], context=scene_context, domain_id=SCENE_DOMAIN)
    source = rclpy.create_node('e0509_joint_state_reader', context=source_context)
    scene = rclpy.create_node('live_joint_state_bridge', namespace='e0509_sim', context=scene_context)
    publisher = scene.create_publisher(JointState, 'joint_states', 5)
    seen = False

    def relay(message):
        nonlocal seen
        positions = dict(zip(message.name, message.position))
        if any(joint not in positions or not math.isfinite(positions[joint]) for joint in AXES):
            return
        sample = JointState()
        sample.header = message.header
        sample.name = list(AXES)
        sample.position = [positions[joint] for joint in AXES]
        if args.preview_gripper:
            sample.name.append('rh_r1_joint')
            sample.position.append(0.0)
        publisher.publish(sample)
        if not seen:
            source.get_logger().info(f'Relaying measured joints from {args.source_topic} to domain {SCENE_DOMAIN}')
            seen = True

    source.create_subscription(JointState, args.source_topic, relay, qos_profile_sensor_data)
    executor = SingleThreadedExecutor(context=source_context)
    executor.add_node(source)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        source.destroy_node()
        scene.destroy_node()
        rclpy.try_shutdown(context=source_context)
        rclpy.try_shutdown(context=scene_context)


if __name__ == '__main__':
    main()

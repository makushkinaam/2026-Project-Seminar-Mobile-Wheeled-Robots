import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool
from tf2_ros import TransformBroadcaster
from tf_transformations import quaternion_from_matrix


class GroundTruth:
    def init(self, webots_node, properties):
        self.supervisor = webots_node.robot
        max_rate = float(os.environ.get('PRACTICE06_FAST_RATE', '0'))
        self.step_period = self.supervisor.getBasicTimeStep() / 1000 / max_rate if max_rate else 0
        self.last_step = time.monotonic()
        self.robot = self.supervisor.getFromDef('TURTLEBOT')
        if self.robot is None:
            raise RuntimeError('The scene must contain DEF TURTLEBOT')

        if not rclpy.ok():
            rclpy.init(args=None)
        self.node = rclpy.create_node('ground_truth')
        self.clock_publisher = self.node.create_publisher(Clock, '/clock', 10)
        self.pose_publisher = self.node.create_publisher(PoseStamped, '/practice06/pose_gt', 10)
        self.contact_publisher = self.node.create_publisher(Bool, '/practice06/contact', 10)
        self.broadcaster = TransformBroadcaster(self.node)

    def step(self):
        if self.step_period:
            delay = self.last_step + self.step_period - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            self.last_step = time.monotonic()
        rclpy.spin_once(self.node, timeout_sec=0.0)
        stamp = Time(seconds=self.supervisor.getTime()).to_msg()
        self.clock_publisher.publish(Clock(clock=stamp))

        # Webots exports the root Robot frame as base_link in its URDF.
        pose = np.array(self.robot.getPose()).reshape(4, 4)
        quaternion = quaternion_from_matrix(pose)

        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = 'map'
        transform.child_frame_id = 'base_link_gt'
        translation = transform.transform.translation
        translation.x = float(pose[0, 3])
        translation.y = float(pose[1, 3])
        translation.z = float(pose[2, 3])
        rotation = transform.transform.rotation
        rotation.x = float(quaternion[0])
        rotation.y = float(quaternion[1])
        rotation.z = float(quaternion[2])
        rotation.w = float(quaternion[3])
        self.broadcaster.sendTransform(transform)

        gt = PoseStamped()
        gt.header = transform.header
        gt.pose.position.x = translation.x
        gt.pose.position.y = translation.y
        gt.pose.position.z = translation.z
        gt.pose.orientation = rotation
        self.pose_publisher.publish(gt)

        # The arena floor is z=0. At this height only wheel-floor contacts occur.
        points = self.robot.getContactPoints(includeDescendants=True)
        self.contact_publisher.publish(Bool(data=any(p.point[2] > 0.015 for p in points)))

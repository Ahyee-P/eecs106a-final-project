#!/usr/bin/env python3

import sys

import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class JointController(Node):
    def __init__(self, joint_angles):
        super().__init__("joint_controller")

        self.joint_names = [
            "shoulder_pan_joint",
            "wrist_2_joint",
            "wrist_3_joint",
            "wrist_1_joint",
            "elbow_joint",
            "shoulder_lift_joint",
        ]

        self.joint_angles = joint_angles

        self.publisher = self.create_publisher(
            JointTrajectory,
            "/joint_trajectory_validated",
            10,
        )

        self.publish_trajectory()

    def publish_trajectory(self):
        # YOUR CODE HERE
<<<<<<< HEAD
        jt_msg = JointTrajectory()
        jt_msg.joint_names = self.joint_names

        jt_point = JointTrajectoryPoint()
        jt_point.positions = self.joint_angles
        jt_point.velocities = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        jt_point.time_from_start.sec = 5

        jt_msg.points.append(jt_point)

        self.publisher.publish(jt_msg)
        #pass

'''
Pose 1:
4.890 1.213 -2.979 -1.724 -1.602 -1.452

[[-0.93351455 -0.02614397  0.35758506  0.08834756]
 [-0.02707442  0.99963053  0.00240485  0.45696335]
 [-0.35751582 -0.00743645 -0.93387748  0.52010715]
 [ 0.          0.          0.          1.        ]]

 

 Pose 2:

4.504 1.811 -2.979 -1.528 -1.837 -1.926

[[-0.88431026  0.31903199 -0.34090167  0.20975825]
 [ 0.45450274  0.75533819 -0.47211383  0.46451937]
 [ 0.10687663 -0.57243585 -0.81295423  0.19720871]
 [ 0.          0.          0.          1.        ]]


'''
=======
        pass
>>>>>>> 91e9905d51ec75d63956fe136b2e097e7a95d076


def main(args=None):
    if len(sys.argv) != 7:
        sys.exit(1)

    joint_angles = [float(angle) for angle in sys.argv[1:]]

    rclpy.init(args=args)
    node = JointController(joint_angles)

    rclpy.spin_once(node, timeout_sec=2.0)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

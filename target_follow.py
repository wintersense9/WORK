"""Example that uses MoveIt 2 to follow a target inside Gazebo

Modified code from: https://raw.githubusercontent.com/AndrejOrsula/ign_moveit2_examples/refs/heads/master/examples/py/ex_follow_target.py

"""

import rclpy
from geometry_msgs.msg import Pose
from pymoveit2 import MoveIt2, MoveIt2State
from pymoveit2.robots import franka
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import QoSProfile
import sys


class MoveItFollowTarget(Node):
    def __init__(self):
        super().__init__("follow_target")

        # Create callback group that allows execution of callbacks in parallel without restrictions
        # More on this here: https://docs.ros.org/en/humble/How-To-Guides/Using-callback-groups.html
        self._callback_group = ReentrantCallbackGroup()

        # Create MoveIt 2 interface and define velocity and acceleration limits
        self._moveit2 = MoveIt2(
            node=self,
            joint_names=franka.joint_names(),
            base_link_name=franka.base_link_name(),
            end_effector_name=franka.end_effector_name(),
            group_name=franka.MOVE_GROUP_ARM,
            use_move_group_action=True,
            callback_group=self._callback_group,
        )

        self._moveit2.max_velocity = 1.0
        self._moveit2.max_acceleration = 1.0
        self.synchronous = True
        self.cancel_after_secs = 0.0

        # Create a subscriber for target pose and subscribe to the topic
        self.__previous_target_pose = Pose()
        self.sub = self.create_subscription(
            msg_type=Pose,
            topic="/model/target/pose",
            callback=self.target_pose_callback,
            qos_profile=QoSProfile(depth=1),
            callback_group=self._callback_group,
        )

        # Print success message using ROS logger
        self.get_logger().info("Initialization successful.")

    def target_pose_callback(self, msg):
        """
        Plan and execute trajectory each time the target pose is changed
        """
        
        # Compare current and previous target pose (for some reason, variables need to be created before comparison)
        t1 = msg
        t2 = self.__previous_target_pose

        # Do nothing if target pose is unchanged
        if t1 != t2:
            print("Current State: " + str(self._moveit2.query_state()))

            # Store current target pose for next time this callback enters
            self.__previous_target_pose = msg

            # Check if MoveIt2 is idle
            if MoveIt2State.IDLE == self._moveit2.query_state():
                self.get_logger().info("Target pose has changed. Planning and executing...")

                # Plan and execute motion
                self._moveit2.move_to_pose(
                    position=msg.position,
                    quat_xyzw=msg.orientation,
                )
                
                # Wait until motion is executed
                self._moveit2.wait_until_executed()
                
                # Print success message using ROS logger
                self.get_logger().warn("Target pose reached!")

def main(args=None):
    # Initialize ROS2 node
    rclpy.init(args=args)

    # Create MoveItFollowTarget object
    target_follower = MoveItFollowTarget()

    # Create MultiThreadedExecutor with 2 threads
    executor = rclpy.executors.MultiThreadedExecutor(2)

    # Add node to executor
    executor.add_node(target_follower)

    # Spin the node until shutdown
    executor.spin()

    # Shutdown ROS2 node and exit
    rclpy.shutdown()
    sys.exit(0)


if __name__ == "__main__":
    main()
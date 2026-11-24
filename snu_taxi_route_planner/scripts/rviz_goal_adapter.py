#!/usr/bin/env python3
"""rviz_goal_adapter.py — bridge RViz "2D Goal Pose" → route_planner.

Subscribes to the PoseStamped topic the RViz Goal Pose tool publishes
to, wraps it in snu_taxi_interfaces/GoalRequest (named_goal_id left
empty, pose forwarded as-is), and republishes to the route_planner's
goal_request topic so the planner switches from forward auto-route
to goal-driven BFS.

Gives the RViz 2D Goal Pose tool a click-to-drive workflow.
"""

from __future__ import annotations

import rclpy
from rclpy.node import Node

from snu_taxi_interfaces.msg import GoalRequest
from geometry_msgs.msg import PoseStamped


class RvizGoalAdapter(Node):
    def __init__(self) -> None:
        super().__init__("rviz_goal_adapter")

        self.declare_parameter("ego_role_name", "ego_vehicle")
        self.declare_parameter("input_topic", "")
        self.declare_parameter("output_topic", "")

        ego = (
            self.get_parameter("ego_role_name").get_parameter_value().string_value
        )
        input_topic = (
            self.get_parameter("input_topic").get_parameter_value().string_value
        )
        output_topic = (
            self.get_parameter("output_topic").get_parameter_value().string_value
        )
        if not input_topic:
            # The topic the rviz config's SetGoal tool publishes to.
            input_topic = f"/carla/{ego}/goal"
        if not output_topic:
            output_topic = f"/route_planner/{ego}/goal_request"

        self._pub = self.create_publisher(GoalRequest, output_topic, 10)
        self._sub = self.create_subscription(
            PoseStamped, input_topic, self._on_pose, 10
        )

        self.get_logger().info(
            f"rviz_goal_adapter: {input_topic} (PoseStamped) "
            f"-> {output_topic} (GoalRequest)"
        )

    def _on_pose(self, msg: PoseStamped) -> None:
        req = GoalRequest()
        req.named_goal_id = ""
        req.pose = msg
        self._pub.publish(req)
        self.get_logger().info(
            "goal forwarded: "
            f"({msg.pose.position.x:.2f}, {msg.pose.position.y:.2f}) "
            f"frame={msg.header.frame_id or '<empty>'}"
        )


def main() -> None:
    rclpy.init()
    node = RvizGoalAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

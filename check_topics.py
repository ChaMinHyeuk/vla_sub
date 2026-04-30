#!/usr/bin/env python3
"""Quick ROS2 topic checker for Isaac Sim sensors."""
import sys, time

# Use Isaac Sim's internal rclpy
sys.path.insert(0, "/home/cmh/miniconda3/envs/env_isaaclab/lib/python3.11/site-packages/isaacsim/exts/isaacsim.ros2.bridge/humble/lib/python3.11/site-packages")

import rclpy
from rclpy.node import Node

def main():
    rclpy.init()
    node = Node('topic_checker')
    time.sleep(2)  # wait for discovery

    topics = node.get_topic_names_and_types()
    print("\n=== Active ROS2 Topics ===")
    for name, types in sorted(topics):
        print(f"  {name}  [{types[0]}]")
    print(f"\nTotal: {len(topics)} topics")

    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()

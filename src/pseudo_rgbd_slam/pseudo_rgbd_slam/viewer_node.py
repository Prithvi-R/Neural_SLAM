#!/usr/bin/env python3
import sys
import os
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np

class LiveViewerNode(Node):
    def __init__(self):
        super().__init__('live_viewer_node')
        self.bridge = CvBridge()
        
        # Subscriptions
        self.rgb_sub = self.create_subscription(
            Image,
            '/camera/rgb/image_raw',
            self.rgb_callback,
            10
        )
        self.depth_sub = self.create_subscription(
            Image,
            '/camera/depth/image_raw',
            self.depth_callback,
            10
        )
        
        self.get_logger().info("Live Viewer Node initialized. Waiting for images...")

    def rgb_callback(self, msg):
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            cv2.imshow("RGB Feed", cv_img)
            cv2.waitKey(1)
        except Exception as e:
            self.get_logger().error(f"Failed to display RGB: {str(e)}")

    def depth_callback(self, msg):
        try:
            # Metric depth map is float32
            depth_map = self.bridge.imgmsg_to_cv2(msg, desired_encoding="32FC1")
            
            # Filter out NaNs/Infs or zero values
            depth_map = np.nan_to_num(depth_map, nan=0.0, posinf=0.0, neginf=0.0)
            
            # For visualization, we normalize depth from [0.3m, 5.0m] to [0, 255]
            min_depth = 0.3
            max_depth = 5.0
            norm_depth = np.clip((depth_map - min_depth) / (max_depth - min_depth), 0.0, 1.0)
            depth_u8 = (norm_depth * 255).astype(np.uint8)
            
            # Apply a colormap (Jet or Viridis)
            depth_color = cv2.applyColorMap(depth_u8, cv2.COLORMAP_JET)
            
            # Put a mask where depth was invalid (0)
            depth_color[depth_map <= 0.01] = 0
            
            cv2.imshow("Depth Map Feed", depth_color)
            cv2.waitKey(1)
        except Exception as e:
            self.get_logger().error(f"Failed to display Depth: {str(e)}")

def main(args=None):
    rclpy.init(args=args)
    node = LiveViewerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

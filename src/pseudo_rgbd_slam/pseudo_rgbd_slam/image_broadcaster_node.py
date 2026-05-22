#!/usr/bin/env python3
import os
import time
import sys
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
import cv2

# Helper to dynamically find the workspace root
def find_workspace_dir():
    curr = os.path.abspath(os.path.dirname(__file__))
    while curr != os.path.dirname(curr):
        if os.path.exists(os.path.join(curr, 'install_deps.sh')) or os.path.exists(os.path.join(curr, 'src', 'pseudo_rgbd_slam')):
            return curr
        curr = os.path.dirname(curr)
    return '/home/atomic/Neural_SLAM'

class ImageBroadcasterNode(Node):
    def __init__(self):
        super().__init__('image_broadcaster_node')
        
        # Declare parameters dynamically
        workspace_dir = find_workspace_dir()
        default_dataset_path = os.path.join(workspace_dir, 'data', 'rgbd_dataset_freiburg1_desk')
        
        self.declare_parameter('dataset_path', default_dataset_path)
        self.declare_parameter('loop', False)
        
        self.dataset_path = self.get_parameter('dataset_path').value
        self.loop = self.get_parameter('loop').value
        
        self.get_logger().info(f"Loading TUM dataset from: {self.dataset_path}")
        
        # Publishers
        self.img_pub = self.create_publisher(Image, '/camera/rgb/image_raw', 10)
        self.info_pub = self.create_publisher(CameraInfo, '/camera/rgb/camera_info', 10)
        
        self.bridge = CvBridge()
        
        # Parse rgb.txt
        rgb_txt_path = os.path.join(self.dataset_path, 'rgb.txt')
        if not os.path.exists(rgb_txt_path):
            self.get_logger().error(f"Cannot find rgb.txt at {rgb_txt_path}!")
            sys.exit(1)
            
        self.frames = []
        with open(rgb_txt_path, 'r') as f:
            for line in f:
                if line.startswith('#') or not line.strip():
                    continue
                parts = line.strip().split()
                if len(parts) >= 2:
                    timestamp = float(parts[0])
                    img_rel_path = parts[1]
                    self.frames.append((timestamp, img_rel_path))
                    
        self.get_logger().info(f"Loaded {len(self.frames)} RGB frames from dataset.")
        
        # Camera Calibration Parameters (TUM Freiburg 1)
        self.camera_info = CameraInfo()
        self.camera_info.header.frame_id = 'camera_link'
        self.camera_info.width = 640
        self.camera_info.height = 480
        self.camera_info.distortion_model = 'plumb_bob'
        # D = [k1, k2, t1, t2, k3]
        self.camera_info.d = [-0.2624, 0.9025, 0.0026, 0.0012, -1.0991]
        # K = [fx, 0, cx, 0, fy, cy, 0, 0, 1]
        self.camera_info.k = [517.3, 0.0, 318.6,
                              0.0, 516.5, 255.3,
                              0.0, 0.0, 1.0]
        # R = Identity
        self.camera_info.r = [1.0, 0.0, 0.0,
                              0.0, 1.0, 0.0,
                              0.0, 0.0, 1.0]
        # P = [fx, 0, cx, Tx, 0, fy, cy, Ty, 0, 0, 1, 0]
        self.camera_info.p = [517.3, 0.0, 318.6, 0.0,
                              0.0, 516.5, 255.3, 0.0,
                              0.0, 0.0, 1.0, 0.0]
                              
        # Run loop
        self.run()

    def run(self):
        frame_idx = 0
        num_frames = len(self.frames)
        
        while rclpy.ok() and frame_idx < num_frames:
            t_curr, img_rel = self.frames[frame_idx]
            img_path = os.path.join(self.dataset_path, img_rel)
            
            if not os.path.exists(img_path):
                self.get_logger().warn(f"Image file not found: {img_path}")
                frame_idx += 1
                continue
                
            # Read image
            cv_img = cv2.imread(img_path)
            if cv_img is None:
                self.get_logger().warn(f"Failed to load image: {img_path}")
                frame_idx += 1
                continue
                
            # Get current time stamp
            now = self.get_clock().now()
            ros_timestamp = now.to_msg()
            
            # Create ROS image message
            img_msg = self.bridge.cv2_to_imgmsg(cv_img, encoding="bgr8")
            img_msg.header.stamp = ros_timestamp
            img_msg.header.frame_id = 'camera_link'
            
            # Update camera info header
            self.camera_info.header.stamp = ros_timestamp
            
            # Publish
            self.img_pub.publish(img_msg)
            self.info_pub.publish(self.camera_info)
            
            # Control publishing rate based on dataset timestamps
            if frame_idx < num_frames - 1:
                t_next, _ = self.frames[frame_idx + 1]
                dt = t_next - t_curr
                # Sanity check on delta time (should be between 0 and 1 sec)
                if dt <= 0 or dt > 1.0:
                    dt = 0.033
            else:
                dt = 0.033
                
            # Sleep using standard time (or node sleep)
            time.sleep(dt)
            
            frame_idx += 1
            if self.loop and frame_idx == num_frames:
                frame_idx = 0
                self.get_logger().info("Dataset completed. Looping back to frame 0.")
                
        self.get_logger().info("Finished broadcasting dataset images.")

def main(args=None):
    rclpy.init(args=args)
    node = ImageBroadcasterNode()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

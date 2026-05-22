#!/usr/bin/env python3
import sys
import os

# Programmatically insert python virtual environment site-packages to use PyTorch/Transformers
def find_workspace_dir():
    # Start at the directory containing this script
    curr = os.path.abspath(os.path.dirname(__file__))
    while curr != os.path.dirname(curr): # Stop at root
        if os.path.exists(os.path.join(curr, 'install_deps.sh')) or os.path.exists(os.path.join(curr, 'src', 'pseudo_rgbd_slam')):
            return curr
        curr = os.path.dirname(curr)
    return os.environ.get('NEURAL_SLAM_WORKSPACE', '/home/atomic/Neural_SLAM')

workspace_dir = find_workspace_dir()
env_lib_dir = os.path.join(workspace_dir, 'env', 'lib')
venv_added = False
if os.path.exists(env_lib_dir):
    for item in os.listdir(env_lib_dir):
        if item.startswith('python'):
            site_packages = os.path.join(env_lib_dir, item, 'site-packages')
            if os.path.exists(site_packages):
                sys.path.insert(0, site_packages)
                venv_added = True
                break

# Fallback to absolute default path if dynamic resolution failed
if not venv_added:
    venv_site = "/home/atomic/Neural_SLAM/env/lib/python3.12/site-packages"
    if os.path.exists(venv_site) and venv_site not in sys.path:
        sys.path.insert(0, venv_site)

import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np

# Import deep learning libraries
try:
    import torch
    from transformers import AutoImageProcessor, AutoModelForDepthEstimation
    TORCH_AVAILABLE = True
except ImportError as e:
    TORCH_AVAILABLE = False
    IMPORT_ERROR_MSG = str(e)

class DepthEstimatorNode(Node):
    def __init__(self):
        super().__init__('depth_estimator_node')
        
        if not TORCH_AVAILABLE:
            self.get_logger().error(f"Failed to import torch/transformers! Error: {IMPORT_ERROR_MSG}")
            self.get_logger().error(f"Please ensure the virtual environment at {os.path.join(workspace_dir, 'env')} is fully installed.")
            sys.exit(1)
            
        # Declare parameters
        self.declare_parameter('use_gpu', True)
        self.use_gpu = self.get_parameter('use_gpu').value
        
        # Select device
        if self.use_gpu and torch.cuda.is_available():
            self.device = torch.device("cuda")
            self.get_logger().info(f"Using GPU device: {torch.cuda.get_device_name(0)}")
        else:
            self.device = torch.device("cpu")
            self.get_logger().info("Using CPU device for depth estimation")
            
        # Load HuggingFace Depth-Anything-V2-Metric-Indoor-Small model
        model_name = "depth-anything/Depth-Anything-V2-Metric-Indoor-Small-hf"
        self.get_logger().info(f"Loading metric depth model: {model_name}...")
        
        try:
            self.image_processor = AutoImageProcessor.from_pretrained(model_name)
            self.model = AutoModelForDepthEstimation.from_pretrained(model_name)
            self.model.to(self.device)
            self.model.eval()
            self.get_logger().info("Model loaded successfully!")
        except Exception as e:
            self.get_logger().error(f"Error loading model: {str(e)}")
            sys.exit(1)
            
        self.bridge = CvBridge()
        
        # Publisher
        self.depth_pub = self.create_publisher(Image, '/camera/depth/image_raw', 10)
        
        # Subscriber
        self.img_sub = self.create_subscription(
            Image,
            '/camera/rgb/image_raw',
            self.image_callback,
            10
        )
        
        # Latency monitoring
        self.frame_count = 0
        self.total_time = 0.0

    def image_callback(self, msg):
        start_time = time.time()
        
        # Convert ROS Image to CV2 Mat
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            self.get_logger().warn(f"cv_bridge conversion error: {str(e)}")
            return
            
        # Convert from BGR to RGB for model processing
        cv_img_rgb = cv2.cvtColor(cv_img, cv2.COLOR_BGR2RGB)
        h, w = cv_img_rgb.shape[:2]
        
        # Process and predict depth
        try:
            inputs = self.image_processor(images=cv_img_rgb, return_tensors="pt").to(self.device)
            
            with torch.no_grad():
                outputs = self.model(**inputs)
                predicted_depth = outputs.predicted_depth
                
            # Interpolate to match original image dimensions
            prediction = torch.nn.functional.interpolate(
                predicted_depth.unsqueeze(1),
                size=(h, w),
                mode="bicubic",
                align_corners=False,
            ).squeeze()
            
            # Convert prediction to float32 numpy array (meters)
            depth_map = prediction.cpu().numpy().astype(np.float32)
            
            # Publish depth image
            # Encoding is 32FC1 (32-bit Float, 1 Channel)
            depth_msg = self.bridge.cv2_to_imgmsg(depth_map, encoding="32FC1")
            # Preserve timestamp for approximate synchronization in SLAM node
            depth_msg.header = msg.header
            self.depth_pub.publish(depth_msg)
            
            # Benchmarking
            elapsed = time.time() - start_time
            self.total_time += elapsed
            self.frame_count += 1
            avg_fps = self.frame_count / self.total_time
            
            if self.frame_count % 30 == 0:
                self.get_logger().info(
                    f"Frame {self.frame_count} - Latency: {elapsed*1000.0:.1f}ms - Avg FPS: {avg_fps:.2f}"
                )
                
        except Exception as e:
            self.get_logger().error(f"Inference or publishing failed: {str(e)}")

def main(args=None):
    rclpy.init(args=args)
    node = DepthEstimatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

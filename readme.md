# Pseudo RGB-D SLAM ROS2 Package Report

This report documents the design, mathematical formulation, step-by-step implementation, configuration, and performance analysis of the Pseudo RGB-D SLAM ROS2 system.

---

## 1. Methodology and System Architecture

The project replaces the physical depth sensor of an RGB-D SLAM system with a state-of-the-art monocular metric depth estimation neural network (**Depth-Anything-V2-Metric-Indoor-Small-hf**). The system architecture is a hybrid Python/C++ pipeline distributed across three modular ROS2 nodes communicating via ROS topics:

```mermaid
graph TD
    A[Node A: Image Broadcaster - Python] -->|/camera/rgb/image_raw| B[Node B: Depth Estimator - Python]
    A -->|/camera/rgb/image_raw| C[Node C: Pseudo SLAM - C++]
    B -->|/camera/depth/image_raw| C
    C -->|Pangolin Viewer| D[3D Camera Tracking & Keyframe Graph]
    C -->|/camera/path & /camera/map_points| E[RViz2 visualization]
```

### Nodes Configuration:
1. **Node A (Broadcaster)**: Written in Python. Reads RGB images and timestamps from the TUM RGB-D `fr1/desk` dataset, publishing them onto the `/camera/rgb/image_raw` topic at the dataset's native frame intervals (equivalent to ~30 FPS).
2. **Node B (Depth Estimator)**: Written in Python. Subscribes to the RGB stream, passes each frame through the monocular metric depth network, and publishes the predicted metric depth map (in float32 meters, encoding `32FC1`) to `/camera/depth/image_raw`. It runs within a dedicated Python virtual environment (`env`) to load PyTorch and Hugging Face dependencies.
3. **Node C (Pseudo SLAM)**: Written in C++. Synchronizes the RGB and depth images using `message_filters::sync_policies::ApproximateTime`. It wraps the compiled C++ **ORB-SLAM2** SLAM engine. The node passes the synchronized RGB and depth matrices to the tracking engine, which maintains the Covisibility Graph, performs keyframe management, conducts loop closures using DBoW2, and optimizes camera poses using Local Bundle Adjustment (BA). It publishes the trajectory (`/camera/path`), TF transforms, and the reconstructed 3D map points (`/camera/map_points`).

## 2. Mathematical Derivations & Detailed Formulation

For the detailed mathematical formulations, coordinate system transformations (Computer Vision to ROS coordinate conventions), 3D back-projection equations, and Frame-to-Frame Motion Estimation (PnP Tracking) derivation, please refer to the compiled project report:

📄 **[ORB_SLAM.pdf](./ORB_SLAM.pdf)**

---

## 3. Repository Directory Structure & Implementation Details

To keep this documentation clean and maintainable, all active scripts, configurations, and source code files are hosted directly within the repository.

> [!IMPORTANT]
> **Compilation & Execution Instructions**
> For detailed instructions on cloning the repository, installing dependencies, configuring your CUDA virtual environment, building the workspace, and running the pipeline, please refer directly to the step-by-step guide in **[follow.md](./follow.md)**.

### 📁 Source Code & Configuration Layout

Here is a map of the repository's files and components:

#### Workspace Root & Setup Scripts
*   **[install_deps.sh](./install_deps.sh)**: A shell script that automatically clones, patches, and builds Pangolin v0.6 and ORB-SLAM2 from source, extracts the DBoW2 vocabulary file, and downloads the TUM `fr1/desk` dataset.
*   **[run_pipeline.sh](./run_pipeline.sh)**: A wrapper script that automates starting SimpleScreenRecorder, launching the ROS 2 pipeline, running the mapping sequence, and saving the screen recording to `recording.mkv`.
*   **[settings.conf](./settings.conf)**: Configuration settings for SimpleScreenRecorder (e.g. framerate, codecs, display, and hotkeys).
*   **[follow.md](./follow.md)**: The comprehensive setup, compilation, and execution walkthrough.

#### ROS 2 Package (`src/pseudo_rgbd_slam/`)
*   **[package.xml](./src/pseudo_rgbd_slam/package.xml)**: Defines package metadata, build tools (`ament_cmake`, `ament_cmake_python`), and dependencies.
*   **[CMakeLists.txt](./src/pseudo_rgbd_slam/CMakeLists.txt)**: Configures build directives, links against Pangolin and ORB-SLAM2, and installs executable targets and modules.
*   **[launch/slam_launch.py](./src/pseudo_rgbd_slam/launch/slam_launch.py)**: Orchestrates launching the entire pipeline (broadcaster node, metric depth estimator node, pseudo SLAM C++ node, live HSV viewer, and RViz2 configuration).
*   **[config/TUM1.yaml](./src/pseudo_rgbd_slam/config/TUM1.yaml)**: Calibration and parameters for the TUM Freiburg 1 camera used by ORB-SLAM2.
*   **[config/slam_config.rviz](./src/pseudo_rgbd_slam/config/slam_config.rviz)**: Preconfigured RViz2 layout showing the 3D map points, camera trajectory path, and transform frames.

#### Modular ROS 2 Nodes
*   **[image_broadcaster_node.py](./src/pseudo_rgbd_slam/pseudo_rgbd_slam/image_broadcaster_node.py)**: Reads the TUM dataset images/timestamps sequentially, generates `sensor_msgs/Image` and `sensor_msgs/CameraInfo` messages, and publishes them at the native frame rate.
*   **[depth_estimator_node.py](./src/pseudo_rgbd_slam/pseudo_rgbd_slam/depth_estimator_node.py)**: Subscribes to the RGB image stream, processes frames through the metric depth model on CUDA, and publishes a `32FC1` (meters) depth map image.
*   **[pseudo_slam_node.cpp](./src/pseudo_rgbd_slam/src/pseudo_slam_node.cpp)**: A highly optimized C++ node that synchronizes the RGB and estimated depth feeds, wraps ORB-SLAM2 for camera tracking, and publishes the trajectory path, camera transforms, and reconstructed 3D map points.
*   **[viewer_node.py](./src/pseudo_rgbd_slam/pseudo_rgbd_slam/viewer_node.py)**: Subscribes to the RGB and estimated depth streams, mapping depth ranges into a JET color-map for live visualization.

---

## 4. Performance Summary and Real-Time Feasibility

### 4.1. Real-Time Benchmarking

Testing was performed on an Intel CPU with an **NVIDIA GeForce RTX 3050 6GB Laptop GPU** running on local display session `:1`.

| Pipeline Node | Running Device | Average Processing Latency | Average Frame Rate (FPS) |
| :--- | :--- | :--- | :--- |
| **Node A (Broadcaster)** | CPU (Thread-based sleep) | <1.0 ms | 30.0 FPS |
| **Node B (Depth Estimator)** | **NVIDIA RTX 3050 GPU** | **77.2 ms** | **11.82 FPS** |
| **Node B (Depth Estimator)** | CPU (Fallback) | ~350.0 ms | ~2.8 FPS |
| **Node C (Pseudo SLAM C++)** | CPU (Single thread tracking) | ~15.0 ms | >60.0 FPS (Unthrottled) |

### 4.2. Analysis
- **System Bottleneck**: The deep learning-based metric depth estimation is the core bottleneck. Running `Depth-Anything-V2-Metric-Indoor-Small-hf` on CUDA yields ~12 FPS.
- **Orchestration**: Since the broadcaster streams at 30 FPS, the depth estimator drops frames if it cannot keep up, or message filters synchronize them at the lower rate. The C++ SLAM tracker is highly optimized, taking only 15ms per frame.
- **SLAM Integrity**: ORB-SLAM2 successfully initialized tracking with `1009` points in the map on the `fr1/desk` sequence. There were no tracking drops, and it successfully established continuous pose estimations. The C++17 compilation fixed the STL memory allocation mismatches between standard packages.

# Neural SLAM: Pseudo RGB-D SLAM Setup & Execution Guide

This guide details the step-by-step procedure to clone, compile, and run the **Pseudo RGB-D SLAM** pipeline using a monocular metric depth estimation neural network (**Depth-Anything-V2**) and **ORB-SLAM2** in a **ROS 2** environment.

---

## 📋 Prerequisites

Before proceeding, ensure your system meets the following requirements:

| Requirement | Details |
| :--- | :--- |
| **Operating System** | Ubuntu 22.04 LTS or Ubuntu 24.04 LTS |
| **ROS 2 Distribution**| ROS 2 Jazzy Jalisco (or ROS 2 Humble Hawksbill) |
| **Python Version** | Python 3.10 or higher (with `python3-venv` and `pip` installed) |
| **GPU (Recommended)** | NVIDIA GPU with CUDA support (e.g., RTX 3050 or higher) for real-time depth estimation |
| **Libraries & Tools** | `build-essential`, `cmake`, `git`, `wget`, `tar`, `pkg-config`, `libopencv-dev`, `libglew-dev` |

---

## 🚀 Step-by-Step Setup

### 1. Clone the Repository
Clone the repository and navigate into the workspace directory:
```bash
git clone https://github.com/Prithvi-R/Neural_SLAM.git
cd Neural_SLAM
```

### 2. Install SLAM Dependencies & Download Dataset
Run the dependency setup script. This script dynamically resolves your workspace location and will:
1. Clone and compile **Pangolin v0.6** from source.
2. Clone and compile **ORB-SLAM2** (OpenCV 4 fixed version) with custom patches for modern C++14/C++17 compilers.
3. Extract the DBoW2 vocabulary file (`ORBvoc.txt`).
4. Download the **TUM RGB-D `fr1/desk` dataset** (1.2 GB) and extract it to the `data/` directory.

```bash
chmod +x install_deps.sh
./install_deps.sh
```

> [!NOTE]
> Compilation of Pangolin and ORB-SLAM2 might take a few minutes depending on your CPU core count.

### 3. Set up the Python Virtual Environment
The metric depth estimator node requires PyTorch and Hugging Face Transformers. To keep the system environment clean, create a local Python virtual environment named `env` inside the workspace root:

```bash
# Create virtual environment
python3 -m venv env

# Activate the virtual environment
source env/bin/activate

# Upgrade pip
pip install --upgrade pip

# Install PyTorch (with CUDA support if you have a GPU, otherwise CPU-only)
# For CUDA 12.1:
pip install torch torchvision --index-url https://download.pytorch.org/whl/cu121

# Install HuggingFace Transformers and computer vision helper libraries
pip install transformers opencv-python numpy

# Deactivate the virtual environment
deactivate
```

> [!IMPORTANT]
> The Python depth estimator node is configured to automatically discover and use this virtual environment's site-packages when run via `ros2 launch`, ensuring Python libraries are loaded correctly regardless of your system configuration.

### 4. Build the ROS 2 Workspace
Compile the `pseudo_rgbd_slam` ROS 2 package using `colcon`:

```bash
# 1. Source your global ROS 2 setup
source /opt/ros/jazzy/setup.bash  # Replace 'jazzy' with 'humble' if applicable

# 2. Build the workspace
colcon build --symlink-install
```

---

## 🏃 Execution

You can run the pipeline either using the automated recorder pipeline script or by launching the nodes manually.

### Option A: Automated Recording Pipeline (Recommended)
If you want to run the pipeline and record a video of the execution automatically, run the wrapper script. It dynamically updates settings, runs a screen recorder on display session `:1`, starts the ROS 2 pipeline, lets it run for 55 seconds to process all frames, and saves the final video to `recording.mkv` in the workspace root.

```bash
chmod +x run_pipeline.sh
./run_pipeline.sh
```

### Option B: Manual Execution & Interactive Visualization
If you are running on a local desktop session and want to interact with Pangolin, RViz2, and the live camera streams in real-time, execute the launch file directly:

```bash
# 1. Source the environment
source /opt/ros/jazzy/setup.bash
source install/setup.bash

# 2. Run the ROS 2 Launch File
ros2 launch pseudo_rgbd_slam slam_launch.py
```

This launch file starts:
* **Node A (Image Broadcaster)**: Reads RGB images from the TUM dataset and streams them on `/camera/rgb/image_raw` at native frame intervals.
* **Node B (Depth Estimator)**: Receives RGB images, runs monocular metric depth inference, and publishes 32-bit float metric depth maps on `/camera/depth/image_raw`.
* **Node C (Pseudo SLAM C++)**: Synchronizes RGB and Depth, runs ORB-SLAM2 tracking/mapping, and publishes the trajectory path, TF frames, and 3D point cloud map.
* **Node D (Live Viewer)**: Displays the raw RGB feed and a color-mapped JET depth feed.
* **RViz2**: Displays the real-time camera trajectory path and the reconstructed 3D map points.

---

## 🛠️ Troubleshooting & Configuration

> [!TIP]
> **Running on CPU (No GPU/Low VRAM)**
> If you do not have an NVIDIA GPU or run into VRAM limitations, you can configure the depth estimator to run on CPU. Open `src/pseudo_rgbd_slam/launch/slam_launch.py` and modify the parameter `use_gpu` to `False`:
> ```python
>     depth_estimator_node = Node(
>         package=package_name,
>         executable='depth_estimator_node.py',
>         name='depth_estimator_node',
>         output='screen',
>         parameters=[{'use_gpu': False}] # Changed from True to False
>     )
> ```

> [!WARNING]
> **Headless Environments & Pangolin GUI**
> ORB-SLAM2 uses Pangolin for 3D visualization, which requires an active X Server display. If you are running the pipeline inside a headless virtual machine, Docker container, or SSH session without a GUI display, make sure to set the `use_viewer` parameter to `False` in the launch file to prevent Pangolin segmentation faults:
> ```python
>         parameters=[{
>             'vocab_file': os.path.join(workspace_dir, 'deps', 'ORB_SLAM2', 'Vocabulary', 'ORBvoc.txt'),
>             'settings_file': settings_file_path,
>             'use_viewer': False # Changed from True to False
>         }]
> ```

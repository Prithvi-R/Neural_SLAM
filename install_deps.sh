#!/usr/bin/env bash
set -e

# Define paths dynamically relative to script location
WORKSPACE_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
DEPS_DIR="${WORKSPACE_DIR}/deps"
mkdir -p "${DEPS_DIR}"

echo "========================================="
echo "Installing SLAM Dependencies"
echo "========================================="

# 1. Clone and build Pangolin v0.6
if [ ! -d "${DEPS_DIR}/Pangolin" ]; then
    echo "Cloning Pangolin v0.6..."
    git clone -b v0.6 https://github.com/stevenlovegrove/Pangolin.git "${DEPS_DIR}/Pangolin"
    echo "Building Pangolin..."
    cd "${DEPS_DIR}/Pangolin"
    mkdir build
    cd build
    cmake ..
    make -j$(nproc)
else
    echo "Pangolin already cloned."
fi

# 2. Clone and build ORB-SLAM2 (OpenCV 4 fixed version)
if [ ! -d "${DEPS_DIR}/ORB_SLAM2" ]; then
    echo "Cloning ORB_SLAM2 (OpenCV 4 fixed version)..."
    git clone https://github.com/shanpenghui/ORB_SLAM2_fixed.git "${DEPS_DIR}/ORB_SLAM2"
    cd "${DEPS_DIR}/ORB_SLAM2"
    
    echo "Applying patches for modern compilers (GCC 13/C++17 compatibility)..."
    # Add missing headers like <unistd.h> and <cstdint> if needed
    # Update CMakeLists to use C++14/C++17 explicitly to ensure modern compile
    sed -i 's/-march=native/-march=native -std=c++14/g' CMakeLists.txt
    
    echo "Building ORB_SLAM2 and third-party libraries..."
    chmod +x build.sh
    ./build.sh
else
    echo "ORB_SLAM2 already cloned."
fi

# 3. Extract vocabulary file
cd "${DEPS_DIR}/ORB_SLAM2/Vocabulary"
if [ ! -f "ORBvoc.txt" ]; then
    echo "Extracting ORBvoc.txt..."
    tar -xf ORBvoc.txt.tar.gz
else
    echo "ORBvoc.txt already extracted."
fi

# 4. Download and extract TUM RGB-D fr1/desk dataset
DATA_DIR="${WORKSPACE_DIR}/data"
mkdir -p "${DATA_DIR}"
cd "${WORKSPACE_DIR}"

if [ ! -f "rgbd_dataset_freiburg1_desk.tgz" ]; then
    echo "Downloading TUM RGB-D fr1/desk dataset (1.2 GB)..."
    wget https://vision.in.tum.de/rgbd/dataset/freiburg1/rgbd_dataset_freiburg1_desk.tgz
else
    echo "Dataset archive already downloaded."
fi

if [ ! -d "${DATA_DIR}/rgbd_dataset_freiburg1_desk" ]; then
    echo "Extracting dataset..."
    tar -xf rgbd_dataset_freiburg1_desk.tgz -C "${DATA_DIR}"
else
    echo "Dataset already extracted."
fi

echo "========================================="
echo "Dependencies built and dataset ready!"
echo "========================================="

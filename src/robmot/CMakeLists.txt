cmake_minimum_required(VERSION 3.22)
project(robmot)

# 1. Compiler & Standard
set(CMAKE_C_COMPILER /usr/bin/gcc-13)
set(CMAKE_CXX_COMPILER /usr/bin/g++-13)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fuse-ld=lld")
set(CMAKE_CXX_FLAGS_DEBUG "-O0 -g1")

# 2. External Paths (LibTorch & CUDA)
set(CMAKE_PREFIX_PATH "/home/mohamed-nagy/libtorch" ${CMAKE_PREFIX_PATH})
set(CUDA_TOOLKIT_ROOT_DIR /usr/local/cuda-12.8)
set(CMAKE_CUDA_COMPILER /usr/local/cuda-12.8/bin/nvcc)

# 3. Find Packages
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED) # Found in your log!
find_package(autoware_perception_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(CUDAToolkit REQUIRED)
find_package(robmot_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)

# 4. Project Sources
set(PROJECT_SOURCES
        src/main.cpp
        src/datatype/data_structure.cpp
        src/util.cpp
        src/object_detection_module/ObjectDetection.cpp
        src/calibration_module/PointCloudCalibration.cpp
        src/memory_module/MemoryManagement.cpp
        src/association_module/ObjectAssociation.cpp
        src/motion_model/DynamicMotionModel.cpp
        src/tracking_module/KF_Tracking.cpp
        src/tracking_module/KalmanFilter.cpp
        src/config/config.cpp
        src/datatype/Box3D.cpp
)

# 5. Build Executable
add_executable(robmot ${PROJECT_SOURCES})

# 6. Modern Include Management
# Adding cv_bridge specifically here ensures the headers are visible to the compiler
target_include_directories(robmot PRIVATE
        include
        ${EIGEN3_INCLUDE_DIR}
        ${cv_bridge_INCLUDE_DIRS}  # <--- CRITICAL FIX
)

# 7. Dependencies (The ROS 2 Way)
ament_target_dependencies(
        robmot
        rclcpp
        sensor_msgs
        std_msgs
        cv_bridge
        autoware_perception_msgs
        tf2_ros
        tf2_geometry_msgs
        robmot_msgs
        visualization_msgs
        tf2_eigen
)

# 8. Linking (The Modern CMake Way)
target_link_libraries(
        robmot
        ${TORCH_LIBRARIES}
        CUDA::cudart
)

# 9. Compiler Definitions
target_compile_definitions(robmot PRIVATE "USE_CUDA")

# 10. Install
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}/)
install(TARGETS robmot DESTINATION lib/${PROJECT_NAME})

ament_package()

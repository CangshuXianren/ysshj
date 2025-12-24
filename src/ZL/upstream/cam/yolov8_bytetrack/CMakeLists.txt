cmake_minimum_required(VERSION 3.10)

project(yolov8_bytetrack)

add_definitions(-DROOT_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/\")
add_definitions(-std=c++11)
add_definitions(-DAPI_EXPORTS)
set(CMAKE_CXX_STANDARD 11)
set(CMAKE_BUILD_TYPE release)

find_package(catkin REQUIRED
    roscpp
    std_msgs
    sensor_msgs
    message_generation
    message_filters
    quadrotor_msgs
    cv_bridge_1
    # image_transport
)

find_package (Eigen3 3.3 REQUIRED NO_MODULE)
find_package(OpenCV 4 REQUIRED ) # 4.8.1
find_package(realsense2 REQUIRED)

catkin_package(
  LIBRARIES cv_bridge_1
#  INCLUDE_DIRS include
#  LIBRARIES yolov5_trace
CATKIN_DEPENDS 
        roscpp 
        std_msgs 
        message_runtime 
        message_filters 
        sensor_msgs
        quadrotor_msgs
        cv_bridge_1
#  DEPENDS system_lib
)

include_directories(
    include
    ${catkin_INCLUDE_DIRS}
    "/usr/include/eigen3"
    ${OpenCV_INCLUDE_DIRS}/include
    /usr/include
    ${PROJECT_SOURCE_DIR}/plugin
    ${PROJECT_SOURCE_DIR}/include/bytetrack
    ${PROJECT_SOURCE_DIR}/include/yolo
    
)

link_directories(
    lib
    ${catkin_LIB_DIRS}
    ${PROJECT_SOURCE_DIR}/lib
)

include_directories("/usr/include/eigen3")

# include and link dirs of cuda and tensorrt, you need adapt them if yours are different
# ============= cuda ============
find_package(CUDA REQUIRED)
include_directories(/usr/local/cuda/include)
link_directories(/usr/local/cuda/lib64)

# ============= tensorrt ============
if (CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
  message("Embed_platform on")
  include_directories(/usr/include/aarch64-linux-gnu)
  link_directories(/usr/lib/aarch64-linux-gnu)
else()
  message("Embed_platform off")
  include_directories(/usr/include/x86_64-linux-gnu)
  link_directories(/usr/lib/x86_64-linux-gnu)
  include_directories(/home/niu2lt/soft_env/trt/TensorRT-8.6.1.6.Linux.x86_64-gnu.cuda-11.8/TensorRT-8.6.1.6/include)
  link_directories(/home/niu2lt/soft_env/trt/TensorRT-8.6.1.6.Linux.x86_64-gnu.cuda-11.8/TensorRT-8.6.1.6/lib)
endif()

# ============ opencv ============
# find_package(OpenCV)
# include_directories(${OpenCV_INCLUDE_DIRS})

# =========== bytetrack lib ===========
# include_directories(${PROJECT_SOURCE_DIR}/bytetrack/include)
# file(GLOB_RECURSE SRCS01 ${PROJECT_SOURCE_DIR}/bytetrack/src/*.cpp)
file(GLOB_RECURSE SRCS01 ${PROJECT_SOURCE_DIR}/src/bytetrack/*.cpp)
add_library(bytetrack SHARED ${SRCS01})
target_link_libraries(bytetrack cudart nvinfer ${OpenCV_LIBS})

# ============= yolov8 lib =============
# include_directories(${PROJECT_SOURCE_DIR}/yolo/include)
# include_directories(${PROJECT_SOURCE_DIR}/yolo/plugin)
# file(GLOB_RECURSE SRCS02 ${PROJECT_SOURCE_DIR}/yolo/src/*.cpp ${PROJECT_SOURCE_DIR}/yolo/src/*.cu ${PROJECT_SOURCE_DIR}/yolo/plugin/*.cu)
file(GLOB_RECURSE SRCS02 ${PROJECT_SOURCE_DIR}/src/yolo/*.cpp ${PROJECT_SOURCE_DIR}/src/yolo/*.cu ${PROJECT_SOURCE_DIR}/plugin/*.cu)
cuda_add_library(yolo_infer SHARED ${SRCS02})
target_link_libraries(yolo_infer nvinfer cudart ${OpenCV_LIBS})

# ======== main execute file ========
# message(STATUS "    include path: ${OpenCV_INCLUDE_DIRS}")
# message(STATUS "    OpenCV_LIBRARIES: ${OpenCV_LIBRARIES}")
# message(STATUS "    OpenCV_LIBS: ${OpenCV_LIBS}")
# message(STATUS "    catkin_LIBRARIES: ${catkin_LIBRARIES}")
# add_executable(main ${PROJECT_SOURCE_DIR}/main.cpp)
# target_link_libraries(main bytetrack yolo_infer)
add_executable(yolov8_bytetrack_node ${PROJECT_SOURCE_DIR}/main.cpp)

# file(GLOB_RECURSE OLD_OPENCV "/usr/lib/x86_64-linux-gnu/libopencv*")
# list(REMOVE_ITEM catkin_LIBRARIES ${OLD_OPENCV})
# message(STATUS "    catkin_LIBRARIES: ${catkin_LIBRARIES}")

# target_link_libraries(yolov8_bytetrack_node bytetrack yolo_infer ${catkin_LIBRARIES} libcv_bridge_1.so)
target_link_libraries(yolov8_bytetrack_node bytetrack yolo_infer ${catkin_LIBRARIES} ${cv_bridge_1_LIBRARIES})


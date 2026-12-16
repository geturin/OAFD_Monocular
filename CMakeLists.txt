cmake_minimum_required(VERSION 3.10)
project(oafd)

find_package(catkin REQUIRED COMPONENTS roscpp rospy cv_bridge geometry_msgs
  sensor_msgs std_msgs std_srvs tf2_ros)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenGL REQUIRED)
find_package(GLEW REQUIRED)
find_package(gazebo REQUIRED)
catkin_python_setup()
catkin_package()

set(OAFD_VENDOR "${CATKIN_DEVEL_PREFIX}/../vendor" CACHE PATH "Pinned upstream libraries")
set(OAFD_TORCH "${OAFD_VENDOR}/cpu/libtorch" CACHE PATH "LibTorch C++11 ABI distribution")
set(orb "${OAFD_VENDOR}/ORB_SLAM3")
if(NOT EXISTS "${orb}/include/System.h" OR NOT EXISTS "${OAFD_TORCH}/lib/libtorch.so")
  message(FATAL_ERROR "Run tools/build.sh to provision ORB-SLAM3 and LibTorch")
endif()

add_executable(oafd_mono src/mono.cpp)
target_compile_features(oafd_mono PRIVATE cxx_std_14)
target_include_directories(oafd_mono SYSTEM PRIVATE ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIR} "${orb}" "${orb}/include"
  "${orb}/include/CameraModels" "${OAFD_VENDOR}/pangolin/include")
target_compile_definitions(oafd_mono PRIVATE OAFD_VOCABULARY="${orb}/Vocabulary/ORBvoc.txt")
target_link_libraries(oafd_mono PRIVATE ${catkin_LIBRARIES} ${OpenCV_LIBS}
  "${orb}/lib/libORB_SLAM3.so" "${OAFD_VENDOR}/pangolin/lib/libpangolin.so"
  GLEW::GLEW OpenGL::GL)

# This target only calls the prebuilt C++ API. It never compiles CUDA kernels
# and does not require nvcc or Torch's global compiler flags in other packages.
add_executable(oafd_midas src/midas.cpp)
target_compile_features(oafd_midas PRIVATE cxx_std_17)
target_include_directories(oafd_midas SYSTEM PRIVATE ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS} "${OAFD_TORCH}/include" "${OAFD_TORCH}/include/torch/csrc/api/include")
target_compile_definitions(oafd_midas PRIVATE OAFD_MODEL="${OAFD_VENDOR}/model-small-traced.pt")
target_link_libraries(oafd_midas PRIVATE ${catkin_LIBRARIES} ${OpenCV_LIBS}
  "-Wl,--no-as-needed" "${OAFD_TORCH}/lib/libtorch.so" "${OAFD_TORCH}/lib/libtorch_cpu.so"
  "${OAFD_TORCH}/lib/libc10.so" "-Wl,--as-needed")

link_directories(${GAZEBO_LIBRARY_DIRS})
add_library(oafd_vehicle SHARED src/gazebo_vehicle.cpp)
target_compile_features(oafd_vehicle PRIVATE cxx_std_17)
target_include_directories(oafd_vehicle SYSTEM PRIVATE ${catkin_INCLUDE_DIRS} ${GAZEBO_INCLUDE_DIRS})
target_link_libraries(oafd_vehicle PRIVATE ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})

catkin_install_python(PROGRAMS scripts/Tello_node.py scripts/mapper.py scripts/planner_ctrl.py
  scripts/sim_demo.py scripts/check_experiment.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
set_target_properties(oafd_mono oafd_midas PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)
install(TARGETS oafd_mono oafd_midas oafd_vehicle
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION})
install(DIRECTORY config launch models worlds DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

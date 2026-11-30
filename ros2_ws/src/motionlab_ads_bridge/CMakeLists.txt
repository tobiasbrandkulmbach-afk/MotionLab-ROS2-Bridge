cmake_minimum_required(VERSION 3.8)
project(motionlab_ads_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
set(THREADS_PREFER_PTHREAD_FLAG ON)
find_package(Threads REQUIRED)

# Beckhoff ADS library (github.com/Beckhoff/ADS), built beforehand with meson/ninja as in the MAS418 example:
#   git clone https://github.com/Beckhoff/ADS $ADS_ROOT && cd $ADS_ROOT && meson setup build && ninja -C build
set(ADS_ROOT "/opt/motionlab-ros2/ADS" CACHE PATH "checkout of github.com/Beckhoff/ADS with a meson build in build/")
find_library(LIBADS_LIBRARY NAMES libAdsLib.a AdsLib HINTS "${ADS_ROOT}/build" REQUIRED NO_DEFAULT_PATH)

add_executable(ads_bridge src/ads_bridge_node.cpp)
target_compile_features(ads_bridge PUBLIC cxx_std_17)
target_include_directories(ads_bridge PRIVATE include "${ADS_ROOT}/AdsLib")
target_link_libraries(ads_bridge ${LIBADS_LIBRARY} Threads::Threads)
ament_target_dependencies(ads_bridge rclcpp std_msgs sensor_msgs diagnostic_msgs)

install(TARGETS ads_bridge DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_package()

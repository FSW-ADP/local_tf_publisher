cmake_minimum_required(VERSION 3.5)
project(local_tf_publisher)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options() #(-Wall -Wextra) #-Wpedantic)
endif()

#GeographicLib fix broken standart install path
find_package(PkgConfig REQUIRED)
pkg_check_modules(GEOGRAPHICLIB REQUIRED geographiclib)

# Map the PkgConfig variables so the rest of the package can use them
if(GEOGRAPHICLIB_FOUND)
    set(GeographicLib_INCLUDE_DIRS ${GEOGRAPHICLIB_INCLUDE_DIRS})
    set(GeographicLib_LIBRARIES ${GEOGRAPHICLIB_LIBRARIES})
else()
    # Fallback to the old method just in case
    find_package(GeographicLib REQUIRED)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(lanelet2_core REQUIRED)
find_package(lanelet2_projection REQUIRED)
find_package(lanelet2_routing REQUIRED)
find_package(lanelet2_traffic_rules REQUIRED)
find_package(lanelet_map_msgs REQUIRED)


add_executable(local_tf_publisher src/local_tf_publisher.cpp)


ament_target_dependencies(
	local_tf_publisher 
	rclcpp
	tf2_ros
	std_msgs 
	sensor_msgs 
	#GeographicLib 
	"geometry_msgs"
	nav_msgs
	"lanelet2_core"
	"lanelet2_projection"
	"lanelet2_routing"
	"lanelet_map_msgs"
)

TARGET_LINK_LIBRARIES(local_tf_publisher dl -lboost_system)# -pthread  -lcrypt -lm -lpthread)
TARGET_LINK_LIBRARIES(local_tf_publisher ${GeographicLib_LIBRARIES})


install(TARGETS
        local_tf_publisher
  DESTINATION lib/${PROJECT_NAME}
)

# Static vehicle/visualization transforms
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)


ament_package()

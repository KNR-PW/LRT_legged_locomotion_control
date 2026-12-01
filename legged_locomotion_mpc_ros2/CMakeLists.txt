cmake_minimum_required(VERSION 3.16)
project(legged_locomotion_mpc_ros2)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)

# Resolve for the package path at compile time.
configure_file(
  "${PROJECT_SOURCE_DIR}/include/${PROJECT_NAME}/path_management/package_path.h.in"
  "${PROJECT_SOURCE_DIR}/include/${PROJECT_NAME}/path_management/package_path.h" @ONLY
)

##################
## Dependencies ##
##################

find_package(ament_cmake REQUIRED)

set(THIS_PACKAGE_DEPENDS
  rclcpp
  rclcpp_lifecycle

  tf2_eigen

  sensor_msgs
  visualization_msgs
  geometry_msgs
  nav_msgs
  trajectory_msgs

  legged_locomotion_mpc
  contact_msgs
  legged_locomotion_msgs
  ocs2_ros_interfaces
  convex_plane_decomposition_msgs
)

foreach(Dependency IN ITEMS ${THIS_PACKAGE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

# Same flags as locomotion_mpc and floating_base_model are compiled with
set(FLAGS
  -Wno-ignored-attributes
  -Wno-invalid-partial-specialization   # to silence warning with unsupported Eigen Tensor
  -DPINOCCHIO_URDFDOM_TYPEDEF_SHARED_PTR
  -DPINOCCHIO_URDFDOM_USE_STD_SHARED_PTR
)

add_library(${PROJECT_NAME}
  src/visualization/LeggedVisualizer.cpp
)

target_include_directories(${PROJECT_NAME}
  PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)

ament_target_dependencies(${PROJECT_NAME} ${THIS_PACKAGE_DEPENDS})
target_compile_options(${PROJECT_NAME} PUBLIC ${FLAGS})

# Legged MPC controller
add_executable(legged_locomotion_mpc_controller_node
  src/controller/LeggedLocomotionMpcControllerNode.cpp
  src/controller/MpcPolicyConversions.cpp
  src/controller/main.cpp
)
target_link_libraries(legged_locomotion_mpc_controller_node ${PROJECT_NAME})
ament_target_dependencies(legged_locomotion_mpc_controller_node ${THIS_PACKAGE_DEPENDS})

# Meldog demos
add_executable(${PROJECT_NAME}_meldog_demo_planar_terrain
  src/demos/meldog_demo/meldog_demo_planar_terrain.cpp
)
target_link_libraries(${PROJECT_NAME}_meldog_demo_planar_terrain ${PROJECT_NAME})
ament_target_dependencies(${PROJECT_NAME}_meldog_demo_planar_terrain ${THIS_PACKAGE_DEPENDS})

add_executable(${PROJECT_NAME}_meldog_demo_segmented_terrain
  src/demos/meldog_demo/meldog_demo_segmented_terrain.cpp
)
target_link_libraries(${PROJECT_NAME}_meldog_demo_segmented_terrain ${PROJECT_NAME})
ament_target_dependencies(${PROJECT_NAME}_meldog_demo_segmented_terrain ${THIS_PACKAGE_DEPENDS})

# Melman demo
add_executable(${PROJECT_NAME}_melman_demo
  src/demos/melman_demo/melman_demo.cpp
)
target_link_libraries(${PROJECT_NAME}_melman_demo ${PROJECT_NAME})
ament_target_dependencies(${PROJECT_NAME}_melman_demo ${THIS_PACKAGE_DEPENDS})

#########################
###   CLANG TOOLING   ###
#########################

find_package(cmake_clang_tools QUIET)
if(cmake_clang_tools_FOUND)
    message(STATUS "Run clang tooling for target " ${PROJECT_NAME})
    add_clang_tooling(
            TARGETS ${PROJECT_NAME}
            SOURCE_DIRS src include
            CT_HEADER_DIRS include
            CF_WERROR
    )
endif (cmake_clang_tools_FOUND)


#############
## Install ##
#############

install(TARGETS legged_locomotion_mpc_controller_node
    DESTINATION lib/${PROJECT_NAME})
    
install(TARGETS ${PROJECT_NAME}_meldog_demo_planar_terrain
    DESTINATION lib/${PROJECT_NAME})

install(TARGETS ${PROJECT_NAME}_meldog_demo_segmented_terrain
    DESTINATION lib/${PROJECT_NAME})

install(TARGETS ${PROJECT_NAME}_melman_demo
    DESTINATION lib/${PROJECT_NAME})

install(TARGETS
  ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

# Launch files, ocs2 configs and ROS parameters
install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(${THIS_PACKAGE_DEPENDS})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

ament_package()

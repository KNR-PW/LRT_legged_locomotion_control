cmake_minimum_required(VERSION 3.16)
project(legged_locomotion_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)

##################
## Dependencies ##
##################
find_package(ament_cmake REQUIRED)

set(THIS_PACKAGE_DEPENDS
  ocs2_core
  ocs2_oc
  ocs2_mpc
  ocs2_sqp
  ocs2_ddp
  floating_base_model
  terrain_model
  legged_locomotion_mpc
  legged_whole_body_control
)

foreach(Dependency IN ITEMS ${THIS_PACKAGE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

set(FLAGS
  ${OCS2_CXX_FLAGS}
  ${pinocchio_CFLAGS_OTHER}
  -Wno-ignored-attributes
  -Wno-invalid-partial-specialization   # to silence warning with unsupported Eigen Tensor
  -DPINOCCHIO_URDFDOM_TYPEDEF_SHARED_PTR
  -DPINOCCHIO_URDFDOM_USE_STD_SHARED_PTR
)

###########
## Build ##
###########
add_library(${PROJECT_NAME}
  src/LocomotionController.cpp
  src/PlannedFoothold.cpp
)

target_include_directories(${PROJECT_NAME}
  PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)

ament_target_dependencies(${PROJECT_NAME} ${THIS_PACKAGE_DEPENDS})
target_compile_options(${PROJECT_NAME} PUBLIC ${FLAGS})

#############
## Install ##
#############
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

ament_export_dependencies(${THIS_PACKAGE_DEPENDS})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

#############
## Testing ##
#############
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  # Robot configs of the ROS packages (sources of this repository)
  ament_add_gtest(${PROJECT_NAME}_test
    test/LocomotionControllerTest.cpp
    TIMEOUT 600
  )
  target_compile_definitions(${PROJECT_NAME}_test PRIVATE
    MPC_CONFIG_DIRECTORY="${CMAKE_CURRENT_SOURCE_DIR}/../legged_locomotion_mpc_ros2/config"
    WBC_CONFIG_DIRECTORY="${CMAKE_CURRENT_SOURCE_DIR}/../legged_whole_body_control_ros2/config"
  )
  ament_target_dependencies(${PROJECT_NAME}_test ${THIS_PACKAGE_DEPENDS})
  target_link_libraries(${PROJECT_NAME}_test ${PROJECT_NAME})

  # Start of walking from standing with velocity commands (MPC failures at starts of the RL evaluation), robot configs
  ament_add_gtest(${PROJECT_NAME}_start_test
    test/StartFromStandingTest.cpp
    TIMEOUT 1200
  )
  target_compile_definitions(${PROJECT_NAME}_start_test PRIVATE
    MPC_CONFIG_DIRECTORY="${CMAKE_CURRENT_SOURCE_DIR}/../legged_locomotion_mpc_ros2/config"
    WBC_CONFIG_DIRECTORY="${CMAKE_CURRENT_SOURCE_DIR}/../legged_whole_body_control_ros2/config"
  )
  ament_target_dependencies(${PROJECT_NAME}_start_test ${THIS_PACKAGE_DEPENDS})
  target_link_libraries(${PROJECT_NAME}_start_test ${PROJECT_NAME})

  # Without the MPC (fast)
  ament_add_gtest(${PROJECT_NAME}_planned_foothold_test
    test/PlannedFootholdTest.cpp
  )
  target_link_libraries(${PROJECT_NAME}_planned_foothold_test ${PROJECT_NAME})
endif()

ament_package()

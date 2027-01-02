cmake_minimum_required(VERSION 3.16)
project(legged_locomotion_rl)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)

##################
## Dependencies ##
##################
find_package(ament_cmake REQUIRED)
find_package(Threads REQUIRED)

set(THIS_PACKAGE_DEPENDS
  ocs2_core
  floating_base_model
  terrain_model
  legged_locomotion_controller
)

foreach(Dependency IN ITEMS ${THIS_PACKAGE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

# RLtools (header only), sources in this repository
set(RL_TOOLS_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../rl-tools/include" CACHE PATH "RLtools include directory")
if(NOT EXISTS "${RL_TOOLS_INCLUDE_DIR}/rl_tools/rl_tools.h")
  message(FATAL_ERROR "RLtools not found in RL_TOOLS_INCLUDE_DIR: ${RL_TOOLS_INCLUDE_DIR}")
endif()

# MuJoCo (release archive for Linux) in this repository, without it the MuJoCo simulator is not built
set(MUJOCO_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../mujoco" CACHE PATH "Directory of the MuJoCo release")
if(EXISTS "${MUJOCO_DIRECTORY}/lib/libmujoco.so" AND EXISTS "${MUJOCO_DIRECTORY}/include/mujoco/mujoco.h")
  set(MUJOCO_FOUND TRUE)
else()
  set(MUJOCO_FOUND FALSE)
  message(WARNING "MuJoCo not found in MUJOCO_DIRECTORY: ${MUJOCO_DIRECTORY}, simulator is not built")
endif()

# Robot configs of the MPC and WBC nodes (sources of this repository), default arguments of the training
set(MPC_CONFIG_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../legged_locomotion_mpc_ros2/config")
set(WBC_CONFIG_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../legged_whole_body_control_ros2/config")

# Scene of the training (scripts/generate_terrain_scene.py), the small scene flat_stairs.xml is used by tests
set(TRAINING_SCENE_FILE "${CMAKE_CURRENT_SOURCE_DIR}/config/mujoco/terrain_grid.xml")

# Compile time parameters of the SAC training (types of RLtools), runtime ones are in config/training.info:
# environments stepped in parallel threads (also in evaluations), decisions of an episode, transitions of the
# replay buffer of every environment, width and number of layers (with the output layer) of the actor and the
# critics, batch of every training step, steps with random actions before the policy acts and is trained
set(RL_ENVIRONMENT_NUMBER 2 CACHE STRING "Parallel environments of the SAC training")
set(RL_EPISODE_STEP_LIMIT 200 CACHE STRING "Decisions of an episode of the SAC training")
set(RL_REPLAY_BUFFER_CAPACITY 100000 CACHE STRING "Replay buffer transitions of every environment")
set(RL_HIDDEN_DIM 256 CACHE STRING "Width of the hidden layers of the actor and the critics")
set(RL_LAYER_NUMBER 3 CACHE STRING "Layers of the actor and the critics (with the output layer)")
set(RL_BATCH_SIZE 32 CACHE STRING "Batch of every training step of the actor and the critics")
set(RL_WARMUP_STEPS 100 CACHE STRING "Steps with random actions before the training, at least the batch")
set(RL_TRAINING_DEFINITIONS
  RL_ENVIRONMENT_NUMBER=${RL_ENVIRONMENT_NUMBER}
  RL_EPISODE_STEP_LIMIT=${RL_EPISODE_STEP_LIMIT}
  RL_REPLAY_BUFFER_CAPACITY=${RL_REPLAY_BUFFER_CAPACITY}
  RL_HIDDEN_DIM=${RL_HIDDEN_DIM}
  RL_LAYER_NUMBER=${RL_LAYER_NUMBER}
  RL_BATCH_SIZE=${RL_BATCH_SIZE}
  RL_WARMUP_STEPS=${RL_WARMUP_STEPS}
)

# RLtools headers have many unused variables and typedefs
set(RL_TOOLS_COMPILE_OPTIONS -Wno-unused-parameter -Wno-unused-variable -Wno-unused-local-typedefs
  -Wno-unused-but-set-variable)

###########
## Build ##
###########

# Environment without RLtools
add_library(${PROJECT_NAME}
  src/core/FallAnalysis.cpp
  src/core/LeggedEnvironment.cpp
  src/core/LeggedEnvironmentSettings.cpp
  src/core/TerrainSampling.cpp
  src/core/TouchdownStatistics.cpp
  src/core/TrainingLog.cpp
  src/core/TrainingSettings.cpp
)

target_include_directories(${PROJECT_NAME}
  PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)

ament_target_dependencies(${PROJECT_NAME} ${THIS_PACKAGE_DEPENDS})

# MuJoCo simulator, static: used only by executables of this package
if(MUJOCO_FOUND)
  add_library(mujoco_library SHARED IMPORTED)
  set_target_properties(mujoco_library PROPERTIES
    IMPORTED_LOCATION "${MUJOCO_DIRECTORY}/lib/libmujoco.so"
    INTERFACE_INCLUDE_DIRECTORIES "${MUJOCO_DIRECTORY}/include"
  )

  add_library(${PROJECT_NAME}_mujoco STATIC
    src/mujoco/MujocoScene.cpp
    src/mujoco/MujocoSimulator.cpp
    src/mujoco/MujocoSimulatorFactory.cpp
    src/mujoco/MujocoSimulatorSettings.cpp
    src/mujoco/MujocoTerrain.cpp
  )
  ament_target_dependencies(${PROJECT_NAME}_mujoco PUBLIC ${THIS_PACKAGE_DEPENDS})
  target_link_libraries(${PROJECT_NAME}_mujoco PUBLIC ${PROJECT_NAME} mujoco_library)
endif()

# SAC training (RLtools), no BLAS, HDF5 and Tensorboard backends
add_executable(train_sac
  src/train_sac.cpp
)
target_include_directories(train_sac PRIVATE "${RL_TOOLS_INCLUDE_DIR}")
target_link_libraries(train_sac ${PROJECT_NAME} Threads::Threads)
target_compile_definitions(train_sac PRIVATE
  RL_TOOLS_BACKEND_DISABLE_BLAS
  RL_TOOLS_DISABLE_HDF5
  RL_TOOLS_DISABLE_TENSORBOARD
  ${RL_TRAINING_DEFINITIONS}
  TRAINING_CONFIG_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/training.info"
  ENVIRONMENT_CONFIG_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/legged_environment.info"
  MPC_CONFIG_DIRECTORY="${MPC_CONFIG_DIRECTORY}"
  WBC_CONFIG_DIRECTORY="${WBC_CONFIG_DIRECTORY}"
)
target_compile_options(train_sac PRIVATE ${RL_TOOLS_COMPILE_OPTIONS})

if(MUJOCO_FOUND)
  target_link_libraries(train_sac ${PROJECT_NAME}_mujoco)
  target_compile_definitions(train_sac PRIVATE
    MUJOCO_SIMULATOR
    SIMULATOR_CONFIG_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/mujoco_simulator.info"
    SCENE_FILE="${TRAINING_SCENE_FILE}"
  )

  # Episodes with random actions, without a learned policy
  add_executable(evaluate_random_actions
    src/evaluate_random_actions.cpp
  )
  target_link_libraries(evaluate_random_actions ${PROJECT_NAME}_mujoco Threads::Threads)
  target_compile_definitions(evaluate_random_actions PRIVATE
    ENVIRONMENT_CONFIG_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/legged_environment.info"
    SIMULATOR_CONFIG_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/mujoco_simulator.info"
    SCENE_FILE="${TRAINING_SCENE_FILE}"
    MPC_CONFIG_DIRECTORY="${MPC_CONFIG_DIRECTORY}"
    WBC_CONFIG_DIRECTORY="${WBC_CONFIG_DIRECTORY}"
  )

  # Installed executables find the MuJoCo library
  set_target_properties(train_sac evaluate_random_actions PROPERTIES INSTALL_RPATH "${MUJOCO_DIRECTORY}/lib")
endif()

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

install(TARGETS train_sac
  DESTINATION lib/${PROJECT_NAME}
)

if(MUJOCO_FOUND)
  install(TARGETS evaluate_random_actions
    DESTINATION lib/${PROJECT_NAME}
  )
endif()

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

# Plots of a training (ros2 run legged_locomotion_rl plot_training.py <training directory>)
# Comparison of two evaluations of random actions in the same episodes (compare_evaluations.py)
install(PROGRAMS scripts/plot_training.py scripts/compare_evaluations.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_dependencies(${THIS_PACKAGE_DEPENDS})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

#############
## Testing ##
#############
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(${PROJECT_NAME}_test
    test/LeggedEnvironmentTest.cpp
    TIMEOUT 600
  )
  target_compile_definitions(${PROJECT_NAME}_test PRIVATE
    ENVIRONMENT_CONFIG_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/legged_environment.info"
    MPC_CONFIG_DIRECTORY="${MPC_CONFIG_DIRECTORY}"
    WBC_CONFIG_DIRECTORY="${WBC_CONFIG_DIRECTORY}"
  )
  ament_target_dependencies(${PROJECT_NAME}_test ${THIS_PACKAGE_DEPENDS})
  target_link_libraries(${PROJECT_NAME}_test ${PROJECT_NAME})

  # Training (RLtools) with a small network and short episodes
  ament_add_gtest(${PROJECT_NAME}_TrainingTest
    test/TrainingTest.cpp
    TIMEOUT 900
  )
  target_include_directories(${PROJECT_NAME}_TrainingTest PRIVATE "${RL_TOOLS_INCLUDE_DIR}")
  target_compile_definitions(${PROJECT_NAME}_TrainingTest PRIVATE
    RL_TOOLS_BACKEND_DISABLE_BLAS
    RL_TOOLS_DISABLE_HDF5
    RL_TOOLS_DISABLE_TENSORBOARD
    TRAINING_CONFIG_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/training.info"
    ENVIRONMENT_CONFIG_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/legged_environment.info"
    MPC_CONFIG_DIRECTORY="${MPC_CONFIG_DIRECTORY}"
    WBC_CONFIG_DIRECTORY="${WBC_CONFIG_DIRECTORY}"
  )
  target_compile_options(${PROJECT_NAME}_TrainingTest PRIVATE ${RL_TOOLS_COMPILE_OPTIONS})
  ament_target_dependencies(${PROJECT_NAME}_TrainingTest ${THIS_PACKAGE_DEPENDS})
  target_link_libraries(${PROJECT_NAME}_TrainingTest ${PROJECT_NAME} Threads::Threads)

  # Statistics of planned touchdowns (without the MPC)
  ament_add_gtest(${PROJECT_NAME}_TouchdownStatisticsTest
    test/TouchdownStatisticsTest.cpp
  )
  target_link_libraries(${PROJECT_NAME}_TouchdownStatisticsTest ${PROJECT_NAME})

  # Probable causes of falls (without the MPC)
  ament_add_gtest(${PROJECT_NAME}_FallAnalysisTest
    test/FallAnalysisTest.cpp
  )
  target_link_libraries(${PROJECT_NAME}_FallAnalysisTest ${PROJECT_NAME})

  if(MUJOCO_FOUND)
    foreach(Test IN ITEMS MujocoSimulatorTest MujocoEnvironmentTest)
      ament_add_gtest(${PROJECT_NAME}_${Test}
        test/${Test}.cpp
        TIMEOUT 600
      )
      target_compile_definitions(${PROJECT_NAME}_${Test} PRIVATE
        ENVIRONMENT_CONFIG_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/legged_environment.info"
        SIMULATOR_CONFIG_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/mujoco_simulator.info"
        SCENE_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/mujoco/flat_stairs.xml"
        TRAINING_SCENE_FILE="${TRAINING_SCENE_FILE}"
        MPC_CONFIG_DIRECTORY="${MPC_CONFIG_DIRECTORY}"
        WBC_CONFIG_DIRECTORY="${WBC_CONFIG_DIRECTORY}"
      )
      target_link_libraries(${PROJECT_NAME}_${Test} ${PROJECT_NAME}_mujoco)
    endforeach()
  endif()
endif()

ament_package()

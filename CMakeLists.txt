cmake_minimum_required(VERSION 3.25)
project(srf_lidar VERSION 0.0.1 LANGUAGES CXX)

# A parent's SRF_BUILD_TESTS (e.g. an app that turns tests off before add_subdirectory) decides the default.
set(_srf_lidar_tests_default ${PROJECT_IS_TOP_LEVEL})
if(NOT PROJECT_IS_TOP_LEVEL AND DEFINED SRF_BUILD_TESTS)
  set(_srf_lidar_tests_default ${SRF_BUILD_TESTS})
endif()

# srf_engine::srf_engine comes from the parent project, or from a srf-engine checkout (default: next to this repo).
if(NOT TARGET srf_engine::srf_engine)
  set(SRF_ENGINE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../srf-engine" CACHE PATH "srf-engine checkout (fetched from GitHub when missing)")
  set(SRF_ENGINE_GIT_TAG "main" CACHE STRING "srf-engine branch or tag to fetch when there is no checkout")
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
  set(SRF_BUILD_TESTS OFF)
  set(SRF_BUILD_BENCH OFF)
  if(EXISTS "${SRF_ENGINE_DIR}/CMakeLists.txt")
    add_subdirectory(${SRF_ENGINE_DIR} srf_engine_build)
  else()  # not next to this repo: fetch it once on the first configure
    include(FetchContent)
    FetchContent_Declare(srf_engine GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-engine.git GIT_TAG ${SRF_ENGINE_GIT_TAG} GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(srf_engine)
  endif()
endif()

# srf_tf::srf_tf (TF buffer, listener, broadcasters): from the parent project, or a srf-tf checkout next to this repo.
if(NOT TARGET srf_tf::srf_tf)
  set(SRF_TF_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../srf-tf" CACHE PATH "srf-tf checkout (fetched from GitHub when missing)")
  if(EXISTS "${SRF_TF_DIR}/CMakeLists.txt")
    add_subdirectory(${SRF_TF_DIR} srf_tf_build)
  else()
    include(FetchContent)
    FetchContent_Declare(srf_tf GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-tf.git GIT_TAG main GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(srf_tf)
  endif()
endif()

option(SRF_LIDAR_BUILD_TESTS "Build srf_lidar tests" ${_srf_lidar_tests_default})

# Lidar nodes: lidar_merge (several LaserScans → one scan in one frame).
add_library(srf_lidar STATIC src/nodes/lidar_merge_node.cpp)
add_library(srf_lidar::srf_lidar ALIAS srf_lidar)
target_include_directories(srf_lidar PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(srf_lidar PUBLIC srf_engine::srf_engine srf_tf::srf_tf)
target_compile_options(srf_lidar PRIVATE -Wall -Wextra -Wpedantic)

if(SRF_LIDAR_BUILD_TESTS)
  get_target_property(SRF_ENGINE_SOURCE_DIR srf_engine SOURCE_DIR)  # the engine's test framework (srf-engine/tests)
  enable_testing()
  add_executable(srf_lidar_tests
    tests/test_lidar_merge.cpp
    ${SRF_ENGINE_SOURCE_DIR}/tests/test_main.cpp)
  target_include_directories(srf_lidar_tests PRIVATE ${SRF_ENGINE_SOURCE_DIR}/tests)
  target_link_libraries(srf_lidar_tests PRIVATE srf_lidar::srf_lidar)
  target_compile_options(srf_lidar_tests PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME srf_lidar_tests COMMAND srf_lidar_tests)
  if(TARGET srf_simulator::srf_simulator)  # only inside a parent project that already has the simulator (its build brings MuJoCo)
    add_executable(srf_lidar_sim_tests
      tests/test_lidar_merge_sim.cpp
      ${SRF_ENGINE_SOURCE_DIR}/tests/test_main.cpp)
    target_include_directories(srf_lidar_sim_tests PRIVATE ${SRF_ENGINE_SOURCE_DIR}/tests)
    target_link_libraries(srf_lidar_sim_tests PRIVATE srf_lidar::srf_lidar srf_simulator::srf_simulator)
    target_compile_options(srf_lidar_sim_tests PRIVATE -Wall -Wextra -Wpedantic)
    add_test(NAME srf_lidar_sim_tests COMMAND srf_lidar_sim_tests)
  endif()
endif()

install(TARGETS srf_lidar ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)

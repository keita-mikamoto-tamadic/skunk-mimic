cmake_minimum_required(VERSION 3.16)
project(robot_control_manager CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 出力先を自分のbuildディレクトリに固定
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/build)

find_package(PkgConfig REQUIRED)
pkg_check_modules(ARROW REQUIRED arrow)

# Dora node api (built from ~/dora)
set(DORA_ROOT "$ENV{HOME}/dora")
set(DORA_NODE_API_INC "${DORA_ROOT}/target/cxxbridge/dora-node-api-cxx/install")
set(DORA_NODE_API_LIB "${DORA_ROOT}/target/release/libdora_node_api_cxx.a")

add_executable(robot_control_manager
  main.cpp
  robot_control_manager.cpp
  ../../lib/robot_config.cpp
  ${DORA_NODE_API_INC}/dora-node-api.cc
)

target_include_directories(robot_control_manager PRIVATE
  ${DORA_NODE_API_INC}
  ${ARROW_INCLUDE_DIRS}
  ${CMAKE_CURRENT_SOURCE_DIR}/../..
)

target_link_libraries(robot_control_manager PRIVATE
  ${DORA_NODE_API_LIB}
  ${ARROW_LIBRARIES}
  pthread
  dl
)

# --- 特性テスト (dora / arrow 非依存) ---
# RobotControlManager を main.cpp と同じ順序で駆動し、出力の motor_commands を
# testdata/*.golden.txt と突き合わせる。実行: build/robot_control_manager_test
add_executable(robot_control_manager_test
  robot_control_manager_test.cpp
  robot_control_manager.cpp
  ../../lib/robot_config.cpp
)

target_include_directories(robot_control_manager_test PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/../..
)

get_filename_component(_RCM_TEST_REPO_ROOT
  "${CMAKE_CURRENT_SOURCE_DIR}/../../../.." ABSOLUTE)
target_compile_definitions(robot_control_manager_test PRIVATE
  RCM_TEST_REPO_ROOT="${_RCM_TEST_REPO_ROOT}"
)

# x86-64 (PC) と aarch64 (Jetson) で同じ記録を使うため、a + b*c の FMA 縮約を禁止する
# (GCC は既定で縮約し、aarch64 だけ最下位ビットが変わる)。
target_compile_options(robot_control_manager_test PRIVATE -ffp-contract=off)

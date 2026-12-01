cmake_minimum_required(VERSION 3.16)
project(foctive_checker CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 出力先を自分のbuildディレクトリに固定
# (scripts/foctive_checker_gui が src/cpp/tool/foctive_checker/build/foctive_checker を起動する)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/build)

# FOCTIVE のチェック用実行ファイル。dora にも arrow にも依存しない
# (CAN とプロトコルは device_control_manager と同じドライバをそのままリンクする)。
add_executable(foctive_checker
  main.cpp
  ../../driver/foctive_can_driver.cpp
  ../../driver/socket_can_comm.cpp
)

target_include_directories(foctive_checker PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/../..
)

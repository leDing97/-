cmake_minimum_required(VERSION 3.16)
project(terrain_v1 LANGUAGES CXX)

add_library(terrain src/terrain.cpp)
target_include_directories(terrain PUBLIC include)
target_compile_features(terrain PUBLIC cxx_std_17)
add_executable(terrain_stream src/stream.cpp)
target_link_libraries(terrain_stream PRIVATE terrain)

include(CTest)
if(BUILD_TESTING)
  add_executable(terrain_tests tests/terrain_tests.cpp)
  target_link_libraries(terrain_tests PRIVATE terrain)
  add_test(NAME geometry COMMAND terrain_tests)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME pipeline COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/tests/pipeline.py $<TARGET_FILE:terrain_stream>)
endif()

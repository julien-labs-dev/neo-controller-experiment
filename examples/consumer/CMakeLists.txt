cmake_minimum_required(VERSION 3.22)
project(neo_consumer LANGUAGES CXX)

find_package(neo_controller CONFIG REQUIRED)
add_executable(consumer main.cpp)
target_link_libraries(consumer PRIVATE neo::core)

enable_testing()
add_test(NAME consume_installed_package COMMAND consumer)

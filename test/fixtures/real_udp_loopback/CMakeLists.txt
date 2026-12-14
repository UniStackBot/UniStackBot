cmake_minimum_required(VERSION 3.16)
project(real_udp_loopback LANGUAGES CXX)

find_package(unistackbot_protocol CONFIG REQUIRED)
add_executable(board board.cpp)
target_link_libraries(board PRIVATE unistackbot_protocol::unistackbot_protocol)

cmake_minimum_required(VERSION 3.16)
project(node_monitor LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_subdirectory(lib/ftxui)

add_executable(node_monitor node_monitor.cpp)
target_link_libraries(node_monitor
    PRIVATE ftxui::screen
    PRIVATE ftxui::dom
    PRIVATE ftxui::component
)

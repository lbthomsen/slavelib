cmake_minimum_required(VERSION 3.22)

# Portable slave library. Include with add_subdirectory() and link "slave".
add_library(slave STATIC
    slave.c
    slave_i2c.c
)

target_include_directories(slave PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

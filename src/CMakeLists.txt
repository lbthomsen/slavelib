cmake_minimum_required(VERSION 3.22)

# Portable slave library.
#
# Usage from an application CMakeLists.txt:
#
#   add_subdirectory(slave)                      # folder inside the project
#   add_subdirectory(path/to/slave/src slave)    # folder outside the project
#   target_link_libraries(app slave::slave)
#
# Transport layers are selected with options (set before add_subdirectory):
#
#   set(SLAVE_I2C OFF)
#   set(SLAVE_SPI OFF)

option(SLAVE_I2C "Build the I2C transport layer" ON)
option(SLAVE_SPI "Build the SPI transport layer" ON)

add_library(slave STATIC
    slave.c
)

if(SLAVE_I2C)
    target_sources(slave PRIVATE slave_i2c.c)
endif()

if(SLAVE_SPI)
    target_sources(slave PRIVATE slave_spi.c)
endif()

target_include_directories(slave PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

add_library(slave::slave ALIAS slave)

cmake_minimum_required(VERSION 3.0)
PROJECT(odometry VERSION 1.0)

SET (CMAKE_MODULE_PATH "${CMAKE_SOURCE_DIR}/.orogen/config")
INCLUDE(odometryBase)

if(ROCK_TEST_ENABLED)
    enable_testing()
    add_subdirectory(test)
endif()

# FIND_PACKAGE(KDL)
# FIND_PACKAGE(OCL)


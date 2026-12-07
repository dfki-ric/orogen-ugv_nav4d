cmake_minimum_required(VERSION 3.10)
PROJECT(ugv_nav4d)

if(ENABLE_DEBUG_DRAWINGS)
    message(STATUS "ENABLE_DEBUG_DRAWINGS is defined with value: ${ENABLE_DEBUG_DRAWINGS}")
    add_definitions(-DENABLE_DEBUG_DRAWINGS)
    add_definitions(-DUSE_PORTS)
else()
    message(STATUS "ENABLE_DEBUG_DRAWINGS is set to OFF. Skipped!")
endif()

SET (CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/.orogen/config")
INCLUDE(ugv_nav4dBase)

# FIND_PACKAGE(KDL)
# FIND_PACKAGE(OCL)
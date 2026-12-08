cmake_minimum_required(VERSION 3.16.0)
# Register the detector alongside the radio and button components it shares
# with the servo project. PlatformIO may already have added src.
list(APPEND EXTRA_COMPONENT_DIRS
    "${CMAKE_CURRENT_LIST_DIR}/src"
    "${CMAKE_CURRENT_LIST_DIR}/../Code/components/wireless_stop"
    "${CMAKE_CURRENT_LIST_DIR}/../Code/components/local_button"
)
list(REMOVE_DUPLICATES EXTRA_COMPONENT_DIRS)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(GasSensor)

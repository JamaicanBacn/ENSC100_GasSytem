cmake_minimum_required(VERSION 3.16.0)
# PlatformIO supplies this project's src directory. The two boards share
# the radio protocol and the debounced GPIO27 button.
list(APPEND EXTRA_COMPONENT_DIRS
    "${CMAKE_CURRENT_LIST_DIR}/../Code/components/wireless_stop"
    "${CMAKE_CURRENT_LIST_DIR}/../Code/components/local_button"
)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(GasSensor)

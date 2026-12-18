# The following five lines of boilerplate have to be in your project's
# CMakeLists in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.16)

# Reject accidental fallback to the SDK's default ESP32 target before configuration.
if(DEFINED IDF_TARGET AND NOT IDF_TARGET STREQUAL "esp32c5")
    message(FATAL_ERROR "This application requires esp32c5; refusing target ${IDF_TARGET}")
endif()
set(IDF_TARGET "esp32c5" CACHE STRING "Preserved Glyph C5 target")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
set(COMPONENTS main)
project(hardware_hack_firmware)

cmake_minimum_required(VERSION 3.16)

set(PROJECT_VER "0.1.0")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)

if(NOT IDF_TARGET STREQUAL "esp32s3")
    message(FATAL_ERROR "esp_truma_victron supports ESP32-S3 only. Run: idf.py set-target esp32s3")
endif()

project(esp_truma_victron)

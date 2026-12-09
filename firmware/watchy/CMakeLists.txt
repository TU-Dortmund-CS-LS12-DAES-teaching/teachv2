# For more information about build system see
# https://docs.espressif.com/projects/esp-idf/en/latest/api-guides/build-system.html
# The following five lines of boilerplate have to be in your project's
# CMakeLists in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.16)

set(EXTRA_COMPONENT_DIRS
    "${CMAKE_CURRENT_LIST_DIR}/esp/watchy"
    "${CMAKE_CURRENT_LIST_DIR}/../common")
include(esp/esp-idf/tools/cmake/project.cmake)
# set(COMPONENTS cxx newlib freertos esp_hw_support heap log soc hal esp_rom esp_common esp_system esp_psram spi_flash driver main arduino Watchy)
idf_build_set_property(MINIMAL_BUILD ON)
project(main)
idf_build_set_property(COMPILE_OPTIONS "-fdiagnostics-color=always" APPEND)
idf_build_set_property(COMPILE_OPTIONS "-DARDUINO_WATCHY_V20" APPEND)

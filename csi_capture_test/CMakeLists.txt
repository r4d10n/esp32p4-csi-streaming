cmake_minimum_required(VERSION 3.16)

set(EXTRA_COMPONENT_DIRS
    $ENV{IDF_PATH}/examples/peripherals/camera/common_components/sensor_init
)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(csi_capture_test)

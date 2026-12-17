project(SOSLAB_DriveWorks_plugin)

#-------------------------------------------------------------------------------
# License Information
#-------------------------------------------------------------------------------
# This project is licensed under the MIT License
# Copyright (c) 2026 SOSLAB Inc.
# See LICENSE file for full license text.


#-------------------------------------------------------------------------------
# SOSLAB SDK Sensor module
#-------------------------------------------------------------------------------
set(SOSLAB_API_DIR ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/soslab_api)

file(GLOB SOSLAB_SENSOR_SOURCES ${SOSLAB_API_DIR}/internal/Sensor/src/*.cpp)

add_library(soslab_dw_sensor STATIC ${SOSLAB_SENSOR_SOURCES})
set_target_properties(soslab_dw_sensor PROPERTIES POSITION_INDEPENDENT_CODE ON)

target_include_directories(soslab_dw_sensor SYSTEM PUBLIC
    ${SOSLAB_API_DIR}/include
    ${SOSLAB_API_DIR}/internal/Sensor/include
    ${SOSLAB_API_DIR}/internal/utill
    ${SOSLAB_API_DIR}/thirdparty/nlohmann_json
)
target_compile_options(soslab_dw_sensor PRIVATE -Wno-error=all -Wno-error)

#-------------------------------------------------------------------------------
# Project files
#-------------------------------------------------------------------------------
set(SOURCES
    include/SOSLABLidar_Properties.hpp
    include/SOSLABLidar.hpp
    include/SOSLABSocket.hpp
    src/SOSLABLidar.cpp
    src/SOSLABSocket.cpp
    SOSLABLidarPlugin.cpp
)

set(LIBRARIES
    ${Driveworks_LIBRARIES}
    sample_sensors_plugin_common
    soslab_dw_sensor
)

#-------------------------------------------------------------------------------
# Final target
#-------------------------------------------------------------------------------
add_library(${PROJECT_NAME} SHARED ${SOURCES})
target_link_libraries(${PROJECT_NAME} PRIVATE ${LIBRARIES})

target_include_directories(${PROJECT_NAME} PUBLIC
                            ${CMAKE_CURRENT_SOURCE_DIR}/include)
#-------------------------------------------------------------------------------
# Install target
#-------------------------------------------------------------------------------
sdk_install_sample_library(${PROJECT_NAME})

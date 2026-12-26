# The following lines of boilerplate have to be in your project's CMakeLists
# in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.11)

# (Not part of the boilerplate)
# This example uses an extra component 
#set(EXTRA_COMPONENT_DIRS $ENV{IDF_PATH}/examples/sensor/components)


if(DEFINED ENV{BUILD_TYPE})
    set(CMAKE_BUILD_TYPE $ENV{BUILD_TYPE} CACHE STRING "" FORCE)
endif()

if(CMAKE_BUILD_TYPE STREQUAL "Release")
    message(STATUS "Building in Release mode")
    set(SDKCONFIG_DEFAULTS "sdkconfig.defaults;sdkconfig.defaults.release")
    add_compile_definitions(ALL_LOGS_DISABLED=1)
    add_compile_definitions(LOG_LOCAL_LEVEL=ESP_LOG_NONE)
    add_compile_definitions(COMPILER_OPTIMIZATION_ASSERTIONS_SILENT)
elseif(CMAKE_BUILD_TYPE STREQUAL "RelWithDebInfo")
    message(STATUS "Building in Release-Developer mode")
    set(SDKCONFIG_DEFAULTS "sdkconfig.defaults")
    add_compile_definitions(ALL_LOGS_DISABLED=1)
    add_compile_definitions(LOG_LOCAL_LEVEL=ESP_LOG_NONE)
    add_compile_definitions(COMPILER_OPTIMIZATION_ASSERTIONS_SILENT)
    add_compile_definitions(DEBUG_AND_TEST=1)
elseif(CMAKE_BUILD_TYPE STREQUAL "RelWithLogInfo")
    message(STATUS "Building in Release-Logging mode")
    set(SDKCONFIG_DEFAULTS "sdkconfig.defaults")
    add_compile_definitions(COMPILER_OPTIMIZATION_ASSERTIONS_SILENT)
else()
    message(STATUS "Building in Debug mode")
    set(SDKCONFIG_DEFAULTS "sdkconfig.defaults")
    add_compile_definitions(DEBUG_AND_TEST=1)
endif()
message(STATUS "CMAKE_BUILD_TYPE = ${CMAKE_BUILD_TYPE}")

# Debug: idf.py -B build_stats -DTASK_STATS=1 build adds the FreeRTOS task runtime stats to the DEBUG_AND_TEST
# output. Its sdkconfig.stats is the local sdkconfig with the stats on, renewed at each configure, so the normal
# sdkconfig stays free of them.
if(TASK_STATS)
    set(local_cfg "${CMAKE_CURRENT_LIST_DIR}/sdkconfig")
    if(NOT EXISTS "${local_cfg}")
        message(FATAL_ERROR "TASK_STATS: build once without it, it starts from the local sdkconfig")
    endif()
    file(READ "${local_cfg}" cfg)
    string(REPLACE "# CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS is not set" "CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS=y"
        cfg "${cfg}")
    set(SDKCONFIG "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.stats")
    set(old_cfg "")
    if(EXISTS "${SDKCONFIG}")
        file(READ "${SDKCONFIG}" old_cfg)
    endif()
    if(NOT old_cfg STREQUAL cfg)
        file(WRITE "${SDKCONFIG}" "${cfg}")
    endif()
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

# The app descriptor version must match the version offered by the online update (esp_app_desc_t.version).
# Without an explicit FW_VERSION, IDF uses git describe, same as main/CMakeLists.txt does for FW_VERSION.
if(DEFINED FW_VERSION)
    set(PROJECT_VER "${FW_VERSION}")
endif()

project(xcvario_pure)

include (${project_dir}/html/CMakeLists.txt)

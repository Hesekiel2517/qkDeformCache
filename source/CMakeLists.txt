# qkDeformCache -- Build
#
#   cmake -B build -S source -DLXSDK_PATH=/path/to/LXSDK-251515
#   cmake --build build --config Release -j
#   cmake --install build --config Release      # -> ../extra/<platform>/qkDeformCache.lx (listed in index.cfg)
#
# Notes
#   - MODULE library with suffix .lx and no prefix: Modo only loads *.lx.
#   - SDK common/*.cpp are compiled into the plug-in (the SDK ships no library).
#   - Symbols hidden by default so several plug-ins never clash.
#   - Windows: build Release x64 only, Modo cannot load the Debug runtime.

cmake_minimum_required(VERSION 3.16)
project(qkDeformCache CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

if(APPLE)
    if(NOT CMAKE_OSX_ARCHITECTURES)
        set(CMAKE_OSX_ARCHITECTURES "arm64;x86_64" CACHE STRING "" FORCE)
    endif()
    set(CMAKE_OSX_DEPLOYMENT_TARGET "11.0" CACHE STRING "" FORCE)
endif()

if(NOT LXSDK_PATH)
    message(FATAL_ERROR "Set LXSDK_PATH to the Modo SDK folder, e.g. -DLXSDK_PATH=$HOME/LXSDK-251515")
endif()
if(NOT EXISTS "${LXSDK_PATH}/include/lxsdk/lxdeform.h")
    message(FATAL_ERROR "LXSDK_PATH=${LXSDK_PATH} does not contain include/lxsdk/lxdeform.h")
endif()

file(GLOB LXSDK_COMMON "${LXSDK_PATH}/common/*.cpp")

set(SOURCES
    cache_store.cpp
    qkdc_util.cpp
    mesh_capture.cpp
    cache_item.cpp
    cache_ops.cpp
    cache_commands.cpp
    cache_listener.cpp
    cache_draw.cpp
    cache_analyze.cpp
    cache_playback.cpp
    cache_actions.cpp
    plugin_main.cpp
)

add_library(qkDeformCache MODULE ${SOURCES} ${LXSDK_COMMON})
target_include_directories(qkDeformCache PRIVATE "${LXSDK_PATH}/include" "${LXSDK_PATH}/include/lxsdk" "${CMAKE_CURRENT_SOURCE_DIR}")
set_target_properties(qkDeformCache PROPERTIES
    PREFIX ""
    SUFFIX ".lx"
    CXX_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN ON)

if(MSVC)
    target_compile_options(qkDeformCache PRIVATE /W3 /O2 /EHsc /MP)
    target_compile_definitions(qkDeformCache PRIVATE _CRT_SECURE_NO_WARNINGS NOMINMAX)
    set(PLATFORM_DIR win64)
elseif(APPLE)
    target_compile_options(qkDeformCache PRIVATE -O2 -Wall -Wno-unused-parameter -Wno-deprecated-declarations)
    set(PLATFORM_DIR macos)
else()
    target_compile_options(qkDeformCache PRIVATE -O2 -fPIC -Wall -Wno-unused-parameter)
    target_link_options(qkDeformCache PRIVATE -static-libstdc++ -static-libgcc)
    set(PLATFORM_DIR linux64)
endif()

find_package(Threads REQUIRED)
target_link_libraries(qkDeformCache PRIVATE Threads::Threads)
if(APPLE)
    target_link_libraries(qkDeformCache PRIVATE "-framework OpenGL" "-framework CoreGraphics")
elseif(WIN32)
    target_link_libraries(qkDeformCache PRIVATE opengl32)
else()
    find_package(OpenGL REQUIRED)
    target_link_libraries(qkDeformCache PRIVATE OpenGL::GL)
endif()

# Lands in <kit>/extra/<platform>/. Modo does not scan sub-folders on its own:
# each platform folder is listed as AutoScan in index.cfg.
set(KIT_PLUGIN_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../extra/${PLATFORM_DIR}")
install(CODE "file(MAKE_DIRECTORY \"${KIT_PLUGIN_DIR}\")")
install(TARGETS qkDeformCache LIBRARY DESTINATION "${KIT_PLUGIN_DIR}" RUNTIME DESTINATION "${KIT_PLUGIN_DIR}")

# Unit tests of the SDK-independent cache store
option(QKDC_TESTS "Build unit tests" OFF)
if(QKDC_TESTS)
    add_executable(test_cache_store ../tests/test_cache_store.cpp cache_store.cpp)
    target_link_libraries(test_cache_store PRIVATE Threads::Threads)
endif()

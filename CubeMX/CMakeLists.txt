cmake_minimum_required(VERSION 3.22)

# Direct IDE imports need the same ARM toolchain as the presets, before project().
if(NOT DEFINED CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_LIST_DIR}/cmake/gcc-arm-none-eabi.cmake" CACHE FILEPATH "ARM GCC toolchain")
endif()

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME dm_mc02)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# 链接脚本换成 User/Bsp/dm_mc02.ld（CubeMX 生成的那份没有 DMA 缓冲区段，见该文件开头）
string(REPLACE "${CMAKE_SOURCE_DIR}/STM32H723xG_flash.ld" "${CMAKE_CURRENT_SOURCE_DIR}/../User/Bsp/dm_mc02.ld"
       new_linker_flags "${CMAKE_EXE_LINKER_FLAGS}")
if(new_linker_flags STREQUAL CMAKE_EXE_LINKER_FLAGS)
    message(FATAL_ERROR "没找到 CubeMX 链接脚本路径，cmake/gcc-arm-none-eabi.cmake 里的 -T 可能变了")
endif()
set(CMAKE_EXE_LINKER_FLAGS "${new_linker_flags}")

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# 自己的代码在外层 User/：每个子目录既是源码目录也是头文件目录，新加的 .c 重新配置 CMake 后自动编进来
set(USER_DIRS App App/Task App/Module Device Algorithm Bsp)
list(TRANSFORM USER_DIRS PREPEND ${CMAKE_CURRENT_SOURCE_DIR}/../User/)
foreach(dir IN LISTS USER_DIRS)
    file(GLOB dir_sources CONFIGURE_DEPENDS ${dir}/*.c)
    list(APPEND USER_SOURCES ${dir_sources})
endforeach()

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${USER_SOURCES}
)

option(H723_AXIS_IDENTIFICATION_BENCH "Build dedicated automatic axis identification firmware" OFF)
if(H723_AXIS_IDENTIFICATION_BENCH)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE H723_AXIS_IDENTIFICATION_BENCH=1)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE ../tests/bench/axis_identification.c)
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE ../tests/bench)
endif()

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${USER_DIRS}
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

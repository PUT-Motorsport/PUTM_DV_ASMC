cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 17)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Sekwencja testowa paska ASSI (WS2815) w Calc_Task. Wyłącz na zawody!
option(ASSI_TEST "Run ASSI WS2815 LED test sequence" ON)

# Set the project name
set(CMAKE_PROJECT_NAME ASMC)


# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C CXX ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}
    Core/Inc/data.hpp
    Core/Src/PDU_Task.cpp
    Core/Src/CAN_Task.cpp
    Core/Src/IO_Task.cpp
    Core/Src/Calc_Task.cpp
    Core/Src/data.cpp
    Core/Src/ASSI.cpp
    Components/BTS72220/BTS72220.cpp
    Components/WS2815/WS2815.cpp
    )

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# PUTM CAN Library
add_subdirectory(Components/PUTM_CAN/PUTM_EV_CAN_LIBRARY)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    Components/BTS72220
    Components/WS2815
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
    $<$<BOOL:${ASSI_TEST}>:ASSI_TEST>
)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
    putm_ev_can
)

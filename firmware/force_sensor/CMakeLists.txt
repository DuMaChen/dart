cmake_minimum_required(VERSION 3.22)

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
set(CMAKE_PROJECT_NAME force_sensor)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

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

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    Core/Src/ads1220.c
    Core/Src/force_sensor_app.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE -u _printf_float)

add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
            ${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
            ${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.bin
    COMMENT "Generating HEX and BIN firmware"
)

target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

# STM32CubeIDE installs STM32CubeProgrammer in a versioned bundle.
file(GLOB stm32_programmer_bundle_dirs LIST_DIRECTORIES true
    "$ENV{CUBE_BUNDLE_PATH}/programmer/*/bin"
    "$ENV{HOME}/Library/Application Support/stm32cube/bundles/programmer/*/bin"
    "$ENV{LOCALAPPDATA}/stm32cube/bundles/programmer/*/bin"
)
list(SORT stm32_programmer_bundle_dirs COMPARE NATURAL ORDER DESCENDING)
find_program(STM32_PROGRAMMER_CLI NAMES STM32_Programmer_CLI
    HINTS ${stm32_programmer_bundle_dirs}
)

if(STM32_PROGRAMMER_CLI)
    add_custom_target(flash-stlink
        COMMAND "${STM32_PROGRAMMER_CLI}" -c port=SWD
            -w "$<TARGET_FILE:${CMAKE_PROJECT_NAME}>" -v -rst
        DEPENDS ${CMAKE_PROJECT_NAME}
        COMMENT "Flashing ${CMAKE_PROJECT_NAME} via ST-Link"
        USES_TERMINAL
        VERBATIM
    )
else()
    message(STATUS "Set STM32_PROGRAMMER_CLI to enable the flash-stlink target")
endif()

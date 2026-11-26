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
set(CMAKE_PROJECT_NAME Robot_Arm)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}
        LIB/Bsp/Log/bsp_log.c
        LIB/Bsp/Uart/bsp_uart.c
        LIB/Bsp/Fdcan/bsp_fdcan.c
        LIB/Algorithm/Crc/alg_crc.c
        LIB/Algorithm/Pid/alg_pid.c
        LIB/Module/Daemon/dev_daemon.h
        LIB/Module/SEGGER/dev_segger.c
        LIB/Module/Referee/dev_referee.h
        LIB/Module/Referee/dev_referee.c
        LIB/Module/Motor/Dm/dev_motor_dm.c
        LIB/Module/SEGGER/Jlink_RTT/SEGGER_RTT.c
        LIB/Module/SEGGER/Jlink_RTT/SEGGER_RTT_printf.c

        ARM/App/Arm_task.c
        ARM/App/App_Init.c
        ARM/App/App_Init.h
        ARM/App/robot_config.h
        ARM/App/Gravity/master_devices.c
        ARM/App/Gravity/master_devices.h
        ARM/Robomodule/Robotics/c_robotics.c
        ARM/Robomodule/Robotics/c_robotics.h
        ARM/Components/Referee/referee_devices.c
        ARM/Components/Referee/referee_devices.h
        ARM/Components/motor_devices/motor_devices.c
        ARM/Components/motor_devices/motor_devices.h
        ARM/Robomodule/gravity/sampling/master_gravity_sampling.c
        ARM/Robomodule/gravity/sampling/master_gravity_sampling.h
        ARM/Robomodule/robomodule_joint_trajectory/joint_trajectory.c
        ARM/Robomodule/robomodule_joint_trajectory/joint_trajectory.h
        ARM/Robomodule/gravity/compensation/master_gravity_comp_model.c
        ARM/Robomodule/gravity/compensation/master_gravity_comp_model.h
        ARM/Robomodule/gravity/compensation/master_gravity_compensation.c
        ARM/Robomodule/gravity/compensation/master_gravity_compensation.h
        ARM/Robomodule/gravity/gravity_alg_for_sampling_debug/gravity_alg.c
        ARM/Robomodule/gravity/gravity_alg_for_sampling_debug/gravity_alg.h
)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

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
    # Add user defined include paths
        LIB/Bsp/Log
        LIB/Bsp/Uart
        LIB/Bsp/Fdcan
        LIB/Algorithm/Crc
        LIB/Algorithm/Pid
        LIB/Module/Daemon
        LIB/Module/SEGGER
        LIB/Module/Referee
        LIB/Module/Motor/Dm
        LIB/Module/SEGGER/Jlink_RTT

        ARM/App/
        ARM/App/Gravity/
        ARM/Components/Referee
        ARM/Robomodule/Robotics/
        ARM/Components/motor_devices
        ARM/Robomodule/gravity/sampling/
        ARM/Robomodule/gravity/compensation/
        ARM/Robomodule/robomodule_joint_trajectory/
        ARM/Robomodule/gravity/gravity_alg_for_sampling_debug/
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
        ${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/ST/ARM/DSP/Lib/GCC/libarm_cortexM7lfdp_math.a
    # Add user defined libraries
)

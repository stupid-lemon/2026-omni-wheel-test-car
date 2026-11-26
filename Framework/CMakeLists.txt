cmake_minimum_required(VERSION 3.22)
enable_language(C ASM)

# 只保留全向轮底盘需要的模块：时间/任务、CAN/UART/PWM、LED、DJI 电机、SBUS 遥控、PID。
set(RMCB_Core_Src
    Src/core/panic.c
    Src/core/os.c
    Src/core/dwt.c
    Src/core/watchdog.c
)
set(RMCB_Algorithm_Src
    Src/algorithm/encode.c
    Src/algorithm/pid.c
    Src/algorithm/ringbuffer.c
)
set(RMCB_Startup_Src
    Src/framework.c
)
set(RMCB_Bsp_Src
    Src/bsp/gpio.c
    Src/bsp/pwm.c
    Src/bsp/can.c
    Src/bsp/uart.c
    Src/bsp/usb.c
)
set(RMCB_Device_Src
    Src/device/led.c
)
set(RMCB_Debug_Src
    Src/debug/panic.c
)
set(RMCB_Motor_Src
    Src/motor/dji.c
)
set(RMCB_Remote_Src
    Src/remote/sbus.c
)

add_library(rmcb_framework INTERFACE)
target_include_directories(rmcb_framework INTERFACE Inc)

add_library(rmcb_core OBJECT)
target_sources(rmcb_core PRIVATE ${RMCB_Core_Src})
target_link_libraries(rmcb_core PUBLIC rmcb_framework PRIVATE stm32cubemx)

add_library(rmcb_algorithm OBJECT)
target_sources(rmcb_algorithm PRIVATE ${RMCB_Algorithm_Src})
target_link_libraries(rmcb_algorithm PUBLIC rmcb_framework PRIVATE stm32cubemx)

foreach(group Startup Bsp Device)
    string(TOLOWER ${group} group_lower)
    add_library(rmcb_${group_lower} OBJECT)
    target_sources(rmcb_${group_lower} PRIVATE ${RMCB_${group}_Src})
    target_link_libraries(rmcb_${group_lower} PUBLIC rmcb_framework PRIVATE stm32cubemx)
endforeach()

add_library(rmcb_debug OBJECT)
target_sources(rmcb_debug PRIVATE ${RMCB_Debug_Src})
target_link_libraries(rmcb_debug
    PUBLIC rmcb_framework
    PRIVATE stm32cubemx
)

add_library(rmcb_motor OBJECT)
target_sources(rmcb_motor PRIVATE ${RMCB_Motor_Src})
target_link_libraries(rmcb_motor PUBLIC rmcb_framework PRIVATE stm32cubemx)

add_library(rmcb_remote OBJECT)
target_sources(rmcb_remote PRIVATE ${RMCB_Remote_Src})
target_link_libraries(rmcb_remote PUBLIC rmcb_framework PRIVATE stm32cubemx)

# Add framework objects to the firmware target
target_link_libraries(${CMAKE_PROJECT_NAME}
    rmcb_core
    rmcb_algorithm
    rmcb_startup
    rmcb_bsp
    rmcb_device
    rmcb_debug
    rmcb_motor
    rmcb_remote
)

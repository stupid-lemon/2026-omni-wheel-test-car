cmake_minimum_required(VERSION 3.22)
enable_language(C ASM)

add_subdirectory(ThirdParty/RTT)

set(RMCB_Core_Src
    Src/core/panic.c
    Src/core/os.c
    Src/core/dwt.c
)
set(RMCB_Math_Src
    Src/math/quaternion.c
)
set(RMCB_Algorithm_Src
    Src/algorithm/attitude.c
    Src/algorithm/crc.c
    Src/algorithm/pid.c
    Src/algorithm/planner.c
    Src/algorithm/ringbuffer.c
    Src/algorithm/smoother.c
)
set(RMCB_Startup_Src
    Src/framework.c
)
set(RMCB_Bsp_Src
    Src/bsp/adc.c
    Src/bsp/flash.c
    Src/bsp/gpio.c
    Src/bsp/pwm.c
    Src/bsp/can.c
    Src/bsp/i2c.c
    Src/bsp/spi.c
    Src/bsp/uart.c
    Src/bsp/usb.c
)
set(RMCB_Device_Src
    Src/device/bmi088.c
    Src/device/buzzer.c
    Src/device/ist8310.c
    Src/device/led.c
    Src/device/key.c
)
set(RMCB_Debug_Src
    Src/debug/log.c
    Src/debug/vofa.c
)
set(RMCB_Motor_Src
    Src/motor/service.c
    Src/motor/dji.c
    Src/motor/dm.c
)
set(RMCB_Remote_Src
    Src/remote/remote.c
    Src/remote/dbus.c
    Src/remote/sbus.c
    Src/remote/vt03.c
)
set(RMCB_Communication_Src
    Src/communication/communication.c
    Src/communication/transport.c
    Src/communication/computer.c
    Src/communication/board.c
    Src/communication/referee.c
)
set(RMCB_Sensor_Src
    Src/sensor/imu.c
)
set(RMCB_Control_Src
    Src/control/controller.c
    Src/control/pid_adapter.c
    Src/control/dji_adapter.c
)

add_library(rmcb_framework INTERFACE)
target_include_directories(rmcb_framework INTERFACE Inc)

add_library(rmcb_core OBJECT)
target_sources(rmcb_core PRIVATE ${RMCB_Core_Src})
target_link_libraries(rmcb_core PUBLIC rmcb_framework PRIVATE stm32cubemx)

add_library(rmcb_math OBJECT)
target_sources(rmcb_math PRIVATE ${RMCB_Math_Src})
target_link_libraries(rmcb_math PUBLIC rmcb_framework PRIVATE stm32cubemx)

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
    PRIVATE stm32cubemx SEGGER_RTT
)

add_library(rmcb_motor OBJECT)
target_sources(rmcb_motor PRIVATE ${RMCB_Motor_Src})
target_link_libraries(rmcb_motor PUBLIC rmcb_framework PRIVATE stm32cubemx)

add_library(rmcb_remote OBJECT)
target_sources(rmcb_remote PRIVATE ${RMCB_Remote_Src})
target_link_libraries(rmcb_remote PUBLIC rmcb_framework PRIVATE stm32cubemx)

add_library(rmcb_communication OBJECT)
target_sources(rmcb_communication PRIVATE ${RMCB_Communication_Src})
target_link_libraries(rmcb_communication PUBLIC rmcb_framework PRIVATE stm32cubemx)

add_library(rmcb_sensor OBJECT)
target_sources(rmcb_sensor PRIVATE ${RMCB_Sensor_Src})
target_link_libraries(rmcb_sensor PUBLIC rmcb_framework PRIVATE stm32cubemx)

add_library(rmcb_control OBJECT)
target_sources(rmcb_control PRIVATE ${RMCB_Control_Src})
target_link_libraries(rmcb_control PUBLIC rmcb_framework PRIVATE stm32cubemx)

# Add framework objects to the firmware target
target_link_libraries(${CMAKE_PROJECT_NAME}
    rmcb_core
    rmcb_math
    rmcb_algorithm
    rmcb_startup
    rmcb_bsp
    rmcb_device
    rmcb_debug
    rmcb_motor
    rmcb_remote
    rmcb_communication
    rmcb_sensor
    rmcb_control
)

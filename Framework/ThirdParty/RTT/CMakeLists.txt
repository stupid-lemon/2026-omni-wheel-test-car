cmake_minimum_required(VERSION 3.22)
project(SEGGER_RTT LANGUAGES C ASM)

add_library(SEGGER_RTT STATIC)
target_sources(SEGGER_RTT PRIVATE
    RTT/SEGGER_RTT.c
    RTT/SEGGER_RTT_ASM_ARMv7M.S
)
target_include_directories(SEGGER_RTT PUBLIC
    RTT
    Config
)

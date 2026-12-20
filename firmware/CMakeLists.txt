# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.1.1)
set(toolchainVersion 14_2_Rel1)
set(picotoolVersion 2.1.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico CACHE STRING "Board type")

cmake_minimum_required(VERSION 3.13)

# Requer o Pico SDK: defina PICO_SDK_PATH (ex.: export PICO_SDK_PATH=~/pico-sdk)
include(pico_sdk_import.cmake)

project(g7_controle_digital C CXX ASM)
set(CMAKE_C_STANDARD 11)
pico_sdk_init()

add_executable(g7_controle
    src/main.c
    src/nucleo.c
    src/controlador.c
)
target_link_libraries(g7_controle pico_stdlib hardware_pwm)

# Serial via USB-CDC (cabo USB do próprio Pico); UART desabilitada
pico_enable_stdio_usb(g7_controle 1)
pico_enable_stdio_uart(g7_controle 1)

pico_add_extra_outputs(g7_controle)   # gera o .uf2

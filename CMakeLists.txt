cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})

project(LR2021_AT)

target_include_directories(app PRIVATE
    include
    lr20xx_driver/inc
)

target_sources(app PRIVATE
    src/main.c
    src/lr20xx_hal.c
    src/at_cmd.c
    lr20xx_driver/src/lr20xx_system.c
    lr20xx_driver/src/lr20xx_radio_common.c
    lr20xx_driver/src/lr20xx_radio_lora.c
    lr20xx_driver/src/lr20xx_radio_fifo.c
    lr20xx_driver/src/lr20xx_regmem.c
    lr20xx_driver/src/lr20xx_workarounds.c
)

cmake_minimum_required(VERSION 3.20.0)

set(BOARD OzturkLab/nrf52840)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})

project(nrf52840_blinky)

target_sources(app PRIVATE src/main.c)
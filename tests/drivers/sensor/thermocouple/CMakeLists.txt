# Copyright (c) 2026 Testo SE & Co. KGaA
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.28.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(thermocouple)

target_sources(app PRIVATE
  src/its90.c
  src/main.c
)

# The conversion functions of the driver are tested directly
target_include_directories(app PRIVATE ${ZEPHYR_BASE}/drivers/sensor/thermocouple)

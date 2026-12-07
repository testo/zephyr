# SPDX-License-Identifier: Apache-2.0

zephyr_library()

zephyr_library_sources(max31865.c)
zephyr_library_sources_ifdef(CONFIG_SENSOR_ASYNC_API max31865_async.c)
zephyr_library_sources_ifdef(CONFIG_SENSOR_MAX31865_EMUL max31865_emul.c)
zephyr_include_directories_ifdef(CONFIG_SENSOR_MAX31865_EMUL .)

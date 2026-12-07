/*
 * Copyright (c) 2026 Testo SE & Co. KGaA
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_SENSOR_MAX31865_MAX31865_EMUL_H_
#define ZEPHYR_DRIVERS_SENSOR_MAX31865_MAX31865_EMUL_H_

#include <stdint.h>

#include <zephyr/drivers/emul.h>

/** Number of registers of the MAX31865 */
#define MAX31865_EMUL_NUM_REGS 8

/**
 * @brief Set the RTD ADC code returned by the next conversion
 *
 * @param target emulator instance
 * @param rtd 15-bit RTD ADC code
 */
void max31865_emul_set_rtd(const struct emul *target, uint16_t rtd);

/**
 * @brief Report a fault
 *
 * Sets the fault status register and the fault bit in the RTD LSB register. Both stay set
 * until the driver clears them through the configuration register, as on the device.
 *
 * @param target emulator instance
 * @param fault_status fault status register value, 0 for no fault
 */
void max31865_emul_set_fault(const struct emul *target, uint8_t fault_status);

/**
 * @brief Read a register
 *
 * @param target emulator instance
 * @param reg register address
 * @return register value
 */
uint8_t max31865_emul_get_reg(const struct emul *target, uint8_t reg);

#endif /* ZEPHYR_DRIVERS_SENSOR_MAX31865_MAX31865_EMUL_H_ */

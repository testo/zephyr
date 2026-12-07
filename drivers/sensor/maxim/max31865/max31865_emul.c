/*
 * Copyright (c) 2026 Testo SE & Co. KGaA
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/device.h>
#include <zephyr/drivers/emul.h>
#include <zephyr/drivers/emul_sensor.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/drivers/spi_emul.h>

#include "max31865.h"
#include "max31865_emul.h"

LOG_MODULE_DECLARE(MAX31865, CONFIG_SENSOR_LOG_LEVEL);

#define MAX31865_CONFIG_FAULT_CLEAR BIT(1)
#define MAX31865_RTD_FAULT_BIT      BIT(0)
#define MAX31865_SPI_WRITE          BIT(7)

struct max31865_emul_data {
	uint8_t regs[MAX31865_EMUL_NUM_REGS];
};

void max31865_emul_set_rtd(const struct emul *target, uint16_t rtd)
{
	struct max31865_emul_data *data = target->data;

	__ASSERT_NO_MSG(rtd <= MAX31865_RTD_CODE_MAX);

	data->regs[REG_RTD_MSB] = rtd >> 7;
	data->regs[REG_RTD_LSB] =
		(uint8_t)(rtd << 1) | (data->regs[REG_RTD_LSB] & MAX31865_RTD_FAULT_BIT);
}

void max31865_emul_set_fault(const struct emul *target, uint8_t fault_status)
{
	struct max31865_emul_data *data = target->data;

	data->regs[REG_FAULT_STATUS] = fault_status;
	WRITE_BIT(data->regs[REG_RTD_LSB], 0, fault_status != 0);
}

uint8_t max31865_emul_get_reg(const struct emul *target, uint8_t reg)
{
	struct max31865_emul_data *data = target->data;

	__ASSERT_NO_MSG(reg < MAX31865_EMUL_NUM_REGS);

	return data->regs[reg];
}

static void max31865_emul_write_reg(const struct emul *target, uint8_t reg, uint8_t val)
{
	struct max31865_emul_data *data = target->data;

	switch (reg) {
	case REG_CONFIG:
		if (val & MAX31865_CONFIG_FAULT_CLEAR) {
			max31865_emul_set_fault(target, 0);
		}
		/* The one-shot and fault clear bits clear themselves */
		data->regs[REG_CONFIG] =
			val & ~(MAX31865_CONFIG_ONE_SHOT | MAX31865_CONFIG_FAULT_CLEAR);
		break;
	case REG_HIGH_FAULT_THR_MSB:
	case REG_HIGH_FAULT_THR_LSB:
	case REG_LOW_FAULT_THR_MSB:
	case REG_LOW_FAULT_THR_LSB:
		data->regs[reg] = val;
		break;
	default:
		/* RTD and fault status registers are read-only */
		break;
	}
}

static uint8_t max31865_emul_read_reg(const struct emul *target, uint8_t reg)
{
	struct max31865_emul_data *data = target->data;

	return reg < MAX31865_EMUL_NUM_REGS ? data->regs[reg] : 0;
}

static int max31865_emul_io(const struct emul *target, const struct spi_config *config,
			    const struct spi_buf_set *tx_bufs, const struct spi_buf_set *rx_bufs)
{
	size_t pos = 0;
	uint8_t addr;
	bool write;

	ARG_UNUSED(config);

	if (tx_bufs == NULL || tx_bufs->count < 1 || tx_bufs->buffers[0].buf == NULL ||
	    tx_bufs->buffers[0].len < 1) {
		LOG_ERR("Missing SPI address byte");
		return -EIO;
	}

	addr = *(const uint8_t *)tx_bufs->buffers[0].buf;
	write = (addr & MAX31865_SPI_WRITE) != 0;
	addr &= ~MAX31865_SPI_WRITE;

	/* Byte 0 of the transfer is the address, the registers follow with auto-increment */
	for (size_t i = 0; i < tx_bufs->count && write; i++) {
		const uint8_t *buf = tx_bufs->buffers[i].buf;

		for (size_t j = 0; j < tx_bufs->buffers[i].len; j++, pos++) {
			if (pos > 0) {
				max31865_emul_write_reg(target, addr + pos - 1, buf[j]);
			}
		}
	}

	pos = 0;
	for (size_t i = 0; rx_bufs != NULL && i < rx_bufs->count; i++) {
		uint8_t *buf = rx_bufs->buffers[i].buf;

		for (size_t j = 0; j < rx_bufs->buffers[i].len; j++, pos++) {
			if (buf == NULL) {
				continue;
			}

			if (pos == 0 || write) {
				buf[j] = 0;
			} else {
				buf[j] = max31865_emul_read_reg(target, addr + pos - 1);
			}
		}
	}

	return 0;
}

static double max31865_emul_temperature(const struct emul *target, uint16_t rtd)
{
	const struct max31865_config *cfg = target->dev->config;

	return max31865_rtd_to_temperature(rtd, cfg->resistance_reference, cfg->resistance_at_zero);
}

static int max31865_emul_set_channel(const struct emul *target, struct sensor_chan_spec ch,
				     const q31_t *value, int8_t shift)
{
	double temperature;
	uint16_t lo = 0;
	uint16_t hi = MAX31865_RTD_CODE_MAX;

	if (ch.chan_type != SENSOR_CHAN_AMBIENT_TEMP || ch.chan_idx != 0) {
		return -ENOTSUP;
	}

	temperature = ldexp((double)*value, shift - 31);

	/* The conversion is monotonic, so search for the closest RTD code */
	while (lo < hi) {
		uint16_t mid = lo + (hi - lo) / 2;

		if (max31865_emul_temperature(target, mid) < temperature) {
			lo = mid + 1;
		} else {
			hi = mid;
		}
	}

	if (lo > 0 && temperature - max31865_emul_temperature(target, lo - 1) <
			      max31865_emul_temperature(target, lo) - temperature) {
		lo--;
	}

	max31865_emul_set_rtd(target, lo);
	return 0;
}

static q31_t max31865_emul_to_q31(double temperature)
{
	return (q31_t)ldexp(temperature, 31 - MAX31865_TEMP_SHIFT);
}

static int max31865_emul_get_sample_range(const struct emul *target, struct sensor_chan_spec ch,
					  q31_t *lower, q31_t *upper, q31_t *epsilon, int8_t *shift)
{
	const double limit = (double)BIT(MAX31865_TEMP_SHIFT) - 1.0;
	double lsb;

	if (ch.chan_type != SENSOR_CHAN_AMBIENT_TEMP || ch.chan_idx != 0) {
		return -ENOTSUP;
	}

	/* One code is largest at the top of the range, where the RTD is least sensitive */
	lsb = max31865_emul_temperature(target, MAX31865_RTD_CODE_MAX) -
	      max31865_emul_temperature(target, MAX31865_RTD_CODE_MAX - 1);

	*shift = MAX31865_TEMP_SHIFT;
	*lower = max31865_emul_to_q31(MAX(max31865_emul_temperature(target, 0), -limit));
	*upper = max31865_emul_to_q31(
		MIN(max31865_emul_temperature(target, MAX31865_RTD_CODE_MAX), limit));
	*epsilon = max31865_emul_to_q31(lsb);

	return 0;
}

static int max31865_emul_init(const struct emul *target, const struct device *parent)
{
	struct max31865_emul_data *data = target->data;

	ARG_UNUSED(parent);

	memset(data->regs, 0, sizeof(data->regs));
	/* Power-on values of the fault thresholds */
	data->regs[REG_HIGH_FAULT_THR_MSB] = 0xFF;
	data->regs[REG_HIGH_FAULT_THR_LSB] = 0xFF;

	return 0;
}

static const struct spi_emul_api max31865_emul_api_spi = {
	.io = max31865_emul_io,
};

static const struct emul_sensor_driver_api max31865_emul_backend_api = {
	.set_channel = max31865_emul_set_channel,
	.get_sample_range = max31865_emul_get_sample_range,
};

#define MAX31865_EMUL_DEFINE(inst)                                                                 \
	static struct max31865_emul_data max31865_emul_data_##inst;                                \
	EMUL_DT_INST_DEFINE(inst, max31865_emul_init, &max31865_emul_data_##inst, NULL,            \
			    &max31865_emul_api_spi, &max31865_emul_backend_api);

DT_INST_FOREACH_STATUS_OKAY(MAX31865_EMUL_DEFINE)

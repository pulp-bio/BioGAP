/*
 * ----------------------------------------------------------------------
 *
 * File: power.c
 *
 * Last edited: 05.01.2026
 *
 * Copyright (C) 2026, ETH Zurich and University of Bologna.
 *
 * ----------------------------------------------------------------------
 * SPDX-License-Identifier: Apache-2.0
 */

#include "bsp/power/power.h"
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include "bsp/pwr_bsp.h"
#include "pwr/pwr_common.h"
#include "max77654.h"
#include "afe/ads_spi_hw.h"

LOG_MODULE_REGISTER(power_bsp, LOG_LEVEL_INF);

#define GPIO_NODE_ads1298_pwr DT_NODELABEL(gpio_ads1298_pwr)
static const struct gpio_dt_spec gpio_p0_31_ads1298_pwr = GPIO_DT_SPEC_GET(GPIO_NODE_ads1298_pwr, gpios);

/*
 * Chip selects of devices that are off at idle. Every one of these lines costs
 * about 1 mA while it is an output, whether driven high or low (PPK2, ExG
 * shield, connected idle: 3.98 mA with the ADS and ESP32 chip selects driven,
 * 0.72 mA with them released). Zephyr's leds-gpio driver configures every pin in the
 * board's gpio-leds groups as an output at boot, these included, so they are
 * released here and driven again only while their device is in use.
 *
 * The ESP32 and SD chip selects keep a weak internal pull at their inactive
 * level instead of floating, so a shield that powers up later never sees a
 * floating select. Measured, both shields fitted: same current as floating.
 *
 * Not released when they belong to a bus that is in use: with CONFIG_WI_FI
 * (QSPI link to the ESP32), or when SPIM3 is enabled for the SD shield
 * (SENSEI_SD_Shield), whose SCK and MISO are P0.14 and P0.16. SPIM3 needs its
 * SCK configured as an output by pinctrl, so releasing it would break the SD
 * card.
 */
#define RELEASE_ESP_SD_CS (!IS_ENABLED(CONFIG_WI_FI) && !DT_NODE_HAS_STATUS(DT_NODELABEL(spi3), okay))

#if RELEASE_ESP_SD_CS
struct idle_pin {
    struct gpio_dt_spec spec;
    gpio_flags_t flags;
};
static const struct idle_pin idle_released_pins[] = {
#if DT_NODE_EXISTS(DT_NODELABEL(gpio_nrf_esp_cs))
    {GPIO_DT_SPEC_GET(DT_NODELABEL(gpio_nrf_esp_cs), gpios),
     GPIO_INPUT | GPIO_PULL_UP}, /* active low: pulled to inactive */
#endif
#if DT_NODE_EXISTS(DT_NODELABEL(gpio_nrf_sd_cs))
    {GPIO_DT_SPEC_GET(DT_NODELABEL(gpio_nrf_sd_cs), gpios),
     GPIO_INPUT | GPIO_PULL_DOWN}, /* active high in the board DTS: pulled to inactive */
#endif
};
#endif

static int power_release_idle_pins(void) {
    int err = ads_spi_cs_release(); /* ADS1298 is off until power_exg_on() */

#if RELEASE_ESP_SD_CS
    /* Neither the ESP32 QSPI link nor the SD shield uses these pins in this image. */
    for (size_t i = 0; i < ARRAY_SIZE(idle_released_pins); i++) {
        const struct gpio_dt_spec *pin = &idle_released_pins[i].spec;
        if (gpio_pin_configure_dt(pin, idle_released_pins[i].flags) < 0) {
            LOG_ERR("Release of %s pin %d failed", pin->port->name, pin->pin);
            err = -EIO;
        }
    }
#endif
    return err;
}

int power_init(void) {
    // Enable ADS1298 power GPIO
    if (!device_is_ready(gpio_p0_31_ads1298_pwr.port)) {
        LOG_ERR("ADS1298 power GPIO port not ready");
        return -1;
    }
    
    if (gpio_pin_configure_dt(&gpio_p0_31_ads1298_pwr, GPIO_OUTPUT_INACTIVE) < 0) {
        LOG_ERR("ADS pwr GPIO init error");
        return -1;
    }

    if (power_release_idle_pins() < 0) {
        LOG_WRN("Some idle chip selects could not be released");
    }

    LOG_INF("Power BSP initialized");
    return 0;
}

int power_ads_off(void) {
    struct max77654_conf *pmic_conf = &pmic_h.conf;

    // Stop driving the chip selects before the ADS loses its supply
    ads_spi_cs_release();

    // Disable ADS1298 power
    if (gpio_pin_set_dt(&gpio_p0_31_ads1298_pwr, 0) < 0) {
        LOG_ERR("ADS1298 power GPIO clear error");
        return -1;
    }

    // Switch off VA1
    pmic_conf->ldo_conf[1].mode = MAX77654_LDO_MODE_LDO;
    pmic_conf->ldo_conf[1].active_discharge = true;
    pmic_conf->ldo_conf[1].en = MAX77654_REG_OFF;
    pmic_conf->ldo_conf[1].output_voltage_mV = 0;

    // Switch off VD1 (only on after bipolar operation; no-op otherwise)
    pmic_conf->sbb_conf[1].mode = MAX77654_SBB_MODE_BUCKBOOST;
    pmic_conf->sbb_conf[1].peak_current = MAX77654_SBB_PEAK_CURRENT_0A5;
    pmic_conf->sbb_conf[1].active_discharge = true;
    pmic_conf->sbb_conf[1].en = MAX77654_REG_OFF;

    int err = 0;
    err |= pwr_rail_config_ldo(MAX77654_LDO1, "VA1 (off)");
    err |= pwr_rail_config_sbb(MAX77654_SBB1, "VD1 (off)");
    return err ? -EIO : 0;
}

int power_ads_on_unipolar(void) {
    struct max77654_conf *pmic_conf = &pmic_h.conf;

    // Enable ADS1298 power
    if (gpio_pin_set_dt(&gpio_p0_31_ads1298_pwr, 1) < 0) {
        LOG_ERR("ADS1298 power GPIO set error");
        return -1;
    }

    // Drive the chip selects (deasserted) now that DVDD is on
    if (ads_spi_cs_attach() < 0) {
        return -1;
    }

    // Switch on VA1, set to 3.0V for unipolar configuration
    pmic_conf->ldo_conf[1].mode = MAX77654_LDO_MODE_LDO;
    pmic_conf->ldo_conf[1].active_discharge = false;
    pmic_conf->ldo_conf[1].en = MAX77654_REG_ON;
    pmic_conf->ldo_conf[1].output_voltage_mV = 3000;

    return pwr_rail_config_ldo(MAX77654_LDO1, "VA1 3.0V");
}

int power_ads_on_bipolar(void) {
    struct max77654_conf *pmic_conf = &pmic_h.conf;

    // Enable ADS1298 power
    if (gpio_pin_set_dt(&gpio_p0_31_ads1298_pwr, 1) < 0) {
        LOG_ERR("ADS1298 power GPIO set error");
        return -1;
    }

    // Drive the chip selects (deasserted) now that DVDD is on
    if (ads_spi_cs_attach() < 0) {
        return -1;
    }

    // First, disable VA1 and SBB1
    pmic_conf->ldo_conf[1].mode = MAX77654_LDO_MODE_LDO;
    pmic_conf->ldo_conf[1].active_discharge = true;
    pmic_conf->ldo_conf[1].en = MAX77654_REG_OFF;
    pmic_conf->ldo_conf[1].output_voltage_mV = 1500;

    pmic_conf->sbb_conf[1].mode = MAX77654_SBB_MODE_BUCKBOOST;
    pmic_conf->sbb_conf[1].peak_current = MAX77654_SBB_PEAK_CURRENT_0A33;
    pmic_conf->sbb_conf[1].active_discharge = true;
    pmic_conf->sbb_conf[1].en = MAX77654_REG_OFF;
    pmic_conf->sbb_conf[1].output_voltage_mV = 1800;

    int err = 0;
    err |= pwr_rail_config_ldo(MAX77654_LDO1, "VA1 (pre-off)");
    err |= pwr_rail_config_sbb(MAX77654_SBB1, "VD1 (pre-off)");
    if (err) {
        return -EIO;
    }

    // Then enable VA1 and SBB1 for bipolar operation
    pmic_conf->ldo_conf[1].mode = MAX77654_LDO_MODE_LDO;
    pmic_conf->ldo_conf[1].active_discharge = false;
    pmic_conf->ldo_conf[1].en = MAX77654_REG_ON;
    pmic_conf->ldo_conf[1].output_voltage_mV = 1500;

    /* Low peak current: the ADS1298 2.7V rail draws only a few mA, and
     * smaller inductor bursts mean less supply ripple on battery. */
    pmic_conf->sbb_conf[1].mode = MAX77654_SBB_MODE_BUCKBOOST;
    pmic_conf->sbb_conf[1].peak_current = MAX77654_SBB_PEAK_CURRENT_0A5;
    pmic_conf->sbb_conf[1].active_discharge = false;
    pmic_conf->sbb_conf[1].en = MAX77654_REG_ON;
    pmic_conf->sbb_conf[1].output_voltage_mV = 2700;

    err |= pwr_rail_config_ldo(MAX77654_LDO1, "VA1 1.5V");
    err |= pwr_rail_config_sbb(MAX77654_SBB1, "VD1 2.7V");
    return err ? -EIO : 0;
}

int power_exg_on(exg_mode_t mode) {
    switch (mode) {
    case EXG_MODE_UNIPOLAR:
        LOG_INF("Powering ADS rails for unipolar (EEG) operation");
        return power_ads_on_unipolar();
    case EXG_MODE_BIPOLAR:
        LOG_INF("Powering ADS rails for bipolar (EMG) operation");
        return power_ads_on_bipolar();
    default:
        LOG_ERR("Unknown EXG mode %d", mode);
        return -EINVAL;
    }
}

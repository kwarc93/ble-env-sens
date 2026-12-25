/*
 * Copyright (c) 2018, Sensirion AG
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * * Redistributions of source code must retain the above copyright notice, this
 *   list of conditions and the following disclaimer.
 *
 * * Redistributions in binary form must reproduce the above copyright notice,
 *   this list of conditions and the following disclaimer in the documentation
 *   and/or other materials provided with the distribution.
 *
 * * Neither the name of Sensirion AG nor the names of its
 *   contributors may be used to endorse or promote products derived from
 *   this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#include <nrf_drv_twi.h>
#include <nrf_gpio.h>

#include "app_error.h"
#include "app_timer.h"
#include "nrf_pwr_mgmt.h"
#include "sensirion_common.h"
#include "sensirion_config.h"
#include "sensirion_i2c_hal.h"

/**
 * Nordic specific configuration. Change the pin numbers if you use other pins
 * than defined below.
 */
#define SENSIRION_SDA_PIN NRF_GPIO_PIN_MAP(1, 8)
#define SENSIRION_SCL_PIN NRF_GPIO_PIN_MAP(1, 1)

/**
 * Create new TWI instance. You may also use a different interface. In this
 * case, please adapt the code below.
 */
static bool i2c_instance_initialized = false;
static int8_t i2c_instance_init_error = NRF_ERROR_INVALID_STATE;
static const nrf_drv_twi_t i2c_instance = NRF_DRV_TWI_INSTANCE(1);

static volatile bool sleep_finished = false;
static bool sleep_timer_created = false;
APP_TIMER_DEF(sleep_timer);

static void sleep_timer_handler(void *p_context)
{
    (void)p_context;
    sleep_finished = true;
}

/**
 * Initialize all hard- and software components that are needed for the I2C
 * communication.
 */
void sensirion_i2c_hal_init(void)
{
    ret_code_t err;
    const nrf_drv_twi_config_t i2c_instance_config =
    {
        .scl = SENSIRION_SCL_PIN,
        .sda = SENSIRION_SDA_PIN,
        .frequency = NRF_TWI_FREQ_100K,
        .interrupt_priority = APP_IRQ_PRIORITY_LOW,
        .clear_bus_init = true
    };

    if (!sleep_timer_created)
    {
        err = app_timer_create(&sleep_timer, APP_TIMER_MODE_SINGLE_SHOT, sleep_timer_handler);
        if (err != NRF_SUCCESS)
        {
            i2c_instance_init_error = (int8_t)err;
            return;
        }
        sleep_timer_created = true;
    }

    /* initiate TWI instance */
    err = nrf_drv_twi_init(&i2c_instance, &i2c_instance_config, NULL, NULL);
    i2c_instance_init_error = (int8_t)err;
    if (err != NRF_SUCCESS)
    {
        return;
    }
    /* enable TWI instance */
    nrf_drv_twi_enable(&i2c_instance);
    i2c_instance_initialized = true;
}

/**
 * Release all resources initialized by sensirion_i2c_hal_init().
 */
void sensirion_i2c_hal_free(void)
{
    if (i2c_instance_initialized)
    {
        nrf_drv_twi_uninit(&i2c_instance);
        i2c_instance_initialized = false;
    }
    i2c_instance_init_error = NRF_ERROR_INVALID_STATE;
}

/**
 * Execute one read transaction on the I2C bus, reading a given number of bytes.
 * If the device does not acknowledge the read command, an error shall be
 * returned.
 *
 * @param address 7-bit I2C address to read from
 * @param data    pointer to the buffer where the data is to be stored
 * @param count   number of bytes to read from I2C and store in the buffer
 * @returns 0 on success, error code otherwise
 *
 * error codes:  3 -> error detected by hardware (internal error)
 *              17 -> driver not ready for new transfer (busy)
 */
int8_t sensirion_i2c_hal_read(uint8_t address, uint8_t* data, uint8_t count)
{
    int8_t err;
    if (!i2c_instance_initialized)
    {
        return i2c_instance_init_error;
    }
    err = nrf_drv_twi_rx(&i2c_instance, address, data, count);
    return err;
}

/**
 * Execute one write transaction on the I2C bus, sending a given number of
 * bytes. The bytes in the supplied buffer must be sent to the given address. If
 * the slave device does not acknowledge any of the bytes, an error shall be
 * returned.
 *
 * @param address 7-bit I2C address to write to
 * @param data    pointer to the buffer containing the data to write
 * @param count   number of bytes to read from the buffer and send over I2C
 * @returns 0 on success, error code otherwise
 *
 * error codes:  3 -> error detected by hardware (internal error)
 *              17 -> driver not ready for new transfer (busy)
 */
int8_t sensirion_i2c_hal_write(uint8_t address, const uint8_t* data, uint8_t count)
{
    int8_t err;
    if (!i2c_instance_initialized)
    {
        return i2c_instance_init_error;
    }
    err = nrf_drv_twi_tx(&i2c_instance, address, data, count, false);
    return err;
}

/**
 * Sleep for a given number of microseconds. The function should delay the
 * execution for at least the given time, but may also sleep longer.
 *
 * @param useconds the sleep time in microseconds
 */
void sensirion_i2c_hal_sleep_usec(uint32_t useconds)
{
    uint32_t timeout_ms;
    uint32_t timeout_ticks;
    ret_code_t err;

    if (useconds == 0)
    {
        return;
    }

    timeout_ms = (uint32_t)(((uint64_t)useconds + 999) / 1000);
    timeout_ticks = APP_TIMER_TICKS(timeout_ms) + 1;
    if (timeout_ticks < APP_TIMER_MIN_TIMEOUT_TICKS)
    {
        timeout_ticks = APP_TIMER_MIN_TIMEOUT_TICKS;
    }

    sleep_finished = false;
    err = app_timer_start(sleep_timer, timeout_ticks, NULL);
    APP_ERROR_CHECK(err);

    while (!sleep_finished)
    {
        nrf_pwr_mgmt_run();
    }
}

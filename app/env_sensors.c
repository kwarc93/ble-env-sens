/*
 * env_sensors.c
 *
 *  Created on: 13 lut 2022
 *      Author: kwarc
 */

#include "env_sensors.h"

#include <stdbool.h>

#include "nrf_pwr_mgmt.h"
#include "nrf_gpio.h"
#include "nrf_delay.h"
#include "hts221.h"
#include "lps22hb.h"
#include "scd4x_i2c.h"
#include "sensirion_common.h"
#include "sensirion_i2c_hal.h"

//-----------------------------------------------------------------------------
/* definitions */

#define ENV_SENS_PWR_PIN                        NRF_GPIO_PIN_MAP(0,22)
#define ENV_SENS_PUP_PIN                        NRF_GPIO_PIN_MAP(1,0)
#define ENV_SENS_TWI_SCL_PIN                    NRF_GPIO_PIN_MAP(0,15)
#define ENV_SENS_TWI_SDA_PIN                    NRF_GPIO_PIN_MAP(0,14)

#define ENV_SENS_TWI_INSTANCE_ID                0
#define ENV_SENS_USE_LPS22BH_TEMP               1
#define ENV_SENS_USE_HTS221_CUSTOM_RH_CAL       1
#define ENV_SENS_USE_SCD4X_PRESSURE_COMP        1
#define ENV_SENS_SCD4X_PRESSURE_COMP_MIN_HPA    700U
#define ENV_SENS_SCD4X_PRESSURE_COMP_MAX_HPA    1200U

//-----------------------------------------------------------------------------
/* private */

NRF_TWI_MNGR_DEF(twi_mngr, HTS221_MIN_QUEUE_SIZE + LPS22HB_MIN_QUEUE_SIZE, ENV_SENS_TWI_INSTANCE_ID);
NRF_TWI_SENSOR_DEF(twi_sensor, &twi_mngr, HTS221_MIN_QUEUE_SIZE + LPS22HB_MIN_QUEUE_SIZE);

static env_sens_drdy_cb_t env_sens_drdy_cb = NULL;
static env_sens_data_t env_sens_data = {0};

HTS221_INSTANCE_DEF(hts221_sensor, &twi_sensor, HTS221_BASE_ADDRESS);

typedef struct
{
    volatile bool ready;
    uint8_t reg;
    int16_t raw_temp;
    int16_t raw_hum;
} hts221_ctx_t;

static hts221_ctx_t hts221_ctx = {0};

LPS22HB_INSTANCE_DEF(lps22hb_sensor, &twi_sensor, LPS22HB_BASE_ADDRESS_LOW);

typedef struct
{
    volatile bool ready;
    uint8_t reg;
    lps22hb_data_t raw_data;
} lps22hb_ctx_t;

static lps22hb_ctx_t lps22hb_ctx = {0};

typedef struct
{
    bool ready;
    uint16_t co2;
} scd4x_ctx_t;

static scd4x_ctx_t scd4x_ctx = {0};

//-----------------------------------------------------------------------------
/* helpers */

static void gpio_cfg_default(uint32_t pin_number)
{
    // Replaces original nrf_gpio_cfg_default() with a change to pull configuration which makes sensors draw less power.
    nrf_gpio_cfg(
        pin_number,
        NRF_GPIO_PIN_DIR_INPUT,
        NRF_GPIO_PIN_INPUT_DISCONNECT,
        NRF_GPIO_PIN_PULLDOWN,
        NRF_GPIO_PIN_S0S1,
        NRF_GPIO_PIN_NOSENSE);
}

static bool is_data_ready_from_all_sensors(void)
{
    return (hts221_ctx.raw_temp != INT16_MIN && hts221_ctx.raw_hum != INT16_MIN
            && lps22hb_ctx.raw_data.pressure != INT32_MIN && lps22hb_ctx.raw_data.temperature != INT16_MIN
            && scd4x_ctx.co2 != UINT16_MAX);
}

static void env_sensors_notify_if_ready(void)
{
    if (is_data_ready_from_all_sensors() && env_sens_drdy_cb != NULL)
    {
        env_sens_drdy_cb(&env_sens_data);
    }
}

//-----------------------------------------------------------------------------
/* HTS221 */

static void hts221_clear_ctx(void);
static void hts221_reg_cb(ret_code_t result, void * p_register_data);
static void hts221_temp_data_cb(ret_code_t result, int16_t * p_data);
static void hts221_hum_data_cb(ret_code_t result, int16_t * p_data);

static void hts221_clear_ctx(void)
{
    hts221_ctx.ready = false;
    hts221_ctx.reg = 0;
    hts221_ctx.raw_temp = INT16_MIN;
    hts221_ctx.raw_hum = INT16_MIN;
}

static void hts221_reg_cb(ret_code_t result, void * p_register_data)
{
    if (result == NRF_SUCCESS)
    {
        uint8_t status_reg = *(uint8_t*)p_register_data;
        if ((status_reg & 0b11) == 0b11)
        {
            /* Data is ready - read it */
            hts221_hum_read(&hts221_sensor, hts221_hum_data_cb, &hts221_ctx.raw_hum);
            hts221_temp_read(&hts221_sensor, hts221_temp_data_cb, &hts221_ctx.raw_temp);
            return;
        }
    }

    /* Read again */
    hts221_status_read(&hts221_sensor, hts221_reg_cb, &hts221_ctx.reg);
}

static void hts221_temp_data_cb(ret_code_t result, int16_t * p_data)
{
    if (result == NRF_SUCCESS)
    {
        /* Data is ready - process it */
#if !ENV_SENS_USE_LPS22BH_TEMP
        int16_t temp = *(int16_t*)p_data;
        env_sens_data.temperature = hts221_temp_process(&hts221_sensor, temp) / 8.0f;
#endif

        env_sensors_notify_if_ready();

        return;
    }

    /* Read again */
    hts221_temp_read(&hts221_sensor, hts221_temp_data_cb, &hts221_ctx.raw_temp);
}

static void hts221_hum_data_cb(ret_code_t result, int16_t * p_data)
{
    if (result == NRF_SUCCESS)
    {
        /* Data is ready - process it */
#if ENV_SENS_USE_HTS221_CUSTOM_RH_CAL
        hts221_sensor.calib_info.H0_T0_OUT = 7489;
        hts221_sensor.calib_info.H1_T0_OUT = -19961;
        hts221_sensor.calib_info.H0_rH_x2 = 28;
        hts221_sensor.calib_info.H1_rH_x2 = 150;
#endif
        int16_t hum = *(int16_t*)p_data;
        env_sens_data.humidity = hts221_hum_process(&hts221_sensor, hum) / 2.0f;

        env_sensors_notify_if_ready();

        return;
    }

    /* Read again */
    hts221_hum_read(&hts221_sensor, hts221_hum_data_cb, &hts221_ctx.raw_hum);
}

static void hts221_who_am_i_cb(ret_code_t result, void *p_register_data)
{
    if (result == NRF_SUCCESS)
    {
        uint8_t who_am_i_reg = *(uint8_t*)p_register_data;
        if (who_am_i_reg == HTS221_WHO_AM_I)
        {
            /* Sensor is ready */
            hts221_ctx.ready = true;
            return;
        }
    }

    /* Read again */
    hts221_who_am_i_read(&hts221_sensor, hts221_who_am_i_cb, &hts221_ctx.reg);
}

//-----------------------------------------------------------------------------
/* LPS22HB */

static void lps22hb_clear_ctx(void);
static void lps22hb_who_am_i_cb(ret_code_t result, void *p_register_data);
static void lps22hb_reg_cb(ret_code_t result, void * p_register_data);
static void lps22hb_drdy_cb(ret_code_t result, lps22hb_data_t * p_raw_data);

static void lps22hb_clear_ctx(void)
{
    lps22hb_ctx.ready = false;
    lps22hb_ctx.reg = 0;
    lps22hb_ctx.raw_data.pressure = INT32_MIN;
    lps22hb_ctx.raw_data.temperature = INT16_MIN;
}

static void lps22hb_who_am_i_cb(ret_code_t result, void *p_register_data)
{
    if (result == NRF_SUCCESS)
    {
        uint8_t who_am_i_reg = *(uint8_t*)p_register_data;
        if (who_am_i_reg == LPS22HB_WHO_AM_I)
        {
            /* Sensor is ready */
            lps22hb_ctx.ready = true;
            return;
        }
    }

    /* Read again */
    lps22hb_who_am_i_read(&lps22hb_sensor, lps22hb_who_am_i_cb, &lps22hb_ctx.reg);
}

static void lps22hb_reg_cb(ret_code_t result, void * p_register_data)
{
    if (result == NRF_SUCCESS)
    {
        uint8_t status_reg = *(uint8_t*)p_register_data;
        if ((status_reg & 0b11) == 0b11)
        {
            /* Data is ready - read it */
            lps22hb_data_read(&lps22hb_sensor, lps22hb_drdy_cb, &lps22hb_ctx.raw_data, 1);
            return;
        }
    }

    /* Read again */
    lps22hb_status_read(&lps22hb_sensor, lps22hb_reg_cb, &lps22hb_ctx.reg);
}

static void lps22hb_drdy_cb(ret_code_t result, lps22hb_data_t * p_raw_data)
{
    if (result == NRF_SUCCESS)
    {
        /* Data is ready - decode it */
        lps22hb_data_decode(p_raw_data, 1);
        env_sens_data.pressure = p_raw_data->pressure / 4096.0f;
#if ENV_SENS_USE_LPS22BH_TEMP
        env_sens_data.temperature = p_raw_data->temperature / 100.0f;
#endif

        env_sensors_notify_if_ready();

        return;
    }

    /* Read again */
    lps22hb_data_read(&lps22hb_sensor, lps22hb_drdy_cb, &lps22hb_ctx.raw_data, 1);

}

//-----------------------------------------------------------------------------
/* SCD4x */

static void scd4x_clear_ctx(void)
{
    scd4x_ctx.ready = false;
    scd4x_ctx.co2 = UINT16_MAX;
}

static ret_code_t scd4x_wake_and_start(void)
{
    scd4x_sensor_variant sensor_variant;
    ret_code_t result = NRF_ERROR_INTERNAL;

    sensirion_i2c_hal_init();
    scd4x_init(SCD41_I2C_ADDR_62);

    (void)scd4x_wake_up();
    if (scd4x_get_sensor_variant(&sensor_variant) != NO_ERROR)
    {
        result = NRF_ERROR_INTERNAL;
    }
    else if (sensor_variant != SCD4X_SENSOR_VARIANT_SCD41)
    {
        result = NRF_ERROR_INVALID_DATA;
    }
    else if (scd4x_set_automatic_self_calibration_enabled(0) != NO_ERROR)
    {
        result = NRF_ERROR_INTERNAL;
    }
    else if (scd4x_start_periodic_measurement() == NO_ERROR)
    {
        scd4x_ctx.ready = true;
        result = NRF_SUCCESS;
    }

    if (result != NRF_SUCCESS)
    {
        (void)scd4x_power_down();
        sensirion_i2c_hal_free();
    }
    return result;
}

static ret_code_t scd4x_stop_and_power_down(void)
{
    if (!scd4x_ctx.ready)
    {
        return NRF_SUCCESS;
    }

    int16_t result = scd4x_stop_periodic_measurement();
    result |= scd4x_power_down();
    sensirion_i2c_hal_free();
    scd4x_ctx.ready = false;

    return (result == NO_ERROR) ? NRF_SUCCESS : NRF_ERROR_INTERNAL;
}

static void scd4x_measurement_read(void)
{
    bool data_ready = false;
    uint16_t co2;
    int32_t temperature_m_deg_c;
    int32_t humidity_m_percent_rh;

#if ENV_SENS_USE_SCD4X_PRESSURE_COMP
    if (env_sens_data.pressure > 0.0f)
    {
        static const float min_pressure_hpa = ENV_SENS_SCD4X_PRESSURE_COMP_MIN_HPA;
        static const float max_pressure_hpa = ENV_SENS_SCD4X_PRESSURE_COMP_MAX_HPA;
        float pressure_hpa = MIN(MAX(env_sens_data.pressure, min_pressure_hpa), max_pressure_hpa);
        (void)scd4x_set_ambient_pressure_raw((uint16_t)(pressure_hpa + 0.5f));
    }
#endif
    if (scd4x_get_data_ready_status(&data_ready) != NO_ERROR || !data_ready)
    {
        return;
    }

    if (scd4x_read_measurement(&co2, &temperature_m_deg_c, &humidity_m_percent_rh) == NO_ERROR)
    {
        scd4x_ctx.co2 = co2;
        env_sens_data.co2 = co2;
    }
}

//-----------------------------------------------------------------------------
/* public */

void env_sensors_init(void)
{
    sensirion_i2c_hal_init();
    scd4x_init(SCD41_I2C_ADDR_62);

    sensirion_i2c_hal_sleep_usec(30 * 1000);
    (void)scd4x_wake_up();
    (void)scd4x_stop_periodic_measurement();
    (void)scd4x_power_down();
    sensirion_i2c_hal_free();
}

env_sens_stat_t env_sensors_enable(void)
{
    hts221_clear_ctx();
    lps22hb_clear_ctx();
    scd4x_clear_ctx();
    env_sens_data = (env_sens_data_t){0};

    /* Config & enable power to sensors (high drive) */
    nrf_gpio_cfg(ENV_SENS_PWR_PIN, NRF_GPIO_PIN_DIR_OUTPUT, NRF_GPIO_PIN_INPUT_DISCONNECT, NRF_GPIO_PIN_NOPULL, NRF_GPIO_PIN_D0H1, NRF_GPIO_PIN_NOSENSE);
    nrf_gpio_pin_set(ENV_SENS_PWR_PIN);

    /* Config & enable pull-up resistors on TWI */
    nrf_gpio_cfg_output(ENV_SENS_PUP_PIN);
    nrf_gpio_pin_set(ENV_SENS_PUP_PIN);

    nrf_delay_ms(10);

    const nrf_drv_twi_config_t twi_config = {
       .scl                = ENV_SENS_TWI_SCL_PIN,
       .sda                = ENV_SENS_TWI_SDA_PIN,
       .frequency          = NRF_DRV_TWI_FREQ_100K,
       .interrupt_priority = APP_IRQ_PRIORITY_LOW,
       .clear_bus_init     = true,
    };

    ret_code_t result = NRF_SUCCESS;
    result |= nrf_twi_mngr_init(&twi_mngr, &twi_config);
    result |= nrf_twi_sensor_init(&twi_sensor);

    result |= lps22hb_who_am_i_read(&lps22hb_sensor, lps22hb_who_am_i_cb, &lps22hb_ctx.reg);
    result |= hts221_who_am_i_read(&hts221_sensor, hts221_who_am_i_cb, &hts221_ctx.reg);

    while (!hts221_ctx.ready || !lps22hb_ctx.ready)
    {
        nrf_pwr_mgmt_run();
    }

    result |= hts221_init(&hts221_sensor);
    result |= lps22hb_init(&lps22hb_sensor);
    result |= hts221_pd_enable(&hts221_sensor, true);
    result |= scd4x_wake_and_start();

    return (result == NRF_SUCCESS) ? ENV_SENS_OK : ENV_SENS_ERROR;
}

env_sens_stat_t env_sensors_disable(void)
{
    ret_code_t result = scd4x_stop_and_power_down();

    nrf_twi_mngr_uninit(&twi_mngr);

    gpio_cfg_default(ENV_SENS_TWI_SCL_PIN);
    gpio_cfg_default(ENV_SENS_TWI_SDA_PIN);

    /* Disable pull-up resistors on TWI */
    gpio_cfg_default(ENV_SENS_PUP_PIN);

    /* Disable power to sensors */
    gpio_cfg_default(ENV_SENS_PWR_PIN);

    return (result == NRF_SUCCESS) ? ENV_SENS_OK : ENV_SENS_ERROR;
}

env_sens_stat_t env_sensors_trigger_measurement(env_sens_drdy_cb_t drdy_cb)
{
    if (drdy_cb != NULL)
    {
        env_sens_drdy_cb = drdy_cb;
    }

    scd4x_measurement_read();

    hts221_clear_ctx();
    hts221_oneshot(&hts221_sensor);
    hts221_status_read(&hts221_sensor, hts221_reg_cb, &hts221_ctx.reg);

    lps22hb_clear_ctx();
    lps22hb_oneshot(&lps22hb_sensor);
    lps22hb_status_read(&lps22hb_sensor, lps22hb_reg_cb, &lps22hb_ctx.reg);

    return ENV_SENS_OK;
}

const env_sens_data_t *env_sensors_get_data(void)
{
    return &env_sens_data;
}

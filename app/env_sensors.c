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
#include "scd4x.h"

//-----------------------------------------------------------------------------
/* definitions */

#define ENV_SENS_PWR_PIN                        NRF_GPIO_PIN_MAP(0,22)
#define ENV_SENS_PUP_PIN                        NRF_GPIO_PIN_MAP(1,0)
#define ENV_SENS_TWI_SCL_PIN                    NRF_GPIO_PIN_MAP(0,15)
#define ENV_SENS_TWI_SDA_PIN                    NRF_GPIO_PIN_MAP(0,14)
#define SCD4X_TWI_SCL_PIN                       NRF_GPIO_PIN_MAP(1,1)
#define SCD4X_TWI_SDA_PIN                       NRF_GPIO_PIN_MAP(1,8)

#define ENV_SENS_TWI_INSTANCE_ID                0
#define SCD4X_TWI_INSTANCE_ID                   1
#define ENV_SENS_USE_LPS22BH_TEMP               1
#define ENV_SENS_USE_HTS221_CUSTOM_RH_CAL       1

//-----------------------------------------------------------------------------
/* private */

NRF_TWI_MNGR_DEF(twi_mngr,
                 HTS221_MIN_QUEUE_SIZE + LPS22HB_MIN_QUEUE_SIZE,
                 ENV_SENS_TWI_INSTANCE_ID);
NRF_TWI_SENSOR_DEF(twi_sensor, &twi_mngr, HTS221_MIN_QUEUE_SIZE + LPS22HB_MIN_QUEUE_SIZE);

NRF_TWI_MNGR_DEF(scd4x_twi_mngr, SCD4X_MIN_QUEUE_SIZE, SCD4X_TWI_INSTANCE_ID);
NRF_TWI_SENSOR_DEF(scd4x_twi_sensor, &scd4x_twi_mngr, SCD4X_MIN_QUEUE_SIZE);

static env_sens_drdy_cb_t env_sens_drdy_cb = NULL;
static env_sens_data_t env_sens_data = {0};

//-----------------------------------------------------------------------------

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

SCD4X_INSTANCE_DEF(scd4x_sensor, &scd4x_twi_sensor, SCD4X_I2C_ADDRESS);

typedef struct
{
    uint16_t co2;
    uint16_t raw_temperature;
    uint16_t raw_humidity;
    volatile bool valid;
    bool data_ready;
    volatile bool sync_done;
    volatile ret_code_t sync_result;
} scd4x_ctx_t;

static scd4x_ctx_t scd4x_ctx = {0};

//-----------------------------------------------------------------------------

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
            && scd4x_ctx.valid);
}

static void env_sensors_notify_if_ready(void)
{
    if (is_data_ready_from_all_sensors() && env_sens_drdy_cb != NULL)
    {
        env_sens_drdy_cb(&env_sens_data);
    }
}

static void hts221_clear_ctx(void);
static void hts221_reg_cb(ret_code_t result, void * p_register_data);
static void hts221_temp_data_cb(ret_code_t result, int16_t * p_data);
static void hts221_hum_data_cb(ret_code_t result, int16_t * p_data);
static void scd4x_clear_ctx(void);

static void hts221_clear_ctx(void)
{
    hts221_ctx.ready = false;
    hts221_ctx.reg = 0;
    hts221_ctx.raw_temp = INT16_MIN;
    hts221_ctx.raw_hum = INT16_MIN;
}

static void scd4x_clear_ctx(void)
{
    scd4x_ctx.co2 = 0;
    scd4x_ctx.raw_temperature = 0;
    scd4x_ctx.raw_humidity = 0;
    scd4x_ctx.valid = false;
    scd4x_ctx.data_ready = false;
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

static void lps22hb_clear_ctx(void);
static void lps22hb_who_am_i_cb(ret_code_t result, void *p_register_data);
static void lps22hb_reg_cb(ret_code_t result, void * p_register_data);
static void lps22hb_drdy_cb(ret_code_t result, lps22hb_data_t * p_raw_data);
static void scd4x_data_ready_cb(ret_code_t result, void *p_context);
static void scd4x_measurement_cb(ret_code_t result, void *p_context);
static void scd4x_lifecycle_cb(ret_code_t result, void *p_context);

static ret_code_t scd4x_wait_for_completion(ret_code_t schedule_result)
{
    if (schedule_result != NRF_SUCCESS)
    {
        return schedule_result;
    }

    while (!scd4x_ctx.sync_done)
    {
        nrf_pwr_mgmt_run();
    }
    return scd4x_ctx.sync_result;
}

static ret_code_t scd4x_wake_and_start(void)
{
    scd4x_sensor_variant_t sensor_variant;
    ret_code_t result;

    scd4x_ctx.sync_done = false;
    result = scd4x_wait_for_completion(
        scd4x_wake_up(&scd4x_sensor, scd4x_lifecycle_cb, NULL));
    if (result != NRF_SUCCESS)
    {
        return result;
    }

    scd4x_ctx.sync_done = false;
    result = scd4x_wait_for_completion(
        scd4x_get_sensor_variant(&scd4x_sensor, &sensor_variant,
                                 scd4x_lifecycle_cb, NULL));
    if (result != NRF_SUCCESS)
    {
        return result;
    }
    if (sensor_variant != SCD4X_SENSOR_VARIANT_SCD41)
    {
        return NRF_ERROR_INVALID_DATA;
    }

    scd4x_ctx.sync_done = false;
    result = scd4x_wait_for_completion(
        scd4x_start_periodic_measurement(&scd4x_sensor,
                                         scd4x_lifecycle_cb, NULL));
    if (result != NRF_SUCCESS)
    {
        return result;
    }

    return NRF_SUCCESS;
}

static ret_code_t scd4x_stop_and_power_down(void)
{
    ret_code_t result;

    while (scd4x_is_busy(&scd4x_sensor) ||
           !nrf_twi_mngr_is_idle(&twi_mngr) ||
           !nrf_twi_mngr_is_idle(&scd4x_twi_mngr))
    {
        nrf_pwr_mgmt_run();
    }

    scd4x_ctx.sync_done = false;
    result = scd4x_wait_for_completion(
        scd4x_stop_periodic_measurement(&scd4x_sensor,
                                        scd4x_lifecycle_cb, NULL));
    if (result != NRF_SUCCESS)
    {
        return result;
    }

    scd4x_ctx.sync_done = false;
    return scd4x_wait_for_completion(
        scd4x_power_down(&scd4x_sensor, scd4x_lifecycle_cb, NULL));
}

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

static void scd4x_lifecycle_cb(ret_code_t result, void *p_context)
{
    UNUSED_PARAMETER(p_context);
    scd4x_ctx.sync_result = result;
    scd4x_ctx.sync_done = true;
}

static void scd4x_measurement_cb(ret_code_t result, void *p_context)
{
    UNUSED_PARAMETER(p_context);
    if (result == NRF_SUCCESS)
    {
        env_sens_data.co2 = scd4x_signal_co2_concentration(scd4x_ctx.co2);
        scd4x_ctx.valid = true;
        env_sensors_notify_if_ready();
    }
}

static void scd4x_data_ready_cb(ret_code_t result, void *p_context)
{
    UNUSED_PARAMETER(p_context);

    if (result != NRF_SUCCESS)
    {
        return;
    }
    if (!scd4x_ctx.data_ready)
    {
        return;
    }

    (void)scd4x_read_measurement_raw(
        &scd4x_sensor,
        &scd4x_ctx.co2,
        &scd4x_ctx.raw_temperature,
        &scd4x_ctx.raw_humidity,
        scd4x_measurement_cb,
        NULL);
}

//-----------------------------------------------------------------------------
/* public */

env_sens_stat_t env_sensors_init(void)
{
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
    const nrf_drv_twi_config_t scd4x_twi_config = {
       .scl                = SCD4X_TWI_SCL_PIN,
       .sda                = SCD4X_TWI_SDA_PIN,
       .frequency          = NRF_DRV_TWI_FREQ_100K,
       .interrupt_priority = APP_IRQ_PRIORITY_LOW,
       .clear_bus_init     = true,
    };

    ret_code_t result = NRF_SUCCESS;
    result |= nrf_twi_mngr_init(&twi_mngr, &twi_config);
    result |= nrf_twi_sensor_init(&twi_sensor);
    result |= nrf_twi_mngr_init(&scd4x_twi_mngr, &scd4x_twi_config);
    result |= nrf_twi_sensor_init(&scd4x_twi_sensor);
    result |= scd4x_init(&scd4x_sensor);

    result |= lps22hb_who_am_i_read(&lps22hb_sensor, lps22hb_who_am_i_cb, &lps22hb_ctx.reg);
    result |= hts221_who_am_i_read(&hts221_sensor, hts221_who_am_i_cb, &hts221_ctx.reg);

    while (!hts221_ctx.ready || !lps22hb_ctx.ready)
    {
        nrf_pwr_mgmt_run();
    }

    result |= hts221_init(&hts221_sensor);
    result |= lps22hb_init(&lps22hb_sensor);
    result |= hts221_pd_enable(&hts221_sensor, true);

    hts221_clear_ctx();
    lps22hb_clear_ctx();
    scd4x_clear_ctx();
    env_sens_data = (env_sens_data_t){0};

    result |= scd4x_wake_and_start();

    return (result == NRF_SUCCESS) ? ENV_SENS_OK : ENV_SENS_ERROR;
}

env_sens_stat_t env_sensors_deinit(void)
{
    ret_code_t result = scd4x_stop_and_power_down();

    nrf_twi_mngr_uninit(&twi_mngr);
    nrf_twi_mngr_uninit(&scd4x_twi_mngr);

    gpio_cfg_default(ENV_SENS_TWI_SCL_PIN);
    gpio_cfg_default(ENV_SENS_TWI_SDA_PIN);
    nrf_gpio_cfg_default(SCD4X_TWI_SCL_PIN);
    nrf_gpio_cfg_default(SCD4X_TWI_SDA_PIN);

    /* Disable pull-up resistors on TWI */
    gpio_cfg_default(ENV_SENS_PUP_PIN);

    /* Disable power to sensors */
    gpio_cfg_default(ENV_SENS_PWR_PIN);

    scd4x_clear_ctx();
    return (result == NRF_SUCCESS) ? ENV_SENS_OK : ENV_SENS_ERROR;
}

env_sens_stat_t env_sensors_trigger_measurement(env_sens_drdy_cb_t drdy_cb)
{
    ret_code_t result;

    if (drdy_cb != NULL)
    {
        env_sens_drdy_cb = drdy_cb;
    }

    hts221_clear_ctx();
    hts221_oneshot(&hts221_sensor);
    hts221_status_read(&hts221_sensor, hts221_reg_cb, &hts221_ctx.reg);

    lps22hb_clear_ctx();
    lps22hb_oneshot(&lps22hb_sensor);
    lps22hb_status_read(&lps22hb_sensor, lps22hb_reg_cb, &lps22hb_ctx.reg);

    scd4x_clear_ctx();
    result = scd4x_get_data_ready_status(&scd4x_sensor,
                                         &scd4x_ctx.data_ready,
                                         scd4x_data_ready_cb,
                                         NULL);
    if (result != NRF_SUCCESS)
    {
        return ENV_SENS_ERROR;
    }

    return ENV_SENS_OK;
}

env_sens_stat_t env_sensors_get_data(env_sens_data_t *data)
{
    if (data == NULL)
        return ENV_SENS_ERROR;

    *data = env_sens_data;
    return ENV_SENS_OK;
}

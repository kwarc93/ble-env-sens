#include "scd4x.h"

#include "app_timer.h"
#include "nrf_error.h"

#define SCD4X_CRC_POLYNOMIAL       0x31
#define SCD4X_CRC_INITIAL          0xFF

static uint8_t crc8(const uint8_t *data, uint8_t length)
{
    uint8_t crc = SCD4X_CRC_INITIAL;
    uint8_t i;
    uint8_t bit;

    for (i = 0; i < length; i++)
    {
        crc ^= data[i];
        for (bit = 0; bit < 8; bit++)
        {
            if (crc & 0x80)
            {
                crc = (uint8_t)((crc << 1) ^ SCD4X_CRC_POLYNOMIAL);
            }
            else
            {
                crc <<= 1;
            }
        }
    }

    return crc;
}

static void response_word(const uint16_t *words, void *const outputs[3])
{
    *(uint16_t *)outputs[0] = words[0];
}

static void response_pressure_pa(const uint16_t *words, void *const outputs[3])
{
    *(uint32_t *)outputs[0] = scd4x_signal_ambient_pressure(words[0]);
}

static void response_data_ready(const uint16_t *words, void *const outputs[3])
{
    *(bool *)outputs[0] = (words[0] & 0x07FF) != 0;
}

static void response_variant(const uint16_t *words, void *const outputs[3])
{
    *(scd4x_sensor_variant_t *)outputs[0] =
        (scd4x_sensor_variant_t)(words[0] & SCD4X_SENSOR_VARIANT_MASK);
}

static void response_raw_measurement(const uint16_t *words,
                                     void *const outputs[3])
{
    *(uint16_t *)outputs[0] = words[0];
    *(uint16_t *)outputs[1] = words[1];
    *(uint16_t *)outputs[2] = words[2];
}

static void response_measurement(const uint16_t *words, void *const outputs[3])
{
    *(uint16_t *)outputs[0] = words[0];
    *(int32_t *)outputs[1] =
        ((21875 * (int32_t)words[1]) >> 13) - 45000;
    *(int32_t *)outputs[2] = (12500 * (int32_t)words[2]) >> 13;
}

static void response_serial_number(const uint16_t *words,
                                   void *const outputs[3])
{
    uint16_t *serial_number = outputs[0];

    serial_number[0] = words[0];
    serial_number[1] = words[1];
    serial_number[2] = words[2];
}

static void finish(scd4x_instance_t * p_instance,
                   ret_code_t result,
                   const uint16_t * words)
{
    scd4x_callback_t callback = p_instance->callback;
    void * p_context = p_instance->p_context;

    if (result == NRF_SUCCESS && words != NULL &&
        p_instance->response_handler != NULL)
    {
        p_instance->response_handler(words, p_instance->p_output);
    }

    p_instance->busy = false;
    p_instance->callback = NULL;
    p_instance->p_context = NULL;
    p_instance->response_handler = NULL;
    p_instance->p_output[0] = NULL;
    p_instance->p_output[1] = NULL;
    p_instance->p_output[2] = NULL;

    if (callback != NULL)
    {
        callback(result, p_context);
    }
}

static void twi_callback(ret_code_t result, void *p_context);
static void delay_timer_callback(void *p_context);

static ret_code_t schedule_read(scd4x_instance_t * p_instance)
{
    p_instance->transaction_is_read = true;
    p_instance->transfer = (nrf_twi_mngr_transfer_t)NRF_TWI_MNGR_READ(
        p_instance->sensor_addr,
        p_instance->rx_buffer,
        p_instance->response_words * 3,
        0);
    p_instance->transaction = (nrf_twi_mngr_transaction_t)
    {
        .callback = twi_callback,
        .p_user_data = p_instance,
        .p_transfers = &p_instance->transfer,
        .number_of_transfers = 1,
        .p_required_twi_cfg = NULL,
    };

    return nrf_twi_mngr_schedule(p_instance->p_sensor_data->p_twi_mngr,
                                 &p_instance->transaction);
}

static ret_code_t start_delay(scd4x_instance_t * p_instance)
{
    ret_code_t result = app_timer_start(*p_instance->p_delay_timer,
                                        APP_TIMER_TICKS(p_instance->delay_ms),
                                        p_instance);
    if (result != NRF_SUCCESS)
    {
        finish(p_instance, result, NULL);
    }
    return result;
}

static void delay_timer_callback(void *p_context)
{
    ret_code_t result;
    scd4x_instance_t * p_instance = (scd4x_instance_t *)p_context;

    if (p_instance->response_words == 0)
    {
        finish(p_instance, NRF_SUCCESS, NULL);
        return;
    }

    result = schedule_read(p_instance);
    if (result != NRF_SUCCESS)
    {
        finish(p_instance, result, NULL);
    }
}

static void twi_callback(ret_code_t result, void *p_context)
{
    uint16_t words[3] = {0};
    uint8_t i;
    uint8_t offset;
    scd4x_instance_t * p_instance = (scd4x_instance_t *)p_context;

    if (!p_instance->transaction_is_read)
    {
        if (p_instance->wake_command)
        {
            /* The SCD4x wake command intentionally does not acknowledge. */
            result = NRF_SUCCESS;
        }

        if (result != NRF_SUCCESS)
        {
            finish(p_instance, result, NULL);
            return;
        }

        if (p_instance->delay_ms != 0)
        {
            (void)start_delay(p_instance);
        }
        else if (p_instance->response_words != 0)
        {
            result = schedule_read(p_instance);
            if (result != NRF_SUCCESS)
            {
                finish(p_instance, result, NULL);
            }
        }
        else
        {
            finish(p_instance, NRF_SUCCESS, NULL);
        }
        return;
    }

    if (result != NRF_SUCCESS)
    {
        finish(p_instance, result, NULL);
        return;
    }

    for (i = 0; i < p_instance->response_words; i++)
    {
        offset = (uint8_t)(i * 3);
        if (crc8(&p_instance->rx_buffer[offset], 2) !=
            p_instance->rx_buffer[offset + 2])
        {
            finish(p_instance, SCD4X_ERROR_CRC, NULL);
            return;
        }
        words[i] = (uint16_t)(((uint16_t)p_instance->rx_buffer[offset] << 8) |
                              p_instance->rx_buffer[offset + 1]);
    }

    finish(p_instance, NRF_SUCCESS, words);
}

static ret_code_t submit(scd4x_instance_t * p_instance,
                         uint16_t command,
                         bool has_argument,
                         uint16_t argument,
                         uint16_t delay_ms,
                         uint8_t response_words,
                         bool wake_command,
                         scd4x_response_handler_t response_handler,
                         void *p_output0,
                         void *p_output1,
                         void *p_output2,
                         scd4x_callback_t callback,
                         void *p_context)
{
    uint8_t length = 2;
    ret_code_t result;

    if (p_instance == NULL)
    {
        return NRF_ERROR_NULL;
    }
    if (!p_instance->initialized)
    {
        return NRF_ERROR_INVALID_STATE;
    }
    if (callback == NULL || response_words > 3)
    {
        return NRF_ERROR_INVALID_PARAM;
    }
    if (p_instance->busy)
    {
        return NRF_ERROR_BUSY;
    }

    p_instance->busy = true;
    p_instance->wake_command = wake_command;
    p_instance->response_words = response_words;
    p_instance->delay_ms = delay_ms;
    p_instance->callback = callback;
    p_instance->p_context = p_context;
    p_instance->response_handler = response_handler;
    p_instance->p_output[0] = p_output0;
    p_instance->p_output[1] = p_output1;
    p_instance->p_output[2] = p_output2;
    p_instance->transaction_is_read = false;
    p_instance->tx_buffer[0] = (uint8_t)(command >> 8);
    p_instance->tx_buffer[1] = (uint8_t)command;

    if (has_argument)
    {
        p_instance->tx_buffer[2] = (uint8_t)(argument >> 8);
        p_instance->tx_buffer[3] = (uint8_t)argument;
        p_instance->tx_buffer[4] = crc8(&p_instance->tx_buffer[2], 2);
        length = 5;
    }

    p_instance->transfer = (nrf_twi_mngr_transfer_t)NRF_TWI_MNGR_WRITE(
        p_instance->sensor_addr,
        p_instance->tx_buffer,
        length,
        0);
    p_instance->transaction = (nrf_twi_mngr_transaction_t)
    {
        .callback = twi_callback,
        .p_user_data = p_instance,
        .p_transfers = &p_instance->transfer,
        .number_of_transfers = 1,
        .p_required_twi_cfg = NULL,
    };

    result = nrf_twi_mngr_schedule(p_instance->p_sensor_data->p_twi_mngr,
                                   &p_instance->transaction);
    if (result != NRF_SUCCESS)
    {
        p_instance->busy = false;
        p_instance->callback = NULL;
        p_instance->p_context = NULL;
    }

    return result;
}

static ret_code_t submit_read(scd4x_instance_t * p_instance,
                              uint16_t command,
                              uint8_t response_words,
                              uint16_t delay_ms,
                              scd4x_response_handler_t response_handler,
                              void *p_output0,
                              void *p_output1,
                              void *p_output2,
                              scd4x_callback_t callback,
                              void *p_context)
{
    if (p_output0 == NULL)
    {
        return NRF_ERROR_NULL;
    }
    return submit(p_instance, command, false, 0, delay_ms, response_words, false,
                  response_handler, p_output0, p_output1, p_output2,
                  callback, p_context);
}

static ret_code_t submit_write(scd4x_instance_t * p_instance,
                               uint16_t command,
                               bool has_argument,
                               uint16_t argument,
                               uint16_t delay_ms,
                               scd4x_callback_t callback,
                               void *p_context)
{
    return submit(p_instance, command, has_argument, argument, delay_ms, 0, false,
                  NULL, NULL, NULL, NULL, callback, p_context);
}

ret_code_t scd4x_init(scd4x_instance_t * p_instance)
{
    ret_code_t result;

    if (p_instance == NULL || p_instance->p_sensor_data == NULL)
    {
        return NRF_ERROR_NULL;
    }
    if (p_instance->sensor_addr > 0x7F)
    {
        return NRF_ERROR_INVALID_PARAM;
    }
    if (p_instance->busy)
    {
        return NRF_ERROR_BUSY;
    }

    if (p_instance->p_sensor_data->p_twi_mngr->p_queue->size <
        SCD4X_MIN_QUEUE_SIZE)
    {
        return NRF_ERROR_INVALID_LENGTH;
    }

    if (!p_instance->timer_created)
    {
        result = app_timer_create(p_instance->p_delay_timer,
                                  APP_TIMER_MODE_SINGLE_SHOT,
                                  delay_timer_callback);
        if (result != NRF_SUCCESS)
        {
            return result;
        }
        p_instance->timer_created = true;
    }

    p_instance->initialized = true;
    return NRF_SUCCESS;
}

bool scd4x_is_busy(scd4x_instance_t * p_instance)
{
    ASSERT(p_instance != NULL);
    return p_instance->busy;
}

uint16_t scd4x_signal_co2_concentration(uint16_t raw_co2_concentration)
{
    return raw_co2_concentration;
}

uint32_t scd4x_signal_ambient_pressure(uint16_t raw_ambient_pressure)
{
    return (uint32_t)raw_ambient_pressure * 100;
}

ret_code_t scd4x_set_ambient_pressure(scd4x_instance_t * p_instance,
                                     uint32_t ambient_pressure,
                                     scd4x_callback_t callback,
                                     void *p_context)
{
    if (ambient_pressure < 70000 || ambient_pressure > 120000)
    {
        return NRF_ERROR_INVALID_PARAM;
    }
    return scd4x_set_ambient_pressure_raw(
        p_instance,
        (uint16_t)((ambient_pressure + 50) / 100), callback, p_context);
}

ret_code_t scd4x_get_ambient_pressure(scd4x_instance_t * p_instance,
                                     uint32_t *ambient_pressure,
                                     scd4x_callback_t callback,
                                     void *p_context)
{
    return submit_read(p_instance, SCD4X_GET_AMBIENT_PRESSURE_RAW_CMD_ID, 1, 1,
                       response_pressure_pa,
                       ambient_pressure, NULL, NULL, callback, p_context);
}

ret_code_t scd4x_get_data_ready_status(scd4x_instance_t * p_instance,
                                       bool *data_ready,
                                       scd4x_callback_t callback,
                                       void *p_context)
{
    return submit_read(p_instance, SCD4X_GET_DATA_READY_STATUS_RAW_CMD_ID, 1, 1,
                       response_data_ready,
                       data_ready, NULL, NULL, callback, p_context);
}

ret_code_t scd4x_get_sensor_variant(scd4x_instance_t * p_instance,
                                    scd4x_sensor_variant_t *sensor_variant,
                                    scd4x_callback_t callback,
                                    void *p_context)
{
    return submit_read(p_instance, SCD4X_GET_SENSOR_VARIANT_RAW_CMD_ID, 1, 1,
                       response_variant,
                       sensor_variant, NULL, NULL, callback, p_context);
}

ret_code_t scd4x_start_periodic_measurement(scd4x_instance_t * p_instance,
                                            scd4x_callback_t callback,
                                            void *p_context)
{
    return submit_write(p_instance, SCD4X_START_PERIODIC_MEASUREMENT_CMD_ID,
                        false, 0, 0, callback, p_context);
}

ret_code_t scd4x_read_measurement_raw(scd4x_instance_t * p_instance,
                                      uint16_t *co2_concentration,
                                      uint16_t *temperature,
                                      uint16_t *relative_humidity,
                                      scd4x_callback_t callback,
                                      void *p_context)
{
    if (co2_concentration == NULL || temperature == NULL ||
        relative_humidity == NULL)
    {
        return NRF_ERROR_NULL;
    }
    return submit_read(p_instance, SCD4X_READ_MEASUREMENT_RAW_CMD_ID, 3, 1,
                       response_raw_measurement,
                       co2_concentration, temperature, relative_humidity,
                       callback, p_context);
}

ret_code_t scd4x_read_measurement(scd4x_instance_t * p_instance,
                                  uint16_t *co2,
                                  int32_t *temperature_m_deg_c,
                                  int32_t *humidity_m_percent_rh,
                                  scd4x_callback_t callback,
                                  void *p_context)
{
    if (co2 == NULL || temperature_m_deg_c == NULL ||
        humidity_m_percent_rh == NULL)
    {
        return NRF_ERROR_NULL;
    }
    return submit_read(p_instance, SCD4X_READ_MEASUREMENT_RAW_CMD_ID, 3, 1,
                       response_measurement,
                       co2, temperature_m_deg_c, humidity_m_percent_rh,
                       callback, p_context);
}

ret_code_t scd4x_stop_periodic_measurement(scd4x_instance_t * p_instance,
                                           scd4x_callback_t callback,
                                           void *p_context)
{
    return submit_write(p_instance, SCD4X_STOP_PERIODIC_MEASUREMENT_CMD_ID,
                        false, 0, 500, callback, p_context);
}

ret_code_t scd4x_set_temperature_offset_raw(scd4x_instance_t * p_instance,
                                            uint16_t offset_temperature,
                                            scd4x_callback_t callback,
                                            void *p_context)
{
    return submit_write(p_instance, SCD4X_SET_TEMPERATURE_OFFSET_RAW_CMD_ID,
                        true, offset_temperature, 1, callback, p_context);
}

ret_code_t scd4x_get_temperature_offset_raw(scd4x_instance_t * p_instance,
                                            uint16_t *offset_temperature,
                                            scd4x_callback_t callback,
                                            void *p_context)
{
    return submit_read(p_instance, SCD4X_GET_TEMPERATURE_OFFSET_RAW_CMD_ID, 1, 1,
                       response_word,
                       offset_temperature, NULL, NULL, callback, p_context);
}

ret_code_t scd4x_set_sensor_altitude(scd4x_instance_t * p_instance,
                                     uint16_t sensor_altitude,
                                     scd4x_callback_t callback,
                                     void *p_context)
{
    return submit_write(p_instance, SCD4X_SET_SENSOR_ALTITUDE_CMD_ID,
                        true, sensor_altitude, 1, callback, p_context);
}

ret_code_t scd4x_get_sensor_altitude(scd4x_instance_t * p_instance,
                                     uint16_t *sensor_altitude,
                                     scd4x_callback_t callback,
                                     void *p_context)
{
    return submit_read(p_instance, SCD4X_GET_SENSOR_ALTITUDE_CMD_ID, 1, 1,
                       response_word,
                       sensor_altitude, NULL, NULL, callback, p_context);
}

ret_code_t scd4x_set_ambient_pressure_raw(scd4x_instance_t * p_instance,
                                          uint16_t ambient_pressure,
                                          scd4x_callback_t callback,
                                          void *p_context)
{
    return submit_write(p_instance, SCD4X_SET_AMBIENT_PRESSURE_RAW_CMD_ID,
                        true, ambient_pressure, 1, callback, p_context);
}

ret_code_t scd4x_get_ambient_pressure_raw(scd4x_instance_t * p_instance,
                                          uint16_t *ambient_pressure,
                                          scd4x_callback_t callback,
                                          void *p_context)
{
    return submit_read(p_instance, SCD4X_GET_AMBIENT_PRESSURE_RAW_CMD_ID, 1, 1,
                       response_word,
                       ambient_pressure, NULL, NULL, callback, p_context);
}

ret_code_t scd4x_perform_forced_recalibration(scd4x_instance_t * p_instance,
                                              uint16_t target_co2_concentration,
                                              uint16_t *frc_correction,
                                              scd4x_callback_t callback,
                                              void *p_context)
{
    if (frc_correction == NULL)
    {
        return NRF_ERROR_NULL;
    }
    return submit(p_instance, SCD4X_PERFORM_FORCED_RECALIBRATION_CMD_ID,
                  true, target_co2_concentration, 400, 1, false,
                  response_word, frc_correction, NULL, NULL,
                  callback, p_context);
}

ret_code_t scd4x_set_automatic_self_calibration_enabled(
                                                        scd4x_instance_t * p_instance,
                                                        uint16_t asc_enabled,
                                                        scd4x_callback_t callback,
                                                        void *p_context)
{
    if (asc_enabled > 1)
    {
        return NRF_ERROR_INVALID_PARAM;
    }
    return submit_write(p_instance, SCD4X_SET_AUTOMATIC_SELF_CALIBRATION_ENABLED_CMD_ID,
                        true, asc_enabled, 1, callback, p_context);
}

ret_code_t scd4x_get_automatic_self_calibration_enabled(
                                                        scd4x_instance_t * p_instance,
                                                        uint16_t *asc_enabled,
                                                        scd4x_callback_t callback,
                                                        void *p_context)
{
    return submit_read(p_instance, SCD4X_GET_AUTOMATIC_SELF_CALIBRATION_ENABLED_CMD_ID, 1, 1,
                       response_word,
                       asc_enabled, NULL, NULL, callback, p_context);
}

ret_code_t scd4x_set_automatic_self_calibration_target(
                                                       scd4x_instance_t * p_instance,
                                                       uint16_t asc_target,
                                                       scd4x_callback_t callback,
                                                       void *p_context)
{
    return submit_write(p_instance, SCD4X_SET_AUTOMATIC_SELF_CALIBRATION_TARGET_CMD_ID,
                        true, asc_target, 1, callback, p_context);
}

ret_code_t scd4x_get_automatic_self_calibration_target(
                                                       scd4x_instance_t * p_instance,
                                                       uint16_t *asc_target,
                                                       scd4x_callback_t callback,
                                                       void *p_context)
{
    return submit_read(p_instance, SCD4X_GET_AUTOMATIC_SELF_CALIBRATION_TARGET_CMD_ID, 1, 1,
                       response_word,
                       asc_target, NULL, NULL, callback, p_context);
}

ret_code_t scd4x_start_low_power_periodic_measurement(scd4x_instance_t * p_instance,
                                                      scd4x_callback_t callback,
                                                      void *p_context)
{
    return submit_write(p_instance, SCD4X_START_LOW_POWER_PERIODIC_MEASUREMENT_CMD_ID,
                        false, 0, 0, callback, p_context);
}

ret_code_t scd4x_get_data_ready_status_raw(scd4x_instance_t * p_instance,
                                           uint16_t *data_ready_status,
                                           scd4x_callback_t callback,
                                           void *p_context)
{
    return submit_read(p_instance, SCD4X_GET_DATA_READY_STATUS_RAW_CMD_ID, 1, 1,
                       response_word,
                       data_ready_status, NULL, NULL, callback, p_context);
}

ret_code_t scd4x_persist_settings(scd4x_instance_t * p_instance,
                                  scd4x_callback_t callback,
                                  void *p_context)
{
    return submit_write(p_instance, SCD4X_PERSIST_SETTINGS_CMD_ID,
                        false, 0, 800, callback, p_context);
}

ret_code_t scd4x_get_serial_number(scd4x_instance_t * p_instance,
                                   uint16_t *serial_number,
                                   uint16_t serial_number_size,
                                   scd4x_callback_t callback,
                                   void *p_context)
{
    if (serial_number == NULL)
    {
        return NRF_ERROR_NULL;
    }
    if (serial_number_size < 3)
    {
        return NRF_ERROR_INVALID_LENGTH;
    }
    return submit_read(p_instance, SCD4X_GET_SERIAL_NUMBER_CMD_ID, 3, 1,
                       response_serial_number,
                       serial_number, NULL, NULL, callback, p_context);
}

ret_code_t scd4x_perform_self_test(scd4x_instance_t * p_instance,
                                   uint16_t *sensor_status,
                                   scd4x_callback_t callback,
                                   void *p_context)
{
    return submit_read(p_instance, SCD4X_PERFORM_SELF_TEST_CMD_ID, 1, 10000,
                       response_word,
                       sensor_status, NULL, NULL, callback, p_context);
}

ret_code_t scd4x_perform_factory_reset(scd4x_instance_t * p_instance,
                                       scd4x_callback_t callback,
                                       void *p_context)
{
    return submit_write(p_instance, SCD4X_PERFORM_FACTORY_RESET_CMD_ID,
                        false, 0, 1200, callback, p_context);
}

ret_code_t scd4x_reinit(scd4x_instance_t * p_instance,
                        scd4x_callback_t callback,
                        void *p_context)
{
    return submit_write(p_instance, SCD4X_REINIT_CMD_ID, false, 0, 30, callback, p_context);
}

ret_code_t scd4x_get_sensor_variant_raw(scd4x_instance_t * p_instance,
                                        uint16_t *sensor_variant,
                                        scd4x_callback_t callback,
                                        void *p_context)
{
    return submit_read(p_instance, SCD4X_GET_SENSOR_VARIANT_RAW_CMD_ID, 1, 1,
                       response_word,
                       sensor_variant, NULL, NULL, callback, p_context);
}

ret_code_t scd4x_measure_single_shot(scd4x_instance_t * p_instance,
                                     scd4x_callback_t callback,
                                     void *p_context)
{
    return submit_write(p_instance, SCD4X_MEASURE_SINGLE_SHOT_CMD_ID,
                        false, 0, 5000, callback, p_context);
}

ret_code_t scd4x_measure_single_shot_rht_only(scd4x_instance_t * p_instance,
                                              scd4x_callback_t callback,
                                              void *p_context)
{
    return submit_write(p_instance, SCD4X_MEASURE_SINGLE_SHOT_RHT_ONLY_CMD_ID,
                        false, 0, 50, callback, p_context);
}

ret_code_t scd4x_power_down(scd4x_instance_t * p_instance,
                            scd4x_callback_t callback,
                            void *p_context)
{
    return submit_write(p_instance, SCD4X_POWER_DOWN_CMD_ID, false, 0, 1, callback, p_context);
}

ret_code_t scd4x_wake_up(scd4x_instance_t * p_instance,
                         scd4x_callback_t callback,
                         void *p_context)
{
    return submit(p_instance, SCD4X_WAKE_UP_CMD_ID, false, 0, 30, 0, true, NULL,
                  NULL, NULL, NULL, callback, p_context);
}

ret_code_t scd4x_set_automatic_self_calibration_initial_period(
    scd4x_instance_t * p_instance,
    uint16_t asc_initial_period,
    scd4x_callback_t callback,
    void *p_context)
{
    return submit_write(p_instance, SCD4X_SET_AUTOMATIC_SELF_CALIBRATION_INITIAL_PERIOD_CMD_ID,
                        true, asc_initial_period, 1, callback, p_context);
}

ret_code_t scd4x_get_automatic_self_calibration_initial_period(
    scd4x_instance_t * p_instance,
    uint16_t *asc_initial_period,
    scd4x_callback_t callback,
    void *p_context)
{
    return submit_read(p_instance, SCD4X_GET_AUTOMATIC_SELF_CALIBRATION_INITIAL_PERIOD_CMD_ID, 1, 1,
                       response_word,
                       asc_initial_period, NULL, NULL, callback, p_context);
}

ret_code_t scd4x_set_automatic_self_calibration_standard_period(
    scd4x_instance_t * p_instance,
    uint16_t asc_standard_period,
    scd4x_callback_t callback,
    void *p_context)
{
    return submit_write(p_instance, SCD4X_SET_AUTOMATIC_SELF_CALIBRATION_STANDARD_PERIOD_CMD_ID,
                        true, asc_standard_period, 1, callback, p_context);
}

ret_code_t scd4x_get_automatic_self_calibration_standard_period(
    scd4x_instance_t * p_instance,
    uint16_t *asc_standard_period,
    scd4x_callback_t callback,
    void *p_context)
{
    return submit_read(p_instance, SCD4X_GET_AUTOMATIC_SELF_CALIBRATION_STANDARD_PERIOD_CMD_ID, 1, 1,
                       response_word,
                       asc_standard_period, NULL, NULL, callback, p_context);
}

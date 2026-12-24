/*
 * SCD4x driver internals.
 */

#ifndef APP_SCD4X_INTERNAL_H_
#define APP_SCD4X_INTERNAL_H_

#include "app_timer.h"

typedef void (*scd4x_response_handler_t)(const uint16_t * words,
                                         void * const outputs[3]);

/**
 * @brief SCD4x sensor instance.
 */
typedef struct
{
    nrf_twi_sensor_t * const p_sensor_data;
    uint8_t const sensor_addr;
    app_timer_id_t const * const p_delay_timer;

    bool initialized;
    bool timer_created;
    volatile bool busy;
    bool wake_command;
    bool transaction_is_read;
    uint8_t response_words;
    uint16_t delay_ms;
    uint8_t tx_buffer[5];
    uint8_t rx_buffer[9];
    nrf_twi_mngr_transfer_t transfer;
    nrf_twi_mngr_transaction_t transaction;
    scd4x_callback_t callback;
    void * p_context;
    scd4x_response_handler_t response_handler;
    void * p_output[3];
} scd4x_instance_t;

#define SCD4X_CONCAT_INNER(_a, _b) _a##_b
#define SCD4X_CONCAT(_a, _b)       SCD4X_CONCAT_INNER(_a, _b)

/**
 * @brief Internal macro creating an SCD4x sensor instance.
 */
#define SCD4X_INTERNAL_INSTANCE_DEF(_name, _p_twi_sensor, _address)                 \
    APP_TIMER_DEF(SCD4X_CONCAT(_name, _delay_timer));                               \
    static scd4x_instance_t _name =                                                \
    {                                                                               \
        .p_sensor_data = _p_twi_sensor,                                             \
        .sensor_addr = _address,                                                    \
        .p_delay_timer = &SCD4X_CONCAT(_name, _delay_timer),                        \
    }

#endif /* APP_SCD4X_INTERNAL_H_ */

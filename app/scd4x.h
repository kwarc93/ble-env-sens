/*
 * SCD4x driver interface.
 */

#ifndef APP_SCD4X_H_
#define APP_SCD4X_H_

#include "nrf_twi_sensor.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief SCD4x I2C address.
 */
#define SCD4X_I2C_ADDRESS                0x62

/**
 * @brief Minimum TWI Manager queue length required for one SCD4x instance.
 *
 * The driver keeps at most one TWI transaction queued for each instance.
 */
#define SCD4X_MIN_QUEUE_SIZE             1

/**
 * @brief Error returned when a received SCD4x word has an invalid CRC.
 */
#define SCD4X_ERROR_CRC                  0x53434401u

/**
 * @brief SCD4x command identifiers.
 */
typedef enum
{
    SCD4X_START_PERIODIC_MEASUREMENT_CMD_ID = 0x21B1,
    SCD4X_READ_MEASUREMENT_RAW_CMD_ID = 0xEC05,
    SCD4X_STOP_PERIODIC_MEASUREMENT_CMD_ID = 0x3F86,
    SCD4X_SET_TEMPERATURE_OFFSET_RAW_CMD_ID = 0x241D,
    SCD4X_GET_TEMPERATURE_OFFSET_RAW_CMD_ID = 0x2318,
    SCD4X_SET_SENSOR_ALTITUDE_CMD_ID = 0x2427,
    SCD4X_GET_SENSOR_ALTITUDE_CMD_ID = 0x2322,
    SCD4X_SET_AMBIENT_PRESSURE_RAW_CMD_ID = 0xE000,
    SCD4X_GET_AMBIENT_PRESSURE_RAW_CMD_ID = 0xE000,
    SCD4X_PERFORM_FORCED_RECALIBRATION_CMD_ID = 0x362F,
    SCD4X_SET_AUTOMATIC_SELF_CALIBRATION_ENABLED_CMD_ID = 0x2416,
    SCD4X_GET_AUTOMATIC_SELF_CALIBRATION_ENABLED_CMD_ID = 0x2313,
    SCD4X_SET_AUTOMATIC_SELF_CALIBRATION_TARGET_CMD_ID = 0x243A,
    SCD4X_GET_AUTOMATIC_SELF_CALIBRATION_TARGET_CMD_ID = 0x233F,
    SCD4X_START_LOW_POWER_PERIODIC_MEASUREMENT_CMD_ID = 0x21AC,
    SCD4X_GET_DATA_READY_STATUS_RAW_CMD_ID = 0xE4B8,
    SCD4X_PERSIST_SETTINGS_CMD_ID = 0x3615,
    SCD4X_GET_SERIAL_NUMBER_CMD_ID = 0x3682,
    SCD4X_PERFORM_SELF_TEST_CMD_ID = 0x3639,
    SCD4X_PERFORM_FACTORY_RESET_CMD_ID = 0x3632,
    SCD4X_REINIT_CMD_ID = 0x3646,
    SCD4X_GET_SENSOR_VARIANT_RAW_CMD_ID = 0x202F,
    SCD4X_MEASURE_SINGLE_SHOT_CMD_ID = 0x219D,
    SCD4X_MEASURE_SINGLE_SHOT_RHT_ONLY_CMD_ID = 0x2196,
    SCD4X_POWER_DOWN_CMD_ID = 0x36E0,
    SCD4X_WAKE_UP_CMD_ID = 0x36F6,
    SCD4X_SET_AUTOMATIC_SELF_CALIBRATION_INITIAL_PERIOD_CMD_ID = 0x2445,
    SCD4X_GET_AUTOMATIC_SELF_CALIBRATION_INITIAL_PERIOD_CMD_ID = 0x2340,
    SCD4X_SET_AUTOMATIC_SELF_CALIBRATION_STANDARD_PERIOD_CMD_ID = 0x244E,
    SCD4X_GET_AUTOMATIC_SELF_CALIBRATION_STANDARD_PERIOD_CMD_ID = 0x234B,
} scd4x_command_id_t;

/**
 * @brief SCD4x sensor variants.
 */
typedef enum
{
    SCD4X_SENSOR_VARIANT_MASK = 0xF000,
    SCD4X_SENSOR_VARIANT_SCD40 = 0x0000,
    SCD4X_SENSOR_VARIANT_SCD41 = 0x1000,
    SCD4X_SENSOR_VARIANT_SCD42 = 0x2000,
    SCD4X_SENSOR_VARIANT_SCD43 = 0x5000,
} scd4x_sensor_variant_t;

/**
 * @brief SCD4x command completion callback.
 *
 * @param[in] result     TWI, CRC, or command completion result.
 * @param[in] p_context  User context passed to the command function.
 */
typedef void (* scd4x_callback_t)(ret_code_t result, void * p_context);

#include "scd4x_internal.h"

/**
 * @brief Macro creating an SCD4x sensor instance.
 *
 * @param[in] _name          Sensor instance name.
 * @param[in] _p_twi_sensor  Pointer to shared TWI sensor instance.
 * @param[in] _address       Sensor's 7-bit I2C address.
 */
#define SCD4X_INSTANCE_DEF(_name, _p_twi_sensor, _address) \
    SCD4X_INTERNAL_INSTANCE_DEF(_name, _p_twi_sensor, _address)

/**
 * @brief Driver usage.
 *
 * Define each sensor instance in global scope with @ref SCD4X_INSTANCE_DEF,
 * then initialize it with @ref scd4x_init after the TWI manager and TWI sensor
 * are initialized. All command functions take the instance pointer as their
 * first parameter.
 *
 * Command functions enqueue non-blocking TWI operations and report completion
 * through the supplied callback. Each instance has independent command state,
 * buffers, and delay timer; one command may be outstanding per instance.
 * Output pointers must remain valid until the callback runs.
 *
 * Commands that require sensor processing time use an application timer; they
 * do not block while waiting. A return value of @ref NRF_SUCCESS means the
 * command was scheduled. An immediate error means no callback will be called.
 * The TWI Manager queue must have at least @ref SCD4X_MIN_QUEUE_SIZE entries.
 */

/**
 * @brief Initialize the driver.
 *
 * @param[in] p_instance Sensor instance created with @ref SCD4X_INSTANCE_DEF.
 *
 * @return Error code from app_timer, queue validation, or parameter validation.
 */
ret_code_t scd4x_init(scd4x_instance_t * p_instance);

/**
 * @brief Check whether an SCD4x command is in progress.
 *
 * @param[in] p_instance Sensor instance.
 *
 * @return True while a command or its required delay is outstanding.
 */
bool scd4x_is_busy(scd4x_instance_t * p_instance);

/**
 * @brief Convert raw CO2 concentration to ppm.
 *
 * @param[in] raw_co2_concentration Raw CO2 value.
 *
 * @return CO2 concentration in ppm.
 */
uint16_t scd4x_signal_co2_concentration(uint16_t raw_co2_concentration);

/**
 * @brief Convert raw ambient pressure to pascals.
 *
 * @param[in] raw_ambient_pressure Pressure in hPa.
 *
 * @return Ambient pressure in Pa.
 */
uint32_t scd4x_signal_ambient_pressure(uint16_t raw_ambient_pressure);

/**
 * @brief Set ambient pressure during periodic measurement.
 *
 * @param[in] ambient_pressure Ambient pressure in Pa (70000-120000).
 * @param[in] callback         Completion callback.
 * @param[in] p_context        User context passed to callback.
 *
 * @return Scheduling or parameter-validation result.
 */
ret_code_t scd4x_set_ambient_pressure(scd4x_instance_t * p_instance,
                                      uint32_t ambient_pressure,
                                      scd4x_callback_t callback,
                                      void * p_context);

/**
 * @brief Read the configured ambient pressure.
 *
 * @param[out] ambient_pressure Pressure in Pa, written before callback.
 * @param[in]  callback         Completion callback.
 * @param[in]  p_context        User context passed to callback.
 *
 * @return Scheduling result.
 */
ret_code_t scd4x_get_ambient_pressure(scd4x_instance_t * p_instance,
                                      uint32_t * ambient_pressure,
                                      scd4x_callback_t callback,
                                      void * p_context);

/**
 * @brief Check whether a periodic or single-shot measurement is ready.
 *
 * @param[out] data_ready True if measurement data is ready, written before callback.
 * @param[in]  callback   Completion callback.
 * @param[in]  p_context  User context passed to callback.
 *
 * @return Scheduling result.
 */
ret_code_t scd4x_get_data_ready_status(scd4x_instance_t * p_instance,
                                      bool * data_ready,
                                      scd4x_callback_t callback,
                                      void * p_context);

/**
 * @brief Read the sensor variant.
 *
 * @param[out] sensor_variant Sensor variant, written before callback.
 * @param[in]  callback       Completion callback.
 * @param[in]  p_context      User context passed to callback.
 *
 * @note Available only while the sensor is idle.
 *
 * @return Scheduling result.
 */
ret_code_t scd4x_get_sensor_variant(scd4x_instance_t * p_instance,
                                   scd4x_sensor_variant_t * sensor_variant,
                                   scd4x_callback_t callback,
                                   void * p_context);

/**
 * @brief Start default periodic measurement (5-second interval).
 *
 * @param[in] callback  Completion callback.
 * @param[in] p_context User context passed to callback.
 *
 * @note Available only while the sensor is idle.
 *
 * @return Scheduling result.
 */
ret_code_t scd4x_start_periodic_measurement(scd4x_instance_t * p_instance,
                                            scd4x_callback_t callback,
                                            void * p_context);

/**
 * @brief Read raw CO2, temperature, and humidity measurements.
 *
 * @param[out] co2_concentration CO2 concentration in ppm.
 * @param[out] temperature       Raw temperature word.
 * @param[out] relative_humidity Raw relative-humidity word.
 * @param[in]  callback          Completion callback.
 * @param[in]  p_context         User context passed to callback.
 *
 * @return Scheduling result.
 */
ret_code_t scd4x_read_measurement_raw(scd4x_instance_t * p_instance,
                                      uint16_t * co2_concentration,
                                      uint16_t * temperature,
                                      uint16_t * relative_humidity,
                                      scd4x_callback_t callback,
                                      void * p_context);

/**
 * @brief Read CO2, temperature, and humidity in physical units.
 *
 * @param[out] co2                   CO2 concentration in ppm.
 * @param[out] temperature_m_deg_c   Temperature in milli-degrees Celsius.
 * @param[out] humidity_m_percent_rh Relative humidity in milli-percent RH.
 * @param[in]  callback              Completion callback.
 * @param[in]  p_context             User context passed to callback.
 *
 * @return Scheduling result.
 */
ret_code_t scd4x_read_measurement(scd4x_instance_t * p_instance,
                                  uint16_t * co2,
                                  int32_t * temperature_m_deg_c,
                                  int32_t * humidity_m_percent_rh,
                                  scd4x_callback_t callback,
                                  void * p_context);

/**
 * @brief Stop periodic measurement.
 *
 * Completion is reported after the sensor's required 500 ms stop delay.
 *
 * @param[in] callback  Completion callback.
 * @param[in] p_context User context passed to callback.
 *
 * @return Scheduling result.
 */
ret_code_t scd4x_stop_periodic_measurement(scd4x_instance_t * p_instance,
                                           scd4x_callback_t callback,
                                           void * p_context);

/**
 * @brief Set raw temperature compensation offset.
 *
 * @param[in] offset_temperature Raw offset value.
 * @param[in] callback            Completion callback.
 * @param[in] p_context           User context passed to callback.
 *
 * @note Available only while the sensor is idle.
 *
 * @return Scheduling result.
 */
ret_code_t scd4x_set_temperature_offset_raw(scd4x_instance_t * p_instance,
                                            uint16_t offset_temperature,
                                            scd4x_callback_t callback,
                                            void * p_context);

/**
 * @brief Read raw temperature compensation offset.
 *
 * @param[out] offset_temperature Raw offset value.
 * @param[in]  callback           Completion callback.
 * @param[in]  p_context          User context passed to callback.
 *
 * @note Available only while the sensor is idle.
 *
 * @return Scheduling result.
 */
ret_code_t scd4x_get_temperature_offset_raw(scd4x_instance_t * p_instance,
                                            uint16_t * offset_temperature,
                                            scd4x_callback_t callback,
                                            void * p_context);

/**
 * @brief Set sensor altitude.
 *
 * @param[in] sensor_altitude Altitude in meters (0-3000).
 * @param[in] callback        Completion callback.
 * @param[in] p_context       User context passed to callback.
 *
 * @note Available only while the sensor is idle.
 *
 * @return Scheduling result.
 */
ret_code_t scd4x_set_sensor_altitude(scd4x_instance_t * p_instance,
                                     uint16_t sensor_altitude,
                                     scd4x_callback_t callback,
                                     void * p_context);

/**
 * @brief Read configured sensor altitude.
 *
 * @param[out] sensor_altitude Altitude in meters.
 * @param[in]  callback        Completion callback.
 * @param[in]  p_context       User context passed to callback.
 *
 * @note Available only while the sensor is idle.
 *
 * @return Scheduling result.
 */
ret_code_t scd4x_get_sensor_altitude(scd4x_instance_t * p_instance,
                                     uint16_t * sensor_altitude,
                                     scd4x_callback_t callback,
                                     void * p_context);

/**
 * @brief Set ambient pressure as a raw hPa value.
 *
 * @param[in] ambient_pressure Pressure in hPa.
 * @param[in] callback         Completion callback.
 * @param[in] p_context        User context passed to callback.
 *
 * @return Scheduling result.
 */
ret_code_t scd4x_set_ambient_pressure_raw(scd4x_instance_t * p_instance,
                                          uint16_t ambient_pressure,
                                          scd4x_callback_t callback,
                                          void * p_context);

/**
 * @brief Read ambient pressure as a raw hPa value.
 *
 * @param[out] ambient_pressure Pressure in hPa.
 * @param[in]  callback         Completion callback.
 * @param[in]  p_context        User context passed to callback.
 *
 * @return Scheduling result.
 */
ret_code_t scd4x_get_ambient_pressure_raw(scd4x_instance_t * p_instance,
                                          uint16_t * ambient_pressure,
                                          scd4x_callback_t callback,
                                          void * p_context);

/**
 * @brief Perform forced recalibration.
 *
 * @param[in]  target_co2_concentration Target CO2 concentration in ppm.
 * @param[out] frc_correction            Correction value, written before callback.
 * @param[in]  callback                  Completion callback.
 * @param[in]  p_context                 User context passed to callback.
 *
 * @note Available only while the sensor is idle.
 *
 * @return Scheduling result.
 */
ret_code_t scd4x_perform_forced_recalibration(scd4x_instance_t * p_instance,
                                              uint16_t target_co2_concentration,
                                              uint16_t * frc_correction,
                                              scd4x_callback_t callback,
                                              void * p_context);

/**
 * @brief Enable or disable automatic self-calibration.
 *
 * @param[in] asc_enabled 1 to enable, 0 to disable.
 * @param[in] callback    Completion callback.
 * @param[in] p_context   User context passed to callback.
 *
 * @note Available only while the sensor is idle.
 *
 * @return Scheduling or parameter-validation result.
 */
ret_code_t scd4x_set_automatic_self_calibration_enabled(
    scd4x_instance_t * p_instance,
    uint16_t asc_enabled,
    scd4x_callback_t callback,
    void * p_context);

/**
 * @brief Read automatic self-calibration state.
 *
 * @param[out] asc_enabled 1 if enabled, otherwise 0.
 * @param[in]  callback    Completion callback.
 * @param[in]  p_context   User context passed to callback.
 *
 * @note Available only while the sensor is idle.
 *
 * @return Scheduling result.
 */
ret_code_t scd4x_get_automatic_self_calibration_enabled(
    scd4x_instance_t * p_instance,
    uint16_t * asc_enabled,
    scd4x_callback_t callback,
    void * p_context);

/**
 * @brief Set the automatic self-calibration target concentration.
 *
 * @param[in] asc_target Target concentration in ppm.
 * @param[in] callback   Completion callback.
 * @param[in] p_context  User context passed to callback.
 *
 * @note Available only while the sensor is idle.
 *
 * @return Scheduling result.
 */
ret_code_t scd4x_set_automatic_self_calibration_target(
    scd4x_instance_t * p_instance,
    uint16_t asc_target,
    scd4x_callback_t callback,
    void * p_context);

/**
 * @brief Read the automatic self-calibration target concentration.
 *
 * @param[out] asc_target Target concentration in ppm.
 * @param[in]  callback   Completion callback.
 * @param[in]  p_context  User context passed to callback.
 *
 * @note Available only while the sensor is idle.
 *
 * @return Scheduling result.
 */
ret_code_t scd4x_get_automatic_self_calibration_target(
    scd4x_instance_t * p_instance,
    uint16_t * asc_target,
    scd4x_callback_t callback,
    void * p_context);

/**
 * @brief Start low-power periodic measurement (30-second interval).
 *
 * @param[in] callback  Completion callback.
 * @param[in] p_context User context passed to callback.
 *
 * @return Scheduling result.
 */
ret_code_t scd4x_start_low_power_periodic_measurement(
    scd4x_instance_t * p_instance,
    scd4x_callback_t callback,
    void * p_context);

/**
 * @brief Read raw data-ready status.
 *
 * @param[out] data_ready_status Raw status word.
 * @param[in]  callback          Completion callback.
 * @param[in]  p_context         User context passed to callback.
 *
 * @return Scheduling result.
 */
ret_code_t scd4x_get_data_ready_status_raw(scd4x_instance_t * p_instance,
                                           uint16_t * data_ready_status,
                                           scd4x_callback_t callback,
                                           void * p_context);

/**
 * @brief Persist volatile configuration in sensor EEPROM.
 *
 * Completion is reported after the sensor's required 800 ms delay.
 *
 * @param[in] callback  Completion callback.
 * @param[in] p_context User context passed to callback.
 *
 * @note Available only while the sensor is idle.
 *
 * @return Scheduling result.
 */
ret_code_t scd4x_persist_settings(scd4x_instance_t * p_instance,
                                  scd4x_callback_t callback,
                                  void * p_context);

/**
 * @brief Read the sensor's 48-bit serial number.
 *
 * @param[out] serial_number     Output array of three 16-bit words.
 * @param[in]  serial_number_size Number of words in the output array; must be >= 3.
 * @param[in]  callback          Completion callback.
 * @param[in]  p_context         User context passed to callback.
 *
 * @note Available only while the sensor is idle.
 *
 * @return Scheduling or parameter-validation result.
 */
ret_code_t scd4x_get_serial_number(scd4x_instance_t * p_instance,
                                   uint16_t * serial_number,
                                   uint16_t serial_number_size,
                                   scd4x_callback_t callback,
                                   void * p_context);

/**
 * @brief Run the sensor self-test.
 *
 * Completion is reported after the sensor's required 10-second delay.
 *
 * @param[out] sensor_status Zero indicates no detected malfunction.
 * @param[in]  callback      Completion callback.
 * @param[in]  p_context     User context passed to callback.
 *
 * @note Available only while the sensor is idle.
 *
 * @return Scheduling result.
 */
ret_code_t scd4x_perform_self_test(scd4x_instance_t * p_instance,
                                   uint16_t * sensor_status,
                                   scd4x_callback_t callback,
                                   void * p_context);

/**
 * @brief Perform a factory reset.
 *
 * Completion is reported after the sensor's required 1200 ms delay.
 *
 * @param[in] callback  Completion callback.
 * @param[in] p_context User context passed to callback.
 *
 * @note Available only while the sensor is idle.
 *
 * @return Scheduling result.
 */
ret_code_t scd4x_perform_factory_reset(scd4x_instance_t * p_instance,
                                       scd4x_callback_t callback,
                                       void * p_context);

/**
 * @brief Reload settings from sensor EEPROM.
 *
 * Completion is reported after the sensor's required 30 ms delay.
 *
 * @param[in] callback  Completion callback.
 * @param[in] p_context User context passed to callback.
 *
 * @note Available only while the sensor is idle.
 *
 * @return Scheduling result.
 */
ret_code_t scd4x_reinit(scd4x_instance_t * p_instance,
                        scd4x_callback_t callback,
                        void * p_context);

/**
 * @brief Read the raw sensor variant word.
 *
 * @param[out] sensor_variant Raw variant word.
 * @param[in]  callback       Completion callback.
 * @param[in]  p_context      User context passed to callback.
 *
 * @note Available only while the sensor is idle.
 *
 * @return Scheduling result.
 */
ret_code_t scd4x_get_sensor_variant_raw(scd4x_instance_t * p_instance,
                                        uint16_t * sensor_variant,
                                        scd4x_callback_t callback,
                                        void * p_context);

/**
 * @brief Trigger an SCD41 single-shot CO2, temperature, and humidity measurement.
 *
 * Completion is reported after the sensor's required 5-second measurement
 * interval. This command is supported by SCD41 only.
 *
 * @param[in] callback  Completion callback.
 * @param[in] p_context User context passed to callback.
 *
 * @return Scheduling result.
 */
ret_code_t scd4x_measure_single_shot(scd4x_instance_t * p_instance,
                                     scd4x_callback_t callback,
                                     void * p_context);

/**
 * @brief Trigger an SCD41 single-shot temperature and humidity measurement.
 *
 * Completion is reported after the sensor's required 50 ms interval.
 * This command is supported by SCD41 only.
 *
 * @param[in] callback  Completion callback.
 * @param[in] p_context User context passed to callback.
 *
 * @return Scheduling result.
 */
ret_code_t scd4x_measure_single_shot_rht_only(scd4x_instance_t * p_instance,
                                              scd4x_callback_t callback,
                                              void * p_context);

/**
 * @brief Put an idle SCD41 into sleep mode.
 *
 * @param[in] callback  Completion callback.
 * @param[in] p_context User context passed to callback.
 *
 * @return Scheduling result.
 */
ret_code_t scd4x_power_down(scd4x_instance_t * p_instance,
                            scd4x_callback_t callback,
                            void * p_context);

/**
 * @brief Wake an SCD41 from sleep mode.
 *
 * The sensor does not acknowledge the wake command. Completion is reported
 * after the required 30 ms delay; callers can verify wake-up by reading the
 * serial number.
 *
 * @param[in] callback  Completion callback.
 * @param[in] p_context User context passed to callback.
 *
 * @return Scheduling result.
 */
ret_code_t scd4x_wake_up(scd4x_instance_t * p_instance,
                         scd4x_callback_t callback,
                         void * p_context);

/**
 * @brief Set the initial automatic self-calibration period.
 *
 * @param[in] asc_initial_period Period in hours.
 * @param[in] callback           Completion callback.
 * @param[in] p_context          User context passed to callback.
 *
 * @note Available only on SCD41 while idle.
 *
 * @return Scheduling result.
 */
ret_code_t scd4x_set_automatic_self_calibration_initial_period(
    scd4x_instance_t * p_instance,
    uint16_t asc_initial_period,
    scd4x_callback_t callback,
    void * p_context);

/**
 * @brief Read the initial automatic self-calibration period.
 *
 * @param[out] asc_initial_period Period in hours.
 * @param[in]  callback           Completion callback.
 * @param[in]  p_context          User context passed to callback.
 *
 * @note Available only on SCD41 while idle.
 *
 * @return Scheduling result.
 */
ret_code_t scd4x_get_automatic_self_calibration_initial_period(
    scd4x_instance_t * p_instance,
    uint16_t * asc_initial_period,
    scd4x_callback_t callback,
    void * p_context);

/**
 * @brief Set the standard automatic self-calibration period.
 *
 * @param[in] asc_standard_period Period in hours.
 * @param[in] callback            Completion callback.
 * @param[in] p_context           User context passed to callback.
 *
 * @note Available only on SCD41 while idle.
 *
 * @return Scheduling result.
 */
ret_code_t scd4x_set_automatic_self_calibration_standard_period(
    scd4x_instance_t * p_instance,
    uint16_t asc_standard_period,
    scd4x_callback_t callback,
    void * p_context);

/**
 * @brief Read the standard automatic self-calibration period.
 *
 * @param[out] asc_standard_period Period in hours.
 * @param[in]  callback            Completion callback.
 * @param[in]  p_context           User context passed to callback.
 *
 * @note Available only on SCD41 while idle.
 *
 * @return Scheduling result.
 */
ret_code_t scd4x_get_automatic_self_calibration_standard_period(
    scd4x_instance_t * p_instance,
    uint16_t * asc_standard_period,
    scd4x_callback_t callback,
    void * p_context);

#ifdef __cplusplus
}
#endif

#endif /* APP_SCD4X_H_ */

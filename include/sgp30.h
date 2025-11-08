#pragma once

#include "driver/i2c_master.h"
#include "esp_check.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct sgp30_handle_t sgp30_handle_t;

esp_err_t sgp30_new(sgp30_handle_t **hdl, i2c_master_bus_handle_t i2c_hdl);

void sgp30_free(sgp30_handle_t *hdl);

/**
 * @brief Activate measurement mode.
 *
 * An sgp30_iaq_init command has to be sent after each powered up or soft
 * reset, then an "sgp30_measure_iaq" has to be sent at regular intervals.
 *
 * @param hdl SGP30 handle
 *
 * @return
 *      - ESP_OK On success
 */
esp_err_t sgp30_iaq_init(sgp30_handle_t *hdl);

/**
 * @brief Measure air quality.
 *
 * An air quality measurment must be read regularly at 1s intervals or the
 * the readings will be incorrect. *For the first 15s after the
 * “sgp30_iaq_init” command the sensor is in an initialization phase during
 * which a “sgp30_measure_iaq” command returns fixed values of 400 ppm CO2eq
 * and 0 ppb TVOC.
 *
 * @param hdl SGP30 handle
 * @param co2 Carbon Dioxide measuremnt output parameter
 * @param tvoc Total Volatile Organic Compounds measurement output parameter
 *
 * @return
 *      - ESP_OK On success
 */
esp_err_t sgp30_measure_iaq(sgp30_handle_t *hdl, uint16_t *co2, uint16_t *tvoc);

/**
 * @brief Get serial ID.
 *
 * Read out the sensor serial ID.
 *
 * @param hdl SGP30 handle
 * @param id Sensor seria ID output parameter
 *
 * @return
 *      - ESP_OK On success
 */
esp_err_t sgp30_get_serial_id(sgp30_handle_t *hdl, uint64_t *id);

/**
 * @brief Get feature set.
 *
 * Read out the sensor product type and version
 *
 * @param hdl SGP30 handle
 * @param product_type Sensor type output parameter
 * @param product_version Sensor version output parameter
 *
 * @return
 *      - ESP_OK On success
 */
esp_err_t sgp30_get_feature_set(sgp30_handle_t *hdl, uint8_t *product_type,
                                uint8_t *product_version);

/**
 * @brief Perform a measurement test.
 *
 * The command “sgp30_measure_test” which is included for integration and
 * production line testing runs an on-chip self-test.
 *
 * @param hdl SGP30 handle
 *
 * @return
 *      - ESP_OK On success
 */
esp_err_t sgp30_measure_test(sgp30_handle_t *hdl);

/**
 * @brief Soft reset.
 *
 * Note: All devices on the same I2C bus that support the General Call mode
 * will perform a reset.
 *
 * @param hdl SGP30 handle
 *
 * @return
 *      - ESP_OK On success
 */
esp_err_t sgp30_reset(sgp30_handle_t *hdl);

#ifdef __cplusplus
}
#endif

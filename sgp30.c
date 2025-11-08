#include "driver/i2c_master.h"
#include "driver/i2c_types.h"
#include "esp_check.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"

#include <freertos/FreeRTOS.h>

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "sgp30.h"

#define LOG_ON_ERROR(func_call, tag, level, msg, ...)                          \
  do {                                                                         \
    esp_err_t _err = (func_call);                                              \
    if (_err != ESP_OK) {                                                      \
      ESP_LOG_LEVEL(level, tag, "%s failed: %s", msg, esp_err_to_name(_err));  \
    }                                                                          \
  } while (0)

#define SGP30_SLAVE_ADDR (0x58)
#define SGP30_FREQ (100000)

#define SGP30_REG_BE(a) ((uint16_t)(((uint16_t)(a) << 8 | (uint16_t)(a) >> 8)))

#define SGP30_GET_SERIAL_ID SGP30_REG_BE(0x3682U)
#define SGP30_GET_SERIAL_ID_DELAY (220)

#define SGP30_IAQ_INIT SGP30_REG_BE(0x2003U)
#define SGP30_IAQ_INIT_DELAY (10)

#define SGP30_MEASURE_IAQ SGP30_REG_BE(0x2008U)
#define SGP30_MEASURE_IAQ_DELAY (20)

#define SGP30_GET_IAQ_BASELINE SGP30_REG_BE(0x2015U)
#define SGP30_GET_IAQ_BASELINE_DELAY (10)

#define SGP30_SET_IAQ_BASELINE SGP30_REG_BE(0x201eU)
#define SGP30_SET_IAQ_BASELINE_DELAY (10)

#define SGP30_SET_ABSOLUTE_HUMIDITY SGP30_REG_BE(0x2061U)
#define SGP30_SET_ABSOLUTE_HUMIDITY_DELAY (10)

#define SGP30_MEASURE_TEST SGP30_REG_BE(0x2032U)
#define SGP30_MEASURE_TEST_DELAY (500)

#define SGP30_GET_FEATURE_SET SGP30_REG_BE(0x202fU)
#define SGP30_GET_FEATURE_SET_DELAY (10)

#define SGP30_MEASURE_RAW SGP30_REG_BE(0x2050U)
#define SGP30_MEASURE_RAW_DELAY (25)

#define SGP30_GET_TVOC_INCEPTIVE_BASELINE SGP30_REG_BE(0x20b3U)
#define SGP30_GET_TVOC_INCEPTIVE_BASELINE_DELAY (10)

#define SGP30_SET_TVOC_BASELINE SGP30_REG_BE(0x2077U)
#define SGP30_SET_TVOC_BASELINE_DELAY (10)

#define SGP30_RESET SGP30_REG_BE(0x0006U)

#define SGP30_NELEMS(a) (sizeof(a) / sizeof(a[0]))

static const char *TAG = "sgp30";

struct sgp30_handle_t {
  i2c_master_dev_handle_t dev_handle;
};

esp_err_t sgp30_new(sgp30_handle_t **hdl, i2c_master_bus_handle_t i2c_hdl) {
  esp_err_t ret = ESP_OK;

  ESP_GOTO_ON_FALSE(
      (*hdl = heap_caps_malloc(sizeof(**hdl), MALLOC_CAP_DEFAULT)) != NULL,
      ESP_ERR_NO_MEM, cleanup, TAG, "Failed to allocate memory");

  memset(*hdl, 0, sizeof(**hdl));

  i2c_device_config_t dev_cfg = {
      .dev_addr_length = I2C_ADDR_BIT_LEN_7,
      .device_address = SGP30_SLAVE_ADDR,
      .scl_speed_hz = 100000, // 100kHz safe default
  };

  ESP_GOTO_ON_ERROR(
      i2c_master_bus_add_device(i2c_hdl, &dev_cfg, &((*hdl)->dev_handle)),
      cleanup, TAG, "Failed to add device to master bus");

  return ESP_OK;

cleanup:
  sgp30_free(*hdl);
  return ret;
}

void sgp30_free(sgp30_handle_t *hdl) {

  if (hdl == NULL) {
    return;
  }

  if (hdl->dev_handle != NULL) {
    LOG_ON_ERROR(i2c_master_bus_rm_device(hdl->dev_handle), TAG, ESP_LOG_ERROR,
                 "Failed to remove device");
    hdl->dev_handle = NULL;
  }

  heap_caps_free(hdl);
}

static uint8_t sgp30_crc8(const uint8_t *data, int len) {
  uint8_t crc = 0xFF;
  for (int i = 0; i < len; i++) {
    crc ^= data[i];
    for (int j = 0; j < 8; j++) {
      if (crc & 0x80)
        crc = (crc << 1) ^ 0x31;
      else
        crc <<= 1;
    }
  }
  return crc;
}

static esp_err_t sgp30_transmit(sgp30_handle_t *hdl, uint16_t reg,
                                uint16_t *write_data, size_t write_syms,
                                int delay, int timeout) {

  static const size_t symsz = sizeof(uint16_t);
  size_t write_size_total = sizeof(reg) + (symsz + 1) * write_syms;

  uint8_t wbuf[write_size_total];
  memcpy(wbuf, &reg, sizeof(reg));

  uint8_t *pwbuf = &wbuf[symsz];
  for (int i = 0; i < write_syms; i++) {
    memcpy(pwbuf, write_data + i * symsz, symsz);
    pwbuf += symsz;
    *pwbuf = sgp30_crc8((uint8_t *)write_data + i * symsz, symsz);
    pwbuf += 1;
  }

  ESP_RETURN_ON_ERROR(
      i2c_master_transmit(hdl->dev_handle, wbuf, write_size_total, timeout),
      TAG, "Failed to transmit data");

  vTaskDelay(pdMS_TO_TICKS(delay));

  return ESP_OK;
}

static esp_err_t sgp30_transmit_receive(sgp30_handle_t *hdl, uint16_t reg,
                                        uint16_t *write_data, size_t write_syms,
                                        uint16_t *read_data, size_t read_syms,
                                        int delay, int timeout) {
  static const size_t symsz = sizeof(uint16_t);

  esp_err_t err =
      sgp30_transmit(hdl, reg, write_data, write_syms, delay, timeout);
  if (err != ESP_OK) {
    return err;
  }

  size_t read_size_total = (symsz + 1) * read_syms;
  uint8_t rbuf[read_size_total];
  ESP_RETURN_ON_ERROR(
      i2c_master_receive(hdl->dev_handle, rbuf, SGP30_NELEMS(rbuf), timeout),
      TAG, "Failed to receive data");

  uint8_t *prbuf = rbuf;
  for (int i = 0; i < read_syms; i++) {
    memcpy(read_data + i, prbuf, symsz);

    uint8_t want_crc = sgp30_crc8(prbuf, symsz);
    prbuf += symsz;
    uint8_t have_crc = *prbuf;
    prbuf += 1;

    ESP_RETURN_ON_FALSE(have_crc == want_crc, ESP_FAIL, TAG, "Checksum error");
  }

  return ESP_OK;
}

esp_err_t sgp30_iaq_init(sgp30_handle_t *hdl) {
  uint16_t reg = SGP30_IAQ_INIT;

  ESP_RETURN_ON_ERROR(
      sgp30_transmit(hdl, reg, NULL, 0, SGP30_IAQ_INIT_DELAY, -1), TAG,
      "Failed to initialize measurement");

  return ESP_OK;
}

esp_err_t sgp30_measure_iaq(sgp30_handle_t *hdl, uint16_t *co2,
                            uint16_t *tvoc) {
  uint16_t reg = SGP30_MEASURE_IAQ;

  uint16_t val[2];

  ESP_RETURN_ON_ERROR(sgp30_transmit_receive(hdl, reg, NULL, 0, val, 2,
                                             SGP30_MEASURE_IAQ_DELAY, -1),
                      TAG, "Failed to get measurement");

  *co2 = val[0] << 8 | val[0] >> 8;
  *tvoc = val[1] << 8 | val[1] >> 8;

  return ESP_OK;
}

esp_err_t sgp30_get_feature_set(sgp30_handle_t *hdl, uint8_t *product_type,
                                uint8_t *feature_set) {
  uint16_t reg = SGP30_GET_FEATURE_SET;

  uint16_t val;

  ESP_RETURN_ON_ERROR(sgp30_transmit_receive(hdl, reg, NULL, 0, &val, 1,
                                             SGP30_GET_FEATURE_SET_DELAY, -1),
                      TAG, "Failed to get feature set");

  *product_type = (uint8_t)(val & 0xff);
  *feature_set = (uint8_t)(val >> 8);

  return ESP_OK;
}

esp_err_t sgp30_get_serial_id(sgp30_handle_t *hdl, uint64_t *id) {
  uint16_t reg = SGP30_GET_SERIAL_ID;

  uint16_t val[3];

  ESP_RETURN_ON_ERROR(sgp30_transmit_receive(hdl, reg, NULL, 0, val, 3, 1, -1),
                      TAG, "Failed to get serial id");

  *id = (uint64_t)val[2] | (uint64_t)val[1] << 16 | (uint64_t)val[0] << 32;

  return ESP_OK;
}

esp_err_t sgp30_measure_test(sgp30_handle_t *hdl) {
  uint16_t reg = SGP30_MEASURE_TEST;
  uint16_t val;

  ESP_RETURN_ON_ERROR(sgp30_transmit_receive(hdl, reg, NULL, 0, &val, 1,
                                             SGP30_MEASURE_TEST_DELAY, -1),
                      TAG, "Failed to perform measurement test");

  ESP_RETURN_ON_FALSE(val == 0x00d4u, ESP_FAIL, TAG, "Measurement test failed");

  return ESP_OK;
}

esp_err_t sgp30_reset(sgp30_handle_t *hdl) {
  uint16_t reg = SGP30_RESET;

  ESP_RETURN_ON_ERROR(sgp30_transmit(hdl, reg, NULL, 0, 10, -1), TAG,
                      "Failed to reset device");

  return ESP_OK;
}

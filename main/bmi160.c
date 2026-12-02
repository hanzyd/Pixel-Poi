#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "esp_timer.h"
#include "esp_log.h"

static const char *TAG = "BMI160";

/* I2C pins on the XIAO ESP32-C3 for the BMI160 */
#define BMI160_SDA_PIN GPIO_NUM_6
#define BMI160_SCL_PIN GPIO_NUM_7
#define BMI160_I2C_ADDR 0x68

/* BMI160 registers */
#define BMI160_REG_CMD 0x7E
#define BMI160_REG_GYR_CONF 0x42
#define BMI160_REG_GYR_RNG 0x43
#define BMI160_REG_GYR_DATA 0x0C /* X_L, X_H, Y_L, Y_H, Z_L, Z_H */

/* FreeRTOS ticks are 10 ms here: a 10 ms timeout is 1 tick and expires at the
 * next tick boundary, which aborts transfers that straddle it. */
#define BMI160_I2C_TIMEOUT_MS 50

static i2c_master_dev_handle_t s_bmi_dev = NULL;

/* Helper function for writing to a BMI160 register */
static esp_err_t bmi160_write_reg(uint8_t reg, uint8_t val)
{
	uint8_t buf[2] = { reg, val };
	esp_err_t ret = i2c_master_transmit(s_bmi_dev, buf, sizeof(buf), BMI160_I2C_TIMEOUT_MS);
	if (ret != ESP_OK)
		ESP_LOGE(TAG, "Write reg 0x%02X failed: %s", reg, esp_err_to_name(ret));
	return ret;
}

/* Initialize the BMI160 in normal mode, ±2000 dps, 800 Hz ODR */
esp_err_t bmi160_init(void)
{
	i2c_master_bus_config_t bus_cfg = {
		.clk_source = I2C_CLK_SRC_DEFAULT,
		.i2c_port = I2C_NUM_0,
		.scl_io_num = BMI160_SCL_PIN,
		.sda_io_num = BMI160_SDA_PIN,
		.glitch_ignore_cnt = 7,
		.flags.enable_internal_pullup = true,
	};
	i2c_master_bus_handle_t bus_handle;
	esp_err_t ret = i2c_new_master_bus(&bus_cfg, &bus_handle);
	if (ret != ESP_OK) {
		ESP_LOGE(TAG, "Bus init failed: %s", esp_err_to_name(ret));
		return ret;
	}

	i2c_device_config_t dev_cfg = {
		.dev_addr_length = I2C_ADDR_BIT_LEN_7,
		.device_address = BMI160_I2C_ADDR,
		.scl_speed_hz = 400000, /* 400 kHz Fast I2C */
	};
	ret = i2c_master_bus_add_device(bus_handle, &dev_cfg, &s_bmi_dev);
	if (ret != ESP_OK) {
		ESP_LOGE(TAG, "Add device failed: %s", esp_err_to_name(ret));
		return ret;
	}

	/* Start the gyroscope in Normal Mode (command 0x15) */
	ret = bmi160_write_reg(BMI160_REG_CMD, 0x15);
	if (ret != ESP_OK)
		return ret;
	vTaskDelay(pdMS_TO_TICKS(100)); /* Gyroscope start-up time (~80 ms) */

	/* ODR = 800 Hz (0x0B), normal filter (0x20) -> 0x2B */
	ret = bmi160_write_reg(BMI160_REG_GYR_CONF, 0x2B);
	if (ret != ESP_OK)
		return ret;

	/* Range ±2000 deg/s (0x00) - required for fast poi spinning!
	 * At ±2000 dps the sensitivity is 16.4 LSB / (deg/s) */
	ret = bmi160_write_reg(BMI160_REG_GYR_RNG, 0x00);
	return ret;
}

/* Read the angular velocity around the Z axis in degrees/second (deg/s) */
float bmi160_read_gyro_z_dps(void)
{
	uint8_t reg = BMI160_REG_GYR_DATA;
	uint8_t raw[6] = { 0 };

	esp_err_t ret = i2c_master_transmit_receive(s_bmi_dev, &reg, 1, raw, sizeof(raw), BMI160_I2C_TIMEOUT_MS);
	if (ret != ESP_OK) {
		ESP_LOGE(TAG, "Read failed: %s", esp_err_to_name(ret));
		return 0.0f;
	}

	/* If the board is mounted transversely in the tube, check which axis (X, Y or Z)
	 * measures the rotation: raw[0..1] = X, raw[2..3] = Y, raw[4..5] = Z */
	int16_t gz_raw = (int16_t)((raw[5] << 8) | raw[4]);

	/* Divide by 16.4 for the ±2000 dps range */
	return (float)gz_raw / 16.4f;
}

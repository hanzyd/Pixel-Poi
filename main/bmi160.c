#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "esp_timer.h"
#include "esp_log.h"

static const char *TAG = "BMI160";

// I2C пинове на XIAO ESP32-C3 за BMI160
#define BMI160_SDA_PIN GPIO_NUM_6
#define BMI160_SCL_PIN GPIO_NUM_7
#define BMI160_I2C_ADDR 0x68

// BMI160 Регистри
#define BMI160_REG_CMD 0x7E
#define BMI160_REG_GYR_CONF 0x42
#define BMI160_REG_GYR_RNG 0x43
#define BMI160_REG_GYR_DATA 0x0C // X_L, X_H, Y_L, Y_H, Z_L, Z_H



static i2c_master_dev_handle_t s_bmi_dev = NULL;

// Помощна функция за запис в регистър на BMI160
static esp_err_t bmi160_write_reg(uint8_t reg, uint8_t val)
{
	uint8_t buf[2] = { reg, val };
	return i2c_master_transmit(s_bmi_dev, buf, sizeof(buf), 50);
}

// Инициализация на BMI160 в нормален режим, ±2000 dps, 800 Hz ODR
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
	ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus_handle));

	i2c_device_config_t dev_cfg = {
		.dev_addr_length = I2C_ADDR_BIT_LEN_7,
		.device_address = BMI160_I2C_ADDR,
		.scl_speed_hz = 400000, // 400 kHz Fast I2C
	};
	ESP_ERROR_CHECK(
		i2c_master_bus_add_device(bus_handle, &dev_cfg, &s_bmi_dev));

	// Пускане на жироскопа в Normal Mode (команда 0x15)
	ESP_ERROR_CHECK(bmi160_write_reg(BMI160_REG_CMD, 0x15));
	vTaskDelay(pdMS_TO_TICKS(100)); // Време за стартиране на жироскопа (~80 ms)

	// ODR = 800 Hz (0x0B), нормален филтър (0x20) -> 0x2B
	ESP_ERROR_CHECK(bmi160_write_reg(BMI160_REG_GYR_CONF, 0x2B));

	// Обхват ±2000 deg/s (0x00) - задължително за бързо въртене на пой!
	// При ±2000 dps чувствителността е 16.4 LSB / (deg/s)
	ESP_ERROR_CHECK(bmi160_write_reg(BMI160_REG_GYR_RNG, 0x00));

	return ESP_OK;
}

// Четене на ъгловата скорост по оста Z в градуси/секунда (deg/s)
float bmi160_read_gyro_z_dps(void)
{
	uint8_t reg = BMI160_REG_GYR_DATA;
	uint8_t raw[6] = { 0 };

	if (i2c_master_transmit_receive(s_bmi_dev, &reg, 1, raw, sizeof(raw), 10) !=
		ESP_OK) {
		return 0.0f;
	}

	// Ако платката е монтирана напречно в тръбата, проверете коя ос (X, Y или Z)
	// отчита въртенето: raw[0..1] = X, raw[2..3] = Y, raw[4..5] = Z
	int16_t gz_raw = (int16_t)((raw[5] << 8) | raw[4]);

	// Делим на 16.4 за обхват ±2000 dps
	return (float)gz_raw / 16.4f;
}


#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <math.h>
#include <esp_log.h>
#include <esp_timer.h>

#include "apa102.h"
#include "bmi160.h"
#include "vbat.h"

#define VBAT_PERIOD_MS 30000

static const char *TAG = "SYNC";
static const char *VBAT_TAG = "VBAT";

static void vbat_task(void *arg)
{
	while (1) {
		int mv;
		esp_err_t ret = vbat_read_mv(&mv);
		if (ret == ESP_OK)
			ESP_LOGI(VBAT_TAG, "Battery: %d mV", mv);

		vTaskDelay(pdMS_TO_TICKS(VBAT_PERIOD_MS));
	}
}

/* Example generation of a column from a test image (checkerboard) */
static void render_test_pattern(uint16_t col_idx, apa102_rgb_t col[POI_LEDS_PER_STRIP])
{
	bool even_sector = ((col_idx / 10) % 2) == 0;
	for (uint8_t px = 0; px < POI_LEDS_PER_STRIP; px++) {
		bool even_band = ((px / 8) % 2) == 0;
		if (even_sector ^ even_band)
			col[px] = (apa102_rgb_t){ 0, 180, 255 }; /* Cyan */
		else
			col[px] = (apa102_rgb_t){ 255, 30, 0 }; /* Orange */
	}
}

void app_main(void)
{
	esp_err_t ret = apa102_init();
	if (ret != ESP_OK)
		return;

	ret = bmi160_init();
	if (ret != ESP_OK)
		return;

	/* Battery monitoring is non-critical: keep running the POV loop without it */
	ret = vbat_adc_init();
	if (ret == ESP_OK)
		xTaskCreate(vbat_task, "vbat", 3072, NULL, 1, NULL);

	apa102_rgb_t current_col[POI_LEDS_PER_STRIP];
	float angle_deg = 0.0f;
	int last_col_idx = -1;
	int64_t last_time_us = esp_timer_get_time();

	ESP_LOGI(TAG, "POV Loop started");

	while (1) {
		int64_t now_us = esp_timer_get_time();
		float dt_sec = (float)(now_us - last_time_us) / 1000000.0f;
		last_time_us = now_us;

		/* 1. Read the rotation speed from the BMI160 */
		float omega_dps = fabsf(bmi160_read_gyro_z_dps());

		if (omega_dps < MIN_SPIN_DPS) {
			/* The poi is at rest - turn off the LEDs to save battery */
			if (last_col_idx != -2) {
				apa102_clear();
				last_col_idx = -2;
			}
			vTaskDelay(pdMS_TO_TICKS(20));
			last_time_us = esp_timer_get_time();
			continue;
		}

		/* 2. Integrate the traveled angle (0..360 degrees) */
		angle_deg += omega_dps * dt_sec;
		if (angle_deg >= 360.0f)
			angle_deg = fmodf(angle_deg, 360.0f);

		/* 3. Determine which image column corresponds to the current angle */
		int col_idx = (int)((angle_deg / 360.0f) * IMAGE_COLS);
		if (col_idx >= IMAGE_COLS)
			col_idx = IMAGE_COLS - 1;

		/* 4. Refresh the APA102 ONLY when the poi has entered a new column */
		if (col_idx != last_col_idx) {
			render_test_pattern(col_idx, current_col);
			apa102_set_poi_column(current_col, 16); /* Brightness 16/31 */
			apa102_apply_power_limit(2200); /* Limit 2.2A */
			apa102_show(); /* Send over SPI (~2.35 ms) */
			last_col_idx = col_idx;
		}
	}
}

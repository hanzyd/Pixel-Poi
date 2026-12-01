
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <math.h>
#include <esp_log.h>
#include <esp_timer.h>

#include "apa102.h"
#include "bmi160.h"

static const char *TAG = "SYNC";

// Примерна генерация на колона от тестова графика (шахматна решетка)
static void render_test_pattern(uint16_t col_idx, apa102_rgb_t col[POI_LEDS_PER_STRIP])
{
	bool even_sector = ((col_idx / 10) % 2) == 0;
	for (uint8_t px = 0; px < POI_LEDS_PER_STRIP; px++) {
		bool even_band = ((px / 8) % 2) == 0;
		if (even_sector ^ even_band) {
			col[px] = (apa102_rgb_t){ 0, 180, 255 }; // Циан
		} else {
			col[px] = (apa102_rgb_t){ 255, 30, 0 }; // Оранжево
		}
	}
}

void app_main(void)
{
	ESP_ERROR_CHECK(apa102_init());
	ESP_ERROR_CHECK(bmi160_init());

	apa102_rgb_t current_col[POI_LEDS_PER_STRIP];
	float angle_deg = 0.0f;
	int last_col_idx = -1;
	int64_t last_time_us = esp_timer_get_time();

	ESP_LOGI(TAG, "POV Loop started");

	while (1) {
		int64_t now_us = esp_timer_get_time();
		float dt_sec = (float)(now_us - last_time_us) / 1000000.0f;
		last_time_us = now_us;

		// 1. Четем скоростта на въртене от BMI160
		float omega_dps = fabsf(bmi160_read_gyro_z_dps());

		if (omega_dps < MIN_SPIN_DPS) {
			// Поят е в покой - гасим диодите, за да пестим батерия
			if (last_col_idx != -2) {
				apa102_clear();
				last_col_idx = -2;
			}
			vTaskDelay(pdMS_TO_TICKS(20));
			last_time_us = esp_timer_get_time();
			continue;
		}

		// 2. Интегрираме изминатия ъгъл (0..360 градуса)
		angle_deg += omega_dps * dt_sec;
		if (angle_deg >= 360.0f) {
			angle_deg = fmodf(angle_deg, 360.0f);
		}

		// 3. Определяме коя колона от картината съответства на текущия ъгъл
		int col_idx = (int)((angle_deg / 360.0f) * IMAGE_COLS);
		if (col_idx >= IMAGE_COLS) {
			col_idx = IMAGE_COLS - 1;
		}

		// 4. Опресняваме APA102 САМО когато пойът е навлязъл в нова колона
		if (col_idx != last_col_idx) {
			render_test_pattern(col_idx, current_col);
			apa102_set_poi_column(current_col, 16); // Яркост 16/31
			apa102_apply_power_limit(2200); // Лимит 2.2A
			apa102_show(); // Изпращане по SPI (~2.35 ms)
			last_col_idx = col_idx;
		}
	}
}

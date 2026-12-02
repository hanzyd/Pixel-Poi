#include "vbat.h"

#include <stddef.h>
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_log.h"

#define VBAT_ADC_UNIT ADC_UNIT_1
#define VBAT_ADC_CHANNEL ADC_CHANNEL_3 // A1 = GPIO3 on XIAO ESP32-C3
#define VBAT_ADC_ATTEN ADC_ATTEN_DB_12 // Measures up to ~2500 mV linearly
#define VBAT_ADC_BITWIDTH ADC_BITWIDTH_DEFAULT
#define VBAT_DIVIDER_RATIO 2 // R1 = R2 = 100 kOhm -> Vbat = 2 * Vadc
#define VBAT_NUM_SAMPLES 8

static const char *TAG = "VBAT";

static adc_oneshot_unit_handle_t s_adc_handle;
static adc_cali_handle_t s_cali_handle;

esp_err_t vbat_adc_init(void)
{
	if (s_adc_handle)
		return ESP_OK;

	esp_err_t err;

	adc_oneshot_unit_init_cfg_t unit_cfg = {
		.unit_id = VBAT_ADC_UNIT,
	};
	err = adc_oneshot_new_unit(&unit_cfg, &s_adc_handle);
	if (err != ESP_OK) {
		ESP_LOGE(TAG, "ADC unit init failed: %s", esp_err_to_name(err));
		return err;
	}

	adc_oneshot_chan_cfg_t chan_cfg = {
		.bitwidth = VBAT_ADC_BITWIDTH,
		.atten = VBAT_ADC_ATTEN,
	};
	err = adc_oneshot_config_channel(s_adc_handle, VBAT_ADC_CHANNEL, &chan_cfg);
	if (err != ESP_OK) {
		ESP_LOGE(TAG, "ADC channel config failed: %s", esp_err_to_name(err));
		goto fail;
	}

	adc_cali_curve_fitting_config_t cali_cfg = {
		.unit_id = VBAT_ADC_UNIT,
		.chan = VBAT_ADC_CHANNEL,
		.atten = VBAT_ADC_ATTEN,
		.bitwidth = VBAT_ADC_BITWIDTH,
	};
	err = adc_cali_create_scheme_curve_fitting(&cali_cfg, &s_cali_handle);
	if (err != ESP_OK) {
		ESP_LOGE(TAG, "ADC calibration unavailable: %s", esp_err_to_name(err));
		goto fail;
	}

	return ESP_OK;

fail:
	vbat_adc_deinit();
	return err;
}

void vbat_adc_deinit(void)
{
	if (s_cali_handle) {
		adc_cali_delete_scheme_curve_fitting(s_cali_handle);
		s_cali_handle = NULL;
	}
	if (s_adc_handle) {
		adc_oneshot_del_unit(s_adc_handle);
		s_adc_handle = NULL;
	}
}

esp_err_t vbat_read_mv(int *out_mv)
{
	if (out_mv == NULL)
		return ESP_ERR_INVALID_ARG;

	if (s_adc_handle == NULL || s_cali_handle == NULL) {
		ESP_LOGE(TAG, "not initialised");
		return ESP_ERR_INVALID_STATE;
	}

	esp_err_t err;
	int32_t sum_raw = 0;
	for (int i = 0; i < VBAT_NUM_SAMPLES; i++) {
		int raw;
		err = adc_oneshot_read(s_adc_handle, VBAT_ADC_CHANNEL, &raw);
		if (err != ESP_OK) {
			ESP_LOGE(TAG, "ADC read failed: %s", esp_err_to_name(err));
			return err;
		}
		sum_raw += raw;
	}

	int pin_mv;
	err = adc_cali_raw_to_voltage(s_cali_handle, sum_raw / VBAT_NUM_SAMPLES,
								  &pin_mv);
	if (err != ESP_OK) {
		ESP_LOGE(TAG, "ADC calibration failed: %s", esp_err_to_name(err));
		return err;
	}

	*out_mv = pin_mv * VBAT_DIVIDER_RATIO;
	return ESP_OK;
}

float vbat_read_volts(void)
{
	int mv;
	esp_err_t err = vbat_read_mv(&mv);
	if (err != ESP_OK)
		return -1.0f;

	return mv / 1000.0f;
}

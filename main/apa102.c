#include <string.h>
#include "driver/spi_master.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "apa102.h"

static const char *TAG = "APA102";

static spi_device_handle_t s_spi_dev = NULL;
static uint8_t *s_tx_buf = NULL; /* DMA-capable SPI buffer */

esp_err_t apa102_init(void)
{
	/* Allocate 4-byte aligned DMA-capable memory for zero-copy SPI transfer */
	s_tx_buf = heap_caps_calloc(1, APA102_FRAME_BYTES, MALLOC_CAP_DMA);
	if (!s_tx_buf) {
		ESP_LOGE(TAG, "Failed to allocate DMA buffer");
		return ESP_ERR_NO_MEM;
	}

	/* Start frame: 4 bytes of 0x00 (already zeroed by calloc)
	 * Initialize all 144 LED headers to 0xE0 (brightness = 0, RGB = 0) */
	for (uint16_t i = 0; i < POI_TOTAL_LEDS; i++) {
		size_t offset = APA102_START_BYTES + (i * 4);
		s_tx_buf[offset + 0] = 0xE0;
	}

	/* End frame: 9 bytes of 0xFF to clock data to the last LED */
	memset(&s_tx_buf[APA102_START_BYTES + (POI_TOTAL_LEDS * 4)], 0xFF,
		   APA102_END_BYTES);

	spi_bus_config_t bus_cfg = {
		.mosi_io_num = APA102_PIN_MOSI,
		.miso_io_num = -1, /* Output-only */
		.sclk_io_num = APA102_PIN_SCLK,
		.quadwp_io_num = -1,
		.quadhd_io_num = -1,
		.max_transfer_sz = APA102_FRAME_BYTES,
	};

	/* ESP32-C3 uses SPI2_HOST as the general-purpose hardware SPI peripheral */
	esp_err_t ret = spi_bus_initialize(SPI2_HOST, &bus_cfg, SPI_DMA_CH_AUTO);
	if (ret != ESP_OK) {
		ESP_LOGE(TAG, "Bus init failed: %s", esp_err_to_name(ret));
		goto fail_buf;
	}

	spi_device_interface_config_t dev_cfg = {
		.clock_speed_hz = APA102_CLOCK_HZ, /* 2 MHz */
		.mode = 0, /* CPOL=0, CPHA=0 (standard for APA102/SK9822) */
		.spics_io_num = -1, /* APA102 has no Chip Select pin */
		.queue_size = 1,
	};

	ret = spi_bus_add_device(SPI2_HOST, &dev_cfg, &s_spi_dev);
	if (ret != ESP_OK) {
		ESP_LOGE(TAG, "Add device failed: %s", esp_err_to_name(ret));
		goto fail_bus;
	}

	ESP_LOGI(TAG, "Initialized %d APA102 LEDs at %d Hz", POI_TOTAL_LEDS,
			 APA102_CLOCK_HZ);
	return ESP_OK;

fail_bus:
	spi_bus_free(SPI2_HOST);
fail_buf:
	heap_caps_free(s_tx_buf);
	s_tx_buf = NULL;
	return ret;
}

void apa102_set_pixel(uint16_t index, uint8_t r, uint8_t g, uint8_t b,
					  uint8_t brightness)
{
	if (index >= POI_TOTAL_LEDS || !s_tx_buf)
		return;
	if (brightness > 31)
		brightness = 31;

	size_t offset = APA102_START_BYTES + (index * 4);
	/* APA102 / SK9822 wire byte order: [0xE0 | Brightness(5-bit)], [Blue], [Green], [Red] */
	s_tx_buf[offset + 0] = 0xE0 | (brightness & 0x1F);
	s_tx_buf[offset + 1] = b;
	s_tx_buf[offset + 2] = g;
	s_tx_buf[offset + 3] = r;
}

void apa102_set_poi_column(const apa102_rgb_t column[POI_LEDS_PER_STRIP],
						   uint8_t brightness)
{
	for (uint8_t strip = 0; strip < POI_STRIPS; strip++) {
		uint16_t base_idx = strip * POI_LEDS_PER_STRIP;
		for (uint8_t px = 0; px < POI_LEDS_PER_STRIP; px++) {
			apa102_set_pixel(base_idx + px, column[px].r, column[px].g,
							 column[px].b, brightness);
		}
	}
}

void apa102_apply_power_limit(uint32_t max_ma)
{
	if (!s_tx_buf)
		return;

	/* Estimate total current: ~1 mA quiescent per LED + ~16.5 mA per full-scale color channel */
	uint32_t total_ma = POI_TOTAL_LEDS * 1;

	for (uint16_t i = 0; i < POI_TOTAL_LEDS; i++) {
		size_t offset = APA102_START_BYTES + (i * 4);
		uint8_t bri = s_tx_buf[offset + 0] & 0x1F;
		uint32_t rgb_sum = (uint32_t)s_tx_buf[offset + 1] +
						   (uint32_t)s_tx_buf[offset + 2] +
						   (uint32_t)s_tx_buf[offset + 3];

		/* Scale by both 8-bit RGB sum (max 765) and 5-bit global brightness (max 31)
		 * Full white (765 * 31) ≈ 50 mA per LED */
		total_ma += (rgb_sum * bri * 50) / (765 * 31);
	}

	if (total_ma <= max_ma)
		return;

	/* Compute fixed-point scale factor (0..256) */
	uint32_t scale = (max_ma * 256) / total_ma;
	for (uint16_t i = 0; i < POI_TOTAL_LEDS; i++) {
		size_t offset = APA102_START_BYTES + (i * 4);
		s_tx_buf[offset + 1] = (s_tx_buf[offset + 1] * scale) >> 8;
		s_tx_buf[offset + 2] = (s_tx_buf[offset + 2] * scale) >> 8;
		s_tx_buf[offset + 3] = (s_tx_buf[offset + 3] * scale) >> 8;
	}
}

esp_err_t apa102_show(void)
{
	if (!s_spi_dev || !s_tx_buf) {
		ESP_LOGE(TAG, "Not initialized");
		return ESP_ERR_INVALID_STATE;
	}

	spi_transaction_t trans = {
		.length = APA102_FRAME_BYTES * 8, /* Length in bits */
		.tx_buffer = s_tx_buf,
	};

	esp_err_t ret = spi_device_polling_transmit(s_spi_dev, &trans);
	if (ret != ESP_OK)
		ESP_LOGE(TAG, "Transmit failed: %s", esp_err_to_name(ret));
	return ret;
}

esp_err_t apa102_clear(void)
{
	for (uint16_t i = 0; i < POI_TOTAL_LEDS; i++) {
		apa102_set_pixel(i, 0, 0, 0, 0);
	}
	esp_err_t ret = apa102_show();
	return ret;
}

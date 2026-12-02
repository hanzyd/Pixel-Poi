#ifndef __APA102_H__
#define __APA102_H__

#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"
#include "driver/gpio.h"

#ifdef __cplusplus
extern "C" {
#endif

#define POI_STRIPS          3
#define POI_LEDS_PER_STRIP  48
#define POI_TOTAL_LEDS      (POI_STRIPS * POI_LEDS_PER_STRIP) /* 144 LEDs */

/* XIAO ESP32-C3 Hardware SPI Pins */
#define APA102_PIN_MOSI     GPIO_NUM_10 /* D10 -> Level Shifter LV1 -> Strip DI */
#define APA102_PIN_SCLK     GPIO_NUM_8  /* D8  -> Level Shifter LV2 -> Strip CI */
#define APA102_CLOCK_HZ     (2 * 1000 * 1000) /* 2 MHz (safe for BSS138 level shifter) */

/* Frame protocol sizes for APA102 / SK9822 */
#define APA102_START_BYTES  4
#define APA102_END_BYTES    ((POI_TOTAL_LEDS + 15) / 16) /* 9 bytes for 144 LEDs */
#define APA102_FRAME_BYTES  (APA102_START_BYTES + (POI_TOTAL_LEDS * 4) + APA102_END_BYTES)

typedef struct {
    uint8_t r;
    uint8_t g;
    uint8_t b;
} apa102_rgb_t;

/**
 * @brief Initialize SPI2 master bus and allocate DMA frame buffer for 144 APA102 LEDs.
 */
esp_err_t apa102_init(void);

/**
 * @brief Set a single LED in the 144-LED chain (brightness: 0..31).
 */
void apa102_set_pixel(uint16_t index, uint8_t r, uint8_t g, uint8_t b, uint8_t brightness);

/**
 * @brief Mirror one 48-pixel POV column across all 3 strips (indices 0-47, 48-95, 96-143).
 *
 * @param column      Array of 48 RGB pixels (base = 0, tip = 47)
 * @param brightness  Global 5-bit hardware brightness (0..31)
 */
void apa102_set_poi_column(const apa102_rgb_t column[POI_LEDS_PER_STRIP], uint8_t brightness);

/**
 * @brief Scale RGB values down if estimated total current exceeds max_ma (e.g., 2200 mA).
 */
void apa102_apply_power_limit(uint32_t max_ma);

/**
 * @brief Transmit the current frame buffer over SPI DMA (blocking until complete).
 */
esp_err_t apa102_show(void);

/**
 * @brief Turn all 144 LEDs off immediately.
 */
esp_err_t apa102_clear(void);

#ifdef __cplusplus
}
#endif

#endif /* __APA102_H__ */

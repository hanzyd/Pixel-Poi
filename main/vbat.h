#ifndef __VBAT_H__
#define __VBAT_H__

#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// Safe to call more than once; later calls are no-ops.
esp_err_t vbat_adc_init(void);

void vbat_adc_deinit(void);

// Battery voltage in millivolts (divider compensated, 8-sample average).
esp_err_t vbat_read_mv(int *out_mv);

// Battery voltage in Volts, or a negative value if the read failed.
float vbat_read_volts(void);

#ifdef __cplusplus
}
#endif

#endif /* __VBAT_H__ */

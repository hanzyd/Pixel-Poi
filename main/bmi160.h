
#ifndef __BMI160_H__
#define __BMI160_H__

#include "esp_err.h"

/* POV image settings */
#define IMAGE_COLS 120 /* Horizontal resolution (columns per revolution) */
#define MIN_SPIN_DPS \
	60.0f /* Threshold (deg/sec) below which we turn off the LEDs or go idle */
	
esp_err_t bmi160_init(void);
float bmi160_read_gyro_z_dps(void);

#endif


#ifndef __BMI160_H__
#define __BMI160_H__

#include "esp_err.h"

// Настройки на POV картината
#define IMAGE_COLS 120 // Хоризонтална резолюция (колони на оборот)
#define MIN_SPIN_DPS \
	60.0f // Праг (град/сек), под който гасим или минаваме в idle
	
esp_err_t bmi160_init(void);
float bmi160_read_gyro_z_dps(void);

#endif

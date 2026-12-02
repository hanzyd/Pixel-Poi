idf_component_register(SRCS 
						"main.c" 
						"bmi160.c" 
						"apa102.c"
						"vbat.c"
                    INCLUDE_DIRS "."
                    REQUIRES
						freertos
						driver
						esp_adc
						esp_driver_gpio 
						esp_driver_spi 
						esp_driver_i2c 
						esp_timer)

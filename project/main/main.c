
/*
 *   Source [main.c]
 */

#include <stdio.h>
#include <stdbool.h>
#include "driver/gpio.h"
#include "imu.h"
#include "lidar.h"
#include "web.h"

#define PIN_LED_CALIBRATING GPIO_NUM_4
#define PIN_LED_READY       GPIO_NUM_2
#define PIN_BUTTON_SCAN     GPIO_NUM_32            // external pull-up; reads 0 while pressed

#define SEND_EVERY  4                              // samples (25 Hz at the IMU's 100 Hz)
#define PRINT_EVERY 10                             // samples (10 Hz)

#define LIDAR_MIN_AMPLITUDE 100                    // TF-Luna: weaker returns are unreliable
#define LIDAR_BAD_AMPLITUDE 65535                  // TF-Luna: overexposed

#define MESSAGE_FORMAT "%.4f %.4f %.4f %.4f %.2f"  // qw qx qy qz distance (m; 0 = no reading), parsed by web/script.js

static void show_ready(bool ready)
{
	gpio_set_level(PIN_LED_CALIBRATING, !ready);
	gpio_set_level(PIN_LED_READY, ready);
}

void app_main(void)
{
	gpio_config_t led_cfg = {
		.pin_bit_mask = (1ULL << PIN_LED_CALIBRATING) | (1ULL << PIN_LED_READY),
		.mode         = GPIO_MODE_OUTPUT,
	};

	gpio_config(&led_cfg);
	show_ready(false);

	gpio_config_t button_cfg = {
		.pin_bit_mask = 1ULL << PIN_BUTTON_SCAN,
		.mode         = GPIO_MODE_INPUT,
	};

	gpio_config(&button_cfg);

	WEB_Init();
	LIDAR_Init();
	IMU_Init();

	IMU_CalibrateAtRest();
	show_ready(true);

	for (int sample_number = 1; ; sample_number++) {
		quat_t q = IMU_WaitForOrientation();
		bool scan_button_held = gpio_get_level(PIN_BUTTON_SCAN) == 0;

		lidar_data_t lidar = LIDAR_Read();
		bool lidar_valid = lidar.distance_cm > 0 && lidar.amplitude >= LIDAR_MIN_AMPLITUDE && lidar.amplitude != LIDAR_BAD_AMPLITUDE;
		float distance_m = (scan_button_held && lidar_valid) ? lidar.distance_cm / 100.0f : 0;

		bool time_to_send  = (sample_number % SEND_EVERY) == 0;
		bool time_to_print = (sample_number % PRINT_EVERY) == 0;

		if (time_to_send) {
			char message[64];
			snprintf(message, sizeof(message), MESSAGE_FORMAT, q.w, q.x, q.y, q.z, distance_m);
			WEB_BroadcastText(message);
		}

		if (time_to_print) {
			printf("Quat: w=%.4f x=%.4f y=%.4f z=%.4f | Dist: %.2f m\n", q.w, q.x, q.y, q.z, distance_m);
		}
	}
}


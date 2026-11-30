
/*
 *   Source [lidar.c]
 */

#include "lidar.h"
#include <stdbool.h>
#include <stdint.h>
#include "driver/uart.h"

#define LIDAR_UART     UART_NUM_2
#define PIN_TX         17  // TX2 -> TF-Luna RX
#define PIN_RX         16  // RX2 <- TF-Luna TX
#define BAUD_RATE      115200
#define RX_BUFFER_SIZE 512

#define FRAME_HEADER   0x59
#define FRAME_SIZE     9   // 0x59 0x59 DistL DistH AmpL AmpH TempL TempH Checksum

static lidar_data_t latest_reading;
static uint8_t frame[FRAME_SIZE];
static int frame_bytes_received;

static void parse_frame(void);
static void receive_byte(uint8_t byte);

/*
 *   Public API
 */

void LIDAR_Init(void)
{
	uart_config_t cfg = {
		.baud_rate  = BAUD_RATE,
		.data_bits  = UART_DATA_8_BITS,
		.parity     = UART_PARITY_DISABLE,
		.stop_bits  = UART_STOP_BITS_1,
		.flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
		.source_clk = UART_SCLK_DEFAULT,
	};

	ESP_ERROR_CHECK(uart_driver_install(LIDAR_UART, RX_BUFFER_SIZE, 0, 0, NULL, 0));
	ESP_ERROR_CHECK(uart_param_config(LIDAR_UART, &cfg));
	ESP_ERROR_CHECK(uart_set_pin(LIDAR_UART, PIN_TX, PIN_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}

lidar_data_t LIDAR_Read(void)
{
	uint8_t chunk[64];
	int count;

	while ((count = uart_read_bytes(LIDAR_UART, chunk, sizeof(chunk), 0)) > 0) {
		for (int i = 0; i < count; i++) { receive_byte(chunk[i]); }
	}

	return latest_reading;
}

/*
 *   Internal Methods
 */

static void parse_frame(void)
{
	uint8_t checksum = 0;
	for (int i = 0; i < FRAME_SIZE - 1; i++) {
		checksum += frame[i];
	}

	bool checksum_matches = checksum == frame[FRAME_SIZE - 1];
	if (!checksum_matches)
		return;

	latest_reading.distance_cm = frame[2] | (frame[3] << 8);
	latest_reading.amplitude   = frame[4] | (frame[5] << 8);
}

static void receive_byte(uint8_t byte)
{
	bool expecting_header = frame_bytes_received < 2;
	bool header_is_wrong  = expecting_header && byte != FRAME_HEADER;

	if (header_is_wrong) {
		frame_bytes_received = 0;
		return;
	}

	frame[frame_bytes_received++] = byte;

	bool frame_is_complete = frame_bytes_received == FRAME_SIZE;
	if (frame_is_complete) {
		parse_frame();
		frame_bytes_received = 0;
	}
}



/*
 *   Source [imu.c]
 */

#include "imu.h"
#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "driver/gpio.h"

#define PIN_SDA        GPIO_NUM_21
#define PIN_SCL        GPIO_NUM_22
#define PIN_INT        GPIO_NUM_18
#define PIN_RESET      GPIO_NUM_19

#define I2C_ADDRESS    0x4A
#define I2C_SPEED_HZ   100000
#define I2C_TIMEOUT_MS 100
#define I2C_STRETCH_US 13000   // the hub stretches the clock while it prepares data; the ESP32
                               // driver's default limit (2 ms) is too short. ~13.1 ms is the max.

#define REPORT_INTERVAL_US 10000  // 100 Hz

#define SHTP_HEADER_SIZE   4
#define SHTP_MAX_PACKET    512
#define CHANNEL_EXECUTABLE 1
#define CHANNEL_CONTROL    2
#define CHANNEL_REPORTS    3

#define CMD_SET_FEATURE    0xFD
#define EXEC_RESET_DONE    0x01

#define REPORT_GAME_ROTATION    0x08
#define REPORT_TIMESTAMP_REBASE 0xFA
#define REPORT_BASE_TIMESTAMP   0xFB

#define SIZE_GAME_ROTATION 12
#define SIZE_TIMESTAMP     5

#define SETTLE_SAMPLES      100  // 1 s; let the sensor fusion converge before calibrating
#define CALIBRATION_SAMPLES 200  // 2 s; device at rest, averaged into the baseline

static i2c_master_dev_handle_t device;
static bool reset_done;

static quat_t orientation;       // latest reading, device -> world (gravity-aligned, no magnetometer)
static bool orientation_updated;
static quat_t heading_inverse = { 1, 0, 0, 0 };  // turns the world frame into the level frame

static quat_t quat_multiply(quat_t a, quat_t b);
static bool   packet_pending(void);
static float  read_fixed_point(const uint8_t *bytes, int fraction_bits);
static void   parse_reports(const uint8_t *data, int length);
static void   receive_packet(void);
static void   receive_or_wait(void);
static void   enable_report(uint8_t report_id, uint32_t interval_us);
static void   setup_gpio(void);
static void   setup_i2c(void);
static quat_t next_orientation(void);

/*
 *   Public API
 */

void imu_init(void)
{
	setup_gpio();
	setup_i2c();

	gpio_set_level(PIN_RESET, 0);
	vTaskDelay(pdMS_TO_TICKS(10));
	gpio_set_level(PIN_RESET, 1);

	while (!reset_done) {
		receive_or_wait();
	}

	enable_report(REPORT_GAME_ROTATION, REPORT_INTERVAL_US);
}

void imu_calibrate(void)
{
	for (int i = 0; i < SETTLE_SAMPLES; i++) {
		next_orientation();
	}

	// Average the orientation at rest (only its direction matters, so there's no need to normalize)
	quat_t sum = { 0 };
	for (int i = 0; i < CALIBRATION_SAMPLES; i++) {
		quat_t q = next_orientation();

		// q and -q are the same rotation; flip to agree with the running sum before adding
		float sign = (sum.w * q.w + sum.x * q.x + sum.y * q.y + sum.z * q.z < 0) ? -1.0f : 1.0f;
		sum.w += sign * q.w;
		sum.x += sign * q.x;
		sum.y += sign * q.y;
		sum.z += sign * q.z;
	}

	// The world frame's heading is arbitrary; remove the device's heading at calibration
	// (yaw about the vertical z axis) so the level frame's x starts along the device's x
	float yaw = atan2f(2.0f * (sum.w * sum.z + sum.x * sum.y),
		sum.w * sum.w + sum.x * sum.x - sum.y * sum.y - sum.z * sum.z);
	heading_inverse = (quat_t){ cosf(0.5f * yaw), 0, 0, -sinf(0.5f * yaw) };
}

quat_t imu_read(void)
{
	return quat_multiply(heading_inverse, next_orientation());
}

/*
 *   Internal Methods
 */

static quat_t quat_multiply(quat_t a, quat_t b)
{
	return (quat_t){
		a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
		a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
		a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
		a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
	};
}

static bool packet_pending(void)
{
	return gpio_get_level(PIN_INT) == 0;
}

static float read_fixed_point(const uint8_t *bytes, int fraction_bits)
{
	int16_t raw = (int16_t)(bytes[0] | (bytes[1] << 8));
	return (float)raw / (float)(1 << fraction_bits);
}

static void parse_reports(const uint8_t *data, int length)
{
	int i = 0;
	while (i < length) {
		const uint8_t *report = &data[i];

		switch (report[0]) {
		case REPORT_BASE_TIMESTAMP:
		case REPORT_TIMESTAMP_REBASE:
			i += SIZE_TIMESTAMP;
			break;
		case REPORT_GAME_ROTATION:
			if (i + SIZE_GAME_ROTATION > length) { return; }
			orientation = (quat_t){
				.x = read_fixed_point(&report[4],  14),
				.y = read_fixed_point(&report[6],  14),
				.z = read_fixed_point(&report[8],  14),
				.w = read_fixed_point(&report[10], 14),
			};
			orientation_updated = true;
			i += SIZE_GAME_ROTATION;
			break;
		default:
			return;
		}
	}
}

static void receive_packet(void)
{
	static uint8_t packet[SHTP_MAX_PACKET];

	if (i2c_master_receive(device, packet, SHTP_HEADER_SIZE, I2C_TIMEOUT_MS) != ESP_OK) { return; }

	int length = (packet[0] | (packet[1] << 8)) & 0x7FFF;
	if (length <= SHTP_HEADER_SIZE) { return; }
	if (length > SHTP_MAX_PACKET) { length = SHTP_MAX_PACKET; }

	if (i2c_master_receive(device, packet, length, I2C_TIMEOUT_MS) != ESP_OK) { return; }

	uint8_t channel = packet[2];
	const uint8_t *payload = &packet[SHTP_HEADER_SIZE];
	int payload_length = length - SHTP_HEADER_SIZE;

	if (channel == CHANNEL_REPORTS) {
		parse_reports(payload, payload_length);
	} else if (channel == CHANNEL_EXECUTABLE && payload[0] == EXEC_RESET_DONE) {
		reset_done = true;
	}
}

static void receive_or_wait(void)
{
	if (packet_pending()) {
		receive_packet();
	} else {
		vTaskDelay(1);
	}
}

static void enable_report(uint8_t report_id, uint32_t interval_us)
{
	static uint8_t sequence = 0;
	uint8_t packet[SHTP_HEADER_SIZE + 17] = { 0 };

	packet[0] = sizeof(packet);
	packet[2] = CHANNEL_CONTROL;
	packet[3] = sequence++;

	uint8_t *cmd = &packet[SHTP_HEADER_SIZE];
	cmd[0] = CMD_SET_FEATURE;
	cmd[1] = report_id;
	cmd[5] = interval_us & 0xFF;
	cmd[6] = (interval_us >> 8) & 0xFF;
	cmd[7] = (interval_us >> 16) & 0xFF;
	cmd[8] = (interval_us >> 24) & 0xFF;

	i2c_master_transmit(device, packet, sizeof(packet), I2C_TIMEOUT_MS);
}

static void setup_gpio(void)
{
	gpio_config_t reset_cfg = {
		.pin_bit_mask = 1ULL << PIN_RESET,
		.mode = GPIO_MODE_OUTPUT,
	};
	gpio_config(&reset_cfg);

	gpio_config_t int_cfg = {
		.pin_bit_mask = 1ULL << PIN_INT,
		.mode = GPIO_MODE_INPUT,
		.pull_up_en = GPIO_PULLUP_ENABLE,
	};
	gpio_config(&int_cfg);
}

static void setup_i2c(void)
{
	i2c_master_bus_config_t bus_cfg = {
		.i2c_port = I2C_NUM_0,
		.sda_io_num = PIN_SDA,
		.scl_io_num = PIN_SCL,
		.clk_source = I2C_CLK_SRC_DEFAULT,
		.glitch_ignore_cnt = 7,
		.flags.enable_internal_pullup = true,
	};
	i2c_master_bus_handle_t bus;
	ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus));

	i2c_device_config_t dev_cfg = {
		.dev_addr_length = I2C_ADDR_BIT_LEN_7,
		.device_address = I2C_ADDRESS,
		.scl_speed_hz = I2C_SPEED_HZ,
		.scl_wait_us = I2C_STRETCH_US,
	};
	ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dev_cfg, &device));
}

// Blocks until the sensor sends a new orientation
static quat_t next_orientation(void)
{
	orientation_updated = false;
	while (!orientation_updated) {
		receive_or_wait();
	}
	return orientation;
}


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

#define PIN_SDA   GPIO_NUM_21
#define PIN_SCL   GPIO_NUM_22
#define PIN_INT   GPIO_NUM_18
#define PIN_RESET GPIO_NUM_19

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

#define Q14_SCALE 16384.0f  // Q14: signed 16-bit fixed point with 14 fraction bits

#define SETTLE_SAMPLES      100  // 1 s; let the sensor fusion converge before calibrating
#define CALIBRATION_SAMPLES 200  // 2 s; device at rest, averaged into the baseline

static i2c_master_dev_handle_t device;
static bool reset_done;

static quat_t device_to_world;
static bool   orientation_updated;
static quat_t world_to_level = { 1, 0, 0, 0 };

static quat_t quat_multiply(quat_t a, quat_t b);
static bool   packet_pending(void);
static float  read_q14(const uint8_t *bytes);
static void   parse_reports(const uint8_t *data, int length);
static void   receive_packet(void);
static void   receive_or_wait(void);
static void   enable_report(uint8_t report_id, uint32_t interval_us);
static void   setup_gpio(void);
static void   setup_i2c(void);
static quat_t wait_for_device_to_world(void);

/*
 *   Public API
 */

void IMU_Init(void)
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

void IMU_CalibrateAtRest(void)
{
	for (int i = 0; i < SETTLE_SAMPLES; i++) {
		wait_for_device_to_world();
	}

	quat_t sum = { 0 };
	for (int i = 0; i < CALIBRATION_SAMPLES; i++) {
		quat_t sample = wait_for_device_to_world();

		float alignment = sum.w * sample.w + sum.x * sample.x + sum.y * sample.y + sum.z * sample.z;
		float aligned_sign = (alignment < 0) ? -1.0f : 1.0f;
		sum.w += aligned_sign * sample.w;
		sum.x += aligned_sign * sample.x;
		sum.y += aligned_sign * sample.y;
		sum.z += aligned_sign * sample.z;
	}

	float heading_x = sum.w * sum.w + sum.x * sum.x - sum.y * sum.y - sum.z * sum.z;
	float heading_y = 2.0f * (sum.w * sum.z + sum.x * sum.y);
	float half_heading_angle = 0.5f * atan2f(heading_y, heading_x);

	world_to_level = (quat_t){
		cosf(half_heading_angle),
		0, 0,
		-sinf(half_heading_angle)
	};
}

quat_t IMU_WaitForOrientation(void)
{
	return quat_multiply(world_to_level, wait_for_device_to_world());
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

static float read_q14(const uint8_t *bytes)
{
	int16_t raw = (int16_t)(bytes[0] | (bytes[1] << 8));
	return raw / Q14_SCALE;
}

static void parse_reports(const uint8_t *data, int length)
{
	int offset = 0;
	while (offset < length) {
		const uint8_t *report = &data[offset];
		bool game_rotation_is_cut_off = offset + SIZE_GAME_ROTATION > length;

		switch (report[0]) {
		case REPORT_BASE_TIMESTAMP:
		case REPORT_TIMESTAMP_REBASE:
			offset += SIZE_TIMESTAMP;
			break;
		case REPORT_GAME_ROTATION:
			if (game_rotation_is_cut_off) { return; }
			device_to_world = (quat_t){
				.x = read_q14(&report[4]),
				.y = read_q14(&report[6]),
				.z = read_q14(&report[8]),
				.w = read_q14(&report[10]),
			};
			orientation_updated = true;
			offset += SIZE_GAME_ROTATION;
			break;
		default:
			return;
		}
	}
}

static void receive_packet(void)
{
	static uint8_t packet[SHTP_MAX_PACKET];

	bool header_received = i2c_master_receive(device, packet, SHTP_HEADER_SIZE, I2C_TIMEOUT_MS) == ESP_OK;
	if (!header_received)
		return;

	int full_length = (packet[0] | (packet[1] << 8)) & 0x7FFF;
	bool packet_is_empty = full_length <= SHTP_HEADER_SIZE;
	if (packet_is_empty)
		return;

	int length = (full_length > SHTP_MAX_PACKET) ? SHTP_MAX_PACKET : full_length;
	bool packet_received = i2c_master_receive(device, packet, length, I2C_TIMEOUT_MS) == ESP_OK;
	if (!packet_received)
		return;

	uint8_t channel = packet[2];
	const uint8_t *payload = &packet[SHTP_HEADER_SIZE];
	int payload_length = length - SHTP_HEADER_SIZE;

	bool has_sensor_reports = channel == CHANNEL_REPORTS;
	bool has_reset_notice   = channel == CHANNEL_EXECUTABLE && payload[0] == EXEC_RESET_DONE;

	if (has_sensor_reports) {
		parse_reports(payload, payload_length);
	}
	else if (has_reset_notice) {
		reset_done = true;
	}
}

static void receive_or_wait(void)
{
	if (packet_pending()) {
		receive_packet();
	}
	else {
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
		.mode         = GPIO_MODE_OUTPUT,
	};

	gpio_config(&reset_cfg);

	gpio_config_t int_cfg = {
		.pin_bit_mask = 1ULL << PIN_INT,
		.mode         = GPIO_MODE_INPUT,
		.pull_up_en   = GPIO_PULLUP_ENABLE,
	};

	gpio_config(&int_cfg);
}

static void setup_i2c(void)
{
	i2c_master_bus_config_t bus_cfg = {
		.i2c_port                     = I2C_NUM_0,
		.sda_io_num                   = PIN_SDA,
		.scl_io_num                   = PIN_SCL,
		.clk_source                   = I2C_CLK_SRC_DEFAULT,
		.glitch_ignore_cnt            = 7,
		.flags.enable_internal_pullup = true,
	};
	i2c_master_bus_handle_t bus;

	ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus));

	i2c_device_config_t dev_cfg = {
		.dev_addr_length = I2C_ADDR_BIT_LEN_7,
		.device_address  = I2C_ADDRESS,
		.scl_speed_hz    = I2C_SPEED_HZ,
		.scl_wait_us     = I2C_STRETCH_US,
	};

	ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dev_cfg, &device));
}

static quat_t wait_for_device_to_world(void)
{
	orientation_updated = false;

	while (!orientation_updated) {
		receive_or_wait();
	}

	return device_to_world;
}


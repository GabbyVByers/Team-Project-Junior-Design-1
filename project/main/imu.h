
/*
 *   Header [imu.h]
 */

#ifndef IMU_HEADER_GUARD
#define IMU_HEADER_GUARD

typedef struct { float w, x, y, z; } quat_t;

void imu_init(void);
void imu_calibrate_at_rest(void);

// Device -> level frame: z is up, x points where the device's x axis pointed during calibration
quat_t imu_wait_for_orientation(void);

#endif /* IMU_HEADER_GUARD */

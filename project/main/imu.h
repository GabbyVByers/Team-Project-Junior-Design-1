
/*
 *   Header [imu.h]
 */

#ifndef IMU_HEADER_GUARD
#define IMU_HEADER_GUARD

typedef struct { float w, x, y, z; } quat_t;

void imu_init(void);
void imu_calibrate(void);  // device must be at rest; blocks for a few seconds

// Blocks until the next reading (100 Hz). Returns the rotation from the device frame to the
// level frame: z is up, x points where the device's x axis pointed during calibration.
quat_t imu_read(void);

#endif /* IMU_HEADER_GUARD */

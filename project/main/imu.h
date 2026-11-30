
/*
 *   Header [imu.h]
 */

#ifndef IMU_HEADER_GUARD
#define IMU_HEADER_GUARD

typedef struct quat_t {
	float w;
	float x;
	float y;
	float z;
} quat_t;

void   IMU_Init(void);
void   IMU_CalibrateAtRest(void);
quat_t IMU_WaitForOrientation(void);

#endif /* IMU_HEADER_GUARD */

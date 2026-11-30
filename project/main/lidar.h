
/*
 *   Header [lidar.h]
 */

#ifndef LIDAR_HEADER_GUARD
#define LIDAR_HEADER_GUARD

typedef struct lidar_data_t {
	int distance_cm;
	int amplitude;
} lidar_data_t;

void         LIDAR_Init(void);
lidar_data_t LIDAR_Read(void);

#endif /* LIDAR_HEADER_GUARD */


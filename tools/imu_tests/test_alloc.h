#ifndef IMU_TEST_ALLOC_H
#define IMU_TEST_ALLOC_H
#include <stddef.h>
void *imu_test_malloc(size_t size);
void imu_test_check_allocations(void);
#endif

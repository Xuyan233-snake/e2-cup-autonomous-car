#ifndef __ICM45608_GAF_H
#define __ICM45608_GAF_H

#include <stdint.h>

/* Device-specific GAF operations / 45608 专用姿态算法接口。 */
int ICM45608_GAF_Configure(void *device, uint32_t period_us);
int ICM45608_GAF_Enable(void *device);
int ICM45608_GAF_Decode(void *device, const uint8_t es0[9], const uint8_t es1[6],
                        int16_t quat[4], int16_t bias[3], int8_t *accuracy,
                        int8_t *stationary);

int ICM45608_GAF_Stop(void *device);
#endif

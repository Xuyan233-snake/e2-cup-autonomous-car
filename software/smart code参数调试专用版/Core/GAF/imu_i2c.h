/* PROJECT_COMMENT_SYNC
 * IMU I2C transport interface / IMU I2C 传输接口.
 * Keep hardware setup in CubeMX/HAL and keep application timing visible here.
 * 硬件配置由 CubeMX/HAL 负责，应用层时序和数据流在本文件中保持清晰。
 */

#ifndef APP_IMU_I2C_H
#define APP_IMU_I2C_H

#include "stm32f4xx_hal.h"

HAL_StatusTypeDef IMU_I2C_Read(uint8_t reg, uint8_t *data, uint16_t length);
HAL_StatusTypeDef IMU_I2C_Write(uint8_t reg, const uint8_t *data, uint16_t length);

typedef struct {
 uint32_t error, sr1, sr2;
 uint16_t length;
 uint8_t status, reg, write, scl, sda, valid;
} IMU_I2C_Diagnostic;
extern IMU_I2C_Diagnostic imu_i2c_last_error;
extern uint8_t imu_i2c_last_status;
void IMU_I2C_ClearDiagnostic(void);
#endif

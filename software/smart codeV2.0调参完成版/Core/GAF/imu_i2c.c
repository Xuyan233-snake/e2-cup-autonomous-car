#include "imu_i2c.h"
#include "i2c.h"
#include <string.h>
#define IMU_I2C_ADDRESS (0x68U << 1)
#define IMU_I2C_TIMEOUT 10U
IMU_I2C_Diagnostic imu_i2c_last_error;
uint8_t imu_i2c_last_status;
void IMU_I2C_ClearDiagnostic(void) {
 memset(&imu_i2c_last_error,0,sizeof(imu_i2c_last_error));
 imu_i2c_last_status=0;
}
static HAL_StatusTypeDef record(HAL_StatusTypeDef rc,uint8_t reg,uint16_t len,uint8_t write) {
 imu_i2c_last_status=(uint8_t)rc;
 if(rc!=HAL_OK) {
  imu_i2c_last_error.status=(uint8_t)rc;
  imu_i2c_last_error.error=HAL_I2C_GetError(&hi2c2);
  /* SR2 only: avoid the SR1/SR2 read sequence clearing ADDR. */
  imu_i2c_last_error.sr2=hi2c2.Instance->SR2;
  imu_i2c_last_error.reg=reg;imu_i2c_last_error.length=len;
  imu_i2c_last_error.write=write;imu_i2c_last_error.valid=1;
  imu_i2c_last_error.scl=(uint8_t)HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_10);
  imu_i2c_last_error.sda=(uint8_t)HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_11);
 }
 return rc;
}
HAL_StatusTypeDef IMU_I2C_Read(uint8_t reg,uint8_t *data,uint16_t length) {
 HAL_StatusTypeDef rc=HAL_I2C_Mem_Read(&hi2c2,IMU_I2C_ADDRESS,reg,I2C_MEMADD_SIZE_8BIT,data,length,IMU_I2C_TIMEOUT);
 return record(rc,reg,length,0);
}
HAL_StatusTypeDef IMU_I2C_Write(uint8_t reg,const uint8_t *data,uint16_t length) {
 HAL_StatusTypeDef rc=HAL_I2C_Mem_Write(&hi2c2,IMU_I2C_ADDRESS,reg,I2C_MEMADD_SIZE_8BIT,(uint8_t*)data,length,IMU_I2C_TIMEOUT);
 return record(rc,reg,length,1);
}

#ifndef __ICM4560X_H
#define __ICM4560X_H

#include <stdint.h>

/* ICM4560X: I2C address, sensor range and GAF period.
 * ICM4560X 的 I2C 地址、传感器量程和 GAF 周期。 */
/* WHO_AM_I values / 两种芯片的识别值。 */
#define ICM4560X_ID_45606       0x84U
#define ICM4560X_ID_45608       0x81U
#define ICM4560X_I2C_ADDR       (0x68U << 1)
/* Both chips use the same range and GAF rate.
 * 两种芯片使用相同量程和姿态解算频率。 */
#define ICM4560X_ACCEL_FSR_G     2.0f
#define ICM4560X_GYRO_FSR_DPS   500.0f
#define ICM4560X_GAF_PERIOD_US  5000U /* GAF 200 Hz / GAF 200 Hz */

typedef struct
{
	uint8_t chip_id;            /* WHO_AM_I / 芯片识别值 */
	int16_t raw_accel[3];       /* Raw acceleration / 原始加速度 */
	int16_t raw_gyro[3];        /* Raw angular rate / 原始角速度 */
	int16_t raw_temp;
	uint8_t raw_valid;
	float accel_g[3];           /* Acceleration in g / 加速度，单位 g */
	float gyro_dps[3];          /* Angular rate in deg/s / 角速度，单位度每秒 */
	float temp_degC;
	int32_t grv_quat_q30[4];    /* Quaternion w, x, y, z / 四元数 */
	uint8_t grv_valid;
	uint32_t gaf_count;
	uint16_t gaf_rate;          /* Decoded frames per second / 每秒解码帧数 */
	uint16_t gaf_change_rate;   /* Changed quaternions per second / 每秒四元数变化次数 */
	uint16_t es0_rate;          /* ES0 valid frames/s / 每秒 ES0 有效帧数 */
	uint16_t es1_rate;          /* ES1 valid frames/s / 每秒 ES1 有效帧数 */
	uint16_t accel_rate;        /* Received accelerometer samples/s / 每秒收到的加速度样本数 */
	uint16_t gyro_rate;         /* Received gyroscope samples/s / 每秒收到的角速度样本数 */
	uint8_t odr_config_ok;      /* Startup ODR register check / 开机输出频率寄存器检查 */
	uint8_t gaf_config_ok;      /* 45606 GAF check / 45606 的 GAF 参数检查 */
	uint16_t fifo_frames;
	uint32_t gaf_dt_us;         /* GAF gyro integration period / GAF 陀螺积分周期 */
	float gyro_integral_z;      /* Debug only, degrees / 调试用 Z 轴角速度积分，单位度 */
	float yaw;
	float pitch;
	float roll;
	int16_t gyr_bias_q12[3];
	int8_t gyr_accuracy;
	int8_t stationary;
} icm4560x_data_t;

extern icm4560x_data_t g_data;

/* Initialize once; process available FIFO frames every 5 ms.
 * 开机初始化；每 5 ms 读取并处理 FIFO。 */
int ICM4560X_Init(void);
int ICM4560X_Process(void);
int ICM4560X_StopCalibration(void);
int ICM4560X_ReadRaw(void);
/* Last process result and most recent failure, retained until recalibration.
 * Steps: 1 readiness, 2 interrupt, 3 count, 4 capacity, 5 read, 6 parse, 7 init. */
extern int imu_diag_rc, imu_diag_error;
extern unsigned imu_diag_step, imu_diag_error_step;
extern uint32_t imu_diag_errors;


#endif

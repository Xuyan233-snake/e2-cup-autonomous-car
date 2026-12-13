#include "icm4560x.h"

#include "main.h"
#include <math.h>
#include <string.h>

#include "imu_i2c.h"

#include "inv_imu_driver_advanced.h"

#include "inv_imu_edmp.h"

#include "inv_imu_edmp_memmap.h"

#include "inv_imu_edmp_algo_defs.h"

#include "ICM45608/icm45608_gaf.h"



#define RAD_TO_DEG 57.295779513f



static inv_imu_device_t imu_dev;

static uint8_t imu_ready;

static uint8_t fifo_data[FIFO_MIRRORING_SIZE];

static uint32_t gyro_last_cycle;

static uint8_t gyro_clock_valid;

static uint32_t gaf_rate_start;

static uint16_t gaf_rate_count;

static uint16_t gaf_change_count;

static uint16_t es0_rate_count;

static uint16_t es1_rate_count;

static uint16_t accel_rate_count;

static uint16_t gyro_rate_count;

static uint8_t gaf_rate_started;

static const int8_t mounting_matrix[9] = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };

static const int32_t gaf_partition_200hz[EDMP_GAF_PARTITION_CNT] =

	EDMP_GAF_PDR_200HZ_DMPODR_200HZ;



icm4560x_data_t g_data;



/* Microsecond delay for the official driver / 官方驱动使用的微秒延时。 */

static void ICM4560X_Delay_Us(uint32_t us)

{

	uint32_t start = DWT->CYCCNT;

	uint32_t cycles = us * (SystemCoreClock / 1000000U);

	while ((DWT->CYCCNT - start) < cycles)

	{

	}

}



/* Use the board's I2C2 driver / 使用主板的 I2C2 驱动。 */

static int ICM4560X_Read(void *context, uint8_t reg, uint8_t *buf, uint32_t len)

{

	(void)context;

	if (len > 65535U) return -1;

	return IMU_I2C_Read(reg, buf, (uint16_t)len) == HAL_OK ? 0 : -1;

}



static int ICM4560X_Write(void *context, uint8_t reg, const uint8_t *buf, uint32_t len)

{

	(void)context;

	if (len > 65535U) return -1;

	return IMU_I2C_Write(reg, buf, (uint16_t)len) == HAL_OK ? 0 : -1;

}



/* Decode one FIFO event / 解析一帧 FIFO 数据。 */

static void ICM4560X_FIFO_Callback(inv_imu_sensor_event_t *event)

{

	inv_imu_edmp_gaf_outputs_t gaf;

	const uint32_t gaf_mask = (1U << INV_SENSOR_ES0) | (1U << INV_SENSOR_ES1);

	float w, x, y, z, sinp;

	uint32_t cycle, elapsed;

	uint8_t quat_changed = 0;

	int32_t quat_q30;

	int i;



	/* Convert signed 16-bit samples using the configured full scale.

	 * 有符号 16 位原始值乘以量程/32768，得到物理量。 */

	if (event->sensor_mask & (1U << INV_SENSOR_ACCEL))

	{

		accel_rate_count++;

		inv_imu_remap_data(event->accel, mounting_matrix);

		for (i = 0; i < 3; i++)

		{

			g_data.raw_accel[i] = event->accel[i];

			g_data.accel_g[i] = event->accel[i] * (ICM4560X_ACCEL_FSR_G / 32768.0f);

		}

		g_data.raw_valid = 1;

	}

	if (event->sensor_mask & (1U << INV_SENSOR_GYRO))

	{

		gyro_rate_count++;

		inv_imu_remap_data(event->gyro, mounting_matrix);

		for (i = 0; i < 3; i++)

		{

			g_data.raw_gyro[i] = event->gyro[i];

			g_data.gyro_dps[i] = event->gyro[i] * (ICM4560X_GYRO_FSR_DPS / 32768.0f);

		}

		/* Approximate Z-axis rotation with actual MCU time; debug only.

		 * 用 MCU 实际时间近似积分 Z 轴角速度，仅供调试对比。 */

		cycle = DWT->CYCCNT;

		elapsed = cycle - gyro_last_cycle;

		if (gyro_clock_valid && SystemCoreClock != 0U && elapsed < SystemCoreClock / 10U)

			g_data.gyro_integral_z += g_data.gyro_dps[2] * ((float)elapsed / (float)SystemCoreClock);

		gyro_last_cycle = cycle;

		gyro_clock_valid = 1;

		g_data.raw_valid = 1;

	}

	if (event->sensor_mask & (1U << INV_SENSOR_TEMPERATURE))

	{

		g_data.raw_temp = event->temperature;

		g_data.temp_degC = 25.0f + event->temperature / 2.0f;

	}



	/* The official ICM4560X GAF output is a Q14 quaternion (w, x, y, z).

	 * 官方 GAF 输出为 Q14 格式的四元数，顺序为 w、x、y、z。 */

	if (event->sensor_mask & (1U << INV_SENSOR_ES0)) es0_rate_count++;

	if (event->sensor_mask & (1U << INV_SENSOR_ES1)) es1_rate_count++;

	if ((event->sensor_mask & gaf_mask) != gaf_mask) return;

	/* 45608 and 45606 use different GAF frame status formats.

	 * 两种芯片的姿态帧标志格式不同，必须分别解析。 */

	if (g_data.chip_id == ICM4560X_ID_45608)

	{

		if (!ICM45608_GAF_Decode(&imu_dev, (const uint8_t *)event->es0,

		                          (const uint8_t *)event->es1, gaf.grv_quat_q14,

		                          gaf.gyr_bias_q12, &gaf.gyr_accuracy_flag,

		                          &gaf.stationary_flag)) return;

	}

	else if (inv_imu_edmp_gaf_decode_fifo(&imu_dev, (const uint8_t *)event->es0,

	                                       (const uint8_t *)event->es1, &gaf) != 0) return;



	for (i = 0; i < 4; i++)

	{

		quat_q30 = (int32_t)gaf.grv_quat_q14[i] * 65536;

		if (quat_q30 != g_data.grv_quat_q30[i]) quat_changed = 1;

		g_data.grv_quat_q30[i] = quat_q30;

	}

	for (i = 0; i < 3; i++)

		g_data.gyr_bias_q12[i] = gaf.gyr_bias_q12[i];

	g_data.gyr_accuracy = gaf.gyr_accuracy_flag;

	g_data.stationary = gaf.stationary_flag;



	w = gaf.grv_quat_q14[0] / 16384.0f;

	x = gaf.grv_quat_q14[1] / 16384.0f;

	y = gaf.grv_quat_q14[2] / 16384.0f;

	z = gaf.grv_quat_q14[3] / 16384.0f;

	sinp = 2.0f * (w * y - z * x);

	if (sinp > 1.0f) sinp = 1.0f;

	if (sinp < -1.0f) sinp = -1.0f;

	/* Quaternion to Euler angles, degrees / 四元数换算为角度。 */

	g_data.roll = atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y)) * RAD_TO_DEG;

	g_data.pitch = asinf(sinp) * RAD_TO_DEG;

	g_data.yaw = atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z)) * RAD_TO_DEG;

	g_data.grv_valid = 1;

	g_data.gaf_count++;



	/* Count decoded frames and changes; publish once per second in Process.

	 * 统计解码帧及变化次数，在 Process 中每秒更新显示值。 */

	gaf_rate_count++;

	if (quat_changed) gaf_change_count++;

}



/* Configure either IMU for the same six-axis GAF output.

 * 按官方六轴 GAF 示例配置 ICM4560X。 */

int ICM4560X_Init(void)

{

	int rc = 0;

	int check_rc;

	int gaf_check_rc;

	uint8_t accel_cfg, gyro_cfg, dmp_cfg;

	uint8_t whoami = 0;

	uint32_t gyro_pdr_us = 0;

	int32_t gaf_partition_read[EDMP_GAF_PARTITION_CNT] = { 0 };

	inv_imu_adv_var_t *advanced;

	inv_imu_edmp_gaf_parameters_t gaf_params;

	inv_imu_adv_fifo_config_t fifo_config;

	inv_imu_int_pin_config_t int_pin_config;

	inv_imu_int_state_t int_config;

	const int32_t acc_bias[3] = { 0, 0, 0 };

	const int16_t gyro_bias[3] = { 0, 0, 0 };



	imu_ready = 0;

	gyro_clock_valid = 0;

	gyro_last_cycle = 0;

	gaf_rate_started = 0;

	gaf_rate_start = 0;

	gaf_rate_count = 0;

	gaf_change_count = 0;

	es0_rate_count = 0;

	es1_rate_count = 0;

	accel_rate_count = 0;

	gyro_rate_count = 0;

	memset(&imu_dev, 0, sizeof(imu_dev));

	memset(&g_data, 0, sizeof(g_data));

	g_data.stationary = -1;

	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

	DWT->CYCCNT = 0;

	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;



	imu_dev.transport.read_reg = ICM4560X_Read;

	imu_dev.transport.write_reg = ICM4560X_Write;

	imu_dev.transport.serif_type = UI_I2C;

	imu_dev.transport.sleep_us = ICM4560X_Delay_Us;

	advanced = (inv_imu_adv_var_t *)imu_dev.adv_var;

	advanced->sensor_event_cb = ICM4560X_FIFO_Callback;

	ICM4560X_Delay_Us(3000);

	/* Identify the IMU before selecting its eDMP configuration.

	 * 根据识别值选择对应的片内姿态算法。 */

	if (ICM4560X_Read(NULL, WHO_AM_I, &whoami, 1U) != 0 ||

	    (whoami != ICM4560X_ID_45606 && whoami != ICM4560X_ID_45608))

		return INV_IMU_ERROR;

	g_data.chip_id = whoami;

	rc = inv_imu_adv_init(&imu_dev);

	if (rc) return rc;



	/* Stop sensors and configure 200 Hz before initializing eDMP.

	 * 关闭传感器，配置 200 Hz 后再初始化 eDMP。 */

	rc |= inv_imu_set_accel_mode(&imu_dev, PWR_MGMT0_ACCEL_MODE_OFF);

	rc |= inv_imu_set_gyro_mode(&imu_dev, PWR_MGMT0_GYRO_MODE_OFF);

	rc |= inv_imu_edmp_disable(&imu_dev);

	rc |= inv_imu_edmp_set_frequency(&imu_dev, DMP_EXT_SEN_ODR_CFG_APEX_ODR_200_HZ);

	rc |= inv_imu_set_accel_frequency(&imu_dev, ACCEL_CONFIG0_ACCEL_ODR_200_HZ);

	rc |= inv_imu_set_gyro_frequency(&imu_dev, GYRO_CONFIG0_GYRO_ODR_200_HZ);

	if (rc) return rc;



	/* eDMP RAM maps and schedules are specific to each device.

	 * 片内算法的内存地址和调度表按型号配置。 */

	if (whoami == ICM4560X_ID_45606)

	{

		rc = inv_imu_edmp_init(&imu_dev);

		if (rc) return rc;

		rc = inv_imu_edmp_get_gaf_parameters(&imu_dev, &gaf_params);

		if (rc) return rc;

		gaf_params.pdr_us = ICM4560X_GAF_PERIOD_US;

		rc |= inv_imu_edmp_set_gaf_acc_bias(&imu_dev, acc_bias);

		rc |= inv_imu_edmp_set_gaf_gyr_bias(&imu_dev, gyro_bias, 0, 0);

		rc |= inv_imu_edmp_set_gaf_parameters(&imu_dev, &gaf_params);

		/* Configure the official 200 Hz GAF schedule before enabling eDMP.

		 * 启用 eDMP 前写入官方 200 Hz GAF 调度表。 */

		if (ICM4560X_GAF_PERIOD_US == 5000U)

			rc |= inv_imu_write_sram(&imu_dev, EDMP_GAF_PDR_PARTITION,

			                         sizeof(gaf_partition_200hz), (const uint8_t *)gaf_partition_200hz);

	}

	else

	{

		rc = ICM45608_GAF_Configure(&imu_dev, ICM4560X_GAF_PERIOD_US);

	}

	rc |= inv_imu_adv_disable_wom(&imu_dev);

	rc |= inv_imu_adv_reset_fifo(&imu_dev);

	if (rc) return rc;



	if (whoami == ICM4560X_ID_45606)

	{

		/* Read back GAF's actual gyro integration period for the debug page.

		 * 读取 GAF 实际陀螺积分周期，用于调试页面。 */

		if (inv_imu_read_sram(&imu_dev, EDMP_GAF_CONFIG_GYR_DT_US,

		                      sizeof(g_data.gaf_dt_us), (uint8_t *)&g_data.gaf_dt_us) != 0)

			g_data.gaf_dt_us = 0;

		/* Verify the programmed GAF gyro processing period before enabling it.

		 * 启用 GAF 前读回陀螺处理周期，确认目标周期已写入。 */

		gaf_check_rc = inv_imu_read_sram(&imu_dev, EDMP_GAF_CONFIG_GYR_PDR_US,

		                                  sizeof(gyro_pdr_us), (uint8_t *)&gyro_pdr_us);

		if (ICM4560X_GAF_PERIOD_US == 5000U)

		{

			gaf_check_rc |= inv_imu_read_sram(&imu_dev, EDMP_GAF_PDR_PARTITION,

			                                  sizeof(gaf_partition_read), (uint8_t *)gaf_partition_read);

			if (memcmp(gaf_partition_read, gaf_partition_200hz, sizeof(gaf_partition_read)) != 0)

				gaf_check_rc = -1;

		}

		g_data.gaf_config_ok = (gaf_check_rc == 0 && gyro_pdr_us == ICM4560X_GAF_PERIOD_US);

	}



	/* Start accelerometer and gyroscope with the example's ranges.

	 * 按示例量程启动加速度计和陀螺仪。 */

	rc |= inv_imu_set_accel_fsr(&imu_dev, ACCEL_CONFIG0_ACCEL_UI_FS_SEL_2_G);

	rc |= inv_imu_set_accel_frequency(&imu_dev, ACCEL_CONFIG0_ACCEL_ODR_200_HZ);

	rc |= inv_imu_set_accel_mode(&imu_dev, PWR_MGMT0_ACCEL_MODE_LN);

	rc |= inv_imu_set_gyro_fsr(&imu_dev, GYRO_CONFIG0_GYRO_UI_FS_SEL_500_DPS);

	rc |= inv_imu_set_gyro_frequency(&imu_dev, GYRO_CONFIG0_GYRO_ODR_200_HZ);

	rc |= inv_imu_set_gyro_mode(&imu_dev, PWR_MGMT0_GYRO_MODE_LN);

	if (rc) return rc;

	ICM4560X_Delay_Us(GYR_STARTUP_TIME_US);



	/* Raw sensor data and both GAF channels share the FIFO.

	 * 原始六轴数据和两路姿态数据共同写入 FIFO。 */

	memset(&fifo_config, 0, sizeof(fifo_config));

	fifo_config.base_conf.fifo_mode = FIFO_CONFIG0_FIFO_MODE_SNAPSHOT;

	fifo_config.base_conf.fifo_depth = FIFO_CONFIG0_FIFO_DEPTH_APEX;

	fifo_config.base_conf.fifo_wm_th = 1;

	fifo_config.base_conf.accel_en = INV_IMU_ENABLE;

	fifo_config.base_conf.gyro_en = INV_IMU_ENABLE;

	fifo_config.fifo_wr_wm_gt_th = FIFO_CONFIG2_FIFO_WR_WM_EQ_OR_GT_TH;

	fifo_config.tmst_fsync_en = INV_IMU_ENABLE;

	fifo_config.es0_en = INV_IMU_ENABLE;

	fifo_config.es1_en = INV_IMU_ENABLE;

	fifo_config.es0_6b_9b = FIFO_CONFIG4_FIFO_ES0_9B;

	fifo_config.comp_nc_flow_cfg = FIFO_CONFIG4_FIFO_COMP_NC_FLOW_CFG_DIS;

	fifo_config.gyro_dec = ODR_DECIMATE_CONFIG_GYRO_FIFO_ODR_DEC_1;

	fifo_config.accel_dec = ODR_DECIMATE_CONFIG_ACCEL_FIFO_ODR_DEC_1;

	rc = inv_imu_adv_set_fifo_config(&imu_dev, &fifo_config);

	if (rc) return rc;



	/* Keep the board's active-low INT1 configuration.

	 * 保持主板 INT1 低电平有效的配置。 */

	int_pin_config.int_polarity = INTX_CONFIG2_INTX_POLARITY_LOW;

	int_pin_config.int_mode = INTX_CONFIG2_INTX_MODE_PULSE;

	int_pin_config.int_drive = INTX_CONFIG2_INTX_DRIVE_PP;

	memset(&int_config, INV_IMU_DISABLE, sizeof(int_config));

	int_config.INV_FIFO_THS = INV_IMU_ENABLE;

	rc |= inv_imu_set_pin_config_int(&imu_dev, INV_IMU_INT1, &int_pin_config);

	rc |= inv_imu_set_config_int(&imu_dev, INV_IMU_INT1, &int_config);

	if (whoami == ICM4560X_ID_45608)

		rc |= ICM45608_GAF_Enable(&imu_dev);

	else

	{

		rc |= inv_imu_edmp_enable_gaf(&imu_dev);

		rc |= inv_imu_edmp_enable(&imu_dev);

	}

	imu_ready = (rc == 0);

	if (imu_ready)

	{

		/* Check the written ODR values once; the sample counters measure reception.

		 * 开机读回 ODR 配置，样本计数则反映实际接收速率。 */

		check_rc = inv_imu_read_reg(&imu_dev, ACCEL_CONFIG0, 1, &accel_cfg);

		check_rc |= inv_imu_read_reg(&imu_dev, GYRO_CONFIG0, 1, &gyro_cfg);

		check_rc |= inv_imu_read_reg(&imu_dev, DMP_EXT_SEN_ODR_CFG, 1, &dmp_cfg);

		g_data.odr_config_ok = (check_rc == 0 &&

			(accel_cfg & 0x0FU) == ACCEL_CONFIG0_ACCEL_ODR_200_HZ &&

			(gyro_cfg & 0x0FU) == GYRO_CONFIG0_GYRO_ODR_200_HZ &&

			(dmp_cfg & 0x07U) == DMP_EXT_SEN_ODR_CFG_APEX_ODR_200_HZ);

	}

	return rc;

}



/* The 5 ms control timer polls and processes the available FIFO frames.

 * 5 ms 控制定时器轮询并处理当前 FIFO 数据。 */

int imu_diag_rc, imu_diag_error;
unsigned imu_diag_step, imu_diag_error_step;
uint32_t imu_diag_errors;
static int diag_result(int rc) {
 imu_diag_rc=rc;
 if(rc) {imu_diag_error=rc;imu_diag_error_step=imu_diag_step;imu_diag_errors++;}
 return rc;
}
int ICM4560X_Process(void)

{

	int rc;

	uint16_t fifo_count = 0;

	uint32_t cycle;

	inv_imu_int_state_t int_state;



	imu_diag_step=1;
	if (!imu_ready) return diag_result(INV_IMU_ERROR);

	/* Update once per second even if new GAF frames stop arriving.

	 * 即使没有新帧，也每秒刷新一次统计值。 */

	cycle = DWT->CYCCNT;

	if (!gaf_rate_started)

	{

		gaf_rate_start = cycle;

		gaf_rate_started = 1;

	}

	if (gaf_rate_started && SystemCoreClock != 0U &&

	    (uint32_t)(cycle - gaf_rate_start) >= SystemCoreClock)

	{

		g_data.gaf_rate = gaf_rate_count;

		g_data.gaf_change_rate = gaf_change_count;

		g_data.es0_rate = es0_rate_count;

		g_data.es1_rate = es1_rate_count;

		g_data.accel_rate = accel_rate_count;

		g_data.gyro_rate = gyro_rate_count;

		gaf_rate_count = 0;

		gaf_change_count = 0;

		es0_rate_count = 0;

		es1_rate_count = 0;

		accel_rate_count = 0;

		gyro_rate_count = 0;

		gaf_rate_start = cycle;

	}

	imu_diag_step=2;
	rc = inv_imu_get_int_status(&imu_dev, INV_IMU_INT1, &int_state);

	if (rc) return diag_result(rc);

	if (!int_state.INV_FIFO_THS) return diag_result(0);

	imu_diag_step=3;
	rc = inv_imu_get_frame_count(&imu_dev, &fifo_count);

	if (rc) return diag_result(rc);

	g_data.fifo_frames = fifo_count;

	if (fifo_count == 0) return diag_result(0);

	/* Reject an invalid frame count before reading into the fixed buffer.

	 * 读取前检查帧数，避免超出固定缓冲区。 */

	imu_diag_step=4;
	if (imu_dev.fifo_frame_size == 0 ||

	    fifo_count > sizeof(fifo_data) / imu_dev.fifo_frame_size)

	{

		inv_imu_adv_reset_fifo(&imu_dev);

		return diag_result(INV_IMU_ERROR);

	}

	imu_diag_step=5;
	rc = inv_imu_read_reg(&imu_dev, FIFO_DATA,

	                      fifo_count * imu_dev.fifo_frame_size, fifo_data);

	if (rc) return diag_result(rc);

	imu_diag_step=6;
	rc=inv_imu_adv_parse_fifo_data(&imu_dev, fifo_data, fifo_count);
	return diag_result(rc);

}


/* Stop internal fusion/calibration; raw sensors remain in low-noise mode. */
int ICM4560X_StopCalibration(void) {
 int rc;
 imu_diag_step=8;
 if(g_data.chip_id==ICM4560X_ID_45608) rc=ICM45608_GAF_Stop(&imu_dev);
 else {
  rc=inv_imu_edmp_disable_gaf(&imu_dev);
  rc|=inv_imu_edmp_disable(&imu_dev);
 }
 return diag_result(rc);
}
int ICM4560X_ReadRaw(void) {
 inv_imu_sensor_data_t d;int rc,i;
 imu_diag_step=9;
 rc=inv_imu_get_register_data(&imu_dev,&d);
 if(rc) return diag_result(rc);
 for(i=0;i<3;i++) {
  g_data.raw_accel[i]=d.accel_data[i];
  g_data.raw_gyro[i]=d.gyro_data[i];
  g_data.accel_g[i]=d.accel_data[i]*(2.0f/32768.0f);
  g_data.gyro_dps[i]=d.gyro_data[i]*(500.0f/32768.0f);
 }
 g_data.raw_valid=1;
 return diag_result(0);
}

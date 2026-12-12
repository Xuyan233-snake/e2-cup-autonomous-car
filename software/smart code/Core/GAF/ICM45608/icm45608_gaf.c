#include "icm45608_namespace.h"

#include "icm45608_gaf.h"

#include "imu/inv_imu_edmp.h"



#include <string.h>



static inv_imu_edmp_gaf_outputs_t gaf_output;



/* The board uses six-axis GAF without a magnetometer.

 * 使用六轴姿态解算，不启用磁力计。 */

int ICM45608_GAF_Configure(void *device, uint32_t period_us)

{

	inv_imu_device_t *imu = (inv_imu_device_t *)device;

	inv_imu_edmp_gaf_parameters_t params;

	inv_imu_edmp_powersave_parameters_t power;

	const int32_t acc_bias[3] = { 0, 0, 0 };

	const int16_t gyro_bias[3] = { 0, 0, 0 };

	const int32_t mag_bias[3] = { 0, 0, 0 };

	const int8_t mounting[9] = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };

	int rc;



	memset(&gaf_output, 0, sizeof(gaf_output));

	rc = inv_imu_edmp_init(imu);

	if (rc) return rc;

	rc = inv_imu_edmp_get_gaf_parameters(imu, &params);

	if (rc) return rc;

	/* Use the common GAF period; disable the absent magnetometer.

	 * 使用统一姿态周期，并关闭未使用的磁力计。 */

	params.pdr_us = period_us;

	params.run_spherical = 1;

	params.mag_dt_us = 0;

	rc |= inv_imu_edmp_set_gaf_acc_bias(imu, acc_bias);

	rc |= inv_imu_edmp_set_gaf_gyr_bias(imu, gyro_bias, 0, 0);

	rc |= inv_imu_edmp_set_gaf_mag_bias(imu, mag_bias, 0);

	rc |= inv_imu_edmp_set_gaf_parameters(imu, &params);

	if (rc) return rc;

	/* Gyro on, magnetometer off; output frames are pushed to the FIFO.

	 * 启用陀螺仪、关闭磁力计，姿态结果推送到 FIFO。 */

	rc |= inv_imu_edmp_set_gaf_mode(imu, 1, 0);

	rc |= inv_imu_edmp_get_powersave_parameters(imu, &power);

	if (rc) return rc;

	power.power_save_en = INV_IMU_DISABLE;

	rc |= inv_imu_edmp_set_powersave_parameters(imu, &power);

	rc |= inv_imu_edmp_set_mounting_matrix(imu, mounting);

	rc |= inv_imu_edmp_start_gaf_fifo_push(imu);

	return rc;

}



int ICM45608_GAF_Enable(void *device)

{

	inv_imu_device_t *imu = (inv_imu_device_t *)device;

	int rc = inv_imu_edmp_enable_gaf(imu);

	rc |= inv_imu_edmp_enable(imu);

	return rc;

}



/* Publish a quaternion only after the 45608 reports a complete valid frame.

 * 45608 数据完整且四元数有效时才更新姿态。 */

int ICM45608_GAF_Decode(void *device, const uint8_t es0[9], const uint8_t es1[6],

                        int16_t quat[4], int16_t bias[3], int8_t *accuracy,

                        int8_t *stationary)

{

	int i;

	int valid;

	if (inv_imu_edmp_gaf_decode_fifo((inv_imu_device_t *)device, es0, es1, &gaf_output) != 0)

	{

		memset(&gaf_output, 0, sizeof(gaf_output));

		return 0;

	}

	/* Retain partial output until the last frame is received.

	 * 未接收完的数据保留到下次处理。 */

	if (!gaf_output.frame_complete) return 0;

	valid = gaf_output.grv_quat_valid;

	if (valid)

	{

		for (i = 0; i < 4; i++) quat[i] = gaf_output.grv_quat_q14[i];

		for (i = 0; i < 3; i++)

			bias[i] = gaf_output.gyr_bias_valid ? gaf_output.gyr_bias_q12[i] : 0;

		*accuracy = (gaf_output.gyr_flags_valid && gaf_output.gyr_bias_valid) ? gaf_output.gyr_accuracy_flag : 0;

		*stationary = gaf_output.gyr_flags_valid ? gaf_output.stationary_flag : -1;

	}

	memset(&gaf_output, 0, sizeof(gaf_output));

	return valid;

}


int ICM45608_GAF_Stop(void *device) {
 int rc=inv_imu_edmp_disable_gaf((inv_imu_device_t*)device);
 rc|=inv_imu_edmp_disable((inv_imu_device_t*)device);
 return rc;
}

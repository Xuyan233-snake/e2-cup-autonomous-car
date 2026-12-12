/* One calibration attempt per MCU boot; independent of steering. */
#include "imu_app.h"
#include "i2c.h"
#include "imu_i2c.h"
#include "icm4560x.h"
#include "oled.h"
#include <stdio.h>
#include <string.h>

enum
{
    CALIBRATING,
    READY,
    FAILED,
    TIMEOUT
};

static volatile uint8_t status = FAILED;
static uint32_t started, last_poll, last_frame, previous_count, stable_since;
static uint8_t stable_active, initialized, boot_called, finished, bias_valid;
static float boot_bias[3];
static volatile float control_yaw;
static volatile uint32_t control_stamp;
static volatile uint8_t control_valid;
static uint8_t final_status;

/* 返回当前 IMU 状态字符串，供界面显示。 */
const char *IMU_Status(void)
{
    return status == READY ? "READY" : status == CALIBRATING ? "CAL"
                                   : status == TIMEOUT       ? "TIMEOUT"
                                                             : "ERROR";
}

/* 每次上电仅初始化一次 IMU，并启动校准；后续由 IMU_Poll 推进。 */
void IMU_Init(void)
{
    int rc;
    if (boot_called)
        return;
    boot_called = 1;
    IMU_I2C_ClearDiagnostic();
    imu_diag_rc = imu_diag_error = 0;
    imu_diag_step = imu_diag_error_step = 0;
    imu_diag_errors = 0;
    status = FAILED;
    initialized = 0;
    stable_active = 0;
    previous_count = 0;
    MX_I2C2_Init();
    rc = ICM4560X_Init();
    if (rc)
    {
        imu_diag_rc = imu_diag_error = rc;
        imu_diag_step = imu_diag_error_step = 7;
        imu_diag_errors = 1;
        return;
    }
    initialized = 1;
    started = last_poll = last_frame = HAL_GetTick();
    status = CALIBRATING;
}

/* 结束校准并记录结果；成功时保存三轴零偏，停止校准失败时转为故障状态。 */
static void finish_calibration(uint8_t result)
{
    int i;
    finished = 1;
    final_status = result;
    if (ICM4560X_StopCalibration() != 0)
    {
        status = final_status = FAILED;
        initialized = 0; /* Do not proceed with an unconfirmed stop. */
        return;
    }
    if (result == READY)
    {
        for (i = 0; i < 3; i++)
            boot_bias[i] = g_data.gyr_bias_q12[i] / 4096.0f;
        bias_valid = 1;
    }
    status = result;
}

/* 在主循环调用，内部按至少 5ms 间隔处理校准或读取数据，并发布校正后的转向角速度。 */
void IMU_Poll(void)
{
    uint32_t now = HAL_GetTick();
    if (!initialized || (uint32_t)(now - last_poll) < 5U)
        return;
    last_poll = now;
    if (finished)
    {
        if (ICM4560X_ReadRaw() != 0)
        {
            status = FAILED;
            control_valid = 0;
        }
        else
        {
            uint32_t mask = __get_PRIMASK();
            __disable_irq();
            last_frame = HAL_GetTick();
            status = final_status;
            control_yaw = -(g_data.gyro_dps[2] - boot_bias[2]);
            control_stamp = last_frame;
            control_valid = (status == READY && bias_valid);
            __set_PRIMASK(mask);
        }
        return;
    }
    if (ICM4560X_Process() != 0)
    {
        finish_calibration(FAILED);
        return;
    }
    now = HAL_GetTick();
    if (g_data.gaf_count != previous_count)
    {
        previous_count = g_data.gaf_count;
        last_frame = now;
        if (g_data.grv_valid && g_data.gyr_accuracy == 3 &&
            (g_data.stationary == 1 || g_data.stationary == 2))
        {
            if (!stable_active)
            {
                stable_since = now;
                stable_active = 1;
            }
            if ((uint32_t)(now - stable_since) >= 1000U)
            {
                finish_calibration(READY);
                return;
            }
        }
        else
            stable_active = 0;
    }
    if ((uint32_t)(now - last_frame) >= 500U)
        finish_calibration(FAILED);
    else if ((uint32_t)(now - started) >= 30000U)
        finish_calibration(TIMEOUT);
}

/* 显示 IMU 状态和三轴加速度、角速度，并刷新屏幕。 */
void IMU_Page(void)
{
    char line[24];
    int i;
    memset(OLED_GRAM, 0, sizeof(OLED_GRAM));
    snprintf(line, sizeof(line), "%02X %s C:%d", g_data.chip_id, IMU_Status(), g_data.gyr_accuracy);
    OLED_ShowString(0, 0, (const uint8_t *)line);
    /* Always show the latest stored sensor readings, including on faults.
  * Before the first sample these values are zero; faults may leave old values.
  * A: mg, G: deg/s. Apply the fixed boot bias only after successful calibration. */
    for (i = 0; i < 3; i++)
    {
        float rate = g_data.gyro_dps[i] - (bias_valid ? boot_bias[i] : 0.0f);
        long v, mag;
        v = (long)(rate * 100.0f);
        mag = v < 0 ? -v : v;
        snprintf(line, sizeof(line), "%c%+5ld %c%ld.%02ld", 'X' + i,
                 (long)(g_data.accel_g[i] * 1000.0f), v < 0 ? '-' : '+', mag / 100, mag % 100);
        OLED_ShowString(0, 16 + 16 * i, (const uint8_t *)line);
    }
    OLED_Refresh_Gram();
}

/* 显示 IMU 错误码、处理阶段、数据帧计数及数据更新时间。 */
void IMU_DiagPage(void)
{
    char b[32];
    memset(OLED_GRAM, 0, sizeof(OLED_GRAM));
    snprintf(b, sizeof(b), "RC:%d S:%u", imu_diag_rc, imu_diag_step);
    OLED_ShowString(0, 0, (const uint8_t *)b);
    snprintf(b, sizeof(b), "E:%d S:%u N:%lu", imu_diag_error, imu_diag_error_step, (unsigned long)(imu_diag_errors % 1000));
    OLED_ShowString(0, 16, (const uint8_t *)b);
    snprintf(b, sizeof(b), "F:%u C:%lu", g_data.fifo_frames, (unsigned long)(g_data.gaf_count % 1000000));
    OLED_ShowString(0, 32, (const uint8_t *)b);
    if (initialized)
        snprintf(b, sizeof(b), "AGE:%lu ms", (unsigned long)(HAL_GetTick() - last_frame));
    else
        snprintf(b, sizeof(b), "AGE:-- INIT FAIL");
    OLED_ShowString(0, 48, (const uint8_t *)b);
    OLED_Refresh_Gram();
}

/* 显示最近一次 I2C 错误及总线状态，便于定位通信故障。 */
void IMU_I2CPage(void)
{
    char b[24];
    IMU_I2C_Diagnostic d = imu_i2c_last_error;
    memset(OLED_GRAM, 0, sizeof(OLED_GRAM));
    snprintf(b, sizeof(b), "H:%u LAST:%u", imu_i2c_last_status, d.status);
    OLED_ShowString(0, 0, (const uint8_t *)b);
    if (!d.valid)
        OLED_ShowString(0, 16, (const uint8_t *)"NO I2C ERROR");
    else
    {
        snprintf(b, sizeof(b), "ERR:%08lX", (unsigned long)d.error);
        OLED_ShowString(0, 16, (const uint8_t *)b);
        snprintf(b, sizeof(b), "%c:%02X LEN:%u", d.write ? 'W' : 'R', d.reg, d.length);
        OLED_ShowString(0, 32, (const uint8_t *)b);
        snprintf(b, sizeof(b), "B:%u CL:%u DA:%u", (d.sr2 & I2C_SR2_BUSY) ? 1u : 0u, d.scl, d.sda);
        OLED_ShowString(0, 48, (const uint8_t *)b);
    }
    OLED_Refresh_Gram();
}

/* ISR-safe published sample; no bus transactions in the controller. */
/* 读取已发布的角速度，单位 deg/s、右转为正；返回非零才有效，超过 30ms 判为过期。rate 必须有效，不访问总线。 */
uint8_t IMU_GetYawRate(float *rate)
{
    uint32_t mask = __get_PRIMASK();
    uint8_t valid;
    __disable_irq();
    valid = control_valid && (uint32_t)(HAL_GetTick() - control_stamp) <= 30U;
    *rate = control_yaw;
    __set_PRIMASK(mask);
    return valid;
}

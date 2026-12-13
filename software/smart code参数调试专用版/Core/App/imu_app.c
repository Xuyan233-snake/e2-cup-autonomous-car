/* 每次上电只尝试一次校准，与转向使能独立。 */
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
static uint32_t started, last_frame, previous_count, stable_since;
static uint8_t stable_active, initialized, boot_called, finished, bias_valid;
static float boot_bias[3];
static volatile float control_yaw;
static volatile uint32_t control_stamp;
static volatile uint8_t control_valid;
static uint8_t final_status;

/* 返回当前惯性传感器状态文字。 */
const char *IMU_Status(void)
{
    return status == READY         ? "READY"
           : status == CALIBRATING ? "CAL"
           : status == TIMEOUT     ? "TIMEOUT"
                                   : "ERROR";
}

/* 每次上电初始化一次并开始校准，由 PendSV 推进后续处理。 */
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
    started = last_frame = HAL_GetTick();
    status = CALIBRATING;
}

/* 结束校准，成功时保存零偏；停止校准失败时标记故障。 */
static void finish_calibration(uint8_t result)
{
    int i;
    finished = 1;
    final_status = result;
    if (ICM4560X_StopCalibration() != 0)
    {
        status = final_status = FAILED;
        initialized = 0; /* 未确认停止校准时，不继续运行。 */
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

/* 仅在 PendSV 中读取 IMU。TIM7 可抢占采集，使用最近一次发布的角速度。 */
void IMU_Tick5ms(void)
{
    uint32_t now = HAL_GetTick();
    if (!initialized)
        return;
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
            if ((uint32_t)(now - stable_since) >= IMU_STABLE_MS)
            {
                finish_calibration(READY);
                return;
            }
        }
        else
            stable_active = 0;
    }
    if ((uint32_t)(now - last_frame) >= IMU_FRAME_TIMEOUT_MS)
        finish_calibration(FAILED);
    else if ((uint32_t)(now - started) >= IMU_CAL_TIMEOUT_MS)
        finish_calibration(TIMEOUT);
}

/* 显示状态、加速度和角速度。 */
void IMU_Page(void)
{
    char line[24];
    int i;
    memset(OLED_GRAM, 0, sizeof(OLED_GRAM));
    snprintf(line, sizeof(line), "%02X %s C:%d", g_data.chip_id, IMU_Status(), g_data.gyr_accuracy);
    OLED_ShowString(0, 0, (const uint8_t *)line);
    /* 始终显示最近保存的数据；首次采样前为零，故障时可能保留旧值。加速度单位为毫重力加速度，角速度单位为度每秒；仅校准成功后扣除零偏。 */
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

/* 显示诊断信息和样本时间间隔。 */
void IMU_DiagPage(void)
{
    char b[32];
    memset(OLED_GRAM, 0, sizeof(OLED_GRAM));
    snprintf(b, sizeof(b), "RC:%d S:%u", imu_diag_rc, imu_diag_step);
    OLED_ShowString(0, 0, (const uint8_t *)b);
    snprintf(b, sizeof(b), "E:%d S:%u N:%lu", imu_diag_error, imu_diag_error_step,
             (unsigned long)(imu_diag_errors % 1000));
    OLED_ShowString(0, 16, (const uint8_t *)b);
    snprintf(b, sizeof(b), "F:%u C:%lu", g_data.fifo_frames,
             (unsigned long)(g_data.gaf_count % 1000000));
    OLED_ShowString(0, 32, (const uint8_t *)b);
    if (initialized)
        snprintf(b, sizeof(b), "AGE:%lu ms", (unsigned long)(HAL_GetTick() - last_frame));
    else
        snprintf(b, sizeof(b), "AGE:-- INIT FAIL");
    OLED_ShowString(0, 48, (const uint8_t *)b);
    OLED_Refresh_Gram();
}

/* 显示最近一次总线错误及状态。 */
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

/* 中断内只读取已发布的数据，控制器不执行总线传输。 */
/* 读取已发布的角速度，右转为正，单位为度每秒；返回非零表示有效，输出指针必须有效，不访问总线。 */
uint8_t IMU_GetYawRate(float *rate)
{
    uint32_t mask = __get_PRIMASK();
    uint8_t valid;
    __disable_irq();
    valid = control_valid && (uint32_t)(HAL_GetTick() - control_stamp) <= IMU_SAMPLE_MAX_AGE_MS;
    *rate = control_yaw;
    __set_PRIMASK(mask);
    return valid;
}

/* 读取样本时间间隔用于停车诊断，不访问总线。 */
uint32_t IMU_ControlAgeMs(void)
{
    uint32_t mask = __get_PRIMASK();
    uint32_t age;
    __disable_irq();
    age = HAL_GetTick() - control_stamp;
    __set_PRIMASK(mask);
    return age;
}

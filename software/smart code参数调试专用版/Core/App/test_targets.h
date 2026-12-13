#ifndef TEST_TARGETS_H
#define TEST_TARGETS_H

/* 八种调试模式的上电默认值。修改后重新编译、下载。
 * OLED 只显示数据，各模式转速独立。PID 增益和控制限幅见 pid.h。
 * RPM 指减速后车轮每分钟转数。前进转速建议填写 1~299。
 * 距离单位 mm，角度单位 °，角速度单位 °/s。右转为正，左转为负。
 */

/* 1 左轮、2 右轮：仅指定轮运行速度 PI，另一轮 PWM 为 0。 */
#define TEST_LEFT_RPM           120.0f
#define TEST_RIGHT_RPM          120.0f

/* 3 双轮：左右轮分别闭环，目标转速相同。 */
#define TEST_SPEED_RPM          120.0f

/* 4 角速度环：基础转速 0 表示原地旋转，1~299 表示行进中转弯。 */
#define TEST_RATE_BASE_RPM        0.0f
#define TEST_RATE_DPS            60.0f  /* -250~250 */

/* 5 转向环：以灰度误差为 0 为目标，设置巡线基础转速。 */
#define TEST_LINE_RPM           120.0f

/* 6 手推标定：长按清零并滑行，沿直线向前推下方指定距离，再长按锁定。
 * 仅作为尺量参考，不限制累计距离。ERR = 双轮平均里程 - 参考距离。
 * K = 参考距离 / 双轮平均里程。多次复测后手动填入模式 7 的 SCALE。
 */
#define TEST_METER_MM          1000.0f  /* 正值，仅在此处修改 */

/* 7 位置环：从启动点向前行驶，接近目标时由位置环减速。
 * 修正系数 = 模式 6 尺量距离 / 屏幕最终里程，两者使用相同单位。
 * 例如尺量 1000 mm、屏显 1010 mm，填 0.9901f。
 */
#define TEST_POSITION_MM       1000.0f  /* 10~9999 */
#define TEST_POSITION_MAX_RPM   120.0f  /* 前进转速上限 */
#define TEST_POSITION_SCALE       1.0f  /* 0.001~3.000 */

/* 8 角度环：从启动时的朝向原地转动，90 为右转直角，-90 为左转直角。 */
#define TEST_ANGLE_DEG           90.0f  /* -360~360 */

#endif

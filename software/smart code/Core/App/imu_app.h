#pragma once
#include "main.h"
void IMU_Init(void);
void IMU_Poll(void);
void IMU_Page(void);
const char *IMU_Status(void);

void IMU_DiagPage(void);

void IMU_I2CPage(void);

uint8_t IMU_GetYawRate(float *rate);

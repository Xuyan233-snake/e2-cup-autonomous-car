#include "square.h"
#include "menu.h"
#include "main.h"
#include "oled.h"
#include "gray_display.h"
#include "imu_app.h"
#include "pid.h"
#include "gray.h"
#include <stdio.h>
#include <string.h>
/* 按键低电平有效；松手产生短按，达到长按阈值后只触发一次。 */
static unsigned page, cursor, loop, detail;
static uint8_t raw_prev=1, stable=1, held;
static uint32_t changed, pressed, last_draw;
enum { HOME, GRAY, ENCODER, TRACK, IMU, LOOPS, PARAM, SQUARE };
static const char *loops[]={"Steering PD","Yaw rate PI","Speed PI","Back"};

/* 按键消抖：返回0表示无事件，1表示短按松手，2表示一次长按。 */
static int key(void)
{
    uint32_t now = HAL_GetTick();
    uint8_t raw = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_0);
    if (raw != raw_prev)
    {
        raw_prev = raw;
        changed = now;
    }
    if (raw != stable && now - changed >= MENU_DEBOUNCE_MS)
    {
        stable = raw;
        if (!stable)
        {
            pressed = now;
            held = 0;
        }
        else if (!held)
            return 1;
    }
    if (!stable && !raw && !held && now - pressed >= MENU_LONG_PRESS_MS)
    {
        held = 1;
        return 2;
    }
    return 0;
}

/* 按16像素行距绘制文字，只写显存。 */
static void line(unsigned r, const char *s)
{
    OLED_ShowString(0, r * 16, (const uint8_t *)s);
}

/* Read-only parameter formatting avoids printf floating-point support. */
static void gain_line(unsigned row,const char *name,float v) {
 char b[24]; long n=(long)(v*1000.0f+(v>=0?0.5f:-0.5f));
 unsigned long mag=(unsigned long)(n<0?-n:n);
 snprintf(b,sizeof(b),"%s:%s%lu.%03lu",name,n<0?"-":"",mag/1000,mag%1000);
 line(row,b);
}
static void draw(void) {
 char b[24];unsigned i,n;
 const char *home[]={"Start tracking","Gray monitor","Encoder","PID view","IMU monitor","Start square"};
 Steering_State motor;
 if(page==GRAY) {GrayDisplay_Update();return;}
 if(page==IMU) {IMU_Page();return;}
 memset(OLED_GRAM,0,sizeof(OLED_GRAM));
 Steering_GetState(&motor);
 if(page==HOME || page==LOOPS) {
  for(i=0;i<4;i++) {
   n=cursor/4*4+i;if(n>=(page==HOME?6u:4u))break;
   snprintf(b,sizeof(b),"%c%s",n==cursor?'>':' ',page==HOME?home[n]:loops[n]);line(i,b);
  }
 } else if(page==SQUARE) {
  const char *status[]={"Stopped","Straight","Right turn","Done","IMU stop"};
  snprintf(b,sizeof(b),"Square %u/4",Square_Side);line(0,b);
  line(1,status[Square_Phase]);
  line(2,Square_Phase==SQ_STRAIGHT || Square_Phase==SQ_TURN?"Long: stop":"Long: start");
  line(3,"Short: back/stop");
 } else if(page==TRACK) {
  Gray_State g;float rate;Gray_GetState(&g);
  if(!Steering_Enable) line(0,"STOPPED");
  else if(motor.distance_done) line(0,"DISTANCE DONE");
  else if(motor.corner_state==STEERING_TRACK && !g.valid) line(0,"WAIT: GRAY");
  else if(motor.target_rpm<=0) line(0,"WAIT: RPM=0");
  else if(!IMU_GetYawRate(&rate)) line(0,"WAIT: IMU");
  else line(0,"RUNNING");
  line(2,Steering_Enable?"Long: stop":"Long: start");
  line(3,"Short: back/stop");
 } else if(page==ENCODER) {
  snprintf(b,sizeof(b),"Left: %d RPM",motor.left_rpm);line(0,b);
  snprintf(b,sizeof(b),"Right:%d RPM",motor.right_rpm);line(1,b);
  snprintf(b,sizeof(b),"Dist:%ld mm",(long)motor.distance_mm);line(2,b);
  line(3,"Trip / Long:back");
 } else if(page==PARAM) {
  if(loop==0) {
   line(0,"Steering PD");gain_line(1,"Kp",Steering_Kp);
   gain_line(2,"Kd",Steering_Kd);line(3,"Long: back");
  } else if(loop==1) {
   line(0,"Yaw rate PI");gain_line(1,"Kp",Steering_RateKp);
   gain_line(2,"Ki",Steering_RateKi);line(3,"Long: back");
  } else {
   line(0,detail?"Speed RIGHT PI":"Speed LEFT PI");
   gain_line(1,"Kp",detail?Steering_SpeedRightKp:Steering_SpeedLeftKp);
   gain_line(2,"Ki",detail?Steering_SpeedRightKi:Steering_SpeedLeftKi);
   snprintf(b,sizeof(b),"Target:%d RPM",motor.target_rpm);line(3,b);
  }
 }
 OLED_Refresh_Gram();
}

/* 初始化按键及首页，安排首次立即刷新。 */
void Menu_Init(void)
{
    GPIO_InitTypeDef io = {0};
    __HAL_RCC_GPIOE_CLK_ENABLE();
    io.Pin = GPIO_PIN_0;
    io.Mode = GPIO_MODE_INPUT;
    io.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOE, &io);
    page = HOME;
    cursor = 0;
    last_draw = HAL_GetTick() - MENU_REFRESH_MS;
}

/* Short cycles, long selects. PID pages never write control parameters. */
void Menu_Poll(void) {
 int e=key();
 if(page==SQUARE && e) {
  if(e==1){Square_Stop();page=HOME;cursor=5;}
  else if(Square_Phase==SQ_STRAIGHT || Square_Phase==SQ_TURN) Square_Stop();
  else Square_Start();
 } else if(page==TRACK && e) {
  if(e==2) Steering_SetEnabled(!Steering_Enable);
  else {Steering_SetEnabled(0);page=HOME;cursor=0;}
 } else if(Steering_Enable && e) {
  Steering_SetEnabled(0);page=HOME;cursor=0;
 } else if(e) {
  if(page==HOME) {
   if(e==1)cursor=(cursor+1)%6;
   else switch(cursor) {
    case 0:page=TRACK;break;
    case 1:page=GRAY;break;
    case 2:page=ENCODER;break;
    case 3:page=LOOPS;cursor=0;break;
    case 4:page=IMU;break;
    case 5:page=SQUARE;Square_Start();break;
   }
  } else if(page==LOOPS) {
   if(e==1)cursor=(cursor+1)%4;
   else if(cursor==3){page=HOME;cursor=3;}
   else {loop=cursor;detail=0;page=PARAM;}
  } else if(page==PARAM) {
   if(e==2){page=LOOPS;cursor=loop;}
   else if(loop==2)detail^=1u;
  } else if(e==2) {
   cursor=page==ENCODER?2u:page==IMU?4u:1u;page=HOME;
  }
 }
 if((e && !((page==IMU || page==GRAY || page==ENCODER) && e==1)) ||
    HAL_GetTick()-last_draw>=MENU_REFRESH_MS) {
  last_draw=HAL_GetTick();draw();
 }
}

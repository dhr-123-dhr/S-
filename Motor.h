#ifndef __Motor_H
#define __Motor_H
#define STEP_ANGLE 1.8
#define MAX_speed 2200.0f
#define MICRO_STEP 16
#define MAX_Accel 5000.0f
#define MAX_JERK 20050.0f
#include <stdint.h>
typedef enum{
	STOP,
	ACCEL_JERK_UP,
	ACCEL_CONST,//恒加速
	ACCEL_JERK_DOWN,//减加速
	CONST_SPEED,//恒速
	DECEL_JERK_UP,
	DECEL_CONST,
	DECEL_JERK_DOWN
}MotionState;

typedef struct {
	MotionState state;
	float current_speed ;
	float current_accel ;
	float target_steps ;
	float current_steps ;
	uint32_t arr_val ;
	uint32_t tick_cnt ;//滴答定时器
	const uint32_t update_freq ;//更新
}StepperCtrl;
void Stepper_Start(float target_steps, uint8_t direction);
void SysTick_Configuration(void);
void Stepper_UpdateSpeed(void);
#endif

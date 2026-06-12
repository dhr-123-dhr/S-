#include "Motor.h"
#include "main.h"
	StepperCtrl stepper = {
 .state = STOP,
 .current_speed = 0.0f,
 .current_accel = 0.0f,
 .target_steps = 0.0f,
 .current_steps = 0.0f,
 .update_freq = 1000,
};
extern TIM_HandleTypeDef htim3;
//S型电机启动算法
void Stepper_UpdateSpeed(void)
{
	if (stepper.state == STOP)
		return;
	float dt = 1.0f / stepper.update_freq;
  float remaining_steps = stepper.target_steps-stepper.current_steps;
	float speed_sq = stepper.current_speed * stepper.current_speed;
	float required_decel_steps = speed_sq / (2 * MAX_Accel);//匀减速所用步骤v2-v02=2ax
	//加速阶段
	if(stepper.current_speed < MAX_speed && remaining_steps > required_decel_steps){
	
		switch (stepper.state){
			case ACCEL_JERK_UP :
				stepper.current_accel += MAX_JERK *dt;
			  if(stepper.current_accel >= MAX_Accel)
				{
					stepper.current_accel = MAX_Accel;
					stepper.state = ACCEL_CONST;//恒加速
				}
				break;
			case ACCEL_CONST :
				if(stepper.current_speed + stepper.current_accel * dt >= MAX_speed)//预测下一阶段速度
				{
					stepper.state = ACCEL_JERK_DOWN;//收力
				}
				break;
		  case ACCEL_JERK_DOWN :
				stepper.current_accel -= MAX_JERK * dt;
			if(stepper.current_accel <= 0)
			{
			stepper.current_accel = 0;
			stepper.current_speed = MAX_speed;
			stepper.state = CONST_SPEED;//恒速
			}
		  break;
		}
	}
 else if (remaining_steps <= required_decel_steps){
 //减速阶段
   switch (stepper.state)
	 {
		 case CONST_SPEED :
		 case ACCEL_JERK_DOWN :
			 stepper.current_accel = -MAX_JERK * dt;
		   stepper.state = DECEL_JERK_UP;//负加速度的加加速度
		 break;
		 case DECEL_JERK_UP :
			 stepper.current_accel -= MAX_JERK * dt;
		 if(stepper.current_accel <= -MAX_Accel)
		 {
		 stepper.current_accel = -MAX_Accel;
		 stepper.state = DECEL_CONST;//恒减速阶段
		 }
		 break;
		 case DECEL_CONST :
		 if(stepper.current_speed + stepper.current_accel * dt <= 0)
		 {
		 stepper.state = DECEL_JERK_DOWN;//收力
		 }
		 break;
		 case DECEL_JERK_DOWN :
			 
		 stepper.current_accel += MAX_JERK * dt;
		 if(stepper.current_accel >= 0)
		 {
		 stepper.current_accel = 0;
		 stepper.current_speed = 0;
		 stepper.state = STOP;
		 HAL_TIM_PWM_Stop(&htim3,TIM_CHANNEL_1);//关闭PWM
		 HAL_GPIO_WritePin(GPIOA,GPIO_PIN_4,GPIO_PIN_SET);//EN关闭使能
		 return;		 
		 }
		 break;
	 }
	 }
  stepper.current_speed += stepper.current_accel * dt ;
	if(stepper.current_speed < 0) {stepper.current_speed = 0;}
	stepper.current_steps += stepper.current_speed * dt ;
	if(stepper.current_speed > 0){
  float period = 1.0f / stepper.current_speed;
  uint32_t arr_val = (uint32_t)(period * 1e6f);
	__HAL_TIM_SET_AUTORELOAD(&htim3,arr_val-1);
	__HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_1,arr_val / 2);
	HAL_TIM_PWM_Start(&htim3,TIM_CHANNEL_1);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
	}
}

//启动
void Stepper_Start(float target_steps, uint8_t direction) {
    stepper.target_steps = target_steps; 
    stepper.current_steps = 0.0f; 
    stepper.current_speed = 0.0f; 
    stepper.current_accel = 0.0f; 
    stepper.state = ACCEL_JERK_UP; 

    if (direction == 0) {//dir
        HAL_GPIO_WritePin(GPIOA,GPIO_PIN_7,GPIO_PIN_SET);
    } else {
        HAL_GPIO_WritePin(GPIOA,GPIO_PIN_7,GPIO_PIN_RESET); 
    }
}
//中断函数，更新电机参数
void SysTick_Configuration(void) {
    SysTick_Config(SystemCoreClock / 1000);//1ms更新一次
}




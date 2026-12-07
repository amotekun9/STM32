#include "bsp_timer.h"
#include "spindle_coder.h"
#include "selvage_driver.h"
#include "vfd_driver.h"
#include "bsp_usart.h"
#include "bsp_rs485.h"
#include "biss_coder.h"
#include "canopen.h"
#include "scissor_driver.h"
#include "pinch_driver.h"

extern CIA402_Node_t g_servo_node_1,g_servo_node_2;

static uint8_t send_can_cnt = 0;
int32_t actual_selvage_delta = 0;
int32_t into_send_selvage_delta = 0;
int32_t left_targe_speed_main_debug = 0;
int32_t right_targe_speed_main_debug = 0;
bool scissor_stop = 0;
	
void bsp_TIM6_Base_Start_IT(void)
{
    HAL_TIM_Base_Start_IT(&BASIC_TIM6_HANDLE);
}

void bsp_TIM7_Base_Start_IT(void)
{
    HAL_TIM_Base_Start_IT(&BASIC_TIM7_HANDLE);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	if (htim->Instance == BASIC_TIM6)
	{
		Coder_Callback();
		static bool last_run_sta = 0;
		int32_t base_vel;
		int32_t low_speed_left_comp_vel,high_speed_left_comp_vel,low_speed_right_comp_vel,high_speed_right_comp_vel;
		bool now_run_sta = (encoder_abs_rpm != 0) ? 1 : 0;
		
		send_can_cnt ++;
		base_vel = (int32_t)encoder_rmp * 20;
		low_speed_left_comp_vel = z_flag_left_delta_pos * 0.4;
		low_speed_right_comp_vel = z_flag_right_delta_pos * 0.4;
		high_speed_left_comp_vel = z_flag_left_delta_pos;
		high_speed_right_comp_vel = z_flag_right_delta_pos;
		left_targe_speed_main_debug = base_vel - high_speed_left_comp_vel;
		right_targe_speed_main_debug = -(base_vel - high_speed_right_comp_vel);

		if (send_can_cnt==1)
		{
			CAN_TX_Process();
			send_can_cnt = 0;
		}

		if (now_run_sta ==1)
		{
			if (encoder_abs_rpm > 100)
			{
				CANopen_SendRxPDO1_OnlyTargetVel(&g_servo_node_1, base_vel - high_speed_left_comp_vel);
				CANopen_SendRxPDO1_OnlyTargetVel(&g_servo_node_2, -(base_vel - high_speed_right_comp_vel));
			}
			else
			{
				CANopen_SendRxPDO1_OnlyTargetVel(&g_servo_node_1, base_vel - low_speed_left_comp_vel);
				CANopen_SendRxPDO1_OnlyTargetVel(&g_servo_node_2, -(base_vel - low_speed_right_comp_vel));
			}
			into_send_selvage_delta+=2;
		}
		
	    if(now_run_sta != last_run_sta)
	    {
	        if(now_run_sta == 0)	//主轴从运行到停止
	        {
			    CANopen_SendRxPDO1_OnlyTargetVel(&g_servo_node_1, 0);
			    CANopen_SendRxPDO1_OnlyTargetVel(&g_servo_node_2, 0);
				into_send_selvage_delta+=2;
	        }
	        else	//主轴从停止变为运行态
	        {
	        	scissor_stop = 1;
				scissor_open_trig(2000);
	        }
	        last_run_sta = now_run_sta;                    // 更新状态记录
	    }
		
		scissor_window_check(2000,32);
		
		/* 处理电子夹纱器请求 */
		Pinch_Motor_task(); //夹持电机任务，处理主机请求; 
	}
	
	if (htim->Instance == BASIC_TIM7)
	{
		Z_pulse_Output();                 //Z脉冲输出，拉低PD9s
	}
}

/**
  * @brief ：
  * 想进该中断必须在stm32f1xx_it.c中的SysTick_Handler中调用HAL_SYSTICK_IRQHandler();
  */
void HAL_SYSTICK_Callback(void)
{
    
}


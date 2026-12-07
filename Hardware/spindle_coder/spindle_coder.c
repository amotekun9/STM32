#include "spindle_coder.h"
#include "math.h"
#include "bsp_delay.h"
#include "tpc_slave.h"
#include "scissor_driver.h"
#include <stdlib.h>
#include "bsp_timer.h"
#include <stdbool.h>

extern TIM_HandleTypeDef htim4;
extern TIM_HandleTypeDef htim7;
extern UploadData_t g_upload_data;
extern CIA402_Node_t g_servo_node_1,g_servo_node_2;
static Coder_t coder;	// 编码器结构体：存放脉冲、原始速度、滤波后速度
static int16_t enc_last = 0;	// 上一次采样的TIM4计数器值，用于计算delta
static int16_t save_last = 0;

int32_t encoder_cnt = 0;	// 单圈脉冲计数（和coder.pos同步）
int32_t encoder_abs_rpm = 0;	// 主轴转速 rpm
int32_t encoder_rmp = 0;
int32_t encoder_angle = 0;	// 单圈角度，单位：0.1°，0~3599 代表0.0~359.9°
uint8_t encoder_z_flag = 0;	// Z相标记：1表示收到Z脉冲，等待采样点清零
uint8_t pinch_z_flag = 0;	//电子夹辊Z相到位标记
uint16_t target_left_pos = 0;
uint16_t target_right_pos = 0;
int16_t z_flag_left_delta_pos = 0; 
int16_t z_flag_right_delta_pos = 0; 
bool z_flag = 1;
bool main_debug = 0;
int16_t z_flag_left_angle_main_debug = 0; 
int16_t z_flag_right_angle_main_debug = 0; 

volatile uint8_t encoder_z_flag_cnt = 0;	// Z相计数器，记录Z脉冲到来次数，避免误触发
volatile uint8_t z_pulse_busy = 0;	// Z脉冲输出忙标志，避免重复触发

/**
 * @brief 编码器初始化
 * @note 初始化变量、启动TIM4编码器模式、启动TIM6定时采样中断
 */
void Coder_Init(void)
{
    coder.pos = 0;
    coder.speed_raw = 0;
    coder.speed_filt = 0;
    enc_last = (int16_t)__HAL_TIM_GET_COUNTER(&htim4);
    encoder_cnt = 0;
    encoder_abs_rpm = 0;
    encoder_angle = 0;
    encoder_z_flag = 0;
    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_1 | TIM_CHANNEL_2);   // 启动TIM4编码器
}

/**
 * @brief 编码器软件手动清零
 * @note 屏/上位机下发清零指令时调用，重置单圈角度、速度、计数器
 */
void Coder_Reset(void)
{
    __HAL_TIM_SET_COUNTER(&htim4, 0);   // 硬件TIM4计数器清零
    coder.pos = 0;
    coder.speed_raw = 0;
    coder.speed_filt = 0;
    enc_last = 0;
    encoder_cnt = 0;
    encoder_abs_rpm = 0;
    encoder_angle = 0;
    encoder_z_flag = 0;
}

/**
 * @brief Z相外部中断回调函数
 */
void Coder_Z_Phase_Callback(void)
{
    // 关闭TIM6更新中断，临界区保护
    __HAL_TIM_DISABLE_IT(&htim6, TIM_IT_UPDATE);

	// 编码器零点清零（这里就是原来TIM6里面那一堆清零）
	__HAL_TIM_SET_COUNTER(&htim4, 0);
	coder.pos = 0;
	enc_last = 0;
	encoder_angle = 0;
	encoder_z_flag_cnt ++;
	z_flag_left_angle_main_debug = left_rel_pos;
	z_flag_right_angle_main_debug = right_rel_pos;
	
	if (encoder_z_flag_cnt ==2 && z_flag)
	{
		target_left_pos = left_rel_pos;
		target_right_pos = right_rel_pos;
		z_flag = 0;
    }
	else if (encoder_z_flag_cnt == 4)
	{
		z_flag_left_delta_pos = (left_rel_pos%1440 - target_left_pos%1440);
		z_flag_right_delta_pos = -(right_rel_pos%1440 - target_right_pos%1440);
		encoder_z_flag_cnt = 2;
		main_debug = 1;
	}
	if (z_flag_left_delta_pos <-720)
	{
		z_flag_left_delta_pos += 1440;
	}
	else if (z_flag_left_delta_pos > 720)
	{
		z_flag_left_delta_pos -= 1440;
	}
	
    if (z_flag_right_delta_pos <-720)
	{
		z_flag_right_delta_pos += 1440;
	}
	else if (z_flag_right_delta_pos > 720)
	{
		z_flag_right_delta_pos -= 1440;
	}
    encoder_z_flag++;
    pinch_z_flag = 1;
//	LOG_DBG("enc_angle=%d\n", encoder_angle);

    // ============ 新增：PD9输出20ms脉冲 ============
    if(z_pulse_busy == 0)
    {
        z_pulse_busy = 1;
		HAL_GPIO_WritePin(GPIOD, GPIO_PIN_9, GPIO_PIN_RESET); // PD9拉低
        __HAL_TIM_SET_COUNTER(&htim7, 0);
        HAL_TIM_Base_Start_IT(&htim7);
    }
    // ==============================================

    // 打开TIM6中断
    __HAL_TIM_ENABLE_IT(&htim6, TIM_IT_UPDATE);
}

/**
 * @brief TIM6定时中断回调，编码器采样、测速、角度计算
 */
void Coder_Callback(void)
{
    // 读取TIM4编码器当前硬件计数值（16位）
    int16_t enc_now = (int16_t)__HAL_TIM_GET_COUNTER(&htim4);
	
	if (enc_last == 1440)
	{
		enc_last = 0;
	}
	int16_t delta = enc_now - enc_last;
	if (delta == 1440)
	{
		delta = 0;
	}
	int16_t enc_delta = delta;
	if (encoder_z_flag)
	{
//		LOG_DBG("save_last=%d,encoder_z_flag=%d,encoder_z_flag_cnt=%d\n",save_last,encoder_z_flag,encoder_z_flag_cnt);
//		if (delta == 0)
//		{
//			LOG_DBG("checkout/n");
//		}
		delta = enc_now;
		encoder_z_flag = 0;
		if (encoder_z_flag_cnt != 1)
		{
			if (delta <=0 && save_last<0)
			{
				if (save_last >=-720)
				{
					enc_delta = delta - save_last;
				}
				else
				{
					if (delta <= -720)
					{
						enc_delta = delta - save_last;
						enc_now = 0;
					}
					else
					{
						enc_delta = -1440 - save_last +delta; 
					}
				}
			}
			else if (delta <0 && save_last >0)
			{
				if ( save_last <= 720)
				{
					enc_delta = delta - save_last;
				}
				else
				{
					enc_delta = delta + save_last -1440;//未验
				}
			}
			else if (delta >0 && save_last<0)
			{
				if (save_last <= -720)
				{
					enc_delta = delta - save_last -1440;
				}
				else
				{
					enc_delta = delta - save_last;
				}
//				sel_delta = delta - save_last;
			}
			else if (delta >=0 && save_last>0)
			{
				if (save_last >=720)
				{
					if (delta != 1440)
					{
						enc_delta = delta + 1440 - save_last;
					}
					else
					{
						enc_delta = delta - save_last;
					}
				}
				else
				{
					enc_delta = delta - save_last;
				}
			}
		}
	}
		
    coder.pos += delta;	// 累加脉冲，记录单圈累计位置
    coder.speed_raw = delta;	// 原始速度：本次采样周期内的脉冲变化量

    enc_last = enc_now;	// 更新本次计数值，作为下一次采样的基准
    save_last = enc_now;
    encoder_cnt = coder.pos;
	
	encoder_rmp = enc_delta*125/(3*CODER_SAMPLE_MS);
	encoder_abs_rpm = abs(encoder_rmp);
	g_upload_data.encoder_rpm_up = encoder_abs_rpm;
	
	/**
	 * 角度计算，输出单位：0.1°
	 * 公式：角度(0.1°) = (pos × 3600) / (4 × P) / 10
	 * 3600：360° × 10，放大10倍，输出0.1°精度
	 * 4：四倍频
	 * P：编码器单圈脉冲
	 * 末尾 /10：还原放大倍数
	 */
    encoder_angle = (coder.pos * 3600L) / (4L * ENC_PULSE_PER_ROUND)/10;
    if(encoder_angle < 0)
    {
        encoder_angle = encoder_angle + 360;
    }
    g_upload_data.encoder_angle_up = encoder_angle;

//	LOG_DBG("enc_now=%d,enc_angle=%d,delta=%d,sel_delta=%d\n", enc_now,encoder_angle,delta,sel_delta);
}

/**
 * @brief EXTI外部中断总回调
 * @param GPIO_Pin 触发中断的引脚号
 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if(GPIO_Pin == GPIO_PIN_12)
    {
        Coder_Z_Phase_Callback();
        return;
    }
}

void Z_pulse_Output(void)
{
    HAL_TIM_Base_Stop_IT(&htim7);
	HAL_GPIO_WritePin(GPIOD, GPIO_PIN_9, GPIO_PIN_SET); // PD9拉高
    z_pulse_busy = 0;
}


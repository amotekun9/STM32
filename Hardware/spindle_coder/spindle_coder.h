#ifndef __SPINDLE_CODER_H
#define __SPINDLE_CODER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"
#include <stdbool.h>

#define CODER_FILTER_K     4        // 编码器速度一阶滤波系数，数值越大滤波越强、响应越慢
#define ENC_PULSE_PER_ROUND 360     // 编码器单圈原始脉冲数（四倍频前）
#define CODER_SAMPLE_MS     1    // 编码器采样周期1ms

/**
 * @brief 编码器数据结构体
 */
typedef struct
{
    int32_t pos;         // 单圈累计脉冲位置
    int32_t speed_raw;   // 原始速度，本次采样间隔脉冲增量
    int32_t speed_filt;  // 滤波平滑后的速度
}Coder_t;

extern int32_t encoder_cnt;        // 主轴脉冲计数，和coder.pos同步
extern int32_t encoder_abs_rpm;         // 主轴转速，单位 rpm
extern int32_t encoder_rmp;         // 主轴转速，单位 rpm
extern int32_t encoder_angle;      // 主轴角度，0~3600，放大10倍，代表0.1°精度
extern uint8_t encoder_z_flag;     // Z相标记位：1=收到Z脉冲，等待采样点清零
extern uint8_t pinch_z_flag;
extern uint16_t tim6_sample_ms;
extern uint16_t target_left_pos,target_right_pos;
extern int16_t z_flag_left_delta_pos,z_flag_right_delta_pos;
extern int32_t left_rel_pos,right_rel_pos;
extern bool main_debug;
extern int16_t z_flag_left_angle_main_debug; 
extern int16_t z_flag_right_angle_main_debug; 

void Coder_Init(void);              // 编码器初始化，启动TIM编码器、TIM6定时采样
void Coder_Reset(void);             // 编码器手动清零，重置位置、角度、速度
void Coder_Callback(void);          // TIM6定时采样回调，计算脉冲、转速、角度
void Coder_Z_Phase_Callback(void);   // Z相中断处理函数，仅置标记，不在中断内清零
void Z_pulse_Output(void);

#ifdef __cplusplus
}
#endif

#endif


#ifndef __BSP_INDICATORLED_H
#define __BSP_INDICATORLED_H

#include "stm32f10x.h"

/* PC13 板载 LED 硬件驱动
 * 低电平点亮; 闪烁节奏由 Service 层的 Task_Indicate 决定
 */

void Indicator_Init(void);      //初始化, 上电默认熄灭
void Indicator_TurnOn(void);    //点亮
void Indicator_TurnOff(void);   //熄灭
void Indicator_Toggle(void);    //翻转当前状态

/* ===== PA4 车头灯（2026-12-08 加）=====
 * 和上面那盏板载灯【相反】：这盏是【高电平点亮】。
 * 由语音「开灯 / 关灯」控制，跟车的启停无关（停车不会把它弄灭）。
 * 为什么放在这个文件：Keil 工程里已经编了这一个 .c，
 * 加在这里就不用往 .uvprojx 里添文件（用户要求不许改 Keil 配置）。 */
void Lamp_Init(void);           //初始化, 上电默认熄灭
void Lamp_TurnOn(void);         //点亮（PA4 拉高）
void Lamp_TurnOff(void);        //熄灭（PA4 拉低）
void Lamp_Toggle(void);         //翻转当前状态

#endif

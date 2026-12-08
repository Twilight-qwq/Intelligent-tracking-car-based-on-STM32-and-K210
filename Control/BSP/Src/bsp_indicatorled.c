#include "bsp_indicatorled.h"

#define LED_PORT    GPIOC
#define LED_PIN     GPIO_Pin_13

void Indicator_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);

    GPIO_InitTypeDef GPIO_InitStruct;
    GPIO_InitStruct.GPIO_Mode  = GPIO_Mode_Out_PP;  //推挽输出
    GPIO_InitStruct.GPIO_Pin   = LED_PIN;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_2MHz;   //PC13 属低功耗引脚, 规格上限 2MHz
    GPIO_Init(LED_PORT, &GPIO_InitStruct);

    Indicator_TurnOff();
}

void Indicator_TurnOn(void)
{
    GPIO_ResetBits(LED_PORT, LED_PIN);//低电平点亮
}

void Indicator_TurnOff(void)
{
    GPIO_SetBits(LED_PORT, LED_PIN);//高电平熄灭
}

void Indicator_Toggle(void)
{
    if (GPIO_ReadOutputDataBit(LED_PORT, LED_PIN) == SET)
    {
        Indicator_TurnOn();
    }
    else
    {
        Indicator_TurnOff();
    }
}


/* =========================================================================
 * PA4 车头灯（2026-12-08 加）
 *
 * 接线：灯的正极经限流电阻接 PA4，负极接 GND。所以 PA4 拉高 = 灯亮。
 * 注意和上面那盏 PC13 板载灯【正好相反】：那盏是低电平亮。
 *
 * PA4 的状态：翻遍整个工程，没有别的代码用它（不是 SPI1 的 NSS，
 * 本工程没开 SPI1；ADC 也没用），所以不会抢引脚。
 *
 * 这盏灯只由语音「开灯 / 关灯」控制，停车、按键、蓝牙都不会碰它。
 * ========================================================================= */
#define LAMP_PORT   GPIOA
#define LAMP_PIN    GPIO_Pin_4

void Lamp_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    GPIO_InitTypeDef GPIO_InitStruct;
    GPIO_InitStruct.GPIO_Mode  = GPIO_Mode_Out_PP;  //推挽输出: 拉高拉低都有力气
    GPIO_InitStruct.GPIO_Pin   = LAMP_PIN;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_2MHz;   //驱动 LED 用不着快沿, 慢一点干扰小
    GPIO_Init(LAMP_PORT, &GPIO_InitStruct);

    Lamp_TurnOff();                                  //上电默认熄灭
}

void Lamp_TurnOn(void)
{
    GPIO_SetBits(LAMP_PORT, LAMP_PIN);      //高电平点亮
}

void Lamp_TurnOff(void)
{
    GPIO_ResetBits(LAMP_PORT, LAMP_PIN);    //低电平熄灭
}

void Lamp_Toggle(void)
{
    if (GPIO_ReadOutputDataBit(LAMP_PORT, LAMP_PIN) == SET)
    {
        Lamp_TurnOff();
    }
    else
    {
        Lamp_TurnOn();
    }
}

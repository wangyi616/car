#ifndef __BLUETOOTH_H
#define __BLUETOOTH_H

#include "stm32f10x.h"
#include <stdio.h>

/* 初始化 USART1 蓝牙串口 (PA9=TX, PA10=RX, 默认波特率 9600) */
void BT_Init(uint32_t baudrate);

/* 发送字符串给手机蓝牙助手 */
void BT_SendString(const char *str);

/* 在主循环里调用: 解析手机发来的无线指令 */
void BT_Process(void);

#endif

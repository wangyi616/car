#ifndef __OLED_H
#define __OLED_H

#include "stm32f10x.h"

/* 初始化 OLED (使用 PB8=SCL, PB9=SDA 软件 I2C) */
void OLED_Init(void);

/* 清屏 */
void OLED_Clear(void);

/* 在第 Line 行(1~4)、第 Column 列(1~16) 显示一个字符 */
void OLED_ShowChar(uint8_t Line, uint8_t Column, char Char);

/* 在第 Line 行(1~4)、第 Column 列(1~16) 显示字符串 */
void OLED_ShowString(uint8_t Line, uint8_t Column, const char *String);

/* 在第 Line 行(1~4)、第 Column 列(1~16) 显示无符号十进制数 */
void OLED_ShowNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);

/* 在第 Line 行(1~4)、第 Column 列(1~16) 显示带符号十进制数 */
void OLED_ShowSignedNum(uint8_t Line, uint8_t Column, int32_t Number, uint8_t Length);

/* 在指定页(0~7)和像素列(0~127)绘制自定义黑白点阵图 (宽 Width 像素, 高 Pages*8 像素) */
void OLED_DrawBMP(uint8_t Page, uint8_t Col, uint8_t Width, uint8_t Pages, const uint8_t *BMP);

#endif

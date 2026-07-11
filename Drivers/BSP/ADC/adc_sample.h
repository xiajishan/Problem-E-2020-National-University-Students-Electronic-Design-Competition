/**
 ****************************************************************************************************
 * @file        adc_sample.h
 * @author      ALIENTEK
 * @version     V1.0
 * @date        2026-07-05
 * @brief       ADC+TIM3+DMA采样模块头文件
 *              TIM3 TRGO触发ADC1单次转换
 *              DMA1_Stream0循环缓冲区
 *              PC0 = ADC1_INP10 = ADC_CHANNEL_10
 * @license     Copyright (c) 2020-2032, ALIENTEK
 ****************************************************************************************************
 */

#ifndef __ADC_SAMPLE_H
#define __ADC_SAMPLE_H

#include "./SYSTEM/sys/sys.h"

#define FFT_LENGTH  2048

/* Global data buffers */
extern uint16_t adcBuf[FFT_LENGTH];       /* DMA目标缓冲区 (DTCM, 无缓存一致性问题) */
extern float    fftInput[FFT_LENGTH * 2]; /* CMSIS FFT输入 (实部/虚部交错) */
extern float    fftMag[FFT_LENGTH];       /* FFT幅度输出 */

/* BSP接口 */
void BSP_ADC_Init(void);
void BSP_ADC_Start(void);
void BSP_ADC_Stop(void);
uint8_t BSP_ADC_GetFinishFlag(void);
void BSP_ADC_ClearFlag(void);
uint16_t* BSP_ADC_GetBuffer(void);

/* DMA中断处理函数封装 (由stm32h7xx_it.c调用) */
void BSP_ADC_DMA_IRQHandler(void);

#endif

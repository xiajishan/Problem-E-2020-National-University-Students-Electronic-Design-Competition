/**
 ****************************************************************************************************
 * @file        adc_sample.c
 * @author      ALIENTEK
 * @version     V1.0
 * @date        2026-07-05
 * @brief       ADC+TIM3+DMA采样模块
 *
 *   数据流:
 *     TIM3 TRGO(更新事件) --> ADC1单次转换 --> DMA1_Stream0循环模式
 *         |
 *         v
 *     adcBuf[FFT_LENGTH] (DTCM)
 *         |
 *         v  (ConvCpltCallback)
 *     fftInput[FFT_LENGTH*2] (AXI SRAM)
 *         |
 *         v  (主循环)
 *     arm_cfft_f32 --> arm_cmplx_mag_f32 --> THD计算
 *
 *   定时器: TIM3, PSC=0, ARR=2343 --> fs = 240MHz/2344 ~= 102389 Hz
 *   ADC:    ADC1, CH10 (PC0), 12位, 外部触发TIM3 TRGO, 非连续模式
 *   DMA:    DMA1_Stream0, 循环模式, 半字, 极高优先级
 *
 * @license     Copyright (c) 2020-2032, ALIENTEK
 ****************************************************************************************************
 */

#include "./BSP/ADC/adc_sample.h"

/* ------------------------------------------------------------------ */
/* 外设句柄                                                            */
/* ------------------------------------------------------------------ */
static TIM_HandleTypeDef  htim3_adc;    /* TIM3: ADC触发定时器        */
static DMA_HandleTypeDef  hdma_adc1;    /* DMA1_Stream0: ADC DMA      */
ADC_HandleTypeDef  hadc1;               /* ADC1: 公开句柄供停止API使用 */

/* ------------------------------------------------------------------ */
/* 内部标志位                                                          */
/* ------------------------------------------------------------------ */
static volatile uint8_t adc_half_done = 0;  /* 半传输完成标志  */
static volatile uint8_t adc_full_done = 0;  /* 全传输完成标志  */

/* ------------------------------------------------------------------ */
/* 数据缓冲区                                                          */
/* ------------------------------------------------------------------ */
/* AXI SRAM (0x24000000): DMA可访问, 读取时维护缓存一致性 */
uint16_t adcBuf[FFT_LENGTH];

/* AXI SRAM (0x24000000): DMA->CPU拷贝后仅CPU使用, 无缓存一致性问题 */
float fftInput[FFT_LENGTH * 2];
float fftMag[FFT_LENGTH];

/* ------------------------------------------------------------------ */
/* 私有函数声明                                                        */
/* ------------------------------------------------------------------ */
static void ADC_GPIO_Init(void);
static void TIM3_ADC_Init(void);
static void ADC_DMA_Init(void);
static void ADC1_Init(void);

/* ================================================================== */
/*  GPIO初始化: PC0 -> 模拟输入                                        */
/* ================================================================== */
static void ADC_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOC_CLK_ENABLE();

    gpio.Pin  = GPIO_PIN_0;
    gpio.Mode = GPIO_MODE_ANALOG;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOC, &gpio);
}

/* ================================================================== */
/*  TIM3初始化: 基本时基, TRGO = 更新事件                              */
/* ================================================================== */
static void TIM3_ADC_Init(void)
{
    TIM_MasterConfigTypeDef sMasterConfig = {0};

    __HAL_RCC_TIM3_CLK_ENABLE();

    htim3_adc.Instance               = TIM3;
    htim3_adc.Init.Prescaler         = 0;       /* PSC=0, 定时器时钟 = 240MHz */
    htim3_adc.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim3_adc.Init.Period            = 2343;    /* ARR=2343, fs=240M/(0+1)/(2343+1)=102389Hz */
    htim3_adc.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    htim3_adc.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    HAL_TIM_Base_Init(&htim3_adc);

    /* 主模式: TRGO = 更新事件 (无需从模式) */
    sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
    sMasterConfig.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
    HAL_TIMEx_MasterConfigSynchronization(&htim3_adc, &sMasterConfig);
}

/* ================================================================== */
/*  DMA初始化: DMA1_Stream0, 循环模式, 半字, 外设->存储器              */
/* ================================================================== */
static void ADC_DMA_Init(void)
{
    __HAL_RCC_DMA1_CLK_ENABLE();

    hdma_adc1.Instance                 = DMA1_Stream0;
    hdma_adc1.Init.Request             = DMA_REQUEST_ADC1;
    hdma_adc1.Init.Direction           = DMA_PERIPH_TO_MEMORY;
    hdma_adc1.Init.PeriphInc           = DMA_PINC_DISABLE;
    hdma_adc1.Init.MemInc              = DMA_MINC_ENABLE;
    hdma_adc1.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    hdma_adc1.Init.MemDataAlignment    = DMA_MDATAALIGN_HALFWORD;
    hdma_adc1.Init.Mode                = DMA_CIRCULAR;
    hdma_adc1.Init.Priority            = DMA_PRIORITY_VERY_HIGH;
    hdma_adc1.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
    hdma_adc1.Init.FIFOThreshold       = DMA_FIFO_THRESHOLD_FULL;
    hdma_adc1.Init.MemBurst            = DMA_MBURST_SINGLE;
    hdma_adc1.Init.PeriphBurst         = DMA_PBURST_SINGLE;
    HAL_DMA_Init(&hdma_adc1);

    /* 将DMA句柄关联到ADC句柄 */
    __HAL_LINKDMA(&hadc1, DMA_Handle, hdma_adc1);
}

/* ================================================================== */
/*  ADC1初始化: 单通道, TIM3 TRGO触发, 非连续模式                      */
/* ================================================================== */
static void ADC1_Init(void)
{
    ADC_ChannelConfTypeDef sConfig = {0};

    __HAL_RCC_ADC12_CLK_ENABLE();   /* STM32H7: ADC1/2共享时钟 */

    hadc1.Instance                   = ADC1;
    hadc1.Init.ClockPrescaler        = ADC_CLOCK_SYNC_PCLK_DIV4;     /* ADC时钟 = 240/4 = 60MHz */
    hadc1.Init.Resolution            = ADC_RESOLUTION_12B;
    hadc1.Init.ScanConvMode          = ADC_SCAN_DISABLE;             /* 仅单通道 */
    hadc1.Init.EOCSelection          = ADC_EOC_SINGLE_CONV;
    hadc1.Init.LowPowerAutoWait      = DISABLE;
    hadc1.Init.ContinuousConvMode    = DISABLE;                      /* 仅由TIM3触发 */
    hadc1.Init.NbrOfConversion       = 1;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.NbrOfDiscConversion   = 1;
    hadc1.Init.ExternalTrigConv      = ADC_EXTERNALTRIG_T3_TRGO;     /* TIM3 TRGO触发 */
    hadc1.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_RISING;
    hadc1.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DMA_CIRCULAR;
    hadc1.Init.Overrun               = ADC_OVR_DATA_OVERWRITTEN;
    hadc1.Init.LeftBitShift          = ADC_LEFTBITSHIFT_NONE;
    hadc1.Init.OversamplingMode      = DISABLE;
    HAL_ADC_Init(&hadc1);

    /* 配置通道: PC0 = ADC1_INP10 = ADC_CHANNEL_10 */
    sConfig.Channel      = ADC_CHANNEL_10;
    sConfig.Rank         = ADC_REGULAR_RANK_1;
    sConfig.SamplingTime = ADC_SAMPLETIME_64CYCLES_5;   /* 64.5 ADC时钟周期 @ 60MHz */
    sConfig.SingleDiff   = ADC_SINGLE_ENDED;
    sConfig.OffsetNumber = ADC_OFFSET_NONE;
    sConfig.Offset       = 0;
    HAL_ADC_ConfigChannel(&hadc1, &sConfig);

    /* ADC自校准 */
    HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED);
}

/* ================================================================== */
/*  HAL_ADC_MspInit: 配置DMA NVIC                                      */
/*  由上述HAL_ADC_Init()调用                                          */
/* ================================================================== */
void HAL_ADC_MspInit(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 1, 0);
        HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
    }
}

/* ================================================================== */
/*  HAL回调函数: 仅设置标志位, 不在中断上下文中执行FFT                  */
/* ================================================================== */
void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        adc_half_done = 1;
    }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    uint32_t i;

    if (hadc->Instance == ADC1)
    {
        /* 使DMA缓冲区D-Cache无效化: CPU必须读取到最新的DMA数据 */
        SCB_CleanInvalidateDCache_by_Addr((uint32_t *)adcBuf, FFT_LENGTH * sizeof(uint16_t));

        /* 将DMA缓冲区数据拷贝到FFT输入数组 (实部=ADC值, 虚部=0) */
        for (i = 0; i < FFT_LENGTH; i++)
        {
            fftInput[2 * i]     = (float)adcBuf[i];
            fftInput[2 * i + 1] = 0.0f;
        }
        adc_full_done = 1;
    }
}

/* ================================================================== */
/*  公开BSP接口                                                        */
/* ================================================================== */

/**
 * @brief  初始化ADC采样系统 (TIM3 + DMA + ADC1)
 * @note   初始化顺序: GPIO -> TIM3 -> DMA -> ADC1
 */
void BSP_ADC_Init(void)
{
    ADC_GPIO_Init();
    TIM3_ADC_Init();
    ADC_DMA_Init();
    ADC1_Init();
}

/**
 * @brief  启动ADC采样
 * @note   先启动ADC+DMA, 再启动TIM3 (准备好触发条件)
 */
void BSP_ADC_Start(void)
{
    adc_half_done = 0;
    adc_full_done = 0;
    HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adcBuf, FFT_LENGTH);
    HAL_TIM_Base_Start(&htim3_adc);
}

/**
 * @brief  停止ADC采样
 */
void BSP_ADC_Stop(void)
{
    HAL_ADC_Stop_DMA(&hadc1);
    HAL_TIM_Base_Stop(&htim3_adc);
}

/**
 * @brief  获取缓冲区满完成标志
 * @retval 1 表示2048采样点缓冲区已就绪
 */
uint8_t BSP_ADC_GetFinishFlag(void)
{
    return adc_full_done;
}

/**
 * @brief  清除完成标志 (在数据处理后调用)
 */
void BSP_ADC_ClearFlag(void)
{
    adc_full_done = 0;
    adc_half_done = 0;
}

/**
 * @brief  获取ADC原始数据缓冲区指针
 * @retval 指向adcBuf[2048]的指针
 */
uint16_t* BSP_ADC_GetBuffer(void)
{
    return adcBuf;
}

/**
 * @brief  DMA中断处理函数封装
 * @note   由stm32h7xx_it.c中的DMA1_Stream0_IRQHandler调用
 */
void BSP_ADC_DMA_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_adc1);
}

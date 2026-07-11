
#include "stdlib.h"
#include "math.h"
#include "./SYSTEM/sys/sys.h"
#include "./SYSTEM/usart/usart.h"
#include "./SYSTEM/delay/delay.h"
#include "./BSP/LED/led.h"
#include "./BSP/KEY/key.h"
#include "./BSP/MPU/mpu.h"
#include "./BSP/LCD/lcd.h"
#include "./BSP/TIMER/btim.h"
#include "./BSP/ADC/adc_sample.h"
#include "./CMSIS/DSP/Include/arm_math.h"
#include "./CMSIS/DSP/Include/arm_const_structs.h"

uint8_t g_timeout;

int main(void)
{
    arm_cfft_instance_f32 cfft;
    uint8_t key, t = 0;
    uint16_t i;
    float dc_offset;
    float fundamental;
    uint16_t fund_bin;
    char buf[50];
    float max_mag;

    sys_cache_enable();                 /* 使能L1缓存（I+D） */
    HAL_Init();                         /* HAL库初始化 */
    sys_stm32_clock_init(240, 2, 2, 4); /* 系统时钟480MHz */
    delay_init(480);                    /* 延时初始化 */
    usart_init(115200);                 /* USART1初始化 */
    mpu_memory_protection();            /* MPU区域配置 */
    led_init();                         /* LED初始化 */
    lcd_init();                         /* LCD初始化 */
    key_init();                         /* 按键初始化 */
    btim_timx_int_init(65535, 240 - 1); /* TIM6基本定时器（1MHz） */

    /* 初始化ADC采样系统（TIM3 + DMA + ADC1） */
    BSP_ADC_Init();

    /* 初始化CMSIS-DSP FFT，2048点 */
    cfft = arm_cfft_sR_f32_len2048;

    /* LCD标题界面 */
    lcd_show_string(30, 50,  240, 16, 16, "2020 Contest E",   RED);
    lcd_show_string(30, 70,  240, 16, 16, "THD Measurement",   RED);
    lcd_show_string(30, 110, 240, 16, 16, "KEY0: Start",      RED);
    lcd_show_string(30, 130, 240, 16, 16, "KEY1: Stop",       RED);

    while (1)
    {
        key = key_scan(0);

        if (key == KEY0_PRES)
        {
            lcd_show_string(30, 150, 240, 16, 16, "Sampling...", BLUE);
            BSP_ADC_Start();
        }

        if (key == KEY1_PRES)
        {
            BSP_ADC_Stop();
            lcd_show_string(30, 150, 240, 16, 16, "Stopped     ", BLUE);
        }

        /* 2048采样点帧就绪 */
        if (BSP_ADC_GetFinishFlag())
        {
            BSP_ADC_ClearFlag();

            /* 执行FFT（正向，比特反转输出） */
            arm_cfft_f32(&cfft, fftInput, 0, 1);

            /* 计算幅度谱 */
            arm_cmplx_mag_f32(fftInput, fftMag, FFT_LENGTH);

            /* --- FFT结果分析 --- */
            /* fftMag[0] = 直流分量（@ fs/N * 0 = 50Hz * 0）    */
            /* fftMag[k] = k次频率幅度 @ k * fs/N = k * 50Hz    */
            /* 对于1kHz基频：fund_bin = 1000 / 50 = 20          */

            /* 归一化：除以FFT_LENGTH（CMSIS FFT未归一化） */
            for (i = 0; i < FFT_LENGTH; i++)
            {
                fftMag[i] /= (float)FFT_LENGTH;
            }

            /* 直流偏置 */
            dc_offset = fftMag[0];

            /* 查找基频（搜索bin 10~30，对应500Hz~1500Hz） */
            max_mag = 0.0f;
            fund_bin = 0;
            for (i = 10; i <= 30; i++)
            {
                if (fftMag[i] > max_mag)
                {
                    max_mag = fftMag[i];
                    fund_bin = i;
                }
            }
            fundamental = max_mag;

            /* 显示结果 */
            sprintf(buf, "Fund:%.1fHz", (float)fund_bin * 102389.0f / FFT_LENGTH);
            lcd_show_string(30, 170, 200, 16, 16, buf, BLUE);

            sprintf(buf, "Vpp:%.2fV  ", fundamental * 2.0f * 3.3f / 4096.0f);
            lcd_show_string(30, 190, 200, 16, 16, buf, BLUE);

            sprintf(buf, "DC:%.2fV   ", dc_offset * 3.3f / 4096.0f);
            lcd_show_string(30, 210, 200, 16, 16, buf, BLUE);

            /* --- THD计算（2~5次谐波） --- */
            {
                float thd_sum = 0.0f;
                float thd_val;
                uint8_t h;

                for (h = 2; h <= 5; h++)
                {
                    uint16_t ideal_bin = fund_bin * h;

                    /* 若谐波超过奈奎斯特频率则跳过 */
                    if (ideal_bin >= FFT_LENGTH / 2)
                        break;

                    /* 在理想谐波位置+/-2个bin内搜索峰值 */
                    uint16_t start_bin = (ideal_bin > 2) ? (ideal_bin - 2) : 1;
                    uint16_t end_bin   = (ideal_bin + 2 < FFT_LENGTH / 2) ? (ideal_bin + 2) : (FFT_LENGTH / 2 - 1);

                    float harm_mag = 0.0f;
                    uint16_t j;
                    for (j = start_bin; j <= end_bin; j++)
                    {
                        if (fftMag[j] > harm_mag)
                        {
                            harm_mag = fftMag[j];
                        }
                    }

                    thd_sum += harm_mag * harm_mag;

                    printf("H%d: bin=%d mag=%.2f\r\n", h, ideal_bin, harm_mag);
                }

                if (fundamental > 0.001f)
                {
                    thd_val = sqrtf(thd_sum) / fundamental * 100.0f;
                }
                else
                {
                    thd_val = 0.0f;
                }

                sprintf(buf, "THD:%.2f%%  ", thd_val);
                lcd_show_string(30, 230, 200, 16, 16, buf, RED);

                printf("THD = %.2f%%\r\n", thd_val);
            }

            printf("Fundamental: bin=%d, mag=%.2f\r\n", fund_bin, fundamental);
        }

        delay_ms(10);

        /* LED心跳灯（~500ms周期） */
        t++;
        if ((t % 50) == 0)
        {
            LED0_TOGGLE();
        }
    }
}

/**
 * @brief 使用CubeMX配置STM32G474的ADC，用于定时触发对模拟信号的采样
 * @note CubeMX 配置
 * 0. Pinout & Configuration -> SYS
 *    - VREFBUF Mode: disabled / External Voltage Reference
 * 1. Pinout & Configuration -> ADC1 -> Mode
 *   - IN1: IN1 Single-ended
 *   - IN2: IN2 Single-ended
 *   ...
 *   - Vrefint Channel [*]
 * 2. Pinout & Configuration -> ADC1 -> Configuration -> Parameter Settings
 *   - ADC_Settings
 *     - DMA Continuous Requests: enabled
 *   - ADC_Regular_ConversionMode
 *     - Number of Conversion: n
 *     - Rank 1
 *       - Channel: Channel 1
 *       - Sample Time: 12.5 Cycles
 *     - Rank 2
 *       - Channel: Channel 2
 *       - Sample Time: 12.5 Cycles
 *     ...
 *     - External Trigger Conversion Source: High Resolution Timer Trigger 1 event
 *     - External Trigger Conversion Edge: rising
 *   - ADC_Injected_ConversionMode
 *     - Enable Injected Conversion
 *     - Number of Conversion: 1
 *     - Rank 1
 *       - Channel: Channel Vrefint
 *       - Sample Time: 640.5 Cycles
 *     - External Trigger Conversion Source: High Resolution Timer Trigger 2 event
 *     - External Trigger Conversion Edge: rising
 * 3. ADC1 -> Configuration -> DMA Settings
 *   - Add
 *   - DMA Request: ADC1
 *   - DMA Request Settings
 *     - Mode: Circular
 *     - Data Width: Half Word,Half Word(16-bit)
 * 4. HRTIM1 -> Configuration -> Timer Master(或者别的)
 *   - Compare Unit 3:
 *     - Compare Unit 3 Configuration: Enable
 *     - Compare Value: 2000
 *   - Compare Unit 4:
 *     - Compare Unit 4 Configuration: Enable
 *     - Compare Value: 2000
 * 5. HRTIM1 -> Configuration -> ADC Triggers Configuration
 *   - ADC Trigger 1:
 *     - ADC Trigger 1 Configuration: Enable
 *     - Update Trigger Source: Master Timer
 *     - Trigger Sources Selection: 1
 *       - 1st Trigger Source: master compare 3
 *   - ADC Trigger 2:
 *     - ADC Trigger 2 Configuration: Enable
 *     - Update Trigger Source: Master Timer
 *     - Trigger Sources Selection: 1
 *       - 1st Trigger Source: master compare 4
 *     - Postscaler: 2000 (可选，降低 VREFINT 刷新率)
 * 6. NVIC 注意几个DMA的抢占优先级需一致，否则会竞态
 *    开DMA、注入组的中断
 */
#ifndef __CONFIG_ADC_H__
#define __CONFIG_ADC_H__

#include "mbase.h"
#include "stm32g474xx.h"
#include "stm32g4xx_hal.h"
#include "adc.h"

/********************* USER CONFIG BEGIN *************************/

/**
 * @brief ADC通道数量
 *
 * @note 只统计规则组模拟通道，VREFINT 在注入组，不计入 ADC1_CHANNEL_NUM
 */
#define ADC1_CHANNEL_NUM 3
#define ADC2_CHANNEL_NUM 0
#define ADC3_CHANNEL_NUM 0
#define ADC4_CHANNEL_NUM 0
#define ADC5_CHANNEL_NUM 0

/**
 * @brief 电压参考通道使用注入组
 */
#define ADC_USE_INJECTED_VREFINT 1
#define ADC_VREFINT_HANDLER      ADC1_HANDLER

/**
 * @brief ADC DMA缓冲区类型
 * @arg uint8_t -> byte
 * @arg uint16_t -> half word
 * @arg uint32_t -> word
 */
typedef uint16_t ADC_DMA_Buffer_t;

/********************* USER CONFIG END ***************************/

/**
 * @brief ADC DMA缓冲区
 */

#define ADC_DMA1_BUFFER_OFFSET (0)
#define ADC_DMA2_BUFFER_OFFSET (ADC_DMA1_BUFFER_OFFSET + ADC1_CHANNEL_NUM)
#define ADC_DMA3_BUFFER_OFFSET (ADC_DMA2_BUFFER_OFFSET + ADC2_CHANNEL_NUM)
#define ADC_DMA4_BUFFER_OFFSET (ADC_DMA3_BUFFER_OFFSET + ADC3_CHANNEL_NUM)
#define ADC_DMA5_BUFFER_OFFSET (ADC_DMA4_BUFFER_OFFSET + ADC4_CHANNEL_NUM)

#define ADC_DMA_BUFFER_SIZE (ADC_DMA5_BUFFER_OFFSET + ADC5_CHANNEL_NUM)

extern volatile ADC_DMA_Buffer_t adc_dma_buffer[ADC_DMA_BUFFER_SIZE];


/**
 * @brief ADC句柄
 */
#define ADC1_HANDLER (&hadc1)
#define ADC2_HANDLER (&hadc2)
#define ADC3_HANDLER (&hadc3)
#define ADC4_HANDLER (&hadc4)
#define ADC5_HANDLER (&hadc5)


/**
 * @brief 校准后的ADC引脚上的电压值(mV)
 */
extern volatile Float_t VDDA_mv;
extern volatile Float_t adc_calibrated_mv[ADC_DMA_BUFFER_SIZE];


/**
 * @brief 启动/停止ADC校准及规则组和注入组
 */
void CADC_Start(void);
void CADC_Stop(void);

/**
 * @brief ADC中断回调函数类型
 */
typedef void (*ADC_IT_cbk)(void);

typedef struct {
    ADC_IT_cbk regular_conv_cplt_cbk;
    ADC_IT_cbk injected_conv_cplt_cbk;
} ADC_IT_Callbacks_t;

/**
 * @brief 注册ADC回调
 * @param adc_it_callbacks ADC回调结构体指针
 */
void ADC_IT_Callbacks_Register(ADC_IT_Callbacks_t* adc_it_callbacks);

#endif

/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "hrtim.h"
#include "i2c.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "mbase.h"
#include "config_hrtim.h"
#include "config_adc.h"
#include "cv_cc.h"
#include "kalman.h"
#include "print_adapt.h"
#include "spwm.h"
#include "sin_analyzer.h"
#include "qpr.h"
#include "sin_lut.h"
#include "soft_start.h"
#include "vofa.h"
#include "dc_meter.h"
// #include "oled.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

typedef struct {
    float voltage;
    float current;
    float power;
} Power_t;
volatile Power_t out;


Kalman_Filter_t kalman[5];

#define MASTER_U_RMS_TARGET 24.0f
#define MASTER_DC_BUS_NOM   48.0f
/* 电流幅值指令斜率限制（A/s）。负载突加时电压环输出会跳，但真正送给
 * QPR 的幅值必须斜坡过去；否则 QPR 参考跳变会造成电流冲击。
 * 100 A/s 对应 20 kHz 下每拍 0.005 A。 */
#define MASTER_I_SLEW 100.0f
/* 50 Hz 一个工频周期的采样点数：20 kHz / 50 Hz = 400。
 * 电压环不能等 Sin_Analyzer 锁定才更新，否则上电时电压永远建不起来；
 * 这里用滚动窗口 RMS，从第一拍开始就能闭环。 */
#define MASTER_RMS_WINDOW 400

Sin_Analyzer_t vout_sin_analyzer;
Sin_Analyzer_t iout_sin_analyzer;
PI_t vout_pi_controller;   // 电压外环：rms -> 电流幅值参考
QPR_t iout_pr_controller;  // 电流内环：瞬时电流 -> 调制信号

Soft_Start_t master_soft_start;

volatile float master_u_rms_ref = 0.0f;  // Soft_Start 给出的电压目标 U_ref
volatile float master_i_amp_ref = 0.0f;  // 实际送给 QPR 的电流幅值（限速后）
volatile float master_i_amp_cmd = 0.0f;  // 电压 PI 的原始输出（限速前）
volatile float master_uo_rms    = 0.0f;  // 滚动窗口测到的输出电压 RMS
volatile float master_duty      = 0.5f;

static float master_uo_buf[MASTER_RMS_WINDOW];
static uint32_t master_uo_idx;
static float master_uo_sum_sq;

SPWM_t spwm;
float vout_theta = 0.0f;  // 电流参考相位（离网内部累加；并网改用 PLL theta）

const int FREQ      = 20000;
const int HALF_FREQ = FREQ / 2;
const int REP       = 5000;
const int HALF_REP  = REP / 2;

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/*
 * 主控制器（逆变器 1）VCM 逻辑
 * --------------------------------------------------------------------------
 * 控制结构（始终闭环）：
 *   Soft_Start：直接给电压目标 U_ref（0 → 24 V RMS）；
 *   电压 PI  ：Uo_rms（400 点滚动窗口）→ 电流幅值 i_amp；
 *   电流 QPR ：i_amp*sin(theta) 与 i_o → 调制修正；
 *              → 加 u_o/Udc 前馈 → 限幅 → PWM。
 *   没有开环调制斜坡，也没有开环/闭环切换。
 *
 * 注意：
 *   out.current 是**逆变器支路输出电流 i_o**（滤波电容之后、负载/并联节点之前），
 *   不是电感电流 i_L；电容电流不进入采样反馈。
 *   电流内环 QPR 直接控 i_o；LC 滤波仍在 plant 里，若空载/轻载出现谐振，
 *   再考虑 notch、降低电流环带宽，或加 i_L 传感器做级联；当前不加 C 相关控制。
 *
 * 启动方式：
 *   Soft_Start 直接给电压目标 U_ref；电压 PI + 电流 QPR 始终闭环。
 *   没有 master_run、没有开环/闭环切换；调试只看 VOFA。
 *
 * VOFA 通道：
 *   out.voltage, out.current, Uo_rms, master_i_amp_ref, duty, state,
 *   adc_calibrated_mv[0], adc_calibrated_mv[1]。
 */

/**
 * @brief 设置全桥占空比。
 * @param pwm 0.0~1.0，0.5 为零输出；内部映射到 master CMP1/CMP2。
 * @note  current code uses unipolar PWM: TA1/TB1 由 CMP1/CMP2 互补置位/复位。
 */
void set_pwm(float pwm) {
    CHRTIM_Compare_Set(HRTIM_TIMERINDEX_MASTER, HRTIM_COMPAREUNIT_1, HALF_REP * (1 - pwm));
    CHRTIM_Compare_Set(HRTIM_TIMERINDEX_MASTER, HRTIM_COMPAREUNIT_2, HALF_REP * (1 + pwm));
}

/**
 * @brief 输出置零：占空比 50%，全桥差分输出为 0。
 */
static void master_output_off(void) {
    master_duty = 0.5f;
    set_pwm(master_duty);
}

/**
 * @brief 主控制器复位：清环路、软启动、相位和中间量；输出置零。
 */
static void master_control_reset(void) {
    PI_Reset(&vout_pi_controller, 0.0f);     // 电压外环
    QPR_Reset(&iout_pr_controller, 0.0f);    // 电流内环
    Sin_Analyzer_Reset(&vout_sin_analyzer);  // 电压 RMS / 频率
    Sin_Analyzer_Reset(&iout_sin_analyzer);  // 电流 RMS / 幅值
    Soft_Start_Reset(&master_soft_start);    // 软启动回到 0

    vout_theta       = 0.0f;  // 50 Hz 参考相位
    master_u_rms_ref = 0.0f;  // 电压目标从 0 开始
    master_i_amp_ref = 0.0f;  // 电流幅值参考（限速后）
    master_i_amp_cmd = 0.0f;  // 电压 PI 原始输出（限速前）
    master_uo_rms    = 0.0f;  // 滚动 RMS 清零
    master_uo_idx    = 0;
    master_uo_sum_sq = 0.0f;
    memset(master_uo_buf, 0, sizeof(master_uo_buf));
    master_output_off();
}

static void master_control_isr(void) {
    /*
     * Soft_Start 直接给电压目标 U_ref；电压 PI + 电流 QPR 从第一拍就闭环。
     * 没有 master_run，没有开环/闭环切换。
     */

    // 1. 软启动：U_ref 从 0 斜坡到 24 V RMS（约 0.5 s）
    master_u_rms_ref = Soft_Start_Update(&master_soft_start, MASTER_U_RMS_TARGET);

    // 2. 滚动窗口 RMS：不等 Sin_Analyzer 锁定，低压启动也能闭环
    float uo  = out.voltage;
    float old = master_uo_buf[master_uo_idx];
    master_uo_sum_sq += uo * uo - old * old;
    master_uo_buf[master_uo_idx] = uo;
    master_uo_idx++;
    if (master_uo_idx >= MASTER_RMS_WINDOW) {
        master_uo_idx = 0;
        float mean_sq = master_uo_sum_sq / (float)MASTER_RMS_WINDOW;
        if (mean_sq < 0.0f) {
            mean_sq = 0.0f;
        }
        master_uo_rms = sqrtf(mean_sq);

        // 每工频周期更新一次电压 PI：Uo_rms -> 电流幅值指令
        master_i_amp_cmd = PI_Update(&vout_pi_controller, master_uo_rms, master_u_rms_ref);
    }

    // 3. 电流幅值指令限速 + PI 反算抗饱和
    float i_step  = MASTER_I_SLEW / (float)FREQ;
    float i_delta = master_i_amp_cmd - master_i_amp_ref;
    if (i_delta > i_step) {
        i_delta = i_step;
    }
    else if (i_delta < -i_step) {
        i_delta = -i_step;
    }
    master_i_amp_ref += i_delta;
    if (fabsf(master_i_amp_cmd - master_i_amp_ref) > 1e-6f) {
        PI_Set_Output(&vout_pi_controller, master_i_amp_ref);
    }

    // 4. 电流内环 QPR + 输出电压前馈
    float i_ref = master_i_amp_ref * Sin_Lut_Get(vout_theta);
    float m_qpr = QPR_Update(&iout_pr_controller, out.current, i_ref);
    float m_ff  = out.voltage / MASTER_DC_BUS_NOM;
    float m     = clamp(m_qpr + m_ff, -0.96f, 0.96f);
    master_duty = 0.5f + 0.5f * m;
    set_pwm(master_duty);

    // 5. 50 Hz 参考相位推进；20 kHz / 50 Hz = 400 拍一个周期
    vout_theta += 2.0f * MATH_PI * GRID_FREQUENCY / (float)FREQ;
    if (vout_theta >= 2.0f * MATH_PI) {
        vout_theta -= 2.0f * MATH_PI;
    }
}

/**
 * @brief ADC 规则组转换完成回调（20 kHz）。
 * @note  规则组：UOUT → adc_calibrated_mv[0]，IOUT → adc_calibrated_mv[1]。
 *        这里先做线性拟合，再喂给电压/电流分析器，最后进主控制器 ISR。
 */
volatile bool out_flag        = false;
volatile float vout_dc        = 0.0f;
volatile float vout_ac_rms_mv = 0.0f;  // 输入 ADC mV 的交流 RMS（已扣直流偏置）
void ADC_IT_cbks(void) {

    // 传感器线性拟合：mV → V / A（系数按实际分压/霍尔重新标定）
    out.voltage = adc_calibrated_mv[0] * 0.050659946f - 63.05782475f;
    out.current = adc_calibrated_mv[1] * 0.009803f - 12.2653f;

    // 电压/电流的 RMS、频率、相位（电压外环用 vout）
    Sin_Analyzer_Update(&vout_sin_analyzer, adc_calibrated_mv[0]);
    if (!out_flag) {
        // 输入是带直流偏置的 ADC 电压：rms_total 含直流，扣掉 dc_offset 才是交流 RMS
        float total    = vout_sin_analyzer.out.rms_total;
        vout_dc        = vout_sin_analyzer.out.dc_offset;
        float ac_sq    = total * total - vout_dc * vout_dc;
        vout_ac_rms_mv = (ac_sq > 0.0f) ? sqrtf(ac_sq) : 0.0f;
        out_flag       = true;
    }
    // Sin_Analyzer_Update(&iout_sin_analyzer, out.current);

    // 主控制器状态机 + 电压/电流双环
    // master_control_isr();


    SPWM_Update(&spwm);
    set_pwm(spwm.out.duty);


    static int i = 0;
    if (i >= HALF_FREQ) {
        HAL_GPIO_TogglePin(LED3_GPIO_Port, LED3_Pin);
        i = 0;
    }
    ++i;
}

/**
 * @brief HRTIM repetition event 回调（你原来的重装载回调）。
 */
void repetition_event_cbk(HRTIM_Timer_Index_t TimerIdx) {
    if (TimerIdx == HRTIM_TIMERINDEX_MASTER) {
        static int i = 0;

        if (i >= HALF_FREQ) {
            HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
            i = 0;
        }
        ++i;
    }
}

/**
 * @brief HRTIM CMP4 回调（你原来的计数/分频回调）。
 */
void cmp4_cbk(HRTIM_Timer_Index_t TimerIdx) {
    if (TimerIdx == HRTIM_TIMERINDEX_MASTER) {
        static int i = 0;

        ++i;
        if (i < HALF_FREQ) {
            return;
        }
        i = 0;
    }
}

/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void) {

    /* USER CODE BEGIN 1 */

    /* USER CODE END 1 */

    /* MCU Configuration--------------------------------------------------------*/

    /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
    HAL_Init();

    /* USER CODE BEGIN Init */

    /* USER CODE END Init */

    /* Configure the system clock */
    SystemClock_Config();

    /* USER CODE BEGIN SysInit */

    /* USER CODE END SysInit */

    /* Initialize all configured peripherals */
    MX_GPIO_Init();
    MX_DMA_Init();
    MX_ADC1_Init();
    MX_HRTIM1_Init();
    MX_UART5_Init();
    MX_I2C1_Init();
    /* USER CODE BEGIN 2 */


    // 始终闭环练习值：Kp=0.05、Ki=0.02（每工频周期调用一次，Ki 不乘 dt）。
    // 始终闭环时启动误差由 U_ref 斜坡承担，增益不能沿用“开环启动”的 0.2/0.05。
    PI_Init(&vout_pi_controller, 0.05f, 0.02f, 0.0f, 6.0f, 0.0f);
    QPR_Init(&iout_pr_controller, 0.1f, 10.0f, GRID_FREQUENCY, 5.0f, (Float_t)FREQ, -0.96f, 0.96f, 0.0f);
    Sin_Analyzer_Init(&vout_sin_analyzer, FREQ, GRID_FREQUENCY - 10, GRID_FREQUENCY + 10, 0.1);
    Sin_Analyzer_Init(&iout_sin_analyzer, FREQ, GRID_FREQUENCY - 10, GRID_FREQUENCY + 10, 0.1);

    // 软启动：U_ref 从 0 → 24 V RMS，约 0.5 s
    // 24 V RMS / 0.5 s / 20 kHz = 0.0024 V 每拍
    Soft_Start_Init(&master_soft_start, 0.0024f, 0.0f);

    // Vrefint 注入转换还没完成前，先用标称 VDDA，避免 ADC 校准全 0
    VDDA_mv = 3300.0f;

    SPWM_Init(&spwm, (Float_t)FREQ, GRID_FREQUENCY, 0.95);

    master_control_reset();  // 清环路；Soft_Start 从 0 开始，PI/QPR 始终闭环

    // 规则组 UOUT/IOUT 由 DMA 搬运；Vrefint 注入组慢速更新 VDDA
    ADC_IT_Callbacks_t cbks = {.regular_conv_cplt_cbk = ADC_IT_cbks, .injected_conv_cplt_cbk = NULL};
    ADC_IT_Callbacks_Register(&cbks);

    // ADC1_2 NVIC 已由 CubeMX 在 HAL_ADC_MspInit 里打开，这里不再重复设置
    CADC_Start();

    // 启动 HRTIM：master + Timer A/B；四路输出先保持 50% 零输出
    CHRTIM_Timer_Start(HRTIM_TIMERID_MASTER | HRTIM_TIMERID_TIMER_A | HRTIM_TIMERID_TIMER_B);
    CHRTIM_Output_Start(HRTIM_OUTPUT_TA1 | HRTIM_OUTPUT_TA2 | HRTIM_OUTPUT_TB1 | HRTIM_OUTPUT_TB2);

    // 恢复你原来的 HRTIM 周期/CMP4 回调和中断使能
    HRTIM_IT_Callbacks_t hrtimcbks = {.repetition_event_cbk = repetition_event_cbk, .compare4_cbk = cmp4_cbk};
    CHRTIM_IT_Callbacks_Register(&hrtimcbks);
    CHRTIM_Master_Enable_IT(HRTIM_MDIER_MREPIE | HRTIM_MDIER_MCMP4IE);

    // Soft_Start 直接给 U_ref；ISR 第一拍起 PI/QPR 就闭环，没有切换。

    /* USER CODE END 2 */

    /* Infinite loop */
    /* USER CODE BEGIN WHILE */
    while (1) {
        /* USER CODE END WHILE */

        /* USER CODE BEGIN 3 */
        // 无按键/LED/故障逻辑：上电自动软启动，建立后自动 RUN。
        // VOFA 通道：电压/电流、输出电压 RMS、电流幅值参考、占空比、状态、两路校准 mV
        if (out_flag) {


            Float_t a[] = {
                // out.voltage,
                // out.current,
                // vout_sin_analyzer.out.rms,
                // master_i_amp_ref,
                // master_duty,
                // master_u_rms_ref,  // 软启动给出的 U_ref
                vout_dc,
                vout_ac_rms_mv,  // ADC 电压的交流 RMS，单位 mV
            };
            out_flag = false;
            Vofa_JustFloat(a, numof(a));
        }
    }
    /* USER CODE END 3 */
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void) {
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    /** Configure the main internal regulator output voltage
     */
    HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

    /** Initializes the RCC Oscillators according to the specified parameters
     * in the RCC_OscInitTypeDef structure.
     */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState       = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM       = RCC_PLLM_DIV1;
    RCC_OscInitStruct.PLL.PLLN       = 25;
    RCC_OscInitStruct.PLL.PLLP       = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ       = RCC_PLLQ_DIV2;
    RCC_OscInitStruct.PLL.PLLR       = RCC_PLLR_DIV2;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    /** Initializes the CPU, AHB and APB buses clocks
     */
    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK) {
        Error_Handler();
    }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void) {
    /* USER CODE BEGIN Error_Handler_Debug */
    /* User can add his own implementation to report the HAL error return state */
    __disable_irq();
    while (1) {
    }
    /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
 * @brief  Reports the name of the source file and the source line number
 *         where the assert_param error has occurred.
 * @param  file: pointer to the source file name
 * @param  line: assert_param error line source number
 * @retval None
 */
void assert_failed(uint8_t* file, uint32_t line) {
    /* USER CODE BEGIN 6 */
    /* User can add his own implementation to report the file name and line number,
       ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
    /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

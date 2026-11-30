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
Power_t out;

Kalman_Filter_t kalman[5];

Sin_Analyzer_t vout_sin_analyzer;
Sin_Analyzer_t iout_sin_analyzer;
PI_t vout_pi_controller;   // 电压外环：rms -> 电流幅值参考
QPR_t iout_pr_controller;  // 电流内环：瞬时电流 -> 调制信号

SPWM_t spwm;
float vout_theta = 0.0f;  // 电流参考相位（离网内部累加；并网改用 PLL theta）
float i_amp_ref  = 0.3f;  // 电压外环输出：电流幅值参考(A)

const int FREQ      = 20000;
const int HALF_FREQ = FREQ / 2;
const int REP       = 5000;
const int HALF_REP  = REP / 2;

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

void set_pwm(float pwm) {
    CHRTIM_Compare_Set(HRTIM_TIMERINDEX_MASTER, HRTIM_COMPAREUNIT_1, HALF_REP * (1 - pwm));
    CHRTIM_Compare_Set(HRTIM_TIMERINDEX_MASTER, HRTIM_COMPAREUNIT_2, HALF_REP * (1 + pwm));
}

void ADC_IT_cbks(void) {

    // 拟合
    out.voltage = adc_calibrated_mv[1] * 0.050911f - 63.3028f;
    out.current = adc_calibrated_mv[2] * 0.009803f - 12.2653f;

    // Sin_Analyzer_Update(&vout_sin_analyzer, out.voltage);
    // Sin_Analyzer_Update(&iout_sin_analyzer, out.current);

    // // 电压外环（每工频周期）：输出电压 rms -> 电流幅值参考
    // if (vout_sin_analyzer.out.data_ready) {
    //     if (vout_sin_analyzer.out.locked) {
    //         i_amp_ref = PI_Update(&vout_pi_controller, vout_sin_analyzer.out.rms, 24.0f);
    //     }
    //     vout_sin_analyzer.out.data_ready = false;
    // }

    // // 电流内环（每 PWM 周期）：PR 跟踪 i_ref = i_amp_ref * sin(theta)
    // // PR 输出是调制信号 m ∈ [-1, 1]，set_pwm 收占空比 0~1（0.5 为零输出）
    // float i_ref = i_amp_ref * Sin_Lut_Get(vout_theta);
    // float i_m   = QPR_Update(&iout_pr_controller, out.current, i_ref);

    // set_pwm(0.5f + 0.5f * i_m);

    // vout_theta += 2.0f * 3.14159265f * GRID_FREQUENCY / (float)FREQ;
    // if (vout_theta >= 2.0f * 3.14159265f) {
    //     vout_theta -= 2.0f * 3.14159265f;
    // }
    static int i = 0;
    ++i;
    if (i < HALF_FREQ) {
        return;
    }
    i = 0;
    HAL_GPIO_TogglePin(LED3_GPIO_Port, LED3_Pin);
}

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


bool flag_key1 = false;
bool flag_key2 = false;
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    if (GPIO_Pin == KEY1_ADD_Pin) {
        flag_key1 = true;
    }
    else if (GPIO_Pin == KEY2_SUB_Pin) {
        flag_key2 = true;
    }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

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


    ADC_IT_Callbacks_t cbks = {.conv_cplt_cbk = ADC_IT_cbks, .conv_half_cplt_cbk = NULL};
    ADC_IT_Callbacks_Register(&cbks);

    CADC_Calibration_Start();
    CADC_Start_DMA();

    CHRTIM_Timer_Start(HRTIM_TIMERID_MASTER | HRTIM_TIMERID_TIMER_A | HRTIM_TIMERID_TIMER_B);
    CHRTIM_Output_Start(HRTIM_OUTPUT_TA1 | HRTIM_OUTPUT_TA2 | HRTIM_OUTPUT_TB1 | HRTIM_OUTPUT_TB2);

    PI_Init(&vout_pi_controller, 0.01f, 0.005f, 0.0f, 3.0f, 0.3f);
    QPR_Init(&iout_pr_controller, 0.1f, 10.0f, GRID_FREQUENCY, 5.0f, (Float_t)FREQ, -0.96f, 0.96f, 0.0f);
    Sin_Analyzer_Init(&vout_sin_analyzer, FREQ, GRID_FREQUENCY - 10, GRID_FREQUENCY + 10, 0.1);
    Sin_Analyzer_Init(&iout_sin_analyzer, FREQ, GRID_FREQUENCY - 10, GRID_FREQUENCY + 10, 0.1);

    SPWM_Init(&spwm, (Float_t)FREQ, GRID_FREQUENCY, 0.95);

    HRTIM_IT_Callbacks_t hrtimcbks = {.repetition_event_cbk = repetition_event_cbk, .compare4_cbk = cmp4_cbk};
    CHRTIM_IT_Callbacks_Register(&hrtimcbks);

    CHRTIM_Master_Enable_IT(HRTIM_MDIER_MREPIE | HRTIM_MDIER_MCMP4IE);

    // Sin_Analyzer_Init(&in.sin_analyzer, FREQ, 40, 60);
    // Sin_Analyzer_Init(&out.sin_analyzer, FREQ, 40, 60);

    // HAL_Delay(1000);
    // OLED_Init();
    // OLED_Clear_all();
    // OLED_Update();


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
    while (1) {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
        Float_t a[] = {
            adc_dma_buffer[0],
            adc_dma_buffer[1],
            adc_dma_buffer[2],
            adc_calibrated_mv[0],
            adc_calibrated_mv[1],
            adc_calibrated_mv[2],
            // out.current,
            // vout_sin_analyzer.out.freq,
            // sinf(vout_sin_analyzer.out.theta),
            //    vout_sin_analyzer.out.dc_offset
        };
        Vofa_JustFloat(a, numof(a));

        // OLED_Print_16x8_px(0, 0, "Ui_min: %f", Ui_min);
        // OLED_Print_16x8_px(0, 16, "Ui_max: %f", Ui_max);
        // OLED_Print_16x8_px(0, 32, "Uo_min: %f", Uo_min);
        // OLED_Print_16x8_px(0, 48, "Uo_max: %f", Uo_max);

        // OLED_Update();
        // OLED_Clear_all();
    }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV2;
  RCC_OscInitStruct.PLL.PLLN = 25;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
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
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
    /* User can add his own implementation to report the file name and line number,
       ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body (faster DisplayTask, precomputed Hann, frame diff skip)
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
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "arm_math.h"

/* USER CODE END Header */

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include "trcRecorder.h"
#include "ssd1306.h"
#include "ssd1306_fonts.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
    uint8_t bars[8];
    uint16_t peak_freq_hz;
    uint16_t display_peak_hz;
} SpectrumData_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ADC_BUF_SIZE 1024
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim2;

TaskHandle_t ProcessingTaskHandle;

TaskHandle_t DisplayTaskHandle;

QueueHandle_t xOledQueueHandle;
/* USER CODE END PM */

/* USER CODE BEGIN PV */
uint16_t adc_raw_buffer[ADC_BUF_SIZE];
volatile uint8_t g_buffer_half = 0; // 0 = first half, 1 = second half

TraceStringHandle_t statusChannel;
TraceStringHandle_t inputChannel;
/* USER CODE END PV */


/* USER CODE BEGIN PFP */
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM2_Init(void);
static void MX_I2C1_Init(void);
void StartTask02(void *argument);
void StartTask03(void *argument);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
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

  /* USER CODE BEGIN Init */
  HAL_Init();
  SystemClock_Config();
  /* USER CODE END Init */


  /* USER CODE BEGIN SysInit */
  xTraceInitialize();

  xTraceStringRegister("Status", &statusChannel);
  xTraceStringRegister("Input", &inputChannel);
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_TIM2_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */

  /* USER CODE END 2 */

  /* Init scheduler */
  //osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */


  /* USER CODE BEGIN RTOS_QUEUES */
  xOledQueueHandle = xQueueCreate(1, sizeof(SpectrumData_t));
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of ProcessingTask */
  xTaskCreate(StartTask02, "ProcessingTask", 2048, NULL, tskIDLE_PRIORITY + 2, &ProcessingTaskHandle);

  /* creation of DisplayTask */
  xTaskCreate(StartTask03, "DisplayTask", 512, NULL, tskIDLE_PRIORITY + 1, &DisplayTaskHandle);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  xTraceEnable(TRC_START);

  // Start the Timer triggering ADC conversions at 20 kHz
  HAL_TIM_Base_Start(&htim2);

  // Start ADC1 with DMA in circular mode over the 1024-element buffer
  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_raw_buffer, ADC_BUF_SIZE);
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  vTaskStartScheduler();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}
/* USER CODE END 0 */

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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 15;
  RCC_OscInitStruct.PLL.PLLN = 216;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T2_TRGO;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 400000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 89;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 49;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA2_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef* hadc)
{
    if (hadc->Instance == ADC1)
    {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        g_buffer_half = 0;
        vTaskNotifyGiveFromISR(ProcessingTaskHandle, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc)
{
    if (hadc->Instance == ADC1)
    {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        g_buffer_half = 1;
        vTaskNotifyGiveFromISR(ProcessingTaskHandle, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}
/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartTask02 */
/**
  * @brief Function implementing the ProcessingTask thread.
  * @param argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartTask02 */
void StartTask02(void *argument)
{
  /* USER CODE BEGIN StartTask02 */
  static arm_rfft_fast_instance_f32 S;
  arm_rfft_fast_init_f32(&S, 512);

  static float32_t fft_input[512];
  static float32_t fft_output[512];
  static float32_t magnitudes[256];
  static float32_t hann_win[512];
  static float32_t smoothed_bars[8] = {0};
  SpectrumData_t spec_data;

  const float32_t bin_hz = 20000.0f / 512.0f; // 39.0625 Hz per bin
  const float32_t two_pi = 6.2831853f;

  // Precompute Hann window once instead of calling cosf() every frame
  for (int i = 0; i < 512; i++)
  {
      hann_win[i] = 0.5f * (1.0f - cosf((two_pi * (float32_t)i) / 511.0f));
  }

  // Threshold tuning knobs
  const float32_t PEAK_MAG_THRESHOLD = 800.0f;
  const float32_t BAR_NOISE_FLOOR    = 1200.0f;
  float32_t smoothed_peak_hz         = 0.0f;
  uint8_t quiet_count                = 0;

  for(;;)
  {
    if (ulTaskNotifyTake(pdTRUE, portMAX_DELAY) != 0)
    {
      uint8_t current_half = g_buffer_half;
      uint16_t *src_ptr = (current_half == 0) ? &adc_raw_buffer[0] : &adc_raw_buffer[512];

      // 1. Compute exact dynamic DC average
      float32_t dc_sum = 0.0f;
      for (int i = 0; i < 512; i++)
      {
          dc_sum += (float32_t)src_ptr[i];
      }
      float32_t dc_offset = dc_sum / 512.0f;

      // 2. Subtract DC bias & apply precomputed Hann window
      for (int i = 0; i < 512; i++)
      {
          fft_input[i] = ((float32_t)src_ptr[i] - dc_offset) * hann_win[i];
      }

      // 3. Run 512-point Real FFT & compute magnitudes
      arm_rfft_fast_f32(&S, fft_input, fft_output, 0);
      arm_cmplx_mag_f32(fft_output, magnitudes, 256);
      magnitudes[0] = 0.0f; // Suppress residual DC bin

      // 4. Find peak frequency across bins 1..255 with noise threshold + smoothing
      float32_t max_mag = 0.0f;
      uint32_t max_idx = 0;
      for (int b = 1; b < 256; b++)
      {
          if (magnitudes[b] > max_mag)
          {
              max_mag = magnitudes[b];
              max_idx = (uint32_t)b;
          }
      }

      bool is_silent = false;
      if (max_mag >= PEAK_MAG_THRESHOLD)
      {
          quiet_count = 0;
          float32_t raw_peak_hz = (float32_t)max_idx * bin_hz;

          if (smoothed_peak_hz <= 0.0f)
          {
              smoothed_peak_hz = raw_peak_hz;
          }
          else
          {
              smoothed_peak_hz = (0.4f * raw_peak_hz) + (0.6f * smoothed_peak_hz);
          }

          spec_data.peak_freq_hz = (uint16_t)(smoothed_peak_hz + 0.5f);
      }
      else
      {
          if (quiet_count < 3)
          {
              quiet_count++;
          }
          else
          {
              smoothed_peak_hz = 0.0f;
              spec_data.peak_freq_hz = 0;
              is_silent = true;
          }
      }
      // Divided frequency by 3.125 as a scaling factor which suits the owner's microphone. This number may vary depending on the mic.
      uint16_t display_peak_hz = (uint16_t)(((float32_t)spec_data.peak_freq_hz / 3.125f) + 0.5f);
      spec_data.display_peak_hz = display_peak_hz;

      // 5. Group bars 1..7 (13 bins each), and drive Bar 8 (index 7) high when display_peak_hz > 1250 Hz
      if (is_silent)
      {
          for (int bar = 0; bar < 8; bar++)
          {
              smoothed_bars[bar] = 0.0f;
              spec_data.bars[bar] = 0;
          }
      }
      else
      {
          for (int bar = 0; bar < 8; bar++)
          {
              float32_t target_h = 0.0f;

              if (bar < 7)
              {
                  float32_t sum = 0.0f;
                  int start_bin = 1 + (bar * 13);
                  int end_bin = start_bin + 13;
                  for (int b = start_bin; b < end_bin && b < 256; b++)
                  {
                      sum += magnitudes[b];
                  }

                  float32_t floor_val = (bar < 3) ? BAR_NOISE_FLOOR : 500.0f;
                  float32_t div_val   = (bar < 3) ? 120.0f          : 60.0f;

                  float32_t clean_sum = sum - floor_val;
                  if (clean_sum < 0.0f) clean_sum = 0.0f;

                  target_h = clean_sum / div_val;
                  if (target_h > 34.0f) target_h = 34.0f;
              }
              else // bar == 7 (Bar 8)
              {
                  if (display_peak_hz > 1250)
                  {
                      float32_t excess = max_mag - PEAK_MAG_THRESHOLD;
                      if (excess < 0.0f) excess = 0.0f;

                      target_h = excess / 80.0f;
                      if (target_h > 34.0f) target_h = 34.0f;
                  }
                  else
                  {
                      target_h = 0.0f;
                  }
              }

              smoothed_bars[bar] = (0.5f * target_h) + (0.5f * smoothed_bars[bar]);
              spec_data.bars[bar] = (uint8_t)(smoothed_bars[bar] + 0.5f);
          }
      }

      // 6. Log to Tracealyzer User Events (full visibility preserved)
      xTracePrintF(statusChannel, "Peak: %u Hz | MaxMag: %d | B7:%u",
                   display_peak_hz,
                   (int)max_mag,
                   spec_data.bars[7]);
      xTracePrintF(inputChannel, "%u", display_peak_hz);

      // 7. Send latest frame to DisplayTask
      xQueueOverwrite(xOledQueueHandle, &spec_data);
    }
  }
  /* USER CODE END StartTask02 */
}

/* USER CODE BEGIN Header_StartTask03 */
/**
  * @brief Function implementing the DisplayTask thread.
  * @param argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartTask03 */
void StartTask03(void *argument)
{
  /* USER CODE BEGIN StartTask03 */
  SpectrumData_t rx_data;
  SpectrumData_t last_drawn;
  bool has_drawn = false;
  char text_buf[24];
  const char *band_labels[8] = {"1", "2", "3", "4", "5", "6", "7", "8"};

  ssd1306_Init();

  for(;;)
  {
    if (xQueueReceive(xOledQueueHandle, &rx_data, portMAX_DELAY) == pdPASS)
    {
      // Skip redundant I2C screen transfer if bars and displayed peak haven't changed
      if (has_drawn &&
          rx_data.display_peak_hz == last_drawn.display_peak_hz &&
          memcmp(rx_data.bars, last_drawn.bars, sizeof(rx_data.bars)) == 0)
      {
          continue;
      }

      ssd1306_Fill(Black);

      // Draw 8 bars in top region (y = 0..34) and single-digit band label (1..8) below (y = 36)
      for (int i = 0; i < 8; i++)
      {
          uint8_t height = rx_data.bars[i];
          if (height > 34) height = 34;

          uint8_t x_start = i * 16 + 2;
          uint8_t x_end = x_start + 12;
          uint8_t y_start = 34 - height;
          uint8_t y_end = 34;

          ssd1306_FillRectangle(x_start, y_start, x_end, y_end, White);

          ssd1306_SetCursor(i * 16 + 4, 36);
          ssd1306_WriteString((char *)band_labels[i], Font_7x10, White);
      }

      // Draw pre-scaled Peak Frequency on bottom line (y = 50)
      snprintf(text_buf, sizeof(text_buf), "Peak: %4u Hz", rx_data.display_peak_hz);
      ssd1306_SetCursor(8, 50);
      ssd1306_WriteString(text_buf, Font_7x10, White);

      ssd1306_UpdateScreen();

      last_drawn = rx_data;
      has_drawn = true;
    }
  }
  /* USER CODE END StartTask03 */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  *         HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  *         a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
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

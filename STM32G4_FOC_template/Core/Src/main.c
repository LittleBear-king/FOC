/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2023 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"
#include "adc.h"
#include "comp.h"
#include "cordic.h"
#include "crc.h"
#include "dac.h"
#include "dma.h"
#include "fmac.h"
#include "fdcan.h"
#include "opamp.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "usb_device.h"
#include "gpio.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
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
#if 0
FDCAN_RxHeaderTypeDef RxHeader;
FDCAN_TxHeaderTypeDef TxHeader;
uint8_t RxData[8] = {0};
uint8_t TxData[8] = {0};

static foc_port_t g_foc_port;
static foc_motor_t g_foc_motor;
#if 0
static foc_adc_raw_sample_t g_adc_sample;
#endif
static uint8_t g_uart_rx_byte = 0U;
static volatile bool g_foc_start_request = false;
static volatile bool g_foc_stop_request = false;
static volatile bool g_foc_toggle_run_request = false;
static volatile bool g_foc_clear_fault_request = false;
static volatile bool g_foc_measure_resistance_request = false;
static volatile bool g_foc_measure_ld_request = false;
static volatile bool g_foc_measure_lq_request = false;
volatile bool g_foc_phase_resistance_start_ok = false;
volatile bool g_foc_phase_resistance_done = false;
volatile bool g_foc_phase_resistance_fault = false;
volatile float g_foc_phase_resistance_ohm = 0.0f;
volatile bool g_foc_phase_inductance_start_ok = false;
volatile bool g_foc_phase_inductance_done = false;
volatile bool g_foc_phase_inductance_fault = false;
volatile float g_foc_phase_ld_h = 0.0f;
volatile float g_foc_phase_lq_h = 0.0f;
volatile float g_foc_phase_inductance_h = 0.0f;
volatile float g_foc_deadtime_comp_voltage_v = FOC_CFG_DEADTIME_COMP_VOLTAGE_V;
volatile uint32_t g_foc_identification_valid_mask = 0U;
#endif


/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void MX_FREERTOS_Init(void);
/* USER CODE BEGIN PFP */
void FDCAN_Config(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
#if 0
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
  MX_USART3_UART_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_OPAMP1_Init();
  MX_OPAMP2_Init();
  MX_OPAMP3_Init();
  MX_TIM1_Init();
  MX_COMP1_Init();
  MX_DAC1_Init();
  MX_DAC3_Init();
  MX_TIM4_Init();
  MX_SPI3_Init();
  MX_CORDIC_Init();
  MX_CRC_Init();
  MX_FMAC_Init();
  MX_USB_Device_Init();
  /* USER CODE BEGIN 2 */
  foc_platform_stm32g4_init_port(&g_foc_port);
  foc_motor_init(&g_foc_motor, &g_foc_port);
  odrive_board_low_level_init();
  if (!foc_platform_stm32g4_start())
  {
    foc_motor_latch_fault(&g_foc_motor, FOC_FAULT_INTERNAL);
    Error_Handler();
  }
  foc_platform_stm32g4_poll_regular_channels();
  foc_motor_background(&g_foc_motor);
  if (HAL_UART_Receive_IT(&huart3, &g_uart_rx_byte, 1U) != HAL_OK)
  {
    foc_motor_latch_fault(&g_foc_motor, FOC_FAULT_INTERNAL);
    Error_Handler();
  }
//  FDCAN_Config();



  /* USER CODE END 2 */

  /* Call init function for freertos objects (in freertos.c) */
  MX_FREERTOS_Init();
  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

    /*
     * 后台任务�?1 ms 节奏运行，但不阻塞主循环�?
     * 真正�?FOC 快环仍由 ADC 注入组中断驱动，这里只负责慢速命令和状态刷新�?
     */

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}
#endif

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);
  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_HSI48;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV6;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
  /** Initializes the peripherals clocks
  */
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART3|RCC_PERIPHCLK_USB
                              |RCC_PERIPHCLK_ADC12|RCC_PERIPHCLK_FDCAN;
  PeriphClkInit.Usart3ClockSelection = RCC_USART3CLKSOURCE_PCLK1;
  PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_HSI48;
  PeriphClkInit.Adc12ClockSelection = RCC_ADC12CLKSOURCE_SYSCLK;
  PeriphClkInit.FdcanClockSelection = RCC_FDCANCLKSOURCE_PCLK1;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
#if 0

void FOC_Background1ms(void)
{
  const foc_identification_result_t *id_result;

  g_foc_motor.limits.deadtime_comp_voltage_v = g_foc_deadtime_comp_voltage_v;
  FOC_ProcessCommandRequests1ms();
  foc_platform_stm32g4_poll_regular_channels();
  foc_motor_background(&g_foc_motor);

  id_result = foc_motor_get_identification_result(&g_foc_motor);
  if (id_result != NULL)
  {
    g_foc_phase_resistance_ohm = id_result->phase_resistance_ohm;
    g_foc_phase_ld_h = id_result->ld_h;
    g_foc_phase_lq_h = id_result->lq_h;
    g_foc_identification_valid_mask = id_result->valid_mask;
  }
  g_foc_phase_resistance_done = g_foc_motor.PhaseResistance.Done;
  g_foc_phase_resistance_fault = g_foc_motor.PhaseResistance.Fault;
  g_foc_phase_inductance_done = g_foc_motor.PhaseInductance.Done;
  g_foc_phase_inductance_fault = g_foc_motor.PhaseInductance.Fault;
  g_foc_phase_inductance_h = g_foc_motor.PhaseInductance.InductanceH;
}

static void FOC_ProcessCommandRequests1ms(void)
{
  if (g_foc_clear_fault_request)
  {
    g_foc_clear_fault_request = false;
    (void)foc_motor_clear_faults(&g_foc_motor);
  }

  if (g_foc_stop_request)
  {
    g_foc_stop_request = false;
    foc_motor_set_run_request(&g_foc_motor, false);
  }

  if (g_foc_toggle_run_request)
  {
    g_foc_toggle_run_request = false;
    foc_motor_set_run_request(&g_foc_motor, !g_foc_motor.run_request);
  }

  if (g_foc_start_request)
  {
    g_foc_start_request = false;
    foc_motor_set_run_request(&g_foc_motor, true);
  }

  if (g_foc_measure_resistance_request)
  {
    g_foc_measure_resistance_request = false;
    g_foc_phase_resistance_start_ok =
      foc_motor_start_phase_resistance_measurement(&g_foc_motor);
  }

  if (g_foc_measure_ld_request)
  {
    g_foc_measure_ld_request = false;
    g_foc_phase_inductance_start_ok =
      foc_motor_start_phase_inductance_measurement(&g_foc_motor, true);
  }

  if (g_foc_measure_lq_request)
  {
    g_foc_measure_lq_request = false;
    g_foc_phase_inductance_start_ok =
      foc_motor_start_phase_inductance_measurement(&g_foc_motor, false);
  }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  /* Prevent unused argument(s) compilation warning */
  UNUSED(GPIO_Pin);
  if (Button3_Pin == GPIO_Pin)
  {
    g_foc_toggle_run_request = true;
  }
  /* NOTE: This function should not be modified, when the callback is needed,
           the HAL_GPIO_EXTI_Callback could be implemented in the user file
   */
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart3)
  {
    if ((g_uart_rx_byte == 's') || (g_uart_rx_byte == 'S'))
    {
      g_foc_start_request = true;
    }
    else if ((g_uart_rx_byte == 'p') || (g_uart_rx_byte == 'P'))
    {
      g_foc_stop_request = true;
    }
    else if ((g_uart_rx_byte == 'r') || (g_uart_rx_byte == 'R'))
    {
      g_foc_clear_fault_request = true;
    }
    else if ((g_uart_rx_byte == 'm') || (g_uart_rx_byte == 'M'))
    {
      g_foc_measure_resistance_request = true;
    }
    else if ((g_uart_rx_byte == 'd') || (g_uart_rx_byte == 'D'))
    {
      g_foc_measure_ld_request = true;
    }
    else if ((g_uart_rx_byte == 'q') || (g_uart_rx_byte == 'Q'))
    {
      g_foc_measure_lq_request = true;
    }
  }

  HAL_UART_Receive_IT(&huart3, &g_uart_rx_byte, 1U);
  /* NOTE: This function should not be modified, when the callback is needed,
           the HAL_UART_TxHalfCpltCallback can be implemented in the user file.
   */
}

int fputc(int ch, FILE *f)
{
 while ((USART3->ISR & 0X40) == 0); 
 USART3->TDR = (uint8_t)ch; 
 return ch;
}

#if 0
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  /* Prevent unused argument(s) compilation warning */
  UNUSED(hadc);
  if (hadc == &hadc1)
  {
    foc_platform_stm32g4_control_timing_begin();
    foc_platform_stm32g4_build_adc_sample(&g_adc_sample);
    foc_motor_on_current_sample(&g_foc_motor, &g_adc_sample);

    if (!foc_platform_stm32g4_control_timing_end() &&
        (g_foc_motor.run_request ||
         g_foc_motor.PhaseResistance.Enable ||
         g_foc_motor.PhaseInductance.Enable))
    {
      foc_motor_latch_fault(&g_foc_motor, FOC_FAULT_CONTROL_TIMEOUT);
    }
  }

  /* NOTE : This function should not be modified. When the callback is needed,
            function HAL_ADCEx_InjectedConvCpltCallback must be implemented in the user file.
  */
}
#endif

#if 0
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  /* Moved to Odriver/Port/board.cpp while the fast-loop path is rebuilt. */
  UNUSED(hadc);
}
#endif

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
  /* Prevent unused argument(s) compilation warning */
  UNUSED(htim);
  if (htim == &htim4)
  {
    foc_platform_stm32g4_on_hall_capture();
  }

  /* NOTE : This function should not be modified, when the callback is needed,
            the HAL_TIM_IC_CaptureCallback could be implemented in the user file
   */
}

void FDCAN_Config(void)
{
  FDCAN_FilterTypeDef sFilterConfig;
  
  HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
  
  sFilterConfig.IdType = FDCAN_EXTENDED_ID;  
  sFilterConfig.FilterIndex = 0;             
  sFilterConfig.FilterType = FDCAN_FILTER_RANGE;  
  sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  sFilterConfig.FilterID1 = 0x00000000;
  sFilterConfig.FilterID2 = 0x01ffffff;       
  HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilterConfig);
  
  TxHeader.Identifier = 0x1B;
  TxHeader.IdType = FDCAN_EXTENDED_ID;
  TxHeader.TxFrameType = FDCAN_DATA_FRAME;
  TxHeader.DataLength = FDCAN_DLC_BYTES_8;
  TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  TxHeader.BitRateSwitch = FDCAN_BRS_OFF;
  TxHeader.FDFormat = FDCAN_CLASSIC_CAN;
  TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  TxHeader.MessageMarker = 0x52;

  HAL_FDCAN_Start(&hfdcan1);
}
#endif
/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM17 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM17) {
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

#ifdef  USE_FULL_ASSERT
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

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/

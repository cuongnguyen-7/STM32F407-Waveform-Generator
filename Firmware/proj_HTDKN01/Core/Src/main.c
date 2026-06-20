/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "math.h"
#define RX_SIZE 17
#define M_PI 3.1414
#define DAC_MAX_VALUE 4095  // DAC 12-bit
#define MAX_SAMPLES 100
uint16_t wavebuf1[MAX_SAMPLES];
uint16_t wavebuf2[MAX_SAMPLES];

uint32_t current_samples_ch1 = 100;
uint32_t current_samples_ch2 = 100;

uint8_t rxBuffer[RX_SIZE] = {0};

uint16_t 	rcv_flag = 0;
char pTxData[] = "Ok\r";
uint16_t ch = 0, mode = 0, amp = 0, duty = 0;
float freq = 0.0f;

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
DAC_HandleTypeDef hdac;
DMA_HandleTypeDef hdma_dac1;
DMA_HandleTypeDef hdma_dac2;

TIM_HandleTypeDef htim6;
TIM_HandleTypeDef htim7;

UART_HandleTypeDef huart4;
DMA_HandleTypeDef hdma_uart4_rx;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_UART4_Init(void);
static void MX_DAC_Init(void);
static void MX_TIM7_Init(void);
static void MX_TIM6_Init(void);
/* USER CODE BEGIN PFP */

//==================================================================
void gen_square_wave(uint16_t *buf, uint32_t N, uint16_t amplitude, uint8_t duty_percent)
{
	float duty = duty_percent / 100.0f; 
  uint32_t highN = (uint32_t)(N * duty);
  for (uint32_t i = 0; i < N; i++)
  {
      buf[i] = (i < highN) ? amplitude : 0;
  }
}
	
void gen_triangle_wave(uint16_t *buf, uint32_t N, uint16_t amplitude, uint8_t duty_percent)
{
	float duty = duty_percent / 100.0f;
  uint32_t riseN = (uint32_t)(N * duty);
  if (riseN == 0) riseN = 1;
  uint32_t fallN = N - riseN;
   // Ramp up
  for (uint32_t i = 0; i < riseN; i++)
      buf[i] = (uint16_t)((float)i / riseN * amplitude);
   // Ramp down
  for (uint32_t i = 0; i < fallN; i++)
      buf[riseN + i] = amplitude - (uint16_t)((float)i / fallN * amplitude);
}
void gen_sawtooth_up_duty(uint16_t *buf, uint32_t N, uint16_t amplitude, uint8_t duty_percent)
{
	
	float duty = duty_percent / 100.0f;
  uint32_t riseN = (uint32_t)(N * duty);
  if (riseN == 0) riseN = 1;
   for (uint32_t i = 0; i < riseN; i++)
      buf[i] = (uint16_t)((float)i / riseN * amplitude);
   for (uint32_t i = riseN; i < N; i++)
      buf[i] = 0;
}
void gen_sawtooth_down_duty(uint16_t *buf, uint32_t N, uint16_t amplitude, uint8_t duty_percent)
{
	float duty = duty_percent / 100.0f;     
  uint32_t fallN = (uint32_t)(N * duty);  // so mau de giam tu amp den 0
	if (fallN == 0) fallN = 1;
  // Giam tuyen tính tinh amp den 0
  for (uint32_t i = 0; i < fallN; i++) {
      buf[i] = amplitude - (uint16_t)((float)i / fallN * amplitude);
  }
  // Phan con lai: giu o muc 0
  for (uint32_t i = fallN; i < N; i++) {
      buf[i] = 0;
  }
}
void gen_sine_wave(uint16_t *buf, uint32_t N, uint16_t amplitude)
{
	for (uint32_t i = 0; i < N; i++) {
  float theta = 2.0f * M_PI * ((float)i / N);
  float s = sinf(theta);
   s = (s + 1.0f) * 0.5f;
   buf[i] = (uint16_t)(s * amplitude);
  }
}
uint32_t gen_waveform(uint16_t mode,uint16_t *buf,uint32_t N,uint16_t amplitude,float f,uint8_t duty_percent)
{
    switch (mode)
    {
        case 0: // square
            gen_square_wave(buf, N, amplitude, duty_percent);
            break;

        case 1: // triangle
            gen_triangle_wave(buf, N, amplitude, duty_percent);
            break;

        case 2: // saw up
            gen_sawtooth_up_duty(buf, N, amplitude, duty_percent);
            break;

        case 3: // saw down
            gen_sawtooth_down_duty(buf, N, amplitude, duty_percent);
            break;

        case 4: // sine
            gen_sine_wave(buf, N, amplitude);
            break;

        default:
            return 0;
    }
    return N; // return number of samples
}

//ham chon so mau theo tan so
uint32_t SelectNumSamples(float freq)
{
    if (freq <= 10000.0f)       return 100;  // nho hon 10 kHz dùng 100 mẫu
    else if (freq <= 20000.0f)  return 99;   // 10–20 kHz dùng 50 mẫu
    else if (freq <= 40000.0f)  return 90;
	  else if (freq <= 50000.0f)  return 80;
    else if (freq <= 100000.0f) return 50;
    else                        return 2;
}

//==================================================================

void Timer_SetFrequency(TIM_HandleTypeDef *htim, uint32_t new_freq)
{
	uint32_t timer_clk = 84000000;
	uint32_t PSC = 1-1;
	uint32_t ARR = (timer_clk / ((PSC+1) * new_freq)) - 1;
	__HAL_TIM_SET_PRESCALER(htim, PSC);
  __HAL_TIM_SET_AUTORELOAD(htim, ARR);
  HAL_TIM_Base_Start(htim);
}
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_UART4_Init();
  MX_DAC_Init();
  MX_TIM7_Init();
  MX_TIM6_Init();
  /* USER CODE BEGIN 2 */
	HAL_UART_Receive_DMA(&huart4,rxBuffer,17);
	
	//Song khoi tao ban dau 
	gen_square_wave(wavebuf1, current_samples_ch1, 3000, 50);
  gen_triangle_wave(wavebuf2, current_samples_ch2, 3000, 50);
  //gen_sawtooth_up_duty(wavebuf1, NUM_SAMPLES, 3000, 100);
  //gen_sawtooth_down_duty(wavebuf2, NUM_SAMPLES, 3000, 100);
  //gen_sine_wave(wavebuf1, NUM_SAMPLES, 3000);
	
	// CH1(100hz)
	HAL_TIM_Base_Start(&htim6);
  HAL_DAC_Start_DMA(&hdac,DAC_CHANNEL_1,(uint32_t*)wavebuf1,current_samples_ch1,DAC_ALIGN_12B_R);
	// CH2(100hz)
	HAL_TIM_Base_Start(&htim7);
  HAL_DAC_Start_DMA(&hdac,DAC_CHANNEL_2,(uint32_t*)wavebuf2,current_samples_ch2,DAC_ALIGN_12B_R);
	
	//dieu chinh song CH1 lai bang 3000hz
	//Timer_SetFrequency(&htim6, 3000 * NUM_SAMPLES, NUM_SAMPLES); 
	
	//dieu chinh song CH2 lai bang 3000hz
	//Timer_SetFrequency(&htim7, 3000 * NUM_SAMPLES, NUM_SAMPLES);
	
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
		  if (rcv_flag) {
				rcv_flag = 0;
			// xu li mang rxBuffer[]
			//CH,MODE,F,D
			//  kênh(1 hay 2) , mode, bien do , tan so, duty.
			// 1,1,3000,00005,40 (kenh1, mode1,bien do3000, tan so 5hz, duty40)  
			//=tong la 17 byte( bao gom dau phay)
        sscanf((char*)rxBuffer, "%hu,%hu,%hu,%f,%hu", &ch, &mode, &amp, &freq, &duty);
			  if (duty > 100) duty = 100;
			  if (amp > 4095) amp = 4095;
			  if(ch==1)
			  {
					uint32_t N = SelectNumSamples(freq);
          current_samples_ch1 = N;
          gen_waveform(mode, wavebuf1, N, amp, freq, duty);
          uint32_t f_new = (uint32_t)(freq * N);
          Timer_SetFrequency(&htim6, f_new);
          //N thay đổi khác trước nên stop & start lại DAC DMA
          HAL_DAC_Stop_DMA(&hdac, DAC_CHANNEL_1);
          HAL_DAC_Start_DMA(&hdac, DAC_CHANNEL_1,(uint32_t*)wavebuf1, N, DAC_ALIGN_12B_R);
			  }
				if(ch==2)
				{
					uint32_t N = SelectNumSamples(freq);
          current_samples_ch2 = N;
          gen_waveform(mode, wavebuf2, N, amp, freq, duty);
          uint32_t f_new = (uint32_t)(freq * N);
          Timer_SetFrequency(&htim7, f_new);
          HAL_DAC_Stop_DMA(&hdac, DAC_CHANNEL_2);
          HAL_DAC_Start_DMA(&hdac, DAC_CHANNEL_2,(uint32_t*)wavebuf2, N, DAC_ALIGN_12B_R);
				}
				//memset(rxBuffer, 0, sizeof(rxBuffer)); //xoa du lieu rxBuffer
    }		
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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief DAC Initialization Function
  * @param None
  * @retval None
  */
static void MX_DAC_Init(void)
{

  /* USER CODE BEGIN DAC_Init 0 */

  /* USER CODE END DAC_Init 0 */

  DAC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN DAC_Init 1 */

  /* USER CODE END DAC_Init 1 */

  /** DAC Initialization
  */
  hdac.Instance = DAC;
  if (HAL_DAC_Init(&hdac) != HAL_OK)
  {
    Error_Handler();
  }

  /** DAC channel OUT1 config
  */
  sConfig.DAC_Trigger = DAC_TRIGGER_T6_TRGO;
  sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
  if (HAL_DAC_ConfigChannel(&hdac, &sConfig, DAC_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }

  /** DAC channel OUT2 config
  */
  sConfig.DAC_Trigger = DAC_TRIGGER_T7_TRGO;
  if (HAL_DAC_ConfigChannel(&hdac, &sConfig, DAC_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DAC_Init 2 */

  /* USER CODE END DAC_Init 2 */

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 84-1;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 100-1;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

}

/**
  * @brief TIM7 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM7_Init(void)
{

  /* USER CODE BEGIN TIM7_Init 0 */

  /* USER CODE END TIM7_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM7_Init 1 */

  /* USER CODE END TIM7_Init 1 */
  htim7.Instance = TIM7;
  htim7.Init.Prescaler = 84-1;
  htim7.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim7.Init.Period = 100-1;
  htim7.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim7) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim7, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM7_Init 2 */

  /* USER CODE END TIM7_Init 2 */

}

/**
  * @brief UART4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_UART4_Init(void)
{

  /* USER CODE BEGIN UART4_Init 0 */

  /* USER CODE END UART4_Init 0 */

  /* USER CODE BEGIN UART4_Init 1 */

  /* USER CODE END UART4_Init 1 */
  huart4.Instance = UART4;
  huart4.Init.BaudRate = 19200;
  huart4.Init.WordLength = UART_WORDLENGTH_8B;
  huart4.Init.StopBits = UART_STOPBITS_1;
  huart4.Init.Parity = UART_PARITY_NONE;
  huart4.Init.Mode = UART_MODE_TX_RX;
  huart4.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart4.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART4_Init 2 */

  /* USER CODE END UART4_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream2_IRQn);
  /* DMA1_Stream5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);
  /* DMA1_Stream6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);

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

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	rcv_flag = 1;// bat co xu li du lieu nhan
	HAL_UART_Transmit(&huart4,(uint8_t*)pTxData,3,100); // Gui lai xac nhan "Ok"
	
	__NOP();//check if we receive all data
	HAL_UART_Receive_DMA(&huart4, rxBuffer, RX_SIZE);  
}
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

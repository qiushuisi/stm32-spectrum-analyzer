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
#include "dac.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdio.h"
#include "ringbuf.h"
#include <string.h>
#include <stdlib.h>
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
	#define N 512
	extern DMA_HandleTypeDef hdma_adc1;   /* CubeMX 没生成到 adc.h，这里补声明 */
	uint16_t adc_buf[N];
	volatile uint32_t cnt = 0;
	uint8_t frame[4 + N * 2 + 2];
	/* 中值 1650 mV，幅度 ±1600 码（±1.29 V），范围 448—3648 */
	const uint16_t sine_table[128] = {
	    2048, 2127, 2205, 2283, 2360, 2437, 2512, 2587,
	    2660, 2732, 2802, 2871, 2937, 3001, 3063, 3122,
	    3179, 3234, 3285, 3333, 3378, 3420, 3459, 3494,
	    3526, 3554, 3579, 3600, 3617, 3631, 3640, 3646,
	    3648, 3646, 3640, 3631, 3617, 3600, 3579, 3554,
	    3526, 3494, 3459, 3420, 3378, 3333, 3285, 3234,
	    3179, 3122, 3063, 3001, 2937, 2871, 2802, 2732,
	    2660, 2587, 2512, 2437, 2360, 2283, 2205, 2127,
	    2048, 1969, 1891, 1813, 1736, 1659, 1584, 1509,
	    1436, 1364, 1294, 1225, 1159, 1095, 1033,  974,
	     917,  862,  811,  763,  718,  676,  637,  602,
	     570,  542,  517,  496,  479,  465,  456,  450,
	     448,  450,  456,  465,  479,  496,  517,  542,
	     570,  602,  637,  676,  718,  763,  811,  862,
	     917,  974, 1033, 1095, 1159, 1225, 1294, 1364,
	    1436, 1509, 1584, 1659, 1736, 1813, 1891, 1969,
	};

	uint8_t rx_byte;
	uint8_t rb_storage[64];
	ringbuf_t rb;
	volatile uint8_t rx_overflow = 0;   /* 1 = 上次 ring_put 失败过 */
	char     line[80];       /* 攒一行命令 */
	uint16_t line_len = 0;
	uint8_t line_overflow = 0;
	volatile uint16_t led_on_ms  = 2000;
	volatile uint16_t led_off_ms = 4000;
	#define FLASH_SAVE_ADDR   0x0803F800U
	#define FLASH_MAGIC       0xA55AU
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void flash_load_param(void);
void flash_save_param(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	/* 本工程不用定时器中断，仅保留空实现 */
}

int __io_putchar(int ch)
{
	HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
	return ch;
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc)
{
	if(hadc->Instance == ADC1)
	{
		cnt++;
	}
}

uint16_t crc16_ccitt(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++)
    {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t b = 0; b < 8; b++)
        {
            if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
            else              crc <<= 1;
        }
    }
    return crc;
}

void send_frame(uint16_t seq)
{
    frame[0] = 0xAA;
    frame[1] = 0x55;
    frame[2] = seq & 0xFF;          /* 低字节 */
    frame[3] = (seq >> 8) & 0xFF;   /* 高字节 */
    for (uint16_t i = 0; i < N; i++)
	{
		frame[4 + i * 2]     = adc_buf[i] & 0xFF;         /* 低字节 */
		frame[4 + i * 2 + 1] = (adc_buf[i] >> 8) & 0xFF;  /* 高字节 */
	}
    uint16_t crc = crc16_ccitt(frame, 4 + N * 2);   /* 只算前 1028 */
    frame[4 + N * 2]     = crc & 0xFF;
    frame[4 + N * 2 + 1] = (crc >> 8) & 0xFF;

    HAL_UART_Transmit(&huart1, frame, 4 + N * 2 + 2, 1000);   /* 1030 */
}

void led_task(void)
{
    static uint32_t last = 0;    /* 上次切换的时刻 */
    static uint8_t  on   = 0;    /* 0=灭 1=亮 */

    uint32_t now = HAL_GetTick();   /* 上电以来的毫秒数 */

    /* 灯亮时等 2000 ms，灯灭时等 4000 ms（比例为便于观察放大 10 倍） */
    uint32_t p = (on ? led_on_ms : led_off_ms);
    if (now - last >= p)
	{
		last = now;
		on = !on;
		/* 根据 on 设置灯的高低电平 */
		if(on)	HAL_GPIO_WritePin(LED0_GPIO_Port, LED0_Pin, GPIO_PIN_RESET);//1  light on
		else	HAL_GPIO_WritePin(LED0_GPIO_Port, LED0_Pin, GPIO_PIN_SET);//0 off
	}
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	if(huart->Instance == USART1)
	{
		if (!ring_put(&rb, rx_byte))   rx_overflow = 1;
		HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
	}
}

void handle_line(char *s)
{
    if (strncmp(s, "SET ", 4) == 0)          /* 前缀匹配 */
    {
        uint32_t v = atoi(s + 4);            /* 跳过 "SET " 取数字 */
        if (v < 50 || v > 20000)
        {
            printf("ERR range 50-20000\r\n");
        }
        else
        {
            led_on_ms  = (uint16_t)v;
            led_off_ms = (uint16_t)(v * 2);
            printf("OK on=%u off=%u\r\n", led_on_ms, led_off_ms);
        }
    }
    else if (strcmp(s, "GET") == 0)           /* 完整匹配 */
    {
        printf("on=%u off=%u\r\n", led_on_ms, led_off_ms);
    }
    else if (strcmp(s, "SAVE") == 0)
    {
        flash_save_param();
        printf("OK saved\r\n");
    }
    else
    {
        printf("ERR unknown\r\n");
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
  MX_TIM6_Init();
  MX_USART1_UART_Init();
  MX_ADC1_Init();
  MX_TIM3_Init();
  MX_DAC_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_Base_Start(&htim6);
  HAL_TIM_Base_Start(&htim3);
  HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_buf, N);
  uint32_t last = 0;
  uint16_t seq = 0;
  HAL_DAC_Start_DMA(&hdac, DAC_CHANNEL_1, (uint32_t*)sine_table, 128, DAC_ALIGN_12B_R);
  ring_init(&rb, rb_storage, sizeof(rb_storage));
  HAL_UART_Receive_IT(&huart1, &rx_byte, 1);/* 启动第一次接收 */
  flash_load_param();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  if (cnt != last)          /* 有新的一帧数据了 */
	  {
		  last = cnt;
		  send_frame(seq++);
	  }
	  led_task();

	  if (rx_overflow)
	  {
	      rx_overflow = 0;
	      uint8_t dump;
	      while (ring_get(&rb, &dump)) { }        /* 清空缓冲区，脏数据不要了 */
	      const char *err = "ERR overflow\r\n";
	      HAL_UART_Transmit(&huart1, (uint8_t *)err, 14, 100);
	  }

	  uint8_t c;
	  while (ring_get(&rb, &c))
	  {
	      if (c == '\n')
	      {
	          line[line_len] = '\0';
	          if (line_len > 0 && !line_overflow)   /* 没溢出才处理 */
	              handle_line(line);
	          line_len = 0;
	          line_overflow = 0;                    /* 一行结束，清标志 */
	      }
	      else if (c != '\r')
	      {
	          if (line_len < sizeof(line) - 1)
	              line[line_len++] = c;
	          else
	              line_overflow = 1;                /* 只置标志，继续吞字符 */
	      }
	  }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void flash_load_param(void)
{
    /* 1. 从 FLASH_SAVE_ADDR 读出魔数（uint16_t）
       2. 如果等于 FLASH_MAGIC，再读参数并赋给 led_on_ms
       3. 否则什么都不做（保留默认 2000）           */
	uint16_t magic = *(volatile uint16_t*)FLASH_SAVE_ADDR;
	uint16_t saved = *(volatile uint16_t *)(FLASH_SAVE_ADDR + 2U);
	if(magic==FLASH_MAGIC)
	{
		led_on_ms = saved;
		led_off_ms = (uint16_t)(saved * 2U);
	}
}

void flash_save_param(void)
{
    /* 1. HAL_FLASH_Unlock()
       2. 填 FLASH_EraseInitTypeDef：TypeErase/Banks/PageAddress/NbPages
       3. HAL_FLASHEx_Erase()
       4. HAL_FLASH_Program 写魔数
       5. HAL_FLASH_Program 写 led_on_ms
       6. HAL_FLASH_Lock()                     */
	HAL_FLASH_Unlock();

	FLASH_EraseInitTypeDef erase = {0};   /* {0} 让没写的字段都是 0，不留野值 */
	uint32_t page_error = 0;
	HAL_StatusTypeDef st;

	erase.TypeErase   = FLASH_TYPEERASE_PAGES;
	erase.Banks       = FLASH_BANK_1;
	erase.PageAddress = FLASH_SAVE_ADDR;   /* 0x0803F800 页起点 */
	erase.NbPages     = 1;

	st = HAL_FLASHEx_Erase(&erase, &page_error);
	if (st != HAL_OK) { HAL_FLASH_Lock(); return; }  /* 擦除失败就别写了 */

	HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, FLASH_SAVE_ADDR,FLASH_MAGIC);
	HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, FLASH_SAVE_ADDR + 2U,led_on_ms);

	HAL_FLASH_Lock();

}

void frame_stats(void)
{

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

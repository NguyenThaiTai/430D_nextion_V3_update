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
#include <stdio.h>
#include <math.h>
#include "string.h"

#define RUN_X 			0x04
#define RUN_Y 			0x05
#define RUN_Z 			0x06
#define STOP 				0x09
#define LOW_RES 		0x07
#define HIGH_RES 		0x08
#define CCHI_ON   	0x0B
#define CCHI_OFF  	0x0A
#define HALF_CUR  	0x0E
#define FULL_CUR  	0x0F
#define DTIEN_ON   	0x0D
#define DTIEN_OFF  	0x0C

#define CLK_2000HZ 	25
#define CLK_2500HZ 	20
#define CLK_3000HZ 	16
#define CLK_4000HZ 11 //(Z-3)
#define CLK_17000HZ 3
#define CLK_25000HZ 2
#define CLK_50000HZ 1

#define SCAN_TEST_1 0x10
#define SCAN_TEST_2 0x11

#define OPTO_1 	0x12
#define OPTO_2 	0x13
#define OPTO_3 	0x14
#define OPTO_4 	0x15
#define OPTO_5 	0x16
#define OPTO_6 	0x17
#define OPTO_7 	0x18
#define OPTO_8 	0x19
#define OPTO_9 	0x20
#define OPTO_10 0x21
#define OPTO_11 0x22
#define OPTO_12 0x23

#define OPTO_13 0x24
#define OPTO_14 0x25
#define OPTO_15 0x26
#define OPTO_16 0x27
#define OPTO_17 0x28
#define OPTO_18 0x29
#define OPTO_19 0x30
#define OPTO_20 0x31

#define CLK_X_ON 				0x32
#define CLK_X_OFF 			0x33
#define EN_X_ON 				0x34
#define EN_X_OFF 				0x35
#define DIR_X_ON 				0x36
#define DIR_X_OFF 			0x37
#define PWR_X_ON 				0x38
#define PWR_X_OFF 			0x39
#define RES_X_ON 				0x40
#define RES_X_OFF 			0x41
#define OTHER_ON_X 			0x42
#define OTHER_OFF_X 		0x44

#define CLK_Y_ON 				0x46
#define CLK_Y_OFF 			0x47
#define EN_Y_ON 				0x48
#define EN_Y_OFF 				0x49
#define DIR_Y_ON 				0x50
#define DIR_Y_OFF 			0x51
#define PWR_Y_ON 				0x52
#define PWR_Y_OFF 			0x53
#define RES_Y_ON 				0x54
#define RES_Y_OFF 			0x55
#define OTHER_ON_Y 			0x56
#define OTHER_OFF_Y 		0x58
	
#define CLK_Z_ON 				0x60
#define CLK_Z_OFF 			0x61
#define EN_Z_ON 				0x62
#define EN_Z_OFF 				0x63
#define DIR_Z_ON 				0x64
#define DIR_Z_OFF 			0x65
#define PWR_Z_ON 				0x66
#define PWR_Z_OFF 			0x67
#define RES_Z_ON 				0x68
#define RES_Z_OFF 			0x69
#define OTHER_ON_Z 			0x70
#define OTHER_OFF_Z 		0x72

#define FULL_X 				0x73
#define HALF_X 				0x74
#define RES0_X 				0x75
#define RES1_X 				0x76
#define BUTTON_X 		 	0x77

#define FULL_Y				0x78
#define HALF_Y				0x79
#define RES0_Y 				0x80
#define RES1_Y 				0x81
#define BUTTON_Y			0x82

#define FULL_Z 				0x83
#define HALF_Z 				0x84
#define RES0_Z 				0x85
#define RES1_Z 				0x86
#define BUTTON_Z 			0x87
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
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_ADC1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
uint8_t Rx_Buffer[8] = {0};
uint8_t Rx_data = 0;
uint8_t Rx_index = 0;

uint8_t x_data_correct 		= 0;
uint8_t y_data_correct 		= 0;
uint8_t z_data_correct 		= 0;
uint8_t speed_1_correct 	= 0;
uint8_t speed_2_correct 	= 0;
uint8_t speed_3_correct 	= 0;
uint8_t low_res_correct 	= 0;
uint8_t high_res_correct 	= 0;
uint8_t cchi_on_correct 	= 0;
uint8_t cchi_off_correct 	= 0;
uint8_t half_cur_correct 	= 0;
uint8_t full_cur_correct 	= 0;
uint8_t dtien_on_correct 	= 0;
uint8_t dtien_off_correct = 0;

uint32_t time 	= 0;
uint32_t start 	= 0;

uint16_t data_ADC[8] = {0};
static float Get_Ample = 0.0;
static float Voltage_channel_0 = 0.0;
static float Value_Ample = 0;
static char TX_Buffer_ample[18];
uint8_t ScanTest_page1_correct = 0;
uint8_t ScanTest_page2_correct = 0;

uint8_t opto_1_correct 	= 0;
uint8_t opto_2_correct 	= 0;
uint8_t opto_3_correct 	= 0;
uint8_t opto_4_correct 	= 0;
uint8_t opto_5_correct 	= 0;
uint8_t opto_6_correct 	= 0;
uint8_t opto_7_correct 	= 0;
uint8_t opto_8_correct 	= 0;
uint8_t opto_9_correct 	= 0;
uint8_t opto_10_correct = 0;
uint8_t opto_11_correct = 0;
uint8_t opto_12_correct = 0;

uint8_t opto_13_correct = 0;
uint8_t opto_14_correct = 0;
uint8_t opto_15_correct = 0;
uint8_t opto_16_correct = 0;
uint8_t opto_17_correct = 0;
uint8_t opto_18_correct = 0;
uint8_t opto_19_correct = 0;
uint8_t opto_20_correct = 0;

uint8_t clk_x_correct 					= 0;
uint8_t en_x_correct 						= 0;
uint8_t dir_x_correct 					= 0;
uint8_t pwr_x_correct 					= 0;
uint8_t res_x_correct 					= 0;
uint8_t other_on_off_x_correct 	= 0;

uint8_t clk_y_correct 					= 0;
uint8_t en_y_correct 						= 0;
uint8_t dir_y_correct 					= 0;
uint8_t pwr_y_correct 					= 0;
uint8_t res_y_correct 					= 0;
uint8_t other_on_off_y_correct 	= 0;

uint8_t clk_z_correct 					= 0;
uint8_t en_z_correct 						= 0;
uint8_t dir_z_correct 					= 0;
uint8_t pwr_z_correct 					= 0;
uint8_t res_z_correct 					= 0;
uint8_t other_on_off_z_correct 	= 0;

uint8_t full_x_correct = 0;
uint8_t half_x_correct = 0;
uint8_t res0_x_correct = 0;
uint8_t res1_x_correct = 0;
uint8_t x_correct = 0;

uint8_t full_y_correct = 0;
uint8_t half_y_correct = 0;
uint8_t res0_y_correct = 0;
uint8_t res1_y_correct = 0;
uint8_t y_correct = 0;

uint8_t full_z_correct = 0;
uint8_t half_z_correct = 0;
uint8_t res0_z_correct = 0;
uint8_t res1_z_correct = 0;
uint8_t z_correct = 0;

void SysTick_Init(void) 
{
    uint32_t ticks = SystemCoreClock / 100000; //72000000/100000=720 -> 720/72000000=10us/uwTick
    SysTick->LOAD = ticks - 1;
    SysTick->VAL = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk | SysTick_CTRL_ENABLE_Msk;
}
void delay_10us(uint32_t N)
{
	uint32_t start_time = uwTick;
	while(uwTick - start_time < N){}
	return;
}

void Erase_Buffer()
{
	memset(Rx_Buffer, 0, sizeof(Rx_Buffer));
	Rx_index = 0;
}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{	
	if(huart->Instance == USART1)
	{
		Rx_Buffer[Rx_index] = Rx_data;
		Rx_index++;
		Rx_data = 0;
		if(Rx_Buffer[0] == 0x04 && Rx_Buffer[1] == 0xFF && Rx_Buffer[2] == 0xFF && Rx_Buffer[3] == 0xFF)
		{
			Erase_Buffer();
		}
		if(((Rx_Buffer[5] == 0xFF)&&(Rx_Buffer[6] == 0xFF)&&(Rx_Buffer[7] == 0xFF)))
		{
			switch(Rx_Buffer[1])
			{
				/*--------------------PAGE 0-----------------------------*/
				case STOP:
					x_data_correct    = 0;
					y_data_correct    = 0;
					z_data_correct    = 0;
					speed_1_correct   = 0;
					speed_2_correct   = 0;
					speed_3_correct   = 0;
					low_res_correct   = 0;
					high_res_correct  = 0;
					cchi_on_correct   = 0;
					cchi_off_correct  = 0;
					half_cur_correct  = 0;
					full_cur_correct  = 0;
					dtien_on_correct  = 0;
					dtien_off_correct = 0;
					Erase_Buffer();
				break;
				
				case RUN_X:
					x_data_correct = 1;
					y_data_correct = 0;
					z_data_correct = 0;
					Erase_Buffer();
				break;
				
				case RUN_Y:
					x_data_correct = 0;
					y_data_correct = 1;
					z_data_correct = 0;
					Erase_Buffer();
				break;
				
				case RUN_Z:
					x_data_correct = 0;
					y_data_correct = 0;
					z_data_correct = 1;
					Erase_Buffer();
				break;
				
				case 0x01:
					speed_1_correct = 1;
					speed_2_correct = 0;
					speed_3_correct = 0;
					Erase_Buffer();
				break;
				
				case 0x02:
					speed_1_correct = 0;
					speed_2_correct = 1;
					speed_3_correct = 0;
					Erase_Buffer();
				break;
				
				case 0x03:
					speed_1_correct = 0;
					speed_2_correct = 0;
					speed_3_correct = 1;
					Erase_Buffer();
				break;
				
				case LOW_RES:
					low_res_correct  = 1;
					high_res_correct = 0;
					Erase_Buffer();
				break;
				
				case HIGH_RES:
					low_res_correct  = 0;
					high_res_correct = 1;
					Erase_Buffer();
				break;
				
				case CCHI_ON:
					cchi_off_correct = 0;
					cchi_on_correct  = 1;
					Erase_Buffer();
				break;
				
				case CCHI_OFF:
					cchi_off_correct = 1;
					cchi_on_correct  = 0;
					Erase_Buffer();
				break;
				
				case HALF_CUR:
					half_cur_correct = 1;
					full_cur_correct = 0;
					Erase_Buffer();
				break;
				
				case FULL_CUR:
					full_cur_correct = 1;
					half_cur_correct = 0;
					Erase_Buffer();			
				break;
				
				case DTIEN_ON:
					dtien_on_correct  = 1;
					dtien_off_correct = 0;
					Erase_Buffer();
				break;
				
				case DTIEN_OFF:
					dtien_on_correct  = 0;
					dtien_off_correct = 1;
					Erase_Buffer();
				break;
				/*-------------------------------------------------------*/
				
				/*--------------------PAGE 1-----------------------------*/
				case SCAN_TEST_1:
					ScanTest_page1_correct = 1;
					Erase_Buffer();
				break;
				/*-------------------------------------------------------*/
				
				/*--------------------PAGE 2-----------------------------*/
				case SCAN_TEST_2:
					ScanTest_page2_correct = 1;
					Erase_Buffer();
				break; 
				/*-------------------------------------------------------*/
				
				/*--------------------PAGE 3-----------------------------*/
				case OPTO_1:
					opto_1_correct = 1;
					Erase_Buffer();
				break;
				
				case OPTO_2:
					opto_2_correct = 1;
					Erase_Buffer();
				break;
				
				case OPTO_3:
					opto_3_correct = 1;
					Erase_Buffer();
				break;
				
				case OPTO_4:
					opto_4_correct = 1;
					Erase_Buffer();
				break;
				
				case OPTO_5:
					opto_5_correct = 1;
					Erase_Buffer();
				break;
				
				case OPTO_6:
					opto_6_correct = 1;
					Erase_Buffer();
				break;
				
				case OPTO_7:
					opto_7_correct = 1;
					Erase_Buffer();
				break;
				
				case OPTO_8:
					opto_8_correct = 1;
					Erase_Buffer();
				break;
				
				case OPTO_9:
					opto_9_correct = 1;
					Erase_Buffer();
				break;
				
				case OPTO_10:
					opto_10_correct = 1;
					Erase_Buffer();
				break;
				
				case OPTO_11:
					opto_11_correct = 1;
					Erase_Buffer();
				break;
				
				case OPTO_12:
					opto_12_correct = 1;
					Erase_Buffer();
				break;
				/*-------------------------------------------------------*/
				
				/*--------------------PAGE 4-----------------------------*/
				case OPTO_13:
					opto_13_correct = 1;
					Erase_Buffer();
				break;
				
				case OPTO_14:
					opto_14_correct = 1;
					Erase_Buffer();
				break;
				
				case OPTO_15:
					opto_15_correct = 1;
					Erase_Buffer();
				break;
				
				case OPTO_16:
					opto_16_correct = 1;
					Erase_Buffer();
				break;
				
				case OPTO_17:
					opto_17_correct = 1;
					Erase_Buffer();
				break;
				
				case OPTO_18:
					opto_18_correct = 1;
					Erase_Buffer();
				break;
				
				case OPTO_19:
					opto_19_correct = 1;
					Erase_Buffer();
				break;
				
				case OPTO_20:
					opto_20_correct = 1;
					Erase_Buffer();
				break;
				/*-------------------------------------------------------*/
				
				/*--------------------PAGE 5-----------------------------*/
				case CLK_X_ON:
					clk_x_correct = 1;
					Erase_Buffer();
				break;
				
				case CLK_X_OFF:
					clk_x_correct = 0;
					Erase_Buffer();
				break;
				
				case EN_X_ON :
					en_x_correct = 1;
					Erase_Buffer();
				break;
				
				case EN_X_OFF:
					en_x_correct = 0;
					Erase_Buffer();
				break;
				
				case DIR_X_ON:
					dir_x_correct = 1;
					Erase_Buffer();
				break;
				
				case DIR_X_OFF:
					dir_x_correct = 0;
					Erase_Buffer();
				break;
				
				case PWR_X_ON:
					pwr_x_correct = 1;
					Erase_Buffer();
				break;
				
				case PWR_X_OFF:
					pwr_x_correct = 0;
					Erase_Buffer();
				break;
				
				case RES_X_ON:
					res_x_correct = 1;
					Erase_Buffer();
				break;
				
				case RES_X_OFF:
					res_x_correct = 0;
					Erase_Buffer();
				break;
			
				case OTHER_ON_X:
					other_on_off_x_correct = 1;
					Erase_Buffer();
				break;
				
				case OTHER_OFF_X:
					other_on_off_x_correct = 0;
					Erase_Buffer();
				break;
				/*-------------------------------------------------------*/
				
				/*--------------------PAGE 6-----------------------------*/
				case CLK_Y_ON:
					clk_y_correct = 1;
					Erase_Buffer();
				break;
				
				case CLK_Y_OFF:
					clk_y_correct = 0;
					Erase_Buffer();
				break;
				
				case EN_Y_ON :
					en_y_correct = 1;
					Erase_Buffer();
				break;
				
				case EN_Y_OFF:
					en_y_correct = 0;
					Erase_Buffer();
				break;
				
				case DIR_Y_ON:
					dir_y_correct = 1;
					Erase_Buffer();
				break;
				
				case DIR_Y_OFF:
					dir_y_correct = 0;
					Erase_Buffer();
				break;
				
				case PWR_Y_ON:
					pwr_y_correct = 1;
					Erase_Buffer();
				break;
				
				case PWR_Y_OFF:
					pwr_y_correct = 0;
					Erase_Buffer();
				break;
				
				case RES_Y_ON:
					res_y_correct = 1;
					Erase_Buffer();
				break;
				
				case RES_Y_OFF:
					res_y_correct = 0;
					Erase_Buffer();
				break;
			
				case OTHER_ON_Y:
					other_on_off_y_correct = 1;
					Erase_Buffer();
				break;
				
				case OTHER_OFF_Y:
					other_on_off_y_correct = 0;
					Erase_Buffer();
				break;
				/*-------------------------------------------------------*/
				
				/*--------------------PAGE 7-----------------------------*/
				case CLK_Z_ON:
					clk_z_correct = 1;
					Erase_Buffer();
				break;
				
				case CLK_Z_OFF:
					clk_z_correct = 0;
					Erase_Buffer();
				break;
				
				case EN_Z_ON :
					en_z_correct = 1;
					Erase_Buffer();
				break;
				
				case EN_Z_OFF:
					en_z_correct = 0;
					Erase_Buffer();
				break;
				
				case DIR_Z_ON:
					dir_z_correct = 1;
					Erase_Buffer();
				break;
				
				case DIR_Z_OFF:
					dir_z_correct = 0;
					Erase_Buffer();
				break;
				
				case PWR_Z_ON:
					pwr_z_correct = 1;
					Erase_Buffer();
				break;
				
				case PWR_Z_OFF:
					pwr_z_correct = 0;
					Erase_Buffer();
				break;
				
				case RES_Z_ON:
					res_z_correct = 1;
					Erase_Buffer();
				break;
				
				case RES_Z_OFF:
					res_z_correct = 0;
					Erase_Buffer();
				break;
			
				case OTHER_ON_Z :
					other_on_off_z_correct = 1;
					Erase_Buffer();
				break;
				
				case OTHER_OFF_Z:
					other_on_off_z_correct = 0;
					Erase_Buffer();
				break;
				/*-------------------------------------------------------*/	
				
				/*--------------------PAGE 8-----------------------------*/
				case FULL_X:
					full_x_correct = 1;
					Erase_Buffer();
				break;
				
				case HALF_X:
					half_x_correct = 1;
					Erase_Buffer();
				break;
				
				case RES0_X:
					res0_x_correct = 1;
					Erase_Buffer();	
				break;
				
				case RES1_X:
					res1_x_correct = 1;
					Erase_Buffer();
				break;
			
				case BUTTON_X:
					x_correct = 1;
					Erase_Buffer();
				break;
				/*-------------------------------------------------------*/	
				
				/*--------------------PAGE 9-----------------------------*/
				case FULL_Y:
					full_y_correct = 1;
					Erase_Buffer();
				break;
				
				case HALF_Y:
					half_y_correct = 1;
					Erase_Buffer();
				break;
				
				case RES0_Y:
					res0_y_correct = 1;
					Erase_Buffer();
				break;
				
				case RES1_Y:
					res1_y_correct = 1;
					Erase_Buffer();
				break;
				
				case BUTTON_Y:
					y_correct = 1;
					Erase_Buffer();
				break;
				/*-------------------------------------------------------*/

				/*--------------------PAGE 10----------------------------*/
				case FULL_Z:
					full_z_correct = 1;
					Erase_Buffer();
				break;
				
				case HALF_Z:
					half_z_correct = 1;
					Erase_Buffer();
				break;
				
				case RES0_Z:
					res0_z_correct = 1;
					Erase_Buffer();
				break;
				
				case RES1_Z:
					res1_z_correct = 1;
					Erase_Buffer();
				break;
				
				case BUTTON_Z:
					z_correct = 1;
					Erase_Buffer();
				break;
				/*-------------------------------------------------------*/

				/*--------------------PAGE 11----------------------------*/
				
				/*-------------------------------------------------------*/
			}
		}
		HAL_UART_Receive_IT(&huart1, &Rx_data, sizeof(Rx_data));
	}
}

void clk_HZ(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, uint16_t pulses_clk, uint32_t time_clk)
{
	uint16_t count = 0;	
	uint32_t start_time = uwTick;
	 
	while (count < pulses_clk)
	{
		if(uwTick - time >= time_clk)
		{
			GPIOx->BSRR = ((GPIOx->ODR & GPIO_Pin) << 16u) | (~(GPIOx->ODR) & GPIO_Pin);
			
			time = uwTick;
		}
		while (uwTick - start_time < time_clk){} 
		start_time = uwTick;
		count++;
	}
}

void axis_X(uint8_t clk, GPIO_PinState Pin_PWR, GPIO_PinState Pin_DIRECTION)
{
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_RESET);
	
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, Pin_PWR);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, Pin_DIRECTION);
	clk_HZ(GPIOB, GPIO_PIN_5, 500, clk);
}

void axis_Y(uint8_t clk, GPIO_PinState Pin_PWR, GPIO_PinState Pin_DIRECTION)
{
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_RESET);
	
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, Pin_PWR);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, Pin_DIRECTION);
	clk_HZ(GPIOB, GPIO_PIN_5, 500, clk);
}

void axis_Z(uint8_t clk, GPIO_PinState Pin_PWR, GPIO_PinState Pin_DIRECTION)
{
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_RESET);
	
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, Pin_PWR);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, Pin_DIRECTION);
	clk_HZ(GPIOB, GPIO_PIN_5, 500, clk);
}

void Function_Poiter_XYZ(void(*Axis)(uint8_t clk, GPIO_PinState Pin_PWR, GPIO_PinState Pin_DIRECTION), uint8_t clk)
{				
//		Axis(clk, GPIO_PIN_RESET, GPIO_PIN_SET);
	
	start = uwTick;
	while ((uwTick - start) < 100000){Axis(clk, GPIO_PIN_RESET, GPIO_PIN_SET);} //1s
	start = uwTick;
	while((uwTick - start) < 50000){Axis(clk, GPIO_PIN_SET, GPIO_PIN_SET);} //0.5s
	start = uwTick;
	while((uwTick - start) < 100000){Axis(clk, GPIO_PIN_RESET, GPIO_PIN_RESET);}	//1s
}

float Calculate_Ample()
{
	HAL_ADC_Start_DMA(&hadc1, (uint32_t *)data_ADC, 8);
	delay_10us(10000);
	Voltage_channel_0 = (((float)(data_ADC[0] + data_ADC[1] + data_ADC[2] + data_ADC[3] + data_ADC[4] + data_ADC[5] + data_ADC[6] + data_ADC[7])/8.0) * 5.1 / 4095.0)+0.05; 
	//Voltage_channel_0 = ((float)Voltage_channel_0 * 5.1 / 4095.0) + 0.06; 
	Get_Ample = ((Voltage_channel_0 - 0.36)/49.7)/0.001;
//	HAL_ADC_Stop_DMA(&hadc1);	
	return Get_Ample;
}	

void Tranmit_Buffer_Ample(uint16_t index, float value)
{
	sprintf(TX_Buffer_ample, "i%d.txt=\"%.3f\"\xff\xff\xff",index, value);
	HAL_UART_Transmit(&huart1, (uint8_t*)TX_Buffer_ample, strlen(TX_Buffer_ample), 100000);
	uint32_t start_time = uwTick;
	while(uwTick - start_time < 100000){}
	memset(TX_Buffer_ample, 0, sizeof(TX_Buffer_ample));
}

void Scan_Test_Page_1(void)
{
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_15, GPIO_PIN_SET);
	Value_Ample = Calculate_Ample();
	Tranmit_Buffer_Ample(1, Value_Ample);

	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_15, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
	Value_Ample = Calculate_Ample();
	Tranmit_Buffer_Ample(2, Value_Ample);

	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
	Value_Ample = Calculate_Ample();
	Tranmit_Buffer_Ample(3, Value_Ample);

	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
	Value_Ample = Calculate_Ample();
	Tranmit_Buffer_Ample(4, Value_Ample);
	
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_SET);
	Value_Ample = Calculate_Ample();
	Tranmit_Buffer_Ample(5, Value_Ample);
	
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_SET);
	Value_Ample = Calculate_Ample();
	Tranmit_Buffer_Ample(6, Value_Ample);
	
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
	Value_Ample = Calculate_Ample();
	Tranmit_Buffer_Ample(7, Value_Ample);
	
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_SET);
	Value_Ample = Calculate_Ample();
	Tranmit_Buffer_Ample(8, Value_Ample);
	
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);
	Value_Ample = Calculate_Ample();
	Tranmit_Buffer_Ample(9, Value_Ample);
	
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_SET);
	Value_Ample = Calculate_Ample();
	Tranmit_Buffer_Ample(10, Value_Ample);
	
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_SET);
	Value_Ample = Calculate_Ample();
	Tranmit_Buffer_Ample(11, Value_Ample);
	
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_SET);
	Value_Ample = Calculate_Ample();
	Tranmit_Buffer_Ample(12, Value_Ample);
}

void Scan_Test_Page_2(void)
{
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);
	Value_Ample = Calculate_Ample();
	Tranmit_Buffer_Ample(13, Value_Ample);
	
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_SET);
	Value_Ample = Calculate_Ample();
	Tranmit_Buffer_Ample(14, Value_Ample);
	
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_12, GPIO_PIN_SET);
	Value_Ample = Calculate_Ample();
	Tranmit_Buffer_Ample(15, Value_Ample);
	
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_12, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_SET);
	Value_Ample = Calculate_Ample();
	Tranmit_Buffer_Ample(16, Value_Ample);
	
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_SET);
	Value_Ample = Calculate_Ample();
	Tranmit_Buffer_Ample(17, Value_Ample);
	
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_SET);
	Value_Ample = Calculate_Ample();
	Tranmit_Buffer_Ample(18, Value_Ample);
	
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_SET);
	Value_Ample = Calculate_Ample();
	Tranmit_Buffer_Ample(19, Value_Ample);
	
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
	Value_Ample = Calculate_Ample();
	Tranmit_Buffer_Ample(20, Value_Ample);
}

void All_Page_Handle(void)
{
	//---------------------------Page 0-------------------------------------------
	if(x_data_correct == 1)
	{
		while(speed_1_correct == 1)
		{	
			Function_Poiter_XYZ(axis_X, CLK_2000HZ);
		}
		while(speed_2_correct == 1)
		{
			Function_Poiter_XYZ(axis_X, CLK_2500HZ);
		}
		while(speed_3_correct == 1)
		{
			Function_Poiter_XYZ(axis_X, CLK_3000HZ);
		}
	}
	else if(y_data_correct == 1)
	{
		while(speed_1_correct == 1)
		{
			Function_Poiter_XYZ(axis_Y, CLK_2000HZ);
		}
		while(speed_2_correct == 1)
		{
			Function_Poiter_XYZ(axis_Y, CLK_2500HZ);
		}
		while(speed_3_correct == 1)
		{
			Function_Poiter_XYZ(axis_Y, CLK_3000HZ);
		}
	}
	else if(z_data_correct == 1)
	{
		while(speed_1_correct == 1)
		{
			Function_Poiter_XYZ(axis_Z, CLK_2000HZ);
		}
		while(speed_2_correct == 1)
		{
			Function_Poiter_XYZ(axis_Z, CLK_2500HZ);
		}
		while(speed_3_correct == 1)
		{
			Function_Poiter_XYZ(axis_Z, CLK_3000HZ);
		}
	}
	
	else if(low_res_correct == 1)
	{
	
	}
	else if(high_res_correct == 1)
	{
	
	}

	else if(cchi_on_correct == 1)
	{

	}
	else if(cchi_off_correct == 1)
	{

	}

	else if(half_cur_correct == 1)
	{
	
	}
	else if(full_cur_correct == 1)
	{

	}

	else if(dtien_on_correct == 1)
	{
	
	}
	else if(dtien_off_correct == 1)
	{
	
	}
	//------------------------------------------------------------------------------
	
	//---------------------------Page 1---------------------------------------------
	else if(ScanTest_page1_correct == 1)
	{
		Scan_Test_Page_1();
		ScanTest_page1_correct = 0;
	}
	//------------------------------------------------------------------------------
		
	//---------------------------Page 2---------------------------------------------
	else if(ScanTest_page2_correct == 1)
	{
		Scan_Test_Page_2();
		ScanTest_page2_correct = 0;
	}
	//------------------------------------------------------------------------------
	
	//---------------------------Page 3---------------------------------------------
	else if(opto_1_correct == 1)
	{
		clk_HZ(GPIOC, GPIO_PIN_15, 500, CLK_50000HZ);
		opto_1_correct = 0;
	}
	else if(opto_2_correct == 1)
	{
		clk_HZ(GPIOA, GPIO_PIN_1, 500, CLK_50000HZ);
		opto_2_correct = 0;
	}
	else if(opto_3_correct == 1)
	{
		clk_HZ(GPIOA, GPIO_PIN_4, 500, CLK_50000HZ);
		opto_3_correct = 0;
	}
	else if(opto_4_correct == 1)
	{
		clk_HZ(GPIOA, GPIO_PIN_5, 500, CLK_50000HZ);
		opto_4_correct = 0;
	}
	else if(opto_5_correct == 1)
	{
		clk_HZ(GPIOA, GPIO_PIN_6, 500, CLK_50000HZ);
		opto_5_correct = 0;
	}
	else if(opto_6_correct == 1)
	{
		clk_HZ(GPIOA, GPIO_PIN_7, 500, CLK_50000HZ);
		opto_6_correct = 0;
	}
	else if(opto_7_correct == 1)
	{
		clk_HZ(GPIOB, GPIO_PIN_0, 500, CLK_50000HZ);
		opto_7_correct = 0;
	}
	else if(opto_8_correct == 1)
	{
		clk_HZ(GPIOB, GPIO_PIN_1, 500, CLK_50000HZ);
		opto_8_correct = 0;
	}
	else if(opto_9_correct == 1)
	{
		clk_HZ(GPIOB, GPIO_PIN_12, 500, CLK_50000HZ);
		opto_9_correct = 0;
	}
	else if(opto_10_correct == 1)
	{
		clk_HZ(GPIOB, GPIO_PIN_13, 500, CLK_50000HZ);
		opto_10_correct = 0;
	}
	else if(opto_11_correct == 1)
	{
		clk_HZ(GPIOB, GPIO_PIN_14, 500, CLK_50000HZ);
		opto_11_correct = 0;
	}
	else if(opto_12_correct == 1)
	{
		clk_HZ(GPIOB, GPIO_PIN_15, 500, CLK_50000HZ);
		opto_12_correct = 0;
	}
	//------------------------------------------------------------------------------
	
	//---------------------------Page 4---------------------------------------------	
	else if(opto_13_correct == 1)
	{
		clk_HZ(GPIOA, GPIO_PIN_8, 500, CLK_50000HZ);
		opto_13_correct = 0;
	}
	else if(opto_14_correct == 1)
	{
		clk_HZ(GPIOA, GPIO_PIN_11, 500, CLK_50000HZ);
		opto_14_correct = 0;
	}
	else if(opto_15_correct == 1)
	{
		clk_HZ(GPIOA, GPIO_PIN_12, 500, CLK_50000HZ);
		opto_15_correct = 0;
	}
	else if(opto_16_correct == 1)
	{
		clk_HZ(GPIOA, GPIO_PIN_15, 500, CLK_50000HZ);
		opto_16_correct = 0;
	}
	else if(opto_17_correct == 1)
	{
		clk_HZ(GPIOB, GPIO_PIN_3, 500, CLK_50000HZ);
		opto_17_correct = 0;
	}
	else if(opto_18_correct == 1)
	{
		clk_HZ(GPIOB, GPIO_PIN_4, 500, CLK_50000HZ);
		opto_18_correct = 0;
	}
	else if(opto_19_correct == 1)
	{
		clk_HZ(GPIOB, GPIO_PIN_5, 500, CLK_50000HZ);
		opto_19_correct = 0;
	}
	else if(opto_20_correct == 1)
	{
		clk_HZ(GPIOB, GPIO_PIN_8, 500, CLK_50000HZ);
		opto_20_correct = 0;
	}
	//------------------------------------------------------------------------------
	
	//---------------------------Page 5---------------------------------------------
	else if(clk_x_correct == 1)
	{
		while(clk_x_correct == 1) {clk_HZ(GPIOB, GPIO_PIN_1, 500, CLK_50000HZ);}
	}
	else if(clk_x_correct == 0)
	{
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
	}
	else if(en_x_correct == 1)
	{
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_RESET);
	}
	else if(en_x_correct == 0)
	{
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_SET);
	}
	else if(dir_x_correct == 1)
	{
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
	}
	else if(dir_x_correct == 0)
	{
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
	}
	else if(pwr_x_correct == 1)
	{
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_SET);
	}
	else if(pwr_x_correct == 0)
	{
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_RESET);
	}
	else if(res_x_correct == 1)
	{}
	else if(res_x_correct == 0)
	{}
	else if(other_on_off_x_correct == 1)
	{
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_15, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1,  GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4,  GPIO_PIN_RESET);
		
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);
		
		while(other_on_off_x_correct == 1)
		{
			clk_HZ(GPIOA, GPIO_PIN_5, 500, CLK_50000HZ);
			clk_HZ(GPIOB, GPIO_PIN_15, 500, CLK_50000HZ);
		}
	}
	else if(other_on_off_x_correct == 0)
	{
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_15, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1,  GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4,  GPIO_PIN_SET);
		
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_SET);
	}
	//------------------------------------------------------------------------------
	
	//---------------------------Page 6---------------------------------------------
	else if(clk_y_correct == 1)
	{
		while(clk_y_correct == 1) {clk_HZ(GPIOB, GPIO_PIN_15, 500, CLK_50000HZ);}
	}
	else if(clk_y_correct == 0)
	{
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_RESET);
	}
	else if(en_y_correct == 1)
	{
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_RESET);
	}
	else if(en_y_correct == 0)
	{
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_SET);
	}
	else if(dir_y_correct == 1)
	{
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_SET);
	}
	else if(dir_y_correct == 0)
	{
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);
	}
	else if(pwr_y_correct == 1)
	{
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);
	}
	else if(pwr_y_correct == 0)
	{
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);
	}
	else if(res_y_correct == 1)
	{}
	else if(res_y_correct == 0)
	{}
	else if(other_on_off_y_correct == 1)
	{
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_15, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1,  GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4,  GPIO_PIN_RESET);
		
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
		
		while(other_on_off_y_correct == 1)
		{
			clk_HZ(GPIOA, GPIO_PIN_5, 500, CLK_50000HZ);
			clk_HZ(GPIOB, GPIO_PIN_1, 500, CLK_50000HZ);
		}
	}
	else if(other_on_off_y_correct == 0)
	{
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_15, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1,  GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4,  GPIO_PIN_SET);
		
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
	}
	//------------------------------------------------------------------------------
	
	//---------------------------Page 7---------------------------------------------
	else if(clk_z_correct == 1)
	{
		while(clk_z_correct == 1) {clk_HZ(GPIOA, GPIO_PIN_5, 500, CLK_50000HZ);}
	}
	else if(clk_z_correct == 0)
	{
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
	}
	else if(en_z_correct == 1)
	{
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
	}
	else if(en_z_correct == 0)
	{
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
	}
	else if(dir_z_correct == 1)
	{
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
	}
	else if(dir_z_correct == 0)
	{
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
	}
	else if(pwr_z_correct == 1)
	{
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_15, GPIO_PIN_SET);
	}
	else if(pwr_z_correct == 0)
	{
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_15, GPIO_PIN_RESET);
	}
	else if(res_z_correct == 1)
	{}
	else if(res_z_correct == 0)
	{}
	else if(other_on_off_z_correct == 1)
	{
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
		
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);
		
		while(other_on_off_z_correct == 1)
		{
			clk_HZ(GPIOB, GPIO_PIN_1, 500, CLK_50000HZ);
			clk_HZ(GPIOB, GPIO_PIN_15, 500, CLK_50000HZ);
		}
	}
	else if(other_on_off_z_correct == 0)
	{
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
		
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_SET);
	}
	//------------------------------------------------------------------------------
	
	//---------------------------Page 8---------------------------------------------
	//------------------------------------------------------------------------------
	
	//---------------------------Page 9---------------------------------------------
	//------------------------------------------------------------------------------
	
	//---------------------------Page 10--------------------------------------------
	//------------------------------------------------------------------------------
	
	//---------------------------Page 11--------------------------------------------
	//------------------------------------------------------------------------------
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
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */
	SysTick_Init();
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_14, GPIO_PIN_SET);
	HAL_UART_Receive_IT(&huart1, &Rx_data, 1);
//	HAL_ADC_PollForConversion(&hadc1, 1);
	
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
	
  while (1)
  {
//		axis_X(CLK_2000HZ, GPIO_PIN_RESET, GPIO_PIN_RESET);    

//		Value_Ample = Calculate_Ample();
		All_Page_Handle();
		
	}
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_1CYCLE_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_15, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1|GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_6
                          |GPIO_PIN_7|GPIO_PIN_8|GPIO_PIN_11|GPIO_PIN_12
                          |GPIO_PIN_15, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_12|GPIO_PIN_13
                          |GPIO_PIN_14|GPIO_PIN_15|GPIO_PIN_3|GPIO_PIN_4
                          |GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_7|GPIO_PIN_8
                          |GPIO_PIN_9, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC15 */
  GPIO_InitStruct.Pin = GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PA1 PA4 PA5 PA6
                           PA7 PA8 PA11 PA12
                           PA15 */
  GPIO_InitStruct.Pin = GPIO_PIN_1|GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_6
                          |GPIO_PIN_7|GPIO_PIN_8|GPIO_PIN_11|GPIO_PIN_12
                          |GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB0 PB1 PB12 PB13
                           PB14 PB15 PB3 PB4
                           PB5 PB6 PB7 PB8
                           PB9 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_12|GPIO_PIN_13
                          |GPIO_PIN_14|GPIO_PIN_15|GPIO_PIN_3|GPIO_PIN_4
                          |GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_7|GPIO_PIN_8
                          |GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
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

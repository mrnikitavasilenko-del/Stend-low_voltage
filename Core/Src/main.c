/* USER CODE BEGIN Header */
//Plata ypravleniya stendom IGBT_PM1 low voltage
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
#include "arm_math.h"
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
ADC_HandleTypeDef hadc2;

CAN_HandleTypeDef hcan1;

TIM_HandleTypeDef htim5;
TIM_HandleTypeDef htim7;

/* USER CODE BEGIN PV */
uint8_t Start = 3;
uint8_t BK = 3;
uint8_t previous_Bit2 = 4;
uint8_t VP = 3;
uint8_t previous_Bit1 = 4;
uint8_t ready = 0;

uint8_t Eigbt = 0;
uint8_t Uch = 0;
uint8_t Ich = 0;
uint8_t avariya = 0;

uint8_t Out1 = 3;
uint8_t Out0 = 3;
uint8_t IMAX = 3;

uint16_t Uout;
uint16_t U_IGBT;
uint16_t Iout;

uint16_t ccr_value_TIM5 = 65535;
volatile uint8_t state = 4;
uint8_t impulse = 0;

uint16_t Uzad = 67;
uint16_t Uyct = 290; // *********************** соответствует 67В
float Izad = 0;
uint16_t Iadc = 0;
uint16_t Ierr = 0;
volatile uint16_t Iyct;

uint8_t Err = 0;
uint8_t Pusk = 3;
uint8_t zaryad = 3;
uint8_t End = 3;
uint8_t Imp = 3;
volatile uint32_t Time = 0;
uint32_t q = 0;
uint8_t St = 0;
uint8_t CAN_error = 0;
uint16_t CAN = 1000;

float sqrt_LC = 422.83f; // L = 22.7, C = 11900, sqrt(L*C)
float sqrt_C_div_L = 18.56f; // sqrt(C/L);
float current_time;
float time_delay_comparator;
float time_delay_adc;
float I_comparator;
float I_ADC;

uint32_t start_time, stop_time;

#define Bottom_Pin_Reset 	GPIOE->BSRR = GPIO_BSRR_BR8;
#define Top_Pin_Reset 		GPIOE->BSRR = GPIO_BSRR_BR9;
#define osc_signal_High 	GPIOE->BSRR = GPIO_BSRR_BS10;

// DSH_AddIndicator/SPI3_MOSI/PC12/pin80/ISP.1
#define  DSH_PC12_1      GPIOC->BSRR = GPIO_BSRR_BS12;		// 0x00001000.
#define  DSH_PC12_0      GPIOC->BSRR = GPIO_BSRR_BR12;		// 0x10000000.
#define Toggle_DSH_PC12  GPIOC->ODR ^= (1<<12); 	        // Toggle DSH/PC12.

// CSH_AddIndicator/SPI3_SCK/PC10/pin78/ISP.3
#define  CSH_PC10_1      GPIOC->BSRR = GPIO_BSRR_BS10;		// 0x00000400.
#define  CSH_PC10_0      GPIOC->BSRR = GPIO_BSRR_BR10;		// 0x04000000.
#define Toggle_CSH_PC10  GPIOC->ODR ^= (1<<10); 	        // Toggle CSH/PC10.

#define CFUref  2.50       // [V].
#define CFCoeffIoutAV   330 // A/V for 1:5000; if 1:1000 => 66 A/V
#define CFIout_1A    (4095.0/(737*2))   // 4.964[ADC/A]. For CFCoeffIoutAV=330.


//uint16_t adc_values[15];
//uint8_t adc_index = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_ADC2_Init(void);
static void MX_CAN1_Init(void);
static void MX_TIM7_Init(void);
static void MX_TIM5_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

CAN_FilterTypeDef sFilterConfig;
CAN_TxHeaderTypeDef TxHeader;
CAN_RxHeaderTypeDef RxHeader;

uint8_t TxData[8];
uint8_t RxData[8];
uint8_t previous_RxData[8];
uint32_t TxMailbox;



void TIM5_IRQHandler(void)
{
    // Проверяем, было ли прерывание по сравнению (CC1)
    if (TIM5->SR & TIM_SR_CC1IF)
    {
    	TIM5->SR = 0;  // Сбросить флаг
        state +=1;
		__disable_irq();

		if (state == 1)
		{
		osc_signal_High// osc signal
		Bottom_Pin_Reset
		Top_Pin_Reset
		TxData [2] = (140+VP);
		St = 4;
		Err = 1;
		avariya = 1;
		Ich = 1;
		}

		if (state >= 2)
		{
			GPIOE->BSRR = GPIO_BSRR_BR9;  // Сброс PE9 в LOW
			GPIOE->BSRR = GPIO_BSRR_BR8;  // Сброс PE8 в LOW
			HAL_TIM_OC_Stop_IT(&htim5, TIM_CHANNEL_1);
			HAL_GPIO_WritePin(GPIOE, EXT_Trig_oscil_Pin, RESET);
			End = 1;
		}
		__enable_irq();
    }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan1)// get message from CAN about I, U
{
	HAL_CAN_GetRxMessage(hcan1, CAN_RX_FIFO0, &RxHeader, RxData);
  if (memcmp(RxData, previous_RxData, sizeof(RxData)) != 0)
  {
	  memcpy(previous_RxData, RxData, sizeof(RxData));
	  //Uzad = RxData[0]*10;
	  Izad = RxData[1]*10;
	  //Uyct = (5.29*Uzad)-130.49; // cointing voltage adc value
	  current_time = (asinf(Izad/(Uzad*sqrt_C_div_L)))*sqrt_LC;  // 61 replace to Uzad/ sqrt_LC*asinf((Izad/20)/(61*sqrt_C_div_L));
	  time_delay_adc = current_time-14;
	  if (Izad < 650)
	  {
		  time_delay_adc = current_time-9;
	  }
	  //I_comparator = 15298.8*arm_sin_f32(time_delay_comparator/sqrt_LC);// 61 replace to Uzad / 20*(61*sqrt_C_div_L*arm_sin_f32(time_delay_comparator/sqrt_LC));
	  I_ADC = (Uzad*sqrt_C_div_L*arm_sin_f32(time_delay_adc/sqrt_LC))*0.935;// 61 replace to Uzad / 20*61*sqrt_C_div_L*arm_sin_f32(time_delay_adc/sqrt_LC);*/

	  Iadc = I_ADC*CFIout_1A;
	  //Iadc = Izad*CFIout_1A;

	  //Iadc = I_ADC*CFIout_1A;
	  //ccr_comparator = 2048.0f*((float)(I_comparator-330)/660);//formula for counting CCR for comparator pwm
  }
}

void ADC1_2_IRQHandler(void) {
	start_time = SysTick->VAL;
    if (ADC1->SR & ADC_SR_EOC) // Проверяем флаг EOC ADC2
    {  // Проверяем флаг EOC ADC2
        ADC1->SR &= ~ADC_SR_EOC;   // Сбрасываем флаг (обязательно!)
        Iyct = ADC1->DR;  // Читаем данные
        if (ready == 1)
        {
        	ready = 0;
            Ierr = Iyct;
        }
        //Toggle_CSH_PC10
        // ... Ваш код обработки ADC1 ...
		if ( (Iyct-Ierr > Iadc)) // check if current > target current => stop 1st phase from adc
		{
			osc_signal_High // osc signal
			if (state == 0)
			{
			__disable_irq();
			Top_Pin_Reset
			Bottom_Pin_Reset
			stop_time = SysTick->VAL;
			state = 1;
			HAL_ADC_Stop_IT(&hadc1);
			St = 1;
			ADC1->SR &= ~ADC_SR_EOC;   // Сбрасываем флаг (обязательно!)
			__enable_irq();
			}
		}

    }
    // Прерывания от ADC2 игнорируются
}


//Iadc = Izad*5.554; *****************************************************************************************************************************************************
/*void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)// regular adc conversion
{
	// CSH_AddIndicator/SPI3_SCK/PC10/pin78/ISP.3
	//CSH_PC10_1
	//CSH_PC10_0
	 //Toggle_CSH_PC10  // Toggle CSH/PC10.
	 //ADC2->DR;
		//HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, SET);
	 Iyct = HAL_ADC_GetValue(&hadc1);
		//if (St == 4)
		{
			adc_values[adc_index] = Iyct;
			adc_index++;
		}*/
/*if ( (Iyct > Iadc)) // check if current > target current => stop 1st phase from adc****************************************************
		{
			if (state == 0)
			{
			__disable_irq();
			HAL_GPIO_WritePin(EXT_Trigger_Oscil_GPIO_Port, EXT_Trigger_Oscil_Pin, SET); // osc signal
			HAL_GPIO_WritePin(Top_GPIO_Port, Top_Pin, RESET);
			HAL_GPIO_WritePin(Bottom_GPIO_Port, Bottom_Pin, RESET);
			state = 1;
			ccr_value = TIM5->CNT + Time_second_pulse; // timer second phase
			if (ccr_value >65365)
			{
			  HAL_TIM_OC_Stop_IT(&htim5, TIM_CHANNEL_1);
			  ccr_value = 19440;
			  Err = 1;
			}
			ccr_value = (uint16_t) ccr_value;
			__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_1, ccr_value); // set time for current, 270 mks
			St = 1;
			__enable_irq();
			}
		}
		//HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, RESET);
}*/

void EXTI9_5_IRQHandler(void)  // current > target current => stop 1st phase from comparator
{
	if( EXTI->PR & Fault_Pin)
	{
		EXTI->PR = Fault_Pin;// Сбросить флаг прерывания EXTI9
		// Ваш код для обработки прерывания от PD9 ОШ ?БКА ДРАЙВЕРА
		if (impulse == 1)
		{
			Bottom_Pin_Reset
			Top_Pin_Reset
			osc_signal_High
			HAL_GPIO_WritePin(GPIOC, GPIO_PIN_7, SET);//разряд через резистор, контактор к5
			Eigbt = 1;
			Err = 1;
			avariya = 1;
			HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, RESET);//не будет происходить заряд
			TxData [2] = (120+VP);
		}

	}

	if( EXTI->PR & BK_Pin)
	{
		EXTI->PR = BK_Pin;
		// Сбросить флаг прерывания EXTI5 КРЫШКА ОТКРЫТА
		// Ваш код для обработки прерывания от PD5
		Top_Pin_Reset
		Bottom_Pin_Reset
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_7, SET);//разряд через резистор, контактор к5
		HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, RESET);//не будет происходить заряд
		TxData [2] = (110+VP);
		Err = 1;
		avariya = 1;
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
//DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_TIM5_STOP;	// 0x0000.0008. Debug TIM5 stopped when Core is halted.
  DBGMCU->CR |= DBGMCU_CR_DBG_TIM5_STOP; // stop TIM5 while debug halt
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_CAN1_Init();
  MX_TIM7_Init();
  MX_TIM5_Init();
  /* USER CODE BEGIN 2 */
  {
  //uint32_t v32_tmp;
  //v32_tmp = SystemCoreClock;
  // In file K:\My_E_disk\STM32F_C\a7\lib\system_stm32f10x.c.
  // In variable SystemCoreClock story core frequncy[Hz].
  // Update  SystemCoreClock variable according to Clock Register Values.
  // This subroutine in  system_stm32f10x.c.
   //SystemCoreClockUpdate();

  //v32_tmp = SystemCoreClock;

  //uint32_t SystemCoreClock         = HSI_VALUE;        /*!< System Clock Frequency (Core Clock) */
  }
  HAL_TIM_Base_Start_IT(&htim7);
  HAL_ADCEx_Calibration_Start(&hadc1);
  HAL_ADCEx_Calibration_Start(&hadc2);
  HAL_ADC_Start(&hadc2);
  //HAL_ADCEx_InjectedStart(&hadc2);
  HAL_CAN_Start(&hcan1);
  NVIC_EnableIRQ(ADC1_2_IRQn);  // Разрешаем общее прерывание ADC1 и ADC2
  ADC1->CR1 |= ADC_CR1_EOCIE;  // Разрешаем прерывание по завершению преобразования ADC1
  // ADC2->CR1 не трогаем, чтобы его прерывания не мешали
  #define  CTratsmiterPC_ID    0x060      // PSN110.
  #define  CFilterIDRecBuff0   0x050		// ID=0x050,


  TxHeader.DLC = 8; // data length
  TxHeader.IDE = CAN_ID_STD; // стандартный ID
  TxHeader.RTR = CAN_RTR_DATA;
  TxHeader.StdId = CTratsmiterPC_ID; // ID
  TxHeader.TransmitGlobalTime = DISABLE; // не передавать время

  TxData [0] = 0x07;
  TxData [1] = 6;
  TxData [2] = VP;
  TxData [3] = 4;
  TxData [4] = 3;
  TxData [5] = 2;
  TxData [6] = 1;
  TxData [7] = 0;


  // Configure the filter
  sFilterConfig.FilterActivation = CAN_FILTER_ENABLE;
  sFilterConfig.FilterFIFOAssignment = CAN_FILTER_FIFO0;
  sFilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
  sFilterConfig.FilterIdHigh = CFilterIDRecBuff0<<5;
  sFilterConfig.FilterIdLow = 0;
  sFilterConfig.FilterMaskIdHigh = 0x7FF<<5; // SET 0 to unfilter
  //sFilterConfig.FilterMaskIdHigh = 0; // SET 0 to unfilter
  sFilterConfig.FilterMaskIdLow = 0;
  sFilterConfig.FilterScale = CAN_FILTERSCALE_16BIT;
  HAL_CAN_ConfigFilter(&hcan1, &sFilterConfig);
  // Activate the notification
  HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);

  //HAL_CAN_AddTxMessage(&hcan1, &TxHeader, TxData, &TxMailbox);
  //HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &RxHeader, RxData);




  /*9.9[V] -> G=0 (прямой)
  9.9[V] -> 100.0[A/V]*9.9[V] = 990[A]

  3.3[V] -> G=1 (прямой)
  3.3[V] -> 100.0[A/V]*3.3[V] = 330[A]

  X       Y     .  Y       .
         прямой . обратный .
 990[A]  G=0    . G=1      .
 330[A]  G=1    . G=0      .

  X      .  Y       .
         . обратный .
 990[A]  . G=1      .
 330[A]  . G=0      .

  X = 660[A]*G + 330[A] для обратного(инверсный) Ш ?М.

  G = (X - 330[A])/660[A] для обратного(инверсный) Ш ?М.



  5000A/V
  5000A -> 1A -> 50V -> 16.95V(на входе ADC) -> 16.95*4096.0/CFUref -> 27769[ADC] -> 5.554[ADC/A]
     1[A] -> 5.554[ADC]
  1000[A] ->  5554[ADC]*/

  //HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6, RESET); // out 2

  //Iyct = (7.63*Izad)-1.27;

  //float angle_rad = 2.0f;  // Угол в радианах
  //float sin_value = arm_sin_f32(angle_rad);
  //float arcsin_value = asinf(sin_value);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

	  /*zaryad = HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_7);
	  VP = HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_6);
	  BK = HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_5);
	  Start = HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_4);

	  IMAX = HAL_GPIO_ReadPin(GPIOE, IMAX_Fault_Pin);

	  HAL_GPIO_TogglePin(GPIOD, GPIO_PIN_13);
	  HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_7);

	  //HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6, RESET);
	  //Err = 1;
	  //HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12, RESET);

	  Iout = HAL_ADC_GetValue(&hadc1);
	  Uout = HAL_ADC_GetValue(&hadc2);
	  //HAL_GPIO_TogglePin(GPIOE, Bottom_Pin);
	  HAL_GPIO_TogglePin(GPIOE, Top_Pin);
	  HAL_Delay(1500);*/





//=======================================================================================
	  //IMAX = HAL_GPIO_ReadPin(GPIOE, IMAX_Fault_Pin);
	  zaryad = HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_7);
	  VP = HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_6);
	  BK = HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_5);
	  Start = HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_4);
	  if (Iyct > 3200)
	  {
		  TxData[2] = (150+VP);
		  Err = 1;
	  }



	  if (previous_Bit1 != VP)
	  {
		  TxData[2] = (TxData[2]/10)*10+VP;
		  previous_Bit1 = VP;
	  }

	  if (previous_Bit2 != BK)
	  {
		  TxData[2] = VP;
		  previous_Bit2 = BK;
	  }
	  if (BK == 1)
	  {
		  zaryad = 1;
		  TxData [2] = (110+VP);
	  }

	  //Для PB10/pin47   TIM2->CCR3 = (TIM2->ARR)*(X - 330[A])/660[A].   для обратного(инверсный) Ш ?М.*/
	   //if (q > 2048) {q = 2048);
	  //HAL_GPIO_WritePin(GPIOE, EXT_Trigger_Oscil_Pin, SET);
	  //HAL_GPIO_TogglePin(GPIOE, EXT_Trigger_Oscil_Pin);



	  if (Start == 1 && zaryad == 0 && Err == 0 && ready == 0) // knopka start nazhata
	  {
		  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_7, RESET);//не будет происходить разряд, к5
		  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13,SET);//происх заряд к7
		  Pusk = 1;
		  TxData [2] = (10+VP);
		  q = Time + 10000; // time for charge capacitor 10 sec
		  if (q < 10000)
		  {
			  Time = 0;
			  q = 10000;
		  }
	  }

	  if (Pusk == 1 && Err == 0 ) //charging capacitor
	  {
		  if (Time > q)
		  {
			  Uch = 1;
			  Err = 1;
			  avariya = 1;
			  TxData [2] = (130+VP);
		  } // capacitor charge mor than 10 sec => Error

		  Uout = HAL_ADC_GetValue(&hadc2); // check voltage

		  if (Uout > Uyct) // voltage more than target voltage => stop charging
		  {
			  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, RESET);//не будет происходить заряд, к7
			  ready = 1; // ready to shot
			  Pusk = 0;
			  TxData [2] = (20+VP);
		  }
	  }
	  if (ready && Err == 0 && Start == 0) // press shot button & ready to shot
	  {
		HAL_Delay(300);
		HAL_ADC_Start_IT(&hadc1);
		impulse = 1;
		TxData [2] = (30+VP);
		switch (VP)
		{
		  case 0: // Top key
			//HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6, RESET);
			//St = 4;
			state = 0;
			ccr_value_TIM5 = 65535;		// 270 mks 4bf0 clk
			__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_1, ccr_value_TIM5);
			HAL_TIM_OC_Start_IT(&htim5, TIM_CHANNEL_1); // current timer, if more than 270 mks=> Error
			HAL_GPIO_WritePin(GPIOE, Top_Pin, SET);
			//start_time = SysTick->VAL;
			break;

		  case 1: // Bottom key
			//HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6, RESET);
			state = 0;
			ccr_value_TIM5 = 65535;
			__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_1, ccr_value_TIM5);
			HAL_TIM_OC_Start_IT(&htim5, TIM_CHANNEL_1); // current timer, if more than 270 mks=> Error
			HAL_GPIO_WritePin(GPIOE, Bottom_Pin, SET);
			break;
		}
	  }

	  if (End == 1 && Err == 0)
	  {
		  Top_Pin_Reset
		  Bottom_Pin_Reset
		  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_7, SET);//К5, происходит разряд
		  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, RESET);//не будет происх заряд к7
		  HAL_TIM_OC_Stop_IT(&htim5, TIM_CHANNEL_1);
		  HAL_ADC_Stop_IT(&hadc1);
		  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_10, RESET);//сброс триггера осциллографа
		  //HAL_TIM_OC_Stop(&htim3, TIM_CHANNEL_4);
		  TxData [2] = (40+VP);
		  HAL_CAN_AddTxMessage(&hcan1, &TxHeader, TxData, &TxMailbox);
		  HAL_Delay(5000);
		  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, SET);//будет происх заряд к7
		  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_7, RESET);//не будет разряд к5
		  Pusk = 0;
		  zaryad = 1;
		  Start = 0;
		  End = 0;
		  state = 0;
		  Time = 0;
		  CAN = 0;
		  q = 0;
		  Uout = 0;
		  impulse = 0;
		  Iyct = 0;
		  TxData [2] = (VP);


	  }
	  if (Err == 1)
	  {
		  Top_Pin_Reset
		  Bottom_Pin_Reset
		  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_7, SET);//К5, происходит разряд
		  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, RESET);//не будет происх заряд к7
		  HAL_TIM_OC_Stop_IT(&htim5, TIM_CHANNEL_1);
		  //HAL_TIM_OC_Stop(&htim3, TIM_CHANNEL_4);
		  HAL_ADC_Stop_IT(&hadc1);
		  HAL_CAN_AddTxMessage(&hcan1, &TxHeader, TxData, &TxMailbox);
		  HAL_ADC_Stop_IT(&hadc1);
		  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_10, RESET);//сброс триггера осциллографа
		  if (TxData [2] == (110+VP))
		  {
			  HAL_Delay(3000);
		  }
		  else{
			  HAL_Delay(120000);
		  }
		  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, SET);//будет происх заряд к7
		  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_7, RESET);//не будет разряд к5

		  Eigbt = 0;
		  Uch = 0;
		  Ich = 0;
		  avariya = 0;
		  Iyct = 0;
		  Pusk = 0;
		  zaryad = 1;
		  Start = 0;
		  End = 0;
		  state = 0;
		  Time = 0;
		  CAN = 0;
		  q = 0;
		  Uout = 0;
		  impulse = 0;
		  Err = 0;
		  TxData [2] = (VP);

	  }

	  if (Time > CAN)
	  {
		  CAN = Time + 100;
		  if (CAN < 100)
		  {
			  Time = 0;
			  CAN = 100;
		  }
		  HAL_CAN_AddTxMessage(&hcan1, &TxHeader, TxData, &TxMailbox);
		  //HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &RxHeader, RxData);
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
  RCC_OscInitStruct.Prediv1Source = RCC_PREDIV1_SOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  RCC_OscInitStruct.PLL2.PLL2State = RCC_PLL_NONE;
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

  /** Configure the Systick interrupt time
  */
  __HAL_RCC_PLLI2S_ENABLE();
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
  sConfig.Channel = ADC_CHANNEL_7;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_13CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief ADC2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC2_Init(void)
{

  /* USER CODE BEGIN ADC2_Init 0 */

  /* USER CODE END ADC2_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC2_Init 1 */

  /* USER CODE END ADC2_Init 1 */

  /** Common config
  */
  hadc2.Instance = ADC2;
  hadc2.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc2.Init.ContinuousConvMode = ENABLE;
  hadc2.Init.DiscontinuousConvMode = DISABLE;
  hadc2.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc2.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc2.Init.NbrOfConversion = 1;
  if (HAL_ADC_Init(&hadc2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_15;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_13CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC2_Init 2 */

  /* USER CODE END ADC2_Init 2 */

}

/**
  * @brief CAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 45;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_5TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = DISABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = ENABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  /* USER CODE END CAN1_Init 2 */

}

/**
  * @brief TIM5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM5_Init(void)
{

  /* USER CODE BEGIN TIM5_Init 0 */

  /* USER CODE END TIM5_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM5_Init 1 */

  /* USER CODE END TIM5_Init 1 */
  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 0;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = 65534;
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim5) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim5, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_OC_Init(&htim5) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim5, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_TOGGLE;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_OC_ConfigChannel(&htim5, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM5_Init 2 */

  /* USER CODE END TIM5_Init 2 */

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
  htim7.Init.Prescaler = 71;
  htim7.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim7.Init.Period = 999;
  htim7.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim7) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim7, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM7_Init 2 */

  /* USER CODE END TIM7_Init 2 */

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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, Bottom_Pin|Top_Pin|EXT_Trig_oscil_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, signal_Pin|signal2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(Out_3_GPIO_Port, Out_3_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(Out_1_GPIO_Port, Out_1_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, Out_2_Pin|CSH_Pin|DSH_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(Out_0_GPIO_Port, Out_0_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(Red_LED_GPIO_Port, Red_LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : Bottom_Pin Top_Pin */
  GPIO_InitStruct.Pin = Bottom_Pin|Top_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pin : EXT_Trig_oscil_Pin */
  GPIO_InitStruct.Pin = EXT_Trig_oscil_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(EXT_Trig_oscil_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : IMAX_PWMref_Pin */
  GPIO_InitStruct.Pin = IMAX_PWMref_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(IMAX_PWMref_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : signal_Pin signal2_Pin */
  GPIO_InitStruct.Pin = signal_Pin|signal2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : In0_Pin Bit_5_input_Pin Bit_4_input_Pin Bit_3_Pin
                           Bit_1_Pin Bit0_Pin */
  GPIO_InitStruct.Pin = In0_Pin|Bit_5_input_Pin|Bit_4_input_Pin|Bit_3_Pin
                          |Bit_1_Pin|Bit0_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pin : Fault_Pin */
  GPIO_InitStruct.Pin = Fault_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(Fault_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : Out_3_Pin Out_1_Pin */
  GPIO_InitStruct.Pin = Out_3_Pin|Out_1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : Out_2_Pin CSH_Pin DSH_Pin */
  GPIO_InitStruct.Pin = Out_2_Pin|CSH_Pin|DSH_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : Out_0_Pin */
  GPIO_InitStruct.Pin = Out_0_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(Out_0_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : Red_LED_Pin */
  GPIO_InitStruct.Pin = Red_LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(Red_LED_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : BK_Pin */
  GPIO_InitStruct.Pin = BK_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(BK_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : U_____Pin */
  GPIO_InitStruct.Pin = U_____Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(U_____GPIO_Port, &GPIO_InitStruct);

  /*Configure peripheral I/O remapping */
  __HAL_AFIO_REMAP_TIM2_PARTIAL_2();

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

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

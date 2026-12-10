//***** Project ***************************************************************
// Стенд
// Мутигуллин А.Н.
// ООО "КБ-Электромаш"
// 2024
//***** Includes **************************************************************
#include "stm32f10x.h"
//***** Defines ***************************************************************

//***** Functions *************************************************************
void CAN_init(uint8_t BtR)
{
 RCC_APB1PeriphClockCmd(RCC_APB1Periph_CAN1, ENABLE);														//Включение тактирования CAN1 (RCC->APB1ENR)
 CAN_InitTypeDef CAN;
//Инициализация CAN1
 CAN.CAN_TTCM = DISABLE;																												//Определяет включение таймера метки времени (CANx->MCR_TTCM)
 CAN.CAN_ABOM = ENABLE;																													//Определяет отключение от шины при накоплении ошибок (CANx->MCR_ABOM)
 CAN.CAN_AWUM = ENABLE;																													//Определяет пробуждение из слипа (CANx->MCR_AWUM)
 CAN.CAN_NART = DISABLE;																												//Определяет неполучение аск на посылку (CANx->MCR_NART)
 CAN.CAN_RFLM = DISABLE;																												//Определяет прерывание приема при переполнении (CANx->MCR_RFLM)
 CAN.CAN_TXFP = ENABLE;																													//Определяет приоритет передачи по FIFO (CANx->MCR_TXFP)
 CAN.CAN_Mode = CAN_Mode_Normal;																								//Определяет режим работы (BTR)
 CAN.CAN_SJW = CAN_SJW_2tq;																											//Определяет SJW (CANx->BTR)
 CAN.CAN_BS1 = CAN_BS1_8tq;																											//Определяет BS1 (CANx->BTR)
 CAN.CAN_BS2 = CAN_BS2_3tq;																											//Определяет BS2 (CANx->BTR)
 uint32_t BtrR;
 switch (BtR)
	{//switch
	 case 10:
   BtrR = 150;																																	//Определяет скорость передачи (CANx->BTR) Scan=36МГц/150*(1+8+3)=20кБит/с
	 break;
	 case 20:
   BtrR = 60;																																		//Определяет скорость передачи (CANx->BTR) Scan=36МГц/60*(1+8+3)=50кБит/с
	 break;
	 case 30:
   BtrR = 30;																																		//Определяет скорость передачи (CANx->BTR) Scan=36МГц/30*(1+8+3)=100кБит/с
	 break;
	 case 40:
   BtrR = 24;																																		//Определяет скорость передачи (CANx->BTR) Scan=36МГц/24*(1+8+3)=125кБит/с
	 break;
	 case 50:
	 BtrR = 12;																																		//Определяет скорость передачи (CANx->BTR) Scan=36МГц/(12*(1+8+3))=250кБит/с
	 break;
	 case 60:
	 BtrR = 6;																																		//Определяет скорость передачи (CANx->BTR) Scan=36МГц/(6*(1+8+3))=500кБит/с
	 break;
	 case 70:
	 BtrR = 3;																																		//Определяет скорость передачи (CANx->BTR) Scan=36МГц/(3*(1+8+3))=1MБит/с
	 break;
	 default:
	 BtrR = 24;																																		//Определяет скорость передачи (CANx->BTR) Scan=36МГц/24*(1+8+3)=125кБит/с
	 break;
	}//switch	
 CAN.CAN_Prescaler = BtrR;																											//Определяет скорость передачи (CANx->BTR)
 CAN_Init(CAN1, &CAN);																													//Запись настроек CAN
//Инициализация фильтра CAN
 CAN_FilterInitTypeDef CAN_Filter;
 CAN_Filter.CAN_FilterNumber = 0;																								//Определяет номер фильтра
 CAN_Filter.CAN_FilterMode = CAN_FilterMode_IdMask;															//Определяет тип фильтрации (CAN1->FM1R_FBMx)
 CAN_Filter.CAN_FilterScale = CAN_FilterScale_32bit;														//Определяет конфигурацию фильтра (CAN1->FS1R_FSCx)
 CAN_Filter.CAN_FilterIdHigh = 0x7E << 5;																				//Определяет ID (CAN1->FxR1)
 CAN_Filter.CAN_FilterIdLow = 0x0;																							//Определяет ID (CAN1->FxR1)
 CAN_Filter.CAN_FilterMaskIdHigh = 0x7F0 << 5;																	//Определяет ID или маску (CAN1->FxR2)
 CAN_Filter.CAN_FilterMaskIdLow = 0x0;																					//Определяет ID или маску (CAN1->FxR2)
 CAN_Filter.CAN_FilterFIFOAssignment = CAN_FIFO1;																//Определяет номер буфера (CAN1->FFA1R)
 CAN_Filter.CAN_FilterActivation = ENABLE;																			//Определяет активацию фильтра (CAN1->FA1R)
 CAN_FilterInit(&CAN_Filter);																										//Запись настроек фильтра CAN
//Параметры настройки вызова прерывания CAN1
 CAN_ITConfig(CAN1,CAN_IT_FMP1,ENABLE);																					//Разрешение прерывания CAN (CANx->IER_FMPIE1)
 CAN_ITConfig(CAN1,CAN_IT_ERR,ENABLE);																					//Разрешение прерывания CAN (CANx->IER_ERRIE)
 NVIC_SetPriority(CAN1_RX1_IRQn, 4);																						//Установка приоритета прерывания (IPR)
 NVIC_SetPriority(CAN1_SCE_IRQn, 5);																						//Установка приоритета прерывания (IPR)
 NVIC_EnableIRQ(CAN1_RX1_IRQn);																									//Разрешаем прерывания CAN_RX (ISER)
 NVIC_EnableIRQ(CAN1_SCE_IRQn);																									//Разрешаем прерывания CAN_SCE (ISER)
}
void GPIO_init(void)
{
 RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB
 | RCC_APB2Periph_GPIOC | RCC_APB2Periph_GPIOD | RCC_APB2Periph_GPIOE
 | RCC_APB2Periph_GPIOF | RCC_APB2Periph_GPIOG | RCC_APB2Periph_AFIO, ENABLE);	//Включение тактирования PORTA, PORTB, PORTC, PORTD, PORTE, PORTF, PORTG (RCC->APB2ENR)
 GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);												//Отключение JTAG (AFIO->MAPR)
 GPIO_InitTypeDef PORT;
//Настройка выводов PA1-4, PA8, PA15
 PORT.GPIO_Mode = GPIO_Mode_Out_PP;																							//Определяет режим работы выбранных пинов (GPIOx->CRL_CRH_CNF)
 PORT.GPIO_Speed = GPIO_Speed_2MHz;																							//Определяет скорость фронта выхода (GPIOx->CRL_CRH_MODE)
 PORT.GPIO_Pin = GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3 | GPIO_Pin_4
 | GPIO_Pin_8 | GPIO_Pin_15;																										//Выбранные пины (GPIOx->IDR)
 GPIO_Init(GPIOA, &PORT);																												//Запись настроек GPIO
 GPIOA->ODR &= 0x7EE1;																													//PA1-4, PA8, PA15 -> 0
// GPIOA->ODR |= 0x811E;																													//PA1-4, PA8, PA15 -> 1
 GPIOA->BSRR |= 1 << 4;																													//PA4, SPI1_CS1 -> 1
//Настройка выводов PB0,1,3-15
 PORT.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_3 | GPIO_Pin_4
 | GPIO_Pin_5 | GPIO_Pin_6 | GPIO_Pin_7| GPIO_Pin_8 | GPIO_Pin_9 | GPIO_Pin_15
 | GPIO_Pin_10 | GPIO_Pin_11 | GPIO_Pin_12| GPIO_Pin_13 | GPIO_Pin_14;					//Выбранные пины (GPIOx->IDR)
 GPIO_Init(GPIOB, &PORT);																												//Запись настроек GPIO
 GPIOA->ODR &= 0x4;																															//PB0,1,3-15 -> 0
// GPIOA->ODR |= 0xFFFB;																													//PB0,1,3-15 -> 1
//Настройка выводов PC0-15
 PORT.GPIO_Pin = GPIO_Pin_All;																									//Выбранные пины (GPIOx->IDR)
 GPIO_Init(GPIOC, &PORT);																												//Запись настроек GPIO
 GPIOC->ODR &= 0x08;																														//PC0-2,4-15 -> 0
// GPIOC->ODR |= 0xFFFF;																													//PC0-15 -> 1
 GPIOC->BSRR |= 1 << 3;																													//SC1 = 1
//Настройка выводов PD0-6,8-15
 PORT.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_3 | GPIO_Pin_4
 | GPIO_Pin_5 | GPIO_Pin_6 | GPIO_Pin_2| GPIO_Pin_8 | GPIO_Pin_9 | GPIO_Pin_15
 | GPIO_Pin_10 | GPIO_Pin_11 | GPIO_Pin_12| GPIO_Pin_13 | GPIO_Pin_14;					//Выбранные пины (GPIOx->IDR)
 GPIO_Init(GPIOD, &PORT);																												//Запись настроек GPIO
 GPIOD->ODR &= 0x80;																														//PD0-6,8-15 -> 0
// GPIOD->ODR |= 0xFF7F;																													//PD0-6,8-15 -> 1
//Настройка выводов PE0-15
 PORT.GPIO_Pin = GPIO_Pin_All;																									//Выбранные пины (GPIOx->IDR)
 GPIO_Init(GPIOE, &PORT);																												//Запись настроек GPIO
 GPIOE->ODR &= 0x0;																															//PE0-15 -> 0
// GPIOE->ODR |= 0xFFFF;																													//PE0-15 -> 1
 GPIOE->BSRR |= 1 << 2;																													//PE2, SPI1_CS2 -> 1
//Настройка выводов PF0-15
 PORT.GPIO_Pin = GPIO_Pin_All;																									//Выбранные пины (GPIOx->IDR)
 GPIO_Init(GPIOF, &PORT);																												//Запись настроек GPIO
 GPIOF->ODR &= 0x0;																															//PF0-15 -> 0
// GPIOF->ODR |= 0xFFFF;																													//PF0-15 -> 1
 GPIOF->BSRR |= 1 << 6;																													//PF6 = 1 (VT89 = 1)
//Настройка выводов PG0-15
 PORT.GPIO_Pin = GPIO_Pin_All;																									//Выбранные пины (GPIOx->IDR)
 GPIO_Init(GPIOG, &PORT);																												//Запись настроек GPIO
 GPIOG->ODR &= 0x0;																															//PG0-15 -> 0
// GPIOG->ODR |= 0xFFFF;																													//PG0-15 -> 1
//Настройка выводов PA5(SPI-sck), PA7(SPI-mosi), PA12(CAN-tx)
 PORT.GPIO_Mode = GPIO_Mode_AF_PP;																							//Определяет режим работы выбранных пинов (GPIOx->CRL_CRH_CNF)
 PORT.GPIO_Speed = GPIO_Speed_50MHz;																						//Определяет скорость фронта выхода (GPIOx->CRL_CRH_MODE)
 PORT.GPIO_Pin = GPIO_Pin_5 | GPIO_Pin_7 | GPIO_Pin_12;													//Выбранные пины (GPIOx->IDR)
 GPIO_Init(GPIOA, &PORT);																												//Запись настроек GPIO
//Настройка выводов PA6(SPI1-miso), PA11(CAN-rx)
 PORT.GPIO_Mode = GPIO_Mode_IPU;																								//Определяет режим работы выбранных пинов (GPIOx->CRL_CRH_CNF)
 PORT.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_11;																			//Выбранные пины (GPIOx->IDR)
 GPIO_Init(GPIOA, &PORT);																												//Запись настроек GPIO
}
void SPI_init(void)
{
 RCC_APB2PeriphClockCmd(RCC_APB2Periph_SPI1, ENABLE);														//Включение тактирования SPI1 (RCC->APB2ENR)
 SPI_InitTypeDef SPI;
//Инициализация SPI1
 SPI.SPI_Direction = SPI_Direction_2Lines_FullDuplex;														//Определяет режим работы вывода данных (SPIx->CR1_BIDIMODE, BIDIOE)
 SPI.SPI_Mode = SPI_Mode_Master;																								//Определяет режим SPI (SPIx->CR1_MSTR)
 SPI.SPI_DataSize = SPI_DataSize_8b;																						//Определяет формат кадра данных (SPIx->CR1_DFF)
 SPI.SPI_CPOL = SPI_CPOL_Low;																									//Определяет полярность тактового сигнала (SPIx->CR1_CPOL)
 SPI.SPI_CPHA = SPI_CPHA_1Edge;																									//Определяет переход тактового сигнала является краем захвата данных (SPIx->CR1_CPHA)
 SPI.SPI_NSS = SPI_NSS_Soft;																										//Определяет управление ведомым устройством (SPIx->CR1_SSM)
 SPI.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_16;													//Определяет скорости передачи (SPIx->CR1_BR) Fs=72/16=4,5МГц
 SPI.SPI_FirstBit = SPI_FirstBit_MSB;																						//Определяет формат кадра (SPIx->CR1_LSBFIRST)
 SPI.SPI_CRCPolynomial = 7;																											//Определяет CRC полином (SPIx->CRCPR)
 SPI_Init(SPI1, &SPI);																													//Запись настроек SPI
 SPI_Cmd(SPI1, ENABLE);																													//Разрешение работы SPI (SPIx->CR1_SPE)
//Параметры настройки вызова прерывания SPI1
 SPI_I2S_ITConfig(SPI1, SPI_I2S_IT_ERR, ENABLE);																//Разрешение прерывания SPI (SPIx->CR2_TXEIE)
 NVIC_SetPriority(SPI1_IRQn, 5);																								//Установка приоритета прерывания (IPR)
 NVIC_EnableIRQ(SPI1_IRQn);																											//Разрешаем прерывания SPI (ISER)
}

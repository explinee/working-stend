//***** Project ***************************************************************
// Стенд
// Мутигуллин А.Н.
// ООО "КБ-Электромаш"
// 2024
//***** Includes **************************************************************
#include "stm32f10x.h"
#include "periphery.h"
#include "subprogram.h"
//***** Defines ***************************************************************
//BtR - индекс скорости по CAN
//CRC8 - значение CRC8
//LeD - индикатор
uint8_t BtR,CRC8,SchL;
//VVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVV
uint32_t CanHd,CanLd;
//AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA
//***** CAN1_RX1 **************************************************************
void CAN1_RX1_IRQHandler(void)
{
 if(CAN1->RF1R & 3 << 0)																												//Прерывание по приему данных
	{//RF1R
//VVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVV
	 CanHd = CAN1->sFIFOMailBox[1].RDHR;																					//Данные H
	 CanLd = CAN1->sFIFOMailBox[1].RDLR;																					//Данные L
//AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA
	 uint8_t DaT [8];
	 uint32_t CanH,CanL;
	 if(CAN1->sFIFOMailBox[1].RIR == 0x0FC00000)																	//Адрес
		{//RIR
	   CanH = CAN1->sFIFOMailBox[1].RDHR;																					//Данные H
	   CanL = CAN1->sFIFOMailBox[1].RDLR;																					//Данные L
		 CRC8 = 0xFF;
     CRC8U(126);
     DaT[0] = CanL;
     DaT[1] = CanL >> 8;
     DaT[2] = CanL >> 16;
     DaT[3] = CanL >> 24;
     DaT[4] = CanH;
     DaT[5] = CanH >> 8;
     DaT[6] = CanH >> 16;
		 DaT[7] = CanH >> 24;
     for (uint8_t dlb = 0; dlb < 7; dlb++)
			 CRC8U(DaT[dlb]);
		 if(CRC8 == DaT[7])
			{//CRC8
			 CanACK();
//-----------------------------------------------------------------------------
			 if(DaT[0] & 1)
			   GPIOA->BSRR |= 1 << 2;																									//PA2 = 1 (К1-K19 = 1)
			 else
			 	 GPIOA->BRR |= 1 << 2;																									//PA2 = 0 (К1-K19 = 0)
			 if(DaT[0] & 2)
			   GPIOG->BSRR |= 1 << 6;																									//PG6 = 1 (К20-K25 = 1)
			 else
			 	 GPIOG->BRR |= 1 << 6;																									//PG6 = 0 (К20-K25 = 0)
			 if(DaT[0] & 4)
			   GPIOB->BSRR |= 1 << 8;																									//PB8 = 1 (К26,K27 = 1)
			 else
			 	 GPIOB->BRR |= 1 << 8;																									//PB8 = 0 (К26,K27 = 0)
			 if(DaT[0] & 8)
			   GPIOA->BSRR |= 1 << 15;																								//PA15 = 1 (К28 = 1)
			 else
			 	 GPIOA->BRR |= 1 << 15;																									//PA15 = 0 (К28 = 0)
			 if(DaT[0] & 16)
			   GPIOF->BSRR |= 1 << 12;																								//PF12 = 1 (К29,K35 = 1)
			 else
			 	 GPIOF->BRR |= 1 << 12;																									//PF12 = 0 (К29,K35 = 0)
			 if(DaT[0] & 32)
			   GPIOF->BSRR |= 1 << 13;																								//PF13 = 1 (К30,K36 = 1)
			 else
			 	 GPIOF->BRR |= 1 << 13;																									//PF13 = 0 (К30,K36 = 0)
			 if(DaT[0] & 64)
			   GPIOB->BSRR |= 1 << 12;																								//PB12 = 1 (К31,K37 = 1)
			 else
			 	 GPIOB->BRR |= 1 << 12;																									//PB12 = 0 (К31,K37 = 0)
			 if(DaT[0] & 128)
			   GPIOB->BSRR |= 1 << 13;																								//PB13 = 1 (К32,K38 = 1)
			 else
			 	 GPIOB->BRR |= 1 << 13;																									//PB13 = 0 (К32,K38 = 0)
//-------------------------------------
			 if(DaT[1] & 1)
			   GPIOC->BSRR |= 1 << 8;																									//PC8 = 1 (К33,K39 = 1)
			 else
			 	 GPIOC->BRR |= 1 << 8;																									//PC8 = 0 (К33,K39 = 0)
			 if(DaT[1] & 2)
			   GPIOC->BSRR |= 1 << 9;																									//PC9 = 1 (К34,K40 = 1)
			 else
			 	 GPIOC->BRR |= 1 << 9;																									//PC9 = 0 (К34,K40 = 0)
			 if(DaT[1] & 4)
			   GPIOC->BSRR |= 1 << 13;																								//PC13 = 1 (К241 = 1)
			 else
			 	 GPIOC->BRR |= 1 << 13;																									//PC13 = 0 (К41 = 0)
			 if(DaT[1] & 8)
			   GPIOC->BSRR |= 1 << 14;																								//PC14 = 1 (К42 = 1)
			 else
			 	 GPIOC->BRR |= 1 << 14;																									//PC14 = 0 (К42 = 0)
			 if(DaT[1] & 16)
			   GPIOC->BSRR |= 1 << 15;																								//PC15 = 1 (К43 = 1)
			 else
			 	 GPIOC->BRR |= 1 << 15;																									//PC15 = 0 (К43 = 0)
			 if(DaT[1] & 32)
			   GPIOF->BSRR |= 1 << 0;																									//PF0 = 1 (К44 = 1)
			 else
			 	 GPIOF->BRR |= 1 << 0;																									//PF0 = 0 (К44 = 0)
			 if(DaT[1] & 64)
			   GPIOF->BSRR |= 1 << 1;																									//PF1 = 1 (К45 = 1)
			 else
			 	 GPIOF->BRR |= 1 << 1;																									//PF1 = 0 (К45 = 0)
			 if(DaT[1] & 128)
			   GPIOB->BSRR |= 1 << 7;																									//PB7 = 1 (К46 = 1)
			 else
			 	 GPIOB->BRR |= 1 << 7;																									//PB7 = 0 (К46 = 0)
//-------------------------------------
			 if(DaT[2] & 1)
			   GPIOB->BSRR |= 1 << 9;																									//PB9 = 1 (К47 = 1)
			 else
			 	 GPIOB->BRR |= 1 << 9;																									//PB9 = 0 (К47 = 0)
			 if(DaT[2] & 2)
			   GPIOE->BSRR |= 1 << 6;																									//PE6 = 1 (К48 = 1)
			 else
			 	 GPIOE->BRR |= 1 << 6;																									//PE6 = 0 (К48 = 0)
			 if(DaT[2] & 4)
			   GPIOF->BSRR |= 1 << 5;																									//PF5 = 1 (К49 = 1)
			 else
			 	 GPIOF->BRR |= 1 << 5;																									//PF5 = 0 (К49 = 0)
			 if(DaT[2] & 8)
			   GPIOF->BSRR |= 1 << 4;																									//PF4 = 1 (К50 = 1)
			 else
			 	 GPIOF->BRR |= 1 << 4;																									//PF4 = 0 (К50 = 0)
			 if(DaT[2] & 16)
			   GPIOF->BSRR |= 1 << 3;																									//PF3 = 1 (К51 = 1)
			 else
			 	 GPIOF->BRR |= 1 << 3;																									//PF3 = 0 (К51 = 0)
			 if(DaT[2] & 32)
			   GPIOF->BSRR |= 1 << 2;																									//PF2 = 1 (К52 = 1)
			 else
			 	 GPIOF->BRR |= 1 << 2;																									//PF2 = 0 (К52 = 0)
			 if(DaT[2] & 64)
			   GPIOB->BSRR |= 1 << 5;																									//PB5 = 1 (К53 = 1)
			 else
			 	 GPIOB->BRR |= 1 << 5;																									//PB5 = 0 (К53 = 0)
			 if(DaT[2] & 128)
			   GPIOB->BSRR |= 1 << 6;																									//PB7 = 1 (К54 = 1)
			 else
			 	 GPIOB->BRR |= 1 << 6;																									//PB7 = 0 (К54 = 0)
//-------------------------------------
		 		if(DaT[3] & 1)
			   GPIOE->BSRR |= 1 << 0;																									//PE0 = 1 (К55 = 1)
			 else
			 	 GPIOE->BRR |= 1 << 0;																									//PE0 = 0 (К55 = 0)
			 if(DaT[3] & 2)
			   GPIOE->BSRR |= 1 << 1;																									//PE1 = 1 (К56 = 1)
			 else
			 	 GPIOE->BRR |= 1 << 1;																									//PE1 = 0 (К56 = 0)
			 if(DaT[3] & 4)
			   GPIOE->BSRR |= 1 << 3;																									//PE3 = 1 (К57 = 1)
			 else
			 	 GPIOE->BRR |= 1 << 3;																									//PE3 = 0 (К57 = 0)
			 if(DaT[3] & 8)
			   GPIOE->BSRR |= 1 << 4;																									//PE4 = 1 (К58 = 1)
			 else
			 	 GPIOE->BRR |= 1 << 4;																									//PE4 = 0 (К58 = 0)
			 if(DaT[3] & 16)
			   GPIOE->BSRR |= 1 << 5;																									//PE5 = 1 (К59 = 1)
			 else
			 	 GPIOE->BRR |= 1 << 5;																									//PE5 = 0 (К59 = 0)
			 if(DaT[3] & 32)
			   GPIOE->BSRR |= 1 << 10;																								//PF10 = 1 (К60 = 1)
			 else
			 	 GPIOE->BRR |= 1 << 10;																									//PF10 = 0 (К60 = 0)
			 if(DaT[3] & 64)
			   GPIOE->BSRR |= 1 << 11;																								//PE11 = 1 (К61 = 1)
			 else
			 	 GPIOE->BRR |= 1 << 11;																									//PE11 = 0 (К61 = 0)
			 if(DaT[3] & 128)
			   GPIOE->BSRR |= 1 << 12;																								//PE12 = 1 (К62 = 1)
			 else
			 	 GPIOE->BRR |= 1 << 12;																									//PE12 = 0 (К62 = 0)
//-------------------------------------
		 		if(DaT[4] & 1)
			   GPIOE->BSRR |= 1 << 13;																								//PE13 = 1 (К63 = 1)
			 else
			 	 GPIOE->BRR |= 1 << 13;																									//PE13 = 0 (К63 = 0)
			 if(DaT[4] & 2)
			   GPIOE->BSRR |= 1 << 14;																								//PE14 = 1 (К64 = 1)
			 else
			 	 GPIOE->BRR |= 1 << 14;																									//PE14 = 0 (К64 = 0)
			 if(DaT[4] & 4)
			   GPIOE->BSRR |= 1 << 15;																								//PE15 = 1 (К65 = 1)
			 else
			 	 GPIOE->BRR |= 1 << 15;																									//PE15 = 0 (К65 = 0)
			 if(DaT[4] & 8)
			   GPIOB->BSRR |= 1 << 10;																								//PB10 = 1 (К66 = 1)
			 else
			 	 GPIOB->BRR |= 1 << 10;																									//PB10 = 0 (К66 = 0)
			 if(DaT[4] & 16)
			   GPIOA->BSRR |= 1 << 3;																									//PA3 = 1 (К67 = 1)
			 else
			 	 GPIOA->BRR |= 1 << 3;																									//PA3 = 0 (К67 = 0)
			 if(DaT[4] & 32)
			   GPIOA->BSRR |= 1 << 1;																									//PA1 = 1 (К68 = 1)
			 else
			 	 GPIOA->BRR |= 1 << 1;																									//PA1 = 0 (К68 = 0)
			 if(DaT[4] & 64)
			   GPIOC->BSRR |= 1 << 4;																									//PC4 = 1 (К69 = 1)
			 else
			 	 GPIOC->BRR |= 1 << 4;																									//PC4 = 0 (К69 = 0)
			 if(DaT[4] & 128)
			   GPIOC->BSRR |= 1 << 5;																									//PC5 = 1 (К70 = 1)
			 else
			 	 GPIOC->BRR |= 1 << 5;																									//PC5 = 0 (К70 = 0)
//-------------------------------------
			 if(DaT[5] & 1)
			   GPIOB->BSRR |= 1 << 0;																									//PB0 = 1 (К71 = 1)
			 else
			 	 GPIOB->BRR |= 1 << 0;																									//PB0 = 0 (К71 = 0)
			 if(DaT[5] & 2)
			   GPIOB->BSRR |= 1 << 1;																									//PB1 = 1 (К72 = 1)
			 else
			 	 GPIOB->BRR |= 1 << 1;																									//PB1 = 0 (К72 = 0)
			 if(DaT[5] & 4)
			   GPIOF->BSRR |= 1 << 11;																								//PF11 = 1 (К73 = 1)
			 else
			 	 GPIOF->BRR |= 1 << 11;																									//PF11 = 0 (К73 = 0)
			 if(DaT[5] & 8)
			   GPIOF->BSRR |= 1 << 14;																								//PF14 = 1 (К74 = 1)
			 else
			 	 GPIOF->BRR |= 1 << 14;																									//PF14 = 0 (К74 = 0)
			 if(DaT[5] & 16)
			   GPIOF->BSRR |= 1 << 15;																								//PF15 = 1 (К75 = 1)
			 else
			 	 GPIOF->BRR |= 1 << 15;																									//PF15 = 0 (К75 = 0)
			 if(DaT[5] & 32)
			   GPIOG->BSRR |= 1 << 0;																									//PG0 = 1 (К76 = 1)
			 else
			 	 GPIOG->BRR |= 1 << 0;																									//PG0 = 0 (К76 = 0)
			 if(DaT[5] & 64)
			   GPIOG->BSRR |= 1 << 1;																									//PG1 = 1 (К77 = 1)
			 else
			 	 GPIOG->BRR |= 1 << 1;																									//PG1 = 0 (К77 = 0)
			 if(DaT[5] & 128)
			   GPIOE->BSRR |= 1 << 7;																									//PE7 = 1 (К78 = 1)
			 else
			 	 GPIOE->BRR |= 1 << 7;																									//PE7 = 0 (К78 = 0)
//-------------------------------------
 			 if(DaT[6] & 1)
			   GPIOE->BSRR |= 1 << 8;																									//PE8 = 1 (К79 = 1)
			 else
			 	 GPIOE->BRR |= 1 << 8;																									//PE8 = 0 (К79 = 0)
			 if(DaT[6] & 2)
			   GPIOE->BSRR |= 1 << 9;																									//PE9 = 1 (К80 = 1)
			 else
			 	 GPIOE->BRR |= 1 << 9;																									//PE9 = 0 (К80 = 0)
			 if(DaT[6] & 4)
			   GPIOB->BSRR |= 1 << 11;																								//PB11 = 1 (К81 = 1)
			 else
			 	 GPIOB->BRR |= 1 << 11;																									//PB11 = 0 (К81 = 0)
			 if(DaT[6] & 8)
			   GPIOG->BSRR |= 1 << 5;																									//PG5 = 1 (К82 = 1)
			 else
			 	 GPIOG->BRR |= 1 << 5;																									//PG5 = 0 (К82 = 0)
			 if(DaT[6] & 16)
			   GPIOG->BSRR |= 1 << 4;																									//PG4 = 1 (К83 = 1)
			 else
			 	 GPIOG->BRR |= 1 << 4;																									//PG4 = 0 (К83 = 0)
			 if(DaT[6] & 32)
			   GPIOC->BSRR |= 1 << 12;																								//PC12 = 1 (К84 = 1)
			 else
			 	 GPIOC->BRR |= 1 << 12;																									//PC12 = 0 (К84 = 0)
			 if(DaT[6] & 64)
			   GPIOG->BSRR |= 1 << 7;																									//PG7 = 1 (К85 = 1)
			 else
			 	 GPIOG->BRR |= 1 << 7;																									//PG7 = 0 (К85 = 0)
			 if(DaT[6] & 128)
			   GPIOD->BSRR |= 1 << 1;																									//PD1 = 1 (К86 = 1)
			 else
			 	 GPIOD->BRR |= 1 << 1;																									//PD1 = 0 (К86 = 0)
//-----------------------------------------------------------------------------
			}//CRC8
		}//RIR
	 if(CAN1->sFIFOMailBox[1].RIR == 0x0FA00000)																	//Адрес
		{//RIR
	   CanL = CAN1->sFIFOMailBox[1].RDLR;																					//Данные L
		 CRC8 = 0xFF;
     CRC8U(125);
     DaT[0] = CanL;
     DaT[1] = CanL >> 8;
     DaT[2] = CanL >> 16;
     DaT[3] = CanL >> 24;
		 CRC8U(DaT[0]);
		 CRC8U(DaT[1]);
		 CRC8U(DaT[2]);
		 if(CRC8 == DaT[3])
			{//CRC8
			 CanACK();
			 WrgriO(0,0);
			 WrgriO(1,0);
//-----------------------------------------------------------------------------
			 uint8_t DatgA,DatgB;
			 if(DaT[0] & 1)
			   DatgB |= 1 << 7;																												//GB7 = 1 (К87 = 1)
			 else
			 	 DatgB &= ~(1 << 7);																										//GB7 = 0 (К87 = 0)
			 if(DaT[0] & 2)
			   DatgB |= 1 << 6;																												//GB6 = 1 (К88 = 1)
			 else
			 	 DatgB &= ~(1 << 6);																										//GB6 = 1 (К88 = 0)
			 if(DaT[0] & 4)
			   DatgB |= 1 << 5;																												//GB5 = 1 (К89 = 1)
			 else
			 	 DatgB &= ~(1 << 5);																										//GB5 = 0 (К89 = 0)
			 if(DaT[0] & 8)
			   DatgA |= 1 << 0;																												//GA0 = 1 (К90 = 1)
			 else
			 	 DatgA &= ~(1 << 0);																										//GA0 = 0 (К90 = 0)
			 if(DaT[0] & 16)
			   DatgA |= 1 << 1;																												//GA1 = 1 (К91 = 1)
			 else
			 	 DatgA &= ~(1 << 1);																										//GA1 = 0 (К91 = 0)
			 if(DaT[0] & 32)
			   DatgB |= 1 << 4;																												//GB4 = 1 (К92 = 1)
			 else
			 	 DatgB &= ~(1 << 4);																										//GB4 = 0 (К92 = 0)
			 if(DaT[0] & 64)
			   DatgA |= 1 << 7;																												//GA7 = 1 (К93 = 1)
			 else
			 	 DatgA &= ~(1 << 7);																										//GA7 = 0 (К93 = 0)
			 if(DaT[0] & 128)
			   DatgA |= 1 << 5;																												//GA5 = 1 (К94 = 1)
			 else
			 	 DatgA &= ~(1 << 5);																										//GA5 = 0 (К94 = 0)
//-------------------------------------
			 if(DaT[1] & 1)
			   DatgA |= 1 << 3;																												//GA3 = 1 (К95 = 1)
			 else
			 	 DatgA &= ~(1 << 3);																										//GA3 = 0 (К95 = 0)
			 if(DaT[1] & 2)
			   DatgA |= 1 << 2;																												//GA2 = 1 (К96 = 1)
			 else
			 	 DatgA &= ~(1 << 2);																										//GA2 = 1 (К96 = 0)
			 if(DaT[1] & 4)
			   DatgA |= 1 << 4;																												//GA4 = 1 (К97 = 1)
			 else
			 	 DatgA &= ~(1 << 4);																										//GA4 = 0 (К97 = 0)
			 if(DaT[1] & 8)
			   DatgA |= 1 << 6;																												//GA6 = 1 (К98 = 1)
			 else
			 	 DatgA &= ~(1 << 6);																										//GA6 = 0 (К98 = 0)
			 if(DaT[1] & 16)
			   DatgB |= 1 << 0;																												//GB0 = 1 (PT1 = 1)
			 else
			 	 DatgB &= ~(1 << 0);																										//GB0 = 0 (PT1 = 0)
			 if(DaT[1] & 32)
			   DatgB |= 1 << 1;																												//GB1 = 1 (PT2 = 1)
			 else
			 	 DatgB &= ~(1 << 1);																										//GB1 = 0 (PT2 = 0)
			 if(DaT[1] & 64)
			   DatgB |= 1 << 2;																												//GB2 = 1 (PT3 = 1)
			 else
			 	 DatgB &= ~(1 << 2);																										//GB2 = 0 (PT3 = 0)
			 if(DaT[1] & 128)
			   DatgB |= 1 << 3;																												//GB3 = 1 (PT4 = 1)
			 else
			 	 DatgB &= ~(1 << 3);																										//GB3 = 0 (PT4 = 0)
//-----------------------------------------------------------------------------
			 WrgriO(18,DatgA);
			 WrgriO(19,DatgB);
			}//CRC8
		}//RIR
	 if(CAN1->sFIFOMailBox[1].RIR == 0x0F800000)																	//Адрес
		{//RIR
	   CanH = CAN1->sFIFOMailBox[1].RDHR;																					//Данные H
	   CanL = CAN1->sFIFOMailBox[1].RDLR;																					//Данные L
		 CRC8 = 0xFF;
     CRC8U(124);
     DaT[0] = CanL;
     DaT[1] = CanL >> 8;
     DaT[2] = CanL >> 16;
     DaT[3] = CanL >> 24;
     DaT[4] = CanH;
     DaT[5] = CanH >> 8;
     for (uint8_t dlb = 0; dlb < 5; dlb++)
			 CRC8U(DaT[dlb]);
		 if(CRC8 == DaT[5])
			{//CRC8
			 CanACK();
//-----------------------------------------------------------------------------
			 if(DaT[0] & 1)
			   GPIOB->BSRR |= 1 << 15;																								//PB15 = 1 (VT9 = 1)
			 else
			 	 GPIOB->BRR |= 1 << 15;																									//PB15 = 0 (VT9 = 0)
			 if(DaT[0] & 2)
			   GPIOB->BSRR |= 1 << 14;																								//PB14 = 1 (VT10 = 1)
			 else
			 	 GPIOB->BRR |= 1 << 14;																									//PB14 = 0 (VT10 = 0)
			 if(DaT[0] & 4)
			   GPIOD->BSRR |= 1 << 8;																									//PD8 = 1 (VT11 = 1)
			 else
			 	 GPIOD->BRR |= 1 << 8;																									//PD8 = 0 (VT11 = 0)
			 if(DaT[0] & 8)
			   GPIOD->BSRR |= 1 << 9;																									//PD9 = 1 (VT12 = 1)
			 else
			 	 GPIOD->BRR |= 1 << 9;																									//PD9 = 0 (VT12 = 0)
			 if(DaT[0] & 16)
			   GPIOD->BSRR |= 1 << 10;																								//PD10 = 1 (VT13 = 1)
			 else
			 	 GPIOD->BRR |= 1 << 10;																									//PD10 = 0 (VT13 = 0)
			 if(DaT[0] & 32)
			   GPIOD->BSRR |= 1 << 11;																								//PD11 = 1 (VT19 = 1)
			 else
			 	 GPIOD->BRR |= 1 << 11;																									//PD11 = 0 (VT19 = 0)
			 if(DaT[0] & 64)
			   GPIOG->BSRR |= 1 << 8;																									//PG8 = 1 (VT20 = 1)
			 else
			 	 GPIOG->BRR |= 1 << 8;																									//PG8 = 0 (VT20 = 0)
			 if(DaT[0] & 128)
			   GPIOC->BSRR |= 1 << 6;																									//PC6 = 1 (VT21 = 1)
			 else
			 	 GPIOC->BRR |= 1 << 6;																									//PC6 = 0 (VT21 = 0)
//-------------------------------------
			 if(DaT[1] & 1)
			   GPIOA->BSRR |= 1 << 8;																									//PA8 = 1 (VT22 = 1)
			 else
			 	 GPIOA->BRR |= 1 << 8;																									//PA8 = 0 (VT22 = 0)
			 if(DaT[1] & 2)
			   GPIOD->BSRR |= 1 << 0;																									//PD0 = 1 (VT23 = 1)
			 else
			 	 GPIOD->BRR |= 1 << 0;																									//PD0 = 0 (VT23 = 0)
			 if(DaT[1] & 4)
			   GPIOD->BSRR |= 1 << 12;																								//PD12 = 1 (VT30 = 1)
			 else
			 	 GPIOD->BRR |= 1 << 12;																									//PD12 = 0 (VT30 = 0)
			 if(DaT[1] & 8)
			   GPIOD->BSRR |= 1 << 13;																								//PD13 = 1 (VT31 = 1)
			 else
			 	 GPIOD->BRR |= 1 << 13;																									//PD13 = 0 (VT31= 0)
			 if(DaT[1] & 16)
			   GPIOD->BSRR |= 1 << 14;																								//PD14 = 1 (VT32 = 1)
			 else
			 	 GPIOD->BRR |= 1 << 14;																									//PD14 = 0 (VT32 = 0)
			 if(DaT[1] & 32)
			   GPIOD->BSRR |= 1 << 15;																								//PD15 = 1 (VT33 = 1)
			 else
			 	 GPIOD->BRR |= 1 << 15;																									//PD15 = 0 (VT33 = 0)
			 if(DaT[1] & 64)
			   GPIOG->BSRR |= 1 << 2;																									//PG2 = 1 (VT34 = 1)
			 else
			 	 GPIOG->BRR |= 1 << 2;																									//PG2 = 0 (VT34 = 0)
			 if(DaT[1] & 128)
			   GPIOG->BSRR |= 1 << 3;																									//PG3 = 1 (VT35 = 1)
			 else
			 	 GPIOG->BRR |= 1 << 3;																									//PG3 = 0 (VT35 = 0)
//-------------------------------------
			 if(DaT[2] & 1)
			   GPIOC->BSRR |= 1 << 7;																									//PC7 = 1 (VT37 = 1)
			 else
			 	 GPIOC->BRR |= 1 << 7;																									//PC7 = 0 (VT37 = 0)
			 if(DaT[2] & 2)
			   GPIOC->BSRR |= 1 << 10;																								//PC10 = 1 (VT48 = 1)
			 else
			 	 GPIOC->BRR |= 1 << 10;																									//PC10 = 0 (VT48 = 0)
			 if(DaT[2] & 4)
			   GPIOD->BSRR |= 1 << 4;																									//PD4 = 1 (VT49 = 1)
			 else
			 	 GPIOD->BRR |= 1 << 4;																									//PD4 = 0 (VT49 = 0)
			 if(DaT[2] & 8)
			   GPIOD->BSRR |= 1 << 5;																									//PD5 = 1 (VT50 = 1)
			 else
			 	 GPIOD->BRR |= 1 << 5;																									//PD5 = 0 (VT50 = 0)
			 if(DaT[2] & 16)
			   GPIOD->BSRR |= 1 << 6;																									//PD6 = 1 (VT51 = 1)
			 else
			 	 GPIOD->BRR |= 1 << 6;																									//PD6 = 0 (VT51 = 0)
			 if(DaT[2] & 32)
			   GPIOG->BSRR |= 1 << 9;																									//PG9 = 1 (VT52 = 1)
			 else
			 	 GPIOG->BRR |= 1 << 9;																									//PG9 = 0 (VT52 = 0)
			 if(DaT[2] & 64)
			   GPIOC->BSRR |= 1 << 11;																								//PC11 = 1 (VT65 = 1)
			 else
			 	 GPIOC->BRR |= 1 << 11;																									//PC11 = 0 (VT65 = 0)
			 if(DaT[2] & 128)
			   GPIOG->BSRR |= 1 << 10;																								//PG10 = 1 (VT66 = 1)
			 else
			 	 GPIOG->BRR |= 1 << 10;																									//PG10 = 0 (VT66 = 0)
//-------------------------------------
		 		if(DaT[3] & 1)
			   GPIOG->BSRR |= 1 << 11;																								//PG11 = 1 (VT67 = 1)
			 else
			 	 GPIOG->BRR |= 1 << 11;																									//PG11 = 0 (VT67 = 0)
			 if(DaT[3] & 2)
			   GPIOG->BSRR |= 1 << 12;																								//PG12 = 1 (VT68 = 1)
			 else
			 	 GPIOG->BRR |= 1 << 12;																									//PG12 = 0 (VT68 = 0)
			 if(DaT[3] & 4)
			   GPIOG->BSRR |= 1 << 13;																								//PG13 = 1 (VT69 = 1)
			 else
			 	 GPIOG->BRR |= 1 << 13;																									//PG13 = 0 (VT69 = 0)
			 if(DaT[3] & 8)
			   GPIOG->BSRR |= 1 << 14;																								//PG14 = 1 (VT70 = 1)
			 else
			 	 GPIOG->BRR |= 1 << 14;																									//PG14 = 0 (VT70 = 0)
			 if(DaT[3] & 16)
			   GPIOG->BSRR |= 1 << 15;																								//PG15 = 1 (VT81 = 1)
			 else
			 	 GPIOG->BRR |= 1 << 15;																									//PG15 = 0 (VT81 = 0)
			 if(DaT[3] & 32)
			   GPIOB->BSRR |= 1 << 3;																									//PB3 = 1 (VT82 = 1)
			 else
			 	 GPIOB->BRR |= 1 << 3;																									//PB3 = 0 (VT82 = 0)
			 if(DaT[3] & 64)
			   GPIOB->BSRR |= 1 << 4;																									//PB4 = 1 (VT83 = 1)
			 else
			 	 GPIOB->BRR |= 1 << 4;																									//PB4 = 0 (VT83 = 0)
			 if(DaT[3] & 128)
			   GPIOD->BSRR |= 1 << 3;																									//PD3 = 1 (VT84 = 1)
			 else
			 	 GPIOD->BRR |= 1 << 3;																									//PD3 = 0 (VT84 = 0)
//-------------------------------------
		 		if(DaT[4] & 1)
			   GPIOD->BSRR |= 1 << 2;																									//PD2 = 1 (VT85 = 1)
			 else
			 	 GPIOD->BRR |= 1 << 2;																									//PD2 = 0 (VT85 = 0)
			 if(DaT[4] & 2)
			   GPIOF->BSRR |= 1 << 7;																									//PF7 = 1 (VT88 = 1)
			 else
			 	 GPIOF->BRR |= 1 << 7;																									//PF7 = 0 (VT88 = 0)
			 if(DaT[4] & 4)
			   GPIOF->BSRR |= 1 << 6;																									//PF6 = 1 (VT89 = 1)
			 else
			 	 GPIOF->BSRR |= 1 << 6;																									//PF6 = 1 (VT89 = 1)
			 if(DaT[4] & 8)
			   GPIOF->BSRR |= 1 << 9;																									//PF9 = 1 (VT93 = 1)
			 else
			 	 GPIOF->BRR |= 1 << 9;																									//PF9 = 0 (VT93 = 0)
			 if(DaT[4] & 16)
			   GPIOF->BSRR |= 1 << 10;																								//PF10 = 1 (VT94 = 1)
			 else
			 	 GPIOF->BRR |= 1 << 10;																									//PF10 = 0 (VT94 = 0)
			 if(DaT[4] & 32)
			   GPIOF->BSRR |= 1 << 8;																									//PF8 = 1 (КVT95 = 1)
			 else
			 	 GPIOF->BRR |= 1 << 8;																									//PF8 = 0 (VT95 = 0)
			//-----------------------------------------------------------------------------
			}//CRC8
		}//RIR
	 if(CAN1->sFIFOMailBox[1].RIR == 0x0F600000)																	//Адрес
		{//RIR
	   CanL = CAN1->sFIFOMailBox[1].RDLR;																					//Данные L
		 CRC8 = 0xFF;
     CRC8U(123);
     DaT[0] = CanL;
     DaT[1] = CanL >> 8;
		 DaT[2] = CanL >> 16;
		 CRC8U(DaT[0]);
		 CRC8U(DaT[1]);
		 if(CRC8 == DaT[2])
			{//CRC8
			 CanACK();
			 WrdaC(DaT[1],DaT[0]);
			}//CRC8
		}//RIR
	 if(CAN1->sFIFOMailBox[1].RIR == 0x0F400000)																	//Адрес
		{//RIR
	   CanL = CAN1->sFIFOMailBox[1].RDLR;																					//Данные L
		 CRC8 = 0xFF;
     CRC8U(122);
     DaT[0] = CanL;
     DaT[1] = CanL >> 8;
		 CRC8U(DaT[0]);
		 if(CRC8 == DaT[1])
			{//CRC8
			 CanACK();
			 PoteN(DaT[0]);
			}//CRC8
		}//RIR
	 if(CAN1->sFIFOMailBox[1].RIR == 0x0F200000)																	//Адрес
		{//RIR
	   CanL = CAN1->sFIFOMailBox[1].RDLR;																					//Данные L
		 CRC8 = 0xFF;
     CRC8U(121);
     BtR = CanL;
     DaT[1] = CanL >> 8;
		 CRC8U(BtR);
		 if(CRC8 == DaT[1])
			{//CRC8
			 CanACK();
			 while ((CAN1->TSR & 7 << 26) != 7 << 26);
			 CAN_DeInit(CAN1);																												//Сброс настроек CAN
			 CAN_init(BtR);
			}//CRC8
		}//RIR
	 CAN1->RF1R |= 1 << 5;																												//Сброс флага прерывания по приему
	}//RF1R
}
//***** CAN1_SCE **************************************************************
void CAN1_SCE_IRQHandler(void)
{
 CAN_DeInit(CAN1);																															//Сброс настроек CAN
 CAN_init(BtR);
}
//***** SPI1 ******************************************************************
void SPI1_IRQHandler(void)
{
 SPI_I2S_DeInit(SPI1);																													//Сброс настроек SPI
 SPI_init();
}
//***** IRQ handlers **********************************************************
void SysTick_Handler(void)
{
 SchL ++;
 if(SchL > 4)
	{//SchL
	 SchL = 0;
	 GPIOC->ODR ^= (1 << 1);																											//PC1 = 1/0		
	}//SchL
}

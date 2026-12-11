//***** Project ***************************************************************
// Стенд
// Мутигуллин А.Н.
// ООО "КБ-Электромаш"
// 2024
//***** Includes **************************************************************
#include "stm32f10x.h"
#include "periphery.h"
//***** Defines ***************************************************************
extern uint8_t CRC8;
uint8_t g_potPosition;
//***** DelaY *****************************************************************
void DelaY(uint32_t Time)
{
 for(uint32_t i=0;i < Time;i++);																								//1 - 140нс
}
//***** PoteN *****************************************************************
void PoteN(uint8_t DriF)
{
 if ((DriF & 128) == 128)
	{//DriF
	 GPIOC->BSRR |= 1 << 3;																												//SC1 = 1
	 GPIOC->BRR |= 1 << 2;																												//U/D1 = 0
	 DelaY(10);
	 GPIOC->BRR |= 1 << 3;
	 DelaY(10);
	 for (uint8_t dlb = 0; dlb < (DriF & 127); dlb++)
		{//for
		 GPIOC->BSRR |= 1 << 2;
		 DelaY(10);
		 GPIOC->BRR |= 1 << 2;
		 DelaY(10);
		}//for
	 GPIOC->BSRR |= 1 << 3;
	}//DriF
 else
	{//DriF
	 GPIOC->BSRR |= 3 << 2;
	 DelaY(10);
	 GPIOC->BRR |= 1 << 3;
	 DelaY(10);
	 for (uint8_t dlb = 0; dlb < (DriF & 127); dlb++)
		{//for
		 GPIOC->BRR |= 1 << 2;
		 DelaY(10);
		 GPIOC->BSRR |= 1 << 2;
		 DelaY(10);
		}//for
	 GPIOC->BSRR |= 1 << 3;
	}//DriF
	{
		uint8_t steps = (uint8_t)(DriF & 127u);
		if ((DriF & 128u) != 0u) {
			g_potPosition = (g_potPosition > steps) ? (uint8_t)(g_potPosition - steps) : 0u;
		} else {
			uint16_t next = (uint16_t)g_potPosition + steps;
			g_potPosition = (next > 63u) ? 63u : (uint8_t)next;
		}
	}
}
//***** WrdaC *****************************************************************
void WrdaC(uint8_t DatH,uint8_t DatL)
{
 GPIOA->BRR |= 1 << 4;																													//PA4, SPI1_CS1 -> 0
 SPI1->DR = DatH;
 while (!(SPI1->SR & 2));
 SPI1->DR = DatL;
 while (SPI1->SR & 128);
 GPIOA->BSRR |= 1 << 4;																													//PA4, SPI1_CS1 -> 1
}
//***** WrgriO ****************************************************************
void WrgriO(uint8_t AdR,uint8_t DatA)
{
 GPIOE->BRR |= 1 << 2;																													//PE2, SPI1_CS2 -> 0
 SPI1->DR = 0x40;
 while (!(SPI1->SR & 2));
 SPI1->DR = AdR;
 while (!(SPI1->SR & 2));
 SPI1->DR = DatA;
 while (SPI1->SR & 128);
 GPIOE->BSRR |= 1 << 2;																													//PE2, SPI1_CS2 -> 1
}
//***** Peripheral init functions *********************************************
void Periph_Init(void)
{
 CAN_init(LinkStore_bitrateCode());
 SPI_init();
 GPIO_init();
 SysTick_Config(72000);
 PoteN(192);
 WrdaC(144,0);
 WrdaC(192,0);
 WrgriO(0,0);
 WrgriO(1,0);
 WrgriO(18,0);
 WrgriO(19,0);
}
//***** CanACK ****************************************************************
void CanACK(void)
{
 uint8_t	MboX;
 if ((CAN1->TSR & CAN_TSR_TME0) == CAN_TSR_TME0)
	 MboX = 0;
 else if ((CAN1->TSR & CAN_TSR_TME1) == CAN_TSR_TME1)
	 MboX = 1;
 else if ((CAN1->TSR & CAN_TSR_TME2) == CAN_TSR_TME2)
	 MboX = 2;
 else
	 MboX = 5;
 if (MboX < 3)
	{//MboX
	 CAN1->sTxMailBox[MboX].TDLR = 195;																						//Данные L
	 CAN1->sTxMailBox[MboX].TDTR = 1;																							//Длина блока данных
	 CAN1->sTxMailBox[MboX].TIR = 0x7F << 21 | 1 << 0;														//Адрес и пуск
	}//MboX
}
//***** CRC8U *****************************************************************
void CRC8U(uint8_t DTcrc)
{
 CRC8 ^= DTcrc;
 for (uint8_t dlb = 0; dlb < 8; dlb++)
  {//for
   if ((CRC8 & 1) == 1)
    { CRC8 >>= 1; CRC8 ^=  0x9B; }
   else
    { CRC8 >>= 1; }
  }//for
}

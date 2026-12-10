//***** Project ***************************************************************
// Ñòåíä
// Ìóòèãóëëèí À.Í.
// ÎÎÎ "ÊÁ-Ýëåêòðîìàø"
// 2024
//***** Includes **************************************************************
#include "stm32f10x.h"
#include "main.h"
#include "CO_ODinterface.h"
#include "OD.h"
#include <string.h>
//***** Defines ***************************************************************
static uint8_t g_canopenReady;
static void canopen_attach(void);
extern uint8_t BtR;
static uint8_t linkCodeFromKbit(uint16_t kbit);

//***** Functions *************************************************************
void CAN_init(uint8_t code)
{
 BtR = code;
 RCC_APB1PeriphClockCmd(RCC_APB1Periph_CAN1, ENABLE);														//Âêëþ÷åíèå òàêòèðîâàíèÿ CAN1 (RCC->APB1ENR)
 CAN_InitTypeDef CAN;
//Èíèöèàëèçàöèÿ CAN1
 CAN.CAN_TTCM = DISABLE;																												//Îïðåäåëÿåò âêëþ÷åíèå òàéìåðà ìåòêè âðåìåíè (CANx->MCR_TTCM)
 CAN.CAN_ABOM = ENABLE;																													//Îïðåäåëÿåò îòêëþ÷åíèå îò øèíû ïðè íàêîïëåíèè îøèáîê (CANx->MCR_ABOM)
 CAN.CAN_AWUM = ENABLE;																													//Îïðåäåëÿåò ïðîáóæäåíèå èç ñëèïà (CANx->MCR_AWUM)
 CAN.CAN_NART = DISABLE;																												//Îïðåäåëÿåò íåïîëó÷åíèå àñê íà ïîñûëêó (CANx->MCR_NART)
 CAN.CAN_RFLM = DISABLE;																												//Îïðåäåëÿåò ïðåðûâàíèå ïðèåìà ïðè ïåðåïîëíåíèè (CANx->MCR_RFLM)
 CAN.CAN_TXFP = ENABLE;																													//Îïðåäåëÿåò ïðèîðèòåò ïåðåäà÷è ïî FIFO (CANx->MCR_TXFP)
 CAN.CAN_Mode = CAN_Mode_Normal;																								//Îïðåäåëÿåò ðåæèì ðàáîòû (BTR)
 CAN.CAN_SJW = CAN_SJW_2tq;																											//Îïðåäåëÿåò SJW (CANx->BTR)
 CAN.CAN_BS1 = CAN_BS1_8tq;																											//Îïðåäåëÿåò BS1 (CANx->BTR)
 CAN.CAN_BS2 = CAN_BS2_3tq;																											//Îïðåäåëÿåò BS2 (CANx->BTR)
 uint32_t BtrR;
 switch (code)
	{//switch
	 case 10:
   BtrR = 150;																																	//Îïðåäåëÿåò ñêîðîñòü ïåðåäà÷è (CANx->BTR) Scan=36ÌÃö/150*(1+8+3)=20êÁèò/ñ
	 break;
	 case 20:
   BtrR = 60;																																		//Îïðåäåëÿåò ñêîðîñòü ïåðåäà÷è (CANx->BTR) Scan=36ÌÃö/60*(1+8+3)=50êÁèò/ñ
	 break;
	 case 30:
   BtrR = 30;																																		//Îïðåäåëÿåò ñêîðîñòü ïåðåäà÷è (CANx->BTR) Scan=36ÌÃö/30*(1+8+3)=100êÁèò/ñ
	 break;
	 case 40:
   BtrR = 24;																																		//Îïðåäåëÿåò ñêîðîñòü ïåðåäà÷è (CANx->BTR) Scan=36ÌÃö/24*(1+8+3)=125êÁèò/ñ
	 break;
	 case 50:
	 BtrR = 12;																																		//Îïðåäåëÿåò ñêîðîñòü ïåðåäà÷è (CANx->BTR) Scan=36ÌÃö/(12*(1+8+3))=250êÁèò/ñ
	 break;
	 case 60:
	 BtrR = 6;																																		//Îïðåäåëÿåò ñêîðîñòü ïåðåäà÷è (CANx->BTR) Scan=36ÌÃö/(6*(1+8+3))=500êÁèò/ñ
	 break;
	 case 70:
	 BtrR = 3;																																		//Îïðåäåëÿåò ñêîðîñòü ïåðåäà÷è (CANx->BTR) Scan=36ÌÃö/(3*(1+8+3))=1MÁèò/ñ
	 break;
	 default:
	 BtrR = 24;																																		//Îïðåäåëÿåò ñêîðîñòü ïåðåäà÷è (CANx->BTR) Scan=36ÌÃö/24*(1+8+3)=125êÁèò/ñ
	 break;
	}//switch	
 CAN.CAN_Prescaler = BtrR;																											//Îïðåäåëÿåò ñêîðîñòü ïåðåäà÷è (CANx->BTR)
 CAN_Init(CAN1, &CAN);																													//Çàïèñü íàñòðîåê CAN
//Èíèöèàëèçàöèÿ ôèëüòðà CAN
 CAN_FilterInitTypeDef CAN_Filter;
 CAN_Filter.CAN_FilterNumber = 0;																								//Îïðåäåëÿåò íîìåð ôèëüòðà
 CAN_Filter.CAN_FilterMode = CAN_FilterMode_IdMask;															//Îïðåäåëÿåò òèï ôèëüòðàöèè (CAN1->FM1R_FBMx)
 CAN_Filter.CAN_FilterScale = CAN_FilterScale_32bit;														//Îïðåäåëÿåò êîíôèãóðàöèþ ôèëüòðà (CAN1->FS1R_FSCx)
 CAN_Filter.CAN_FilterIdHigh = 0x7E << 5;																				//Îïðåäåëÿåò ID (CAN1->FxR1)
 CAN_Filter.CAN_FilterIdLow = 0x0;																							//Îïðåäåëÿåò ID (CAN1->FxR1)
 CAN_Filter.CAN_FilterMaskIdHigh = 0x7F0 << 5;																	//Îïðåäåëÿåò ID èëè ìàñêó (CAN1->FxR2)
 CAN_Filter.CAN_FilterMaskIdLow = 0x0;																					//Îïðåäåëÿåò ID èëè ìàñêó (CAN1->FxR2)
 CAN_Filter.CAN_FilterFIFOAssignment = CAN_FIFO1;																//Îïðåäåëÿåò íîìåð áóôåðà (CAN1->FFA1R)
 CAN_Filter.CAN_FilterActivation = ENABLE;																			//Îïðåäåëÿåò àêòèâàöèþ ôèëüòðà (CAN1->FA1R)
 CAN_FilterInit(&CAN_Filter);																										//Çàïèñü íàñòðîåê ôèëüòðà CAN
//Ïàðàìåòðû íàñòðîéêè âûçîâà ïðåðûâàíèÿ CAN1
 CAN_ITConfig(CAN1,CAN_IT_FMP1,ENABLE);																					//Ðàçðåøåíèå ïðåðûâàíèÿ CAN (CANx->IER_FMPIE1)
 CAN_ITConfig(CAN1,CAN_IT_ERR,ENABLE);																					//Ðàçðåøåíèå ïðåðûâàíèÿ CAN (CANx->IER_ERRIE)
 NVIC_SetPriority(CAN1_RX1_IRQn, 4);																						//Óñòàíîâêà ïðèîðèòåòà ïðåðûâàíèÿ (IPR)
 NVIC_SetPriority(CAN1_SCE_IRQn, 5);																						//Óñòàíîâêà ïðèîðèòåòà ïðåðûâàíèÿ (IPR)
 NVIC_EnableIRQ(CAN1_RX1_IRQn);																									//Ðàçðåøàåì ïðåðûâàíèÿ CAN_RX (ISER)
 NVIC_EnableIRQ(CAN1_SCE_IRQn);																									//Ðàçðåøàåì ïðåðûâàíèÿ CAN_SCE (ISER)
 if (g_canopenReady) {
  canopen_attach();
 }
}
void GPIO_init(void)
{
 RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB
 | RCC_APB2Periph_GPIOC | RCC_APB2Periph_GPIOD | RCC_APB2Periph_GPIOE
 | RCC_APB2Periph_GPIOF | RCC_APB2Periph_GPIOG | RCC_APB2Periph_AFIO, ENABLE);	//Âêëþ÷åíèå òàêòèðîâàíèÿ PORTA, PORTB, PORTC, PORTD, PORTE, PORTF, PORTG (RCC->APB2ENR)
 GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);												//Îòêëþ÷åíèå JTAG (AFIO->MAPR)
 GPIO_InitTypeDef PORT;
//Íàñòðîéêà âûâîäîâ PA1-4, PA8, PA15
 PORT.GPIO_Mode = GPIO_Mode_Out_PP;																							//Îïðåäåëÿåò ðåæèì ðàáîòû âûáðàííûõ ïèíîâ (GPIOx->CRL_CRH_CNF)
 PORT.GPIO_Speed = GPIO_Speed_2MHz;																							//Îïðåäåëÿåò ñêîðîñòü ôðîíòà âûõîäà (GPIOx->CRL_CRH_MODE)
 PORT.GPIO_Pin = GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3 | GPIO_Pin_4
 | GPIO_Pin_8 | GPIO_Pin_15;																										//Âûáðàííûå ïèíû (GPIOx->IDR)
 GPIO_Init(GPIOA, &PORT);																												//Çàïèñü íàñòðîåê GPIO
 GPIOA->ODR &= 0x7EE1;																													//PA1-4, PA8, PA15 -> 0
// GPIOA->ODR |= 0x811E;																													//PA1-4, PA8, PA15 -> 1
 GPIOA->BSRR |= 1 << 4;																													//PA4, SPI1_CS1 -> 1
//Íàñòðîéêà âûâîäîâ PB0,1,3-15
 PORT.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_3 | GPIO_Pin_4
 | GPIO_Pin_5 | GPIO_Pin_6 | GPIO_Pin_7| GPIO_Pin_8 | GPIO_Pin_9 | GPIO_Pin_15
 | GPIO_Pin_10 | GPIO_Pin_11 | GPIO_Pin_12| GPIO_Pin_13 | GPIO_Pin_14;					//Âûáðàííûå ïèíû (GPIOx->IDR)
 GPIO_Init(GPIOB, &PORT);																												//Çàïèñü íàñòðîåê GPIO
 GPIOA->ODR &= 0x4;																															//PB0,1,3-15 -> 0
// GPIOA->ODR |= 0xFFFB;																													//PB0,1,3-15 -> 1
//Íàñòðîéêà âûâîäîâ PC0-15
 PORT.GPIO_Pin = GPIO_Pin_All;																									//Âûáðàííûå ïèíû (GPIOx->IDR)
 GPIO_Init(GPIOC, &PORT);																												//Çàïèñü íàñòðîåê GPIO
 GPIOC->ODR &= 0x08;																														//PC0-2,4-15 -> 0
// GPIOC->ODR |= 0xFFFF;																													//PC0-15 -> 1
 GPIOC->BSRR |= 1 << 3;																													//SC1 = 1
//Íàñòðîéêà âûâîäîâ PD0-6,8-15
 PORT.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_3 | GPIO_Pin_4
 | GPIO_Pin_5 | GPIO_Pin_6 | GPIO_Pin_2| GPIO_Pin_8 | GPIO_Pin_9 | GPIO_Pin_15
 | GPIO_Pin_10 | GPIO_Pin_11 | GPIO_Pin_12| GPIO_Pin_13 | GPIO_Pin_14;					//Âûáðàííûå ïèíû (GPIOx->IDR)
 GPIO_Init(GPIOD, &PORT);																												//Çàïèñü íàñòðîåê GPIO
 GPIOD->ODR &= 0x80;																														//PD0-6,8-15 -> 0
// GPIOD->ODR |= 0xFF7F;																													//PD0-6,8-15 -> 1
//Íàñòðîéêà âûâîäîâ PE0-15
 PORT.GPIO_Pin = GPIO_Pin_All;																									//Âûáðàííûå ïèíû (GPIOx->IDR)
 GPIO_Init(GPIOE, &PORT);																												//Çàïèñü íàñòðîåê GPIO
 GPIOE->ODR &= 0x0;																															//PE0-15 -> 0
// GPIOE->ODR |= 0xFFFF;																													//PE0-15 -> 1
 GPIOE->BSRR |= 1 << 2;																													//PE2, SPI1_CS2 -> 1
//Íàñòðîéêà âûâîäîâ PF0-15
 PORT.GPIO_Pin = GPIO_Pin_All;																									//Âûáðàííûå ïèíû (GPIOx->IDR)
 GPIO_Init(GPIOF, &PORT);																												//Çàïèñü íàñòðîåê GPIO
 GPIOF->ODR &= 0x0;																															//PF0-15 -> 0
// GPIOF->ODR |= 0xFFFF;																													//PF0-15 -> 1
 GPIOF->BSRR |= 1 << 6;																													//PF6 = 1 (VT89 = 1)
//Íàñòðîéêà âûâîäîâ PG0-15
 PORT.GPIO_Pin = GPIO_Pin_All;																									//Âûáðàííûå ïèíû (GPIOx->IDR)
 GPIO_Init(GPIOG, &PORT);																												//Çàïèñü íàñòðîåê GPIO
 GPIOG->ODR &= 0x0;																															//PG0-15 -> 0
// GPIOG->ODR |= 0xFFFF;																													//PG0-15 -> 1
//Íàñòðîéêà âûâîäîâ PA5(SPI-sck), PA7(SPI-mosi), PA12(CAN-tx)
 PORT.GPIO_Mode = GPIO_Mode_AF_PP;																							//Îïðåäåëÿåò ðåæèì ðàáîòû âûáðàííûõ ïèíîâ (GPIOx->CRL_CRH_CNF)
 PORT.GPIO_Speed = GPIO_Speed_50MHz;																						//Îïðåäåëÿåò ñêîðîñòü ôðîíòà âûõîäà (GPIOx->CRL_CRH_MODE)
 PORT.GPIO_Pin = GPIO_Pin_5 | GPIO_Pin_7 | GPIO_Pin_12;													//Âûáðàííûå ïèíû (GPIOx->IDR)
 GPIO_Init(GPIOA, &PORT);																												//Çàïèñü íàñòðîåê GPIO
//Íàñòðîéêà âûâîäîâ PA6(SPI1-miso), PA11(CAN-rx)
 PORT.GPIO_Mode = GPIO_Mode_IPU;																								//Îïðåäåëÿåò ðåæèì ðàáîòû âûáðàííûõ ïèíîâ (GPIOx->CRL_CRH_CNF)
 PORT.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_11;																			//Âûáðàííûå ïèíû (GPIOx->IDR)
 GPIO_Init(GPIOA, &PORT);																												//Çàïèñü íàñòðîåê GPIO
}
void SPI_init(void)
{
 RCC_APB2PeriphClockCmd(RCC_APB2Periph_SPI1, ENABLE);														//Âêëþ÷åíèå òàêòèðîâàíèÿ SPI1 (RCC->APB2ENR)
 SPI_InitTypeDef SPI;
//Èíèöèàëèçàöèÿ SPI1
 SPI.SPI_Direction = SPI_Direction_2Lines_FullDuplex;														//Îïðåäåëÿåò ðåæèì ðàáîòû âûâîäà äàííûõ (SPIx->CR1_BIDIMODE, BIDIOE)
 SPI.SPI_Mode = SPI_Mode_Master;																								//Îïðåäåëÿåò ðåæèì SPI (SPIx->CR1_MSTR)
 SPI.SPI_DataSize = SPI_DataSize_8b;																						//Îïðåäåëÿåò ôîðìàò êàäðà äàííûõ (SPIx->CR1_DFF)
 SPI.SPI_CPOL = SPI_CPOL_Low;																									//Îïðåäåëÿåò ïîëÿðíîñòü òàêòîâîãî ñèãíàëà (SPIx->CR1_CPOL)
 SPI.SPI_CPHA = SPI_CPHA_1Edge;																									//Îïðåäåëÿåò ïåðåõîä òàêòîâîãî ñèãíàëà ÿâëÿåòñÿ êðàåì çàõâàòà äàííûõ (SPIx->CR1_CPHA)
 SPI.SPI_NSS = SPI_NSS_Soft;																										//Îïðåäåëÿåò óïðàâëåíèå âåäîìûì óñòðîéñòâîì (SPIx->CR1_SSM)
 SPI.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_16;													//Îïðåäåëÿåò ñêîðîñòè ïåðåäà÷è (SPIx->CR1_BR) Fs=72/16=4,5ÌÃö
 SPI.SPI_FirstBit = SPI_FirstBit_MSB;																						//Îïðåäåëÿåò ôîðìàò êàäðà (SPIx->CR1_LSBFIRST)
 SPI.SPI_CRCPolynomial = 7;																											//Îïðåäåëÿåò CRC ïîëèíîì (SPIx->CRCPR)
 SPI_Init(SPI1, &SPI);																													//Çàïèñü íàñòðîåê SPI
 SPI_Cmd(SPI1, ENABLE);																													//Ðàçðåøåíèå ðàáîòû SPI (SPIx->CR1_SPE)
//Ïàðàìåòðû íàñòðîéêè âûçîâà ïðåðûâàíèÿ SPI1
 SPI_I2S_ITConfig(SPI1, SPI_I2S_IT_ERR, ENABLE);																//Ðàçðåøåíèå ïðåðûâàíèÿ SPI (SPIx->CR2_TXEIE)
 NVIC_SetPriority(SPI1_IRQn, 5);																								//Óñòàíîâêà ïðèîðèòåòà ïðåðûâàíèÿ (IPR)
 NVIC_EnableIRQ(SPI1_IRQn);																											//Ðàçðåøàåì ïðåðûâàíèÿ SPI (ISER)
}

CAN_HandleTypeDef CanOpenHandle;
volatile uint32_t g_halTick;

void CAN_open_init(uint16_t kbit)
{
    uint8_t code = linkCodeFromKbit(kbit);
    if (code == 0) {
        code = 40;
    }
    CAN_init(code);
}

void CANopen_mark_ready(void)
{
    g_canopenReady = 1;
    canopen_attach();
}

static void canopen_attach(void)
{
    CAN_FilterInitTypeDef filter;

    filter.CAN_FilterNumber = 1;
    filter.CAN_FilterMode = CAN_FilterMode_IdMask;
    filter.CAN_FilterScale = CAN_FilterScale_32bit;
    filter.CAN_FilterIdHigh = 0;
    filter.CAN_FilterIdLow = 0;
    filter.CAN_FilterMaskIdHigh = 0;
    filter.CAN_FilterMaskIdLow = 0;
    filter.CAN_FilterFIFOAssignment = CAN_FIFO0;
    filter.CAN_FilterActivation = ENABLE;
    CAN_FilterInit(&filter);
    CAN_ITConfig(CAN1, CAN_IT_FMP0, ENABLE);
    CAN_ITConfig(CAN1, CAN_IT_TME, ENABLE);
    NVIC_SetPriority(USB_LP_CAN1_RX0_IRQn, 4);
    NVIC_EnableIRQ(USB_LP_CAN1_RX0_IRQn);
    NVIC_SetPriority(USB_HP_CAN1_TX_IRQn, 4);
    NVIC_EnableIRQ(USB_HP_CAN1_TX_IRQn);
}

static CAN_TypeDef* can_instance(const CAN_HandleTypeDef* hcan)
{
    if ((hcan != 0) && (hcan->Instance != 0)) {
        return hcan->Instance;
    }
    return CAN1;
}

static uint8_t free_mailbox(CAN_TypeDef* can)
{
    if ((can->TSR & CAN_TSR_TME0) == CAN_TSR_TME0) {
        return 0;
    }
    if ((can->TSR & CAN_TSR_TME1) == CAN_TSR_TME1) {
        return 1;
    }
    if ((can->TSR & CAN_TSR_TME2) == CAN_TSR_TME2) {
        return 2;
    }
    return 3;
}

uint32_t HAL_GetTick(void)
{
    return g_halTick;
}

void HAL_NVIC_SystemReset(void)
{
    NVIC_SystemReset();
}

HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef* htim)
{
    (void)htim;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_Base_Stop_IT(TIM_HandleTypeDef* htim)
{
    (void)htim;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_Stop(CAN_HandleTypeDef* hcan)
{
    CAN_TypeDef* can = can_instance(hcan);
    uint32_t wait = 1000000;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_CAN1, ENABLE);
    can->MCR |= CAN_MCR_INRQ;
    while (((can->MSR & CAN_MSR_INAK) == 0) && (wait > 0)) {
        wait--;
    }
    return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef* hcan)
{
    CAN_TypeDef* can = can_instance(hcan);
    uint32_t wait = 1000000;

    can->MCR &= ~CAN_MCR_INRQ;
    while (((can->MSR & CAN_MSR_INAK) != 0) && (wait > 0)) {
        wait--;
    }
    if ((can->MSR & CAN_MSR_INAK) != 0) {
        return HAL_ERROR;
    }
    return HAL_OK;
}

uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef* hcan)
{
    CAN_TypeDef* can = can_instance(hcan);
    uint32_t free = 0;

    if ((can->TSR & CAN_TSR_TME0) == CAN_TSR_TME0) {
        free++;
    }
    if ((can->TSR & CAN_TSR_TME1) == CAN_TSR_TME1) {
        free++;
    }
    if ((can->TSR & CAN_TSR_TME2) == CAN_TSR_TME2) {
        free++;
    }
    return free;
}

HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef* hcan, const CAN_TxHeaderTypeDef* pHeader,
                                       const uint8_t aData[], uint32_t* pTxMailbox)
{
    CAN_TypeDef* can = can_instance(hcan);
    uint8_t box = free_mailbox(can);
    uint32_t low = 0;
    uint32_t high = 0;
    uint32_t i;

    if ((pHeader == 0) || (box > 2)) {
        return HAL_ERROR;
    }
    for (i = 0; (i < 4) && (i < pHeader->DLC); i++) {
        low |= (uint32_t)aData[i] << (8 * i);
    }
    for (; (i < 8) && (i < pHeader->DLC); i++) {
        high |= (uint32_t)aData[i] << (8 * (i - 4));
    }
    can->sTxMailBox[box].TDLR = low;
    can->sTxMailBox[box].TDHR = high;
    can->sTxMailBox[box].TDTR = pHeader->DLC & 0x0F;
    can->sTxMailBox[box].TIR = (pHeader->StdId << 21) | (pHeader->RTR & CAN_RTR_REMOTE) | CAN_TI0R_TXRQ;
    if (pTxMailbox != 0) {
        *pTxMailbox = box;
    }
    return HAL_OK;
}

uint32_t HAL_CAN_GetRxFifoFillLevel(const CAN_HandleTypeDef* hcan, uint32_t RxFifo)
{
    CAN_TypeDef* can = can_instance(hcan);

    if (RxFifo == CAN_RX_FIFO1) {
        return can->RF1R & 3;
    }
    return can->RF0R & 3;
}

HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef* hcan, uint32_t RxFifo, CAN_RxHeaderTypeDef* pHeader,
                                       uint8_t aData[])
{
    CAN_TypeDef* can = can_instance(hcan);
    uint32_t rir;
    uint32_t low;
    uint32_t high;
    uint32_t dlc;
    uint32_t i;

    if (pHeader == 0) {
        return HAL_ERROR;
    }
    if (RxFifo == CAN_RX_FIFO1) {
        if ((can->RF1R & 3) == 0) {
            return HAL_ERROR;
        }
        rir = can->sFIFOMailBox[1].RIR;
        dlc = can->sFIFOMailBox[1].RDTR & 0x0F;
        if (dlc > 8) {
            dlc = 8;
        }
        low = can->sFIFOMailBox[1].RDLR;
        high = can->sFIFOMailBox[1].RDHR;
        can->RF1R |= CAN_RF1R_RFOM1;
    } else {
        if ((can->RF0R & 3) == 0) {
            return HAL_ERROR;
        }
        rir = can->sFIFOMailBox[0].RIR;
        dlc = can->sFIFOMailBox[0].RDTR & 0x0F;
        if (dlc > 8) {
            dlc = 8;
        }
        low = can->sFIFOMailBox[0].RDLR;
        high = can->sFIFOMailBox[0].RDHR;
        can->RF0R |= CAN_RF0R_RFOM0;
    }
    pHeader->StdId = (rir >> 21) & 0x7FF;
    pHeader->ExtId = 0;
    pHeader->IDE = CAN_ID_STD;
    pHeader->RTR = (rir & CAN_RI0R_RTR) ? CAN_RTR_REMOTE : CAN_RTR_DATA;
    pHeader->DLC = dlc;
    pHeader->Timestamp = 0;
    pHeader->FilterMatchIndex = 0;
    for (i = 0; i < dlc; i++) {
        if (i < 4) {
            aData[i] = (uint8_t)(low >> (8 * i));
        } else {
            aData[i] = (uint8_t)(high >> (8 * (i - 4)));
        }
    }
    return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef* hcan, const CAN_FilterTypeDef* sFilterConfig)
{
    (void)hcan;
    (void)sFilterConfig;
    canopen_attach();
    return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef* hcan, uint32_t ActiveITs)
{
    (void)hcan;
    if ((ActiveITs & CAN_IT_RX_FIFO0_MSG_PENDING) != 0) {
        CAN_ITConfig(CAN1, CAN_IT_FMP0, ENABLE);
        NVIC_SetPriority(USB_LP_CAN1_RX0_IRQn, 4);
        NVIC_EnableIRQ(USB_LP_CAN1_RX0_IRQn);
    }
    if ((ActiveITs & CAN_IT_RX_FIFO1_MSG_PENDING) != 0) {
        CAN_ITConfig(CAN1, CAN_IT_FMP1, ENABLE);
    }
    if ((ActiveITs & CAN_IT_TX_MAILBOX_EMPTY) != 0) {
        CAN_ITConfig(CAN1, CAN_IT_TME, ENABLE);
        NVIC_SetPriority(USB_HP_CAN1_TX_IRQn, 4);
        NVIC_EnableIRQ(USB_HP_CAN1_TX_IRQn);
    }
    return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_DeactivateNotification(CAN_HandleTypeDef* hcan, uint32_t InactiveITs)
{
    (void)hcan;
    if ((InactiveITs & CAN_IT_RX_FIFO0_MSG_PENDING) != 0) {
        CAN_ITConfig(CAN1, CAN_IT_FMP0, DISABLE);
    }
    if ((InactiveITs & CAN_IT_TX_MAILBOX_EMPTY) != 0) {
        CAN_ITConfig(CAN1, CAN_IT_TME, DISABLE);
    }
    return HAL_OK;
}

/* Last 2 KB flash page. Node number and bitrate survive power-off. */
#define LINK_PAGE  0x080FF800u
#define LINK_MAGIC 0x314E4F43u
#define LINK_VER   1u

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t length;
    uint32_t crc;
} LinkHdr;

static OD_PERSIST_COMM_t linkDefaults;
static uint8_t linkDefaultsReady;
static OD_extension_t linkExt1010;
static OD_extension_t linkExt1011;
static OD_extension_t linkExt2000;
static OD_extension_t linkExt2001;

static uint8_t linkCodeFromKbit(uint16_t kbit)
{
    switch (kbit) {
    case 20:
        return 10;
    case 50:
        return 20;
    case 100:
        return 30;
    case 125:
        return 40;
    case 250:
        return 50;
    case 500:
        return 60;
    case 1000:
        return 70;
    default:
        return 0;
    }
}

static uint32_t linkCrc(const uint8_t* data, uint32_t len)
{
    uint32_t crc = 0xFFFFFFFFu;
    uint32_t i;
    uint32_t bit;

    for (i = 0; i < len; i++) {
        crc ^= data[i];
        for (bit = 0; bit < 8u; bit++) {
            if ((crc & 1u) != 0u) {
                crc = (crc >> 1) ^ 0xEDB88320u;
            } else {
                crc >>= 1;
            }
        }
    }
    return ~crc;
}

static int linkWait(void)
{
    while ((FLASH->SR & 0x01u) != 0u) {
    }
    if ((FLASH->SR & 0x14u) != 0u) {
        FLASH->SR = 0x14u;
        return 0;
    }
    return 1;
}

static void linkUnlock(void)
{
    if ((FLASH->CR & 0x80u) != 0u) {
        FLASH->KEYR = 0x45670123u;
        FLASH->KEYR = 0xCDEF89ABu;
    }
}

static void linkLock(void)
{
    FLASH->CR |= 0x80u;
}

static int linkErasePage(void)
{
    int ok;

    ok = linkWait();
    if (!ok) {
        return 0;
    }
    linkUnlock();
    FLASH->SR = 0x34u;
    FLASH->CR |= 0x02u;
    FLASH->AR = LINK_PAGE;
    FLASH->CR |= 0x40u;
    ok = linkWait();
    FLASH->CR &= ~0x02u;
    linkLock();
    return ok;
}

static int linkProgram(const uint8_t* data, uint32_t len)
{
    uint8_t page[sizeof(LinkHdr) + 96];
    uint32_t total;
    uint32_t addr;
    uint32_t i;
    uint16_t half;
    int ok;
    LinkHdr hdr;

    if (len > 96u) {
        return 0;
    }
    memset(page, 0xFF, sizeof(page));
    hdr.magic = LINK_MAGIC;
    hdr.version = LINK_VER;
    hdr.length = len;
    hdr.crc = linkCrc(data, len);
    memcpy(page, &hdr, sizeof(hdr));
    memcpy(page + sizeof(LinkHdr), data, len);
    total = sizeof(LinkHdr) + len;
    if ((total & 1u) != 0u) {
        total++;
    }

    ok = linkWait();
    if (!ok) {
        return 0;
    }
    linkUnlock();
    FLASH->SR = 0x34u;
    FLASH->CR |= 0x02u;
    FLASH->AR = LINK_PAGE;
    FLASH->CR |= 0x40u;
    ok = linkWait();
    FLASH->CR &= ~0x02u;

    addr = LINK_PAGE;
    for (i = 0; ok && (i < total); i += 2u) {
        half = (uint16_t)page[i] | ((uint16_t)page[i + 1] << 8);
        FLASH->SR = 0x34u;
        FLASH->CR |= 0x01u;
        *(volatile uint16_t*)addr = half;
        ok = linkWait();
        FLASH->CR &= ~0x01u;
        addr += 2u;
    }
    linkLock();
    if (!ok) {
        return 0;
    }
    return memcmp((const void*)LINK_PAGE, page, sizeof(LinkHdr) + len) == 0;
}

static void linkCaptureDefaults(void)
{
    if (!linkDefaultsReady) {
        linkDefaults = OD_PERSIST_COMM;
        linkDefaultsReady = 1;
    }
}

static void linkSanitize(void)
{
    if ((OD_PERSIST_COMM.x2000_nodeId < 1u) || (OD_PERSIST_COMM.x2000_nodeId > 127u)) {
        OD_PERSIST_COMM.x2000_nodeId = 1u;
    }
    if (linkCodeFromKbit(OD_PERSIST_COMM.x2001_canBitrate) == 0u) {
        OD_PERSIST_COMM.x2001_canBitrate = 125u;
    }
}

static int linkLoad(void)
{
    const LinkHdr* hdr = (const LinkHdr*)LINK_PAGE;
    const uint8_t* payload = (const uint8_t*)(LINK_PAGE + sizeof(LinkHdr));

    linkCaptureDefaults();
    if ((hdr->magic != LINK_MAGIC) || (hdr->version != LINK_VER) || (hdr->length != sizeof(OD_PERSIST_COMM))) {
        return 0;
    }
    if (linkCrc(payload, hdr->length) != hdr->crc) {
        return 0;
    }
    memcpy(&OD_PERSIST_COMM, payload, sizeof(OD_PERSIST_COMM));
    return 1;
}

uint8_t LinkStore_bitrateCode(void)
{
    uint8_t code = linkCodeFromKbit(OD_PERSIST_COMM.x2001_canBitrate);
    if (code == 0u) {
        return 40u;
    }
    return code;
}

void LinkStore_load(void)
{
    (void)linkLoad();
    linkSanitize();
}

static ODR_t writeStore(OD_stream_t* stream, const void* buf, OD_size_t count, OD_size_t* countWritten)
{
    if ((stream == NULL) || (buf == NULL) || (countWritten == NULL) || (count != 4u)) {
        return ODR_DEV_INCOMPAT;
    }
    if (stream->subIndex == 0u) {
        return ODR_READONLY;
    }
    if (stream->subIndex > 2u) {
        return ODR_SUB_NOT_EXIST;
    }
    if (CO_getUint32(buf) != 0x65766173u) {
        return ODR_DATA_TRANSF;
    }
    if (!linkProgram((const uint8_t*)&OD_PERSIST_COMM, sizeof(OD_PERSIST_COMM))) {
        return ODR_HW;
    }
    *countWritten = 4u;
    return ODR_OK;
}

static ODR_t writeRestore(OD_stream_t* stream, const void* buf, OD_size_t count, OD_size_t* countWritten)
{
    if ((stream == NULL) || (buf == NULL) || (countWritten == NULL) || (count != 4u)) {
        return ODR_DEV_INCOMPAT;
    }
    if (stream->subIndex == 0u) {
        return ODR_READONLY;
    }
    if (stream->subIndex > 2u) {
        return ODR_SUB_NOT_EXIST;
    }
    if (CO_getUint32(buf) != 0x64616F6Cu) {
        return ODR_DATA_TRANSF;
    }
    linkCaptureDefaults();
    if (!linkErasePage()) {
        return ODR_HW;
    }
    OD_PERSIST_COMM = linkDefaults;
    *countWritten = 4u;
    return ODR_OK;
}

static ODR_t writeNode(OD_stream_t* stream, const void* buf, OD_size_t count, OD_size_t* countWritten)
{
    uint8_t previous;
    uint8_t value;
    ODR_t ret;

    if ((stream == NULL) || (buf == NULL) || (countWritten == NULL) || (count != 1u)) {
        return ODR_DEV_INCOMPAT;
    }
    value = CO_getUint8(buf);
    if (value < 1u) {
        return ODR_VALUE_LOW;
    }
    if (value > 127u) {
        return ODR_VALUE_HIGH;
    }
    previous = OD_PERSIST_COMM.x2000_nodeId;
    ret = OD_writeOriginal(stream, buf, count, countWritten);
    if (ret != ODR_OK) {
        return ret;
    }
    if (!linkProgram((const uint8_t*)&OD_PERSIST_COMM, sizeof(OD_PERSIST_COMM))) {
        OD_PERSIST_COMM.x2000_nodeId = previous;
        return ODR_HW;
    }
    return ODR_OK;
}

static ODR_t writeBitrate(OD_stream_t* stream, const void* buf, OD_size_t count, OD_size_t* countWritten)
{
    uint16_t previous;
    uint16_t value;
    ODR_t ret;

    if ((stream == NULL) || (buf == NULL) || (countWritten == NULL) || (count != 2u)) {
        return ODR_DEV_INCOMPAT;
    }
    value = CO_getUint16(buf);
    if (linkCodeFromKbit(value) == 0u) {
        return ODR_INVALID_VALUE;
    }
    previous = OD_PERSIST_COMM.x2001_canBitrate;
    ret = OD_writeOriginal(stream, buf, count, countWritten);
    if (ret != ODR_OK) {
        return ret;
    }
    if (!linkProgram((const uint8_t*)&OD_PERSIST_COMM, sizeof(OD_PERSIST_COMM))) {
        OD_PERSIST_COMM.x2001_canBitrate = previous;
        return ODR_HW;
    }
    return ODR_OK;
}

void LinkStore_bind(void)
{
    linkExt1010.read = OD_readOriginal;
    linkExt1010.write = writeStore;
    OD_extension_init(OD_ENTRY_H1010_storeParameters, &linkExt1010);

    linkExt1011.read = OD_readOriginal;
    linkExt1011.write = writeRestore;
    OD_extension_init(OD_ENTRY_H1011_restoreDefaultParameters, &linkExt1011);

    linkExt2000.read = OD_readOriginal;
    linkExt2000.write = writeNode;
    OD_extension_init(OD_ENTRY_H2000_nodeId, &linkExt2000);

    linkExt2001.read = OD_readOriginal;
    linkExt2001.write = writeBitrate;
    OD_extension_init(OD_ENTRY_H2001_canBitrate, &linkExt2001);
}

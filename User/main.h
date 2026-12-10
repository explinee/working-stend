#ifndef MAIN_H
#define MAIN_H

#include "stm32f10x.h"
#include <stdint.h>

/* Minimal OD: no LSS slave, no CiA 303 LEDs, no error-history object 0x1003.
   The emergency producer stays on. 0x01 is CO_CONFIG_EM_PRODUCER. */
#define CO_MULTIPLE_OD
#define CO_CONFIG_LSS  0
#define CO_CONFIG_LEDS 0
#define CO_CONFIG_EM   0x01

#define log_printf(...) ((void)0)

#define USE_HAL_CAN_REGISTER_CALLBACKS 0

typedef enum {
    HAL_OK = 0x00U,
    HAL_ERROR = 0x01U,
    HAL_BUSY = 0x02U,
    HAL_TIMEOUT = 0x03U
} HAL_StatusTypeDef;

typedef struct {
    CAN_TypeDef* Instance;
} CAN_HandleTypeDef;

typedef struct {
    TIM_TypeDef* Instance;
} TIM_HandleTypeDef;

typedef struct {
    uint32_t StdId;
    uint32_t ExtId;
    uint32_t IDE;
    uint32_t RTR;
    uint32_t DLC;
    FunctionalState TransmitGlobalTime;
} CAN_TxHeaderTypeDef;

typedef struct {
    uint32_t StdId;
    uint32_t ExtId;
    uint32_t IDE;
    uint32_t RTR;
    uint32_t DLC;
    uint32_t Timestamp;
    uint32_t FilterMatchIndex;
} CAN_RxHeaderTypeDef;

typedef struct {
    uint32_t FilterIdHigh;
    uint32_t FilterIdLow;
    uint32_t FilterMaskIdHigh;
    uint32_t FilterMaskIdLow;
    uint32_t FilterFIFOAssignment;
    uint32_t FilterBank;
    uint32_t FilterMode;
    uint32_t FilterScale;
    uint32_t FilterActivation;
    uint32_t SlaveStartFilterBank;
} CAN_FilterTypeDef;

#define CAN_FILTERMODE_IDMASK  0x00000000U
#define CAN_FILTERSCALE_32BIT  0x00000001U
#define CAN_RX_FIFO0           0x00000000U
#define CAN_RX_FIFO1           0x00000001U
#define CAN_TX_MAILBOX0        0x00000000U
#define CAN_TX_MAILBOX1        0x00000001U
#define CAN_TX_MAILBOX2        0x00000002U

#define CAN_IT_RX_FIFO0_MSG_PENDING 0x00000001U
#define CAN_IT_RX_FIFO1_MSG_PENDING 0x00000002U
#define CAN_IT_TX_MAILBOX_EMPTY     0x00000004U

extern CAN_HandleTypeDef CanOpenHandle;
extern volatile uint32_t g_halTick;

void CAN_open_init(uint16_t kbit);
void CANopen_mark_ready(void);

HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef* hcan);
HAL_StatusTypeDef HAL_CAN_Stop(CAN_HandleTypeDef* hcan);
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef* hcan, const CAN_FilterTypeDef* sFilterConfig);
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef* hcan, uint32_t ActiveITs);
HAL_StatusTypeDef HAL_CAN_DeactivateNotification(CAN_HandleTypeDef* hcan, uint32_t InactiveITs);
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef* hcan, const CAN_TxHeaderTypeDef* pHeader,
                                       const uint8_t aData[], uint32_t* pTxMailbox);
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef* hcan, uint32_t RxFifo, CAN_RxHeaderTypeDef* pHeader,
                                       uint8_t aData[]);
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef* hcan);
uint32_t HAL_CAN_GetRxFifoFillLevel(const CAN_HandleTypeDef* hcan, uint32_t RxFifo);
uint32_t HAL_GetTick(void);
void HAL_NVIC_SystemReset(void);
HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef* htim);
HAL_StatusTypeDef HAL_TIM_Base_Stop_IT(TIM_HandleTypeDef* htim);

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef* hcan);
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef* hcan);
void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef* hcan);
void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef* hcan);
void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef* hcan);

#endif

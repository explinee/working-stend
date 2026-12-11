//***** Project ***************************************************************
// Стенд
// Мутигуллин А.Н.
// ООО "КБ-Электромаш"
// 2024
//***** Includes **************************************************************
#include "stm32f10x.h"
#include "subprogram.h"
#include "main.h"
#include "periphery.h"
#include "outputs.h"
#include "CO_app_STM32.h"
#include "OD.h"
//***** Defines ***************************************************************
static CANopenNodeSTM32 canopenNode;

static void CANopenHwInit(void)
{
    CAN_open_init(canopenNode.baudrate);
}

//***** Main ******************************************************************
int main(void)
{
    LinkStore_load();
    Periph_Init();
    CanOpenHandle.Instance = CAN1;
    canopenNode.desiredNodeID = OD_PERSIST_COMM.x2000_nodeId;
    canopenNode.baudrate = OD_PERSIST_COMM.x2001_canBitrate;
    canopenNode.timerHandle = 0;
    canopenNode.CANHandle = &CanOpenHandle;
    canopenNode.HWInitFunction = CANopenHwInit;
    if (canopen_app_init(&canopenNode) == 0) {
        LinkStore_bind();
        Outputs_bind();
        CANopen_mark_ready();
        while (1) {
            canopen_app_process();
        }
    }
    while (1) {
    }
}

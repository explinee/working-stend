//***** Project ***************************************************************
// Стенд
// Мутигуллин А.Н.
// ООО "КБ-Электромаш"
// 2024
//*****************************************************************************
#ifndef __interrupt_H
#define __interrupt_H
#ifdef __cplusplus
extern "C" {
#endif
void CAN1_RX1_IRQHandler(void);
void CAN1_SCE_IRQHandler(void);
void SPI1_IRQHandler(void);
void SysTick_Handler(void);
#ifdef __cplusplus
}
#endif
#endif

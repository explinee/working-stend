//***** Project ***************************************************************
// Стенд
// Мутигуллин А.Н.
// ООО "КБ-Электромаш"
// 2024
//*****************************************************************************
#ifndef __periphery_H
#define __periphery_H
#ifdef __cplusplus
extern "C" {
#endif
void CAN_init(uint8_t BtR);
void GPIO_init(void);
void SPI_init(void);
#ifdef __cplusplus
}
#endif
#endif

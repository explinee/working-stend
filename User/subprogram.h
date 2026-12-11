//***** Project ***************************************************************
// Стенд
// Мутигуллин А.Н.
// ООО "КБ-Электромаш"
// 2024
//*****************************************************************************
#ifndef __subprogram_H
#define __subprogram_H
#ifdef __cplusplus
extern "C" {
#endif
void Periph_Init(void);
void CanACK(void);
void CRC8U(uint8_t DTcrc);
void WrdaC(uint8_t DatH,uint8_t DatL);
void WrgriO(uint8_t AdR,uint8_t DatA);
void PoteN(uint8_t DriF);
extern uint8_t g_potPosition;
#ifdef __cplusplus
}
#endif
#endif

#include "stm32f10x.h"
#include "CO_ODinterface.h"
#include "OD.h"
#include "subprogram.h"
#include "outputs.h"

typedef struct {
    GPIO_TypeDef* port;
    uint8_t pin;
} OutPin;

typedef struct {
    uint8_t portB;
    uint8_t bit;
} ExpBit;

/* Same pin order as the legacy 0x07E command, one subindex per bit. */
static const OutPin relayPins[OD_CNT_ARR_2100] = {
    {GPIOA, 2},  {GPIOG, 6},  {GPIOB, 8},  {GPIOA, 15}, {GPIOF, 12}, {GPIOF, 13}, {GPIOB, 12}, {GPIOB, 13},
    {GPIOC, 8},  {GPIOC, 9},  {GPIOC, 13}, {GPIOC, 14}, {GPIOC, 15}, {GPIOF, 0},  {GPIOF, 1},  {GPIOB, 7},
    {GPIOB, 9},  {GPIOE, 6},  {GPIOF, 5},  {GPIOF, 4},  {GPIOF, 3},  {GPIOF, 2},  {GPIOB, 5},  {GPIOB, 6},
    {GPIOE, 0},  {GPIOE, 1},  {GPIOE, 3},  {GPIOE, 4},  {GPIOE, 5},  {GPIOE, 10}, {GPIOE, 11}, {GPIOE, 12},
    {GPIOE, 13}, {GPIOE, 14}, {GPIOE, 15}, {GPIOB, 10}, {GPIOA, 3},  {GPIOA, 1},  {GPIOC, 4},  {GPIOC, 5},
    {GPIOB, 0},  {GPIOB, 1},  {GPIOF, 11}, {GPIOF, 14}, {GPIOF, 15}, {GPIOG, 0},  {GPIOG, 1},  {GPIOE, 7},
    {GPIOE, 8},  {GPIOE, 9},  {GPIOB, 11}, {GPIOG, 5},  {GPIOG, 4},  {GPIOC, 12}, {GPIOG, 7},  {GPIOD, 1}
};

/* Same pin order as the legacy 0x07C command. Subindex 0x23 is PF6 (VT89). */
static const OutPin vtPins[OD_CNT_ARR_2120] = {
    {GPIOB, 15}, {GPIOB, 14}, {GPIOD, 8},  {GPIOD, 9},  {GPIOD, 10}, {GPIOD, 11}, {GPIOG, 8},  {GPIOC, 6},
    {GPIOA, 8},  {GPIOD, 0},  {GPIOD, 12}, {GPIOD, 13}, {GPIOD, 14}, {GPIOD, 15}, {GPIOG, 2},  {GPIOG, 3},
    {GPIOC, 7},  {GPIOC, 10}, {GPIOD, 4},  {GPIOD, 5},  {GPIOD, 6},  {GPIOG, 9},  {GPIOC, 11}, {GPIOG, 10},
    {GPIOG, 11}, {GPIOG, 12}, {GPIOG, 13}, {GPIOG, 14}, {GPIOG, 15}, {GPIOB, 3},  {GPIOB, 4},  {GPIOD, 3},
    {GPIOD, 2},  {GPIOF, 7},  {GPIOF, 6},  {GPIOF, 9},  {GPIOF, 10}, {GPIOF, 8}
};

/* MCP23S17: portB=1 is GPA/GPB bit. Order matches legacy 0x07D. */
static const ExpBit expMap[OD_CNT_ARR_2110] = {
    {1, 7}, {1, 6}, {1, 5}, {0, 0}, {0, 1}, {1, 4}, {0, 7}, {0, 5},
    {0, 3}, {0, 2}, {0, 4}, {0, 6}, {1, 0}, {1, 1}, {1, 2}, {1, 3}
};

static OD_extension_t extRelay;
static OD_extension_t extExp;
static OD_extension_t extVt;
static OD_extension_t extDac;
static OD_extension_t extPot;
static uint8_t dacWtmSent;

static void criticalEnter(uint32_t* saved)
{
    *saved = __get_PRIMASK();
    __disable_irq();
}

static void criticalLeave(uint32_t saved)
{
    if (saved == 0u) {
        __enable_irq();
    }
}

static void pinWrite(const OutPin* pin, uint8_t on)
{
    if (on != 0u) {
        pin->port->BSRR = (1u << pin->pin);
    } else {
        pin->port->BRR = (1u << pin->pin);
    }
}

static void expanderApply(void)
{
    uint8_t portA = 0u;
    uint8_t portB = 0u;
    uint8_t i;

    for (i = 0u; i < OD_CNT_ARR_2110; i++) {
        if (OD_RAM.x2110_expanderCommand[i] != 0u) {
            uint8_t mask = (uint8_t)(1u << expMap[i].bit);
            if (expMap[i].portB != 0u) {
                portB |= mask;
            } else {
                portA |= mask;
            }
        }
    }
    WrgriO(0u, 0u);
    WrgriO(1u, 0u);
    WrgriO(18u, portA);
    WrgriO(19u, portB);
}

static void dacWrite(uint8_t channel, uint16_t code)
{
    uint16_t word;

    if (dacWtmSent == 0u) {
        WrdaC(0x90u, 0x00u);
        dacWtmSent = 1u;
    }
    word = (uint16_t)(((uint16_t)channel << 12) | ((code & 0x03FFu) << 2));
    WrdaC((uint8_t)(word >> 8), (uint8_t)word);
}

static ODR_t writeBits(OD_stream_t* stream, const void* buf, OD_size_t count, OD_size_t* countWritten,
                       const OutPin* pins, uint8_t n, uint8_t* echo)
{
    uint8_t value;
    uint32_t saved;
    ODR_t ret;

    if ((stream == NULL) || (buf == NULL) || (countWritten == NULL) || (count != 1u)) {
        return ODR_DEV_INCOMPAT;
    }
    if (stream->subIndex == 0u) {
        return ODR_READONLY;
    }
    if (stream->subIndex > n) {
        return ODR_SUB_NOT_EXIST;
    }
    value = CO_getUint8(buf);
    if (value > 1u) {
        return ODR_VALUE_HIGH;
    }
    ret = OD_writeOriginal(stream, buf, count, countWritten);
    if (ret != ODR_OK) {
        return ret;
    }
    criticalEnter(&saved);
    pinWrite(&pins[stream->subIndex - 1u], value);
    criticalLeave(saved);
    echo[stream->subIndex - 1u] = value;
    return ODR_OK;
}

static ODR_t writeRelay(OD_stream_t* stream, const void* buf, OD_size_t count, OD_size_t* countWritten)
{
    return writeBits(stream, buf, count, countWritten, relayPins, OD_CNT_ARR_2100, OD_RAM.x2101_relayGroupCommandEcho);
}

static ODR_t writeVt(OD_stream_t* stream, const void* buf, OD_size_t count, OD_size_t* countWritten)
{
    return writeBits(stream, buf, count, countWritten, vtPins, OD_CNT_ARR_2120, OD_RAM.x2121_transistorCommandEcho);
}

static ODR_t writeExpander(OD_stream_t* stream, const void* buf, OD_size_t count, OD_size_t* countWritten)
{
    uint8_t value;
    uint32_t saved;
    ODR_t ret;

    if ((stream == NULL) || (buf == NULL) || (countWritten == NULL) || (count != 1u)) {
        return ODR_DEV_INCOMPAT;
    }
    if (stream->subIndex == 0u) {
        return ODR_READONLY;
    }
    if (stream->subIndex > OD_CNT_ARR_2110) {
        return ODR_SUB_NOT_EXIST;
    }
    value = CO_getUint8(buf);
    if (value > 1u) {
        return ODR_VALUE_HIGH;
    }
    ret = OD_writeOriginal(stream, buf, count, countWritten);
    if (ret != ODR_OK) {
        return ret;
    }
    criticalEnter(&saved);
    expanderApply();
    criticalLeave(saved);
    OD_RAM.x2111_expanderCommandEcho[stream->subIndex - 1u] = value;
    return ODR_OK;
}

static ODR_t writeDac(OD_stream_t* stream, const void* buf, OD_size_t count, OD_size_t* countWritten)
{
    uint16_t value;
    uint32_t saved;
    ODR_t ret;

    if ((stream == NULL) || (buf == NULL) || (countWritten == NULL) || (count != 2u)) {
        return ODR_DEV_INCOMPAT;
    }
    if (stream->subIndex == 0u) {
        return ODR_READONLY;
    }
    if (stream->subIndex > OD_CNT_ARR_2130) {
        return ODR_SUB_NOT_EXIST;
    }
    value = CO_getUint16(buf);
    if (value > 1023u) {
        return ODR_VALUE_HIGH;
    }
    ret = OD_writeOriginal(stream, buf, count, countWritten);
    if (ret != ODR_OK) {
        return ret;
    }
    criticalEnter(&saved);
    dacWrite((uint8_t)(stream->subIndex - 1u), value);
    criticalLeave(saved);
    OD_RAM.x2131_DAC_CommandEcho[stream->subIndex - 1u] = value;
    return ODR_OK;
}

static ODR_t writePot(OD_stream_t* stream, const void* buf, OD_size_t count, OD_size_t* countWritten)
{
    uint8_t value;
    uint32_t saved;
    ODR_t ret;

    if ((stream == NULL) || (buf == NULL) || (countWritten == NULL) || (count != 1u)) {
        return ODR_DEV_INCOMPAT;
    }
    value = CO_getUint8(buf);
    if (value > 63u) {
        return ODR_VALUE_HIGH;
    }
    ret = OD_writeOriginal(stream, buf, count, countWritten);
    if (ret != ODR_OK) {
        return ret;
    }
    criticalEnter(&saved);
    if (value > g_potPosition) {
        PoteN((uint8_t)(value - g_potPosition));
    } else if (value < g_potPosition) {
        PoteN((uint8_t)(0x80u | (g_potPosition - value)));
    }
    criticalLeave(saved);
    OD_RAM.x2141_pot_CommandEcho = value;
    return ODR_OK;
}

void Outputs_bind(void)
{
    extRelay.read = OD_readOriginal;
    extRelay.write = writeRelay;
    OD_extension_init(OD_ENTRY_H2100_relayGroupCommand, &extRelay);

    extExp.read = OD_readOriginal;
    extExp.write = writeExpander;
    OD_extension_init(OD_ENTRY_H2110_expanderCommand, &extExp);

    extVt.read = OD_readOriginal;
    extVt.write = writeVt;
    OD_extension_init(OD_ENTRY_H2120_transistorCommand, &extVt);

    extDac.read = OD_readOriginal;
    extDac.write = writeDac;
    OD_extension_init(OD_ENTRY_H2130_DAC_SetCode, &extDac);

    extPot.read = OD_readOriginal;
    extPot.write = writePot;
    OD_extension_init(OD_ENTRY_H2140_pot_SetPosition, &extPot);
}

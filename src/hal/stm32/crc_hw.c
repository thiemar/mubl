/*
 * CRC-32 in the CRC unit (F3, F4, G4 and H7 by default; F0 can too, with MUBL_HW_CRC32), the same
 * function as the software crc32_update: reflected polynomial 0xEDB88320, no inversion, continuing
 * from `crc`.
 *
 * The unit computes MSB first with polynomial 0x04C11DB7 (its reset value; F04x has no other).
 * A reflected CRC is the same computation on bit-reversed data with a bit-reversed register, so:
 * INIT = reverse(crc), input bits reversed within each byte (REV_IN = 01), output reversed
 * (REV_OUT).  Bytes are fed one at a time until the pointer is word aligned, then as words; a
 * little-endian word is byte-swapped first so its lowest-addressed byte is processed first, as in
 * the byte stream.  Writes stall the bus until the unit is ready, so no waiting is needed.
 *
 * F4's unit (STM32_CRC_V1) takes only whole words, always starts from 0xFFFFFFFF and reverses
 * nothing.  RBIT does the reversing; the starting value goes in with the first word, which the unit
 * XORs into its register anyway; the few bytes outside aligned words are done in software.
 */
#include "hal/hal.h"
#include "crc.h"

#if MUBL_HW_CRC32

#ifdef MUBL_CRC_MODEL
/* tests/crc_hw_test.c: a software model of the peripheral in place of its registers. */
#include "hal/host/crc_model.h"
#ifndef STM32_CORTEX_M0
#define STM32_CORTEX_M0 0
#endif
#define CRC_CR_REV_IN_BYTE (1U << 5)                 /* as in stm32.h */
#define CRC_CR_REV_OUT (1U << 7)
#define CRC_START(init, cr) model_start((init), (cr))
#define CRC_PUT8(b) model_put8(b)
#define CRC_PUT32(w) model_put32(w)
#define CRC_GET() model_get()
#else
#include "stm32.h"
#if STM32_CRC_V1
#define CRC_START(init, cr) (REG32(STM32_CRC + CRC_CR) = CRC_CR_RESET)
#else
#define CRC_START(init, cr) (REG32(STM32_CRC + CRC_INIT) = (init), REG32(STM32_CRC + CRC_CR) = (cr) | CRC_CR_RESET)
#endif
#define CRC_PUT8(b) (*(volatile uint8_t*)(uintptr_t)(STM32_CRC + CRC_DR) = (b))
#define CRC_PUT32(w) (REG32(STM32_CRC + CRC_DR) = (w))
#define CRC_GET() REG32(STM32_CRC + CRC_DR)
#endif

static inline uint32_t reverse(uint32_t x)
{
#if STM32_CORTEX_M0
    /* No RBIT instruction: started from x, the unit reads as x reversed. */
    CRC_START(x, CRC_CR_REV_IN_BYTE | CRC_CR_REV_OUT);
    return CRC_GET();
#elif defined __arm__
    __asm("rbit %0, %0" : "+r"(x));
    return x;
#else
    x = ((x >> 1) & 0x55555555U) | ((x & 0x55555555U) << 1);
    x = ((x >> 2) & 0x33333333U) | ((x & 0x33333333U) << 2);
    x = ((x >> 4) & 0x0F0F0F0FU) | ((x & 0x0F0F0F0FU) << 4);
    return __builtin_bswap32(x);
#endif
}

#if STM32_CRC_V1
static uint32_t in_software(uint32_t crc, const uint8_t* p, uint32_t n)
{
    while (n--) {
        crc ^= *p++;
        for (uint32_t i = 8U; i != 0U; i--) crc = (crc >> 1) ^ (0xEDB88320U & (0U - (crc & 1U)));
    }
    return crc;
}

uint32_t crc32_update(uint32_t crc, const uint8_t* p, uint32_t n)
{
    uint32_t head = (0U - (uint32_t)(uintptr_t)p) & 3U;
    if (head > n) head = n;
    crc = in_software(crc, p, head);
    p += head;
    n -= head;
    if (n >= 4U) {
        CRC_START(0xFFFFFFFFU, 0U);
        for (uint32_t first = ~crc; n >= 4U; n -= 4U, p += 4, first = 0) {
            CRC_PUT32(reverse(*(const uint32_t*)(const void*)p ^ first));
        }
        crc = reverse(CRC_GET());
    }
    return in_software(crc, p, n);
}
#else
uint32_t crc32_update(uint32_t crc, const uint8_t* p, uint32_t n)
{
    CRC_START(reverse(crc), CRC_CR_REV_IN_BYTE | CRC_CR_REV_OUT);
    for (; n != 0U && ((uintptr_t)p & 3U) != 0U; n--) CRC_PUT8(*p++);
    for (; n >= 4U; n -= 4U, p += 4) CRC_PUT32(__builtin_bswap32(*(const uint32_t*)(const void*)p));
    for (; n != 0U; n--) CRC_PUT8(*p++);
    return CRC_GET();
}
#endif

#endif

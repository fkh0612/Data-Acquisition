#include "crc16.h"

static uint16_t s_table[256];

void crc16_init(void)
{
    uint16_t i;
    uint8_t  b;

    for (i = 0; i < 256; i++)
    {
        uint16_t c = (uint16_t)(i << 8);
        for (b = 0; b < 8; b++)
        {
            c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
        }
        s_table[i] = c;
    }
}

uint16_t crc16_ccitt(const void *data, uint32_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    uint16_t crc = 0xFFFF;

    while (len-- > 0)
    {
        crc = (uint16_t)((crc << 8) ^ s_table[((crc >> 8) ^ *p++) & 0xFF]);
    }
    return crc;
}

#ifndef DAQ_CRC16_H
#define DAQ_CRC16_H

#include <stdint.h>

/* CRC16-CCITT-FALSE: poly 0x1021, init 0xFFFF, 不反射, xorout 0.
 * 与 Python 的 binascii.crc_hqx(data, 0xFFFF) 等价。 */
void     crc16_init(void);
uint16_t crc16_ccitt(const void *data, uint32_t len);

#endif /* DAQ_CRC16_H */

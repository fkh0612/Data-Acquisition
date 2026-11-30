#ifndef DAQ_TRANSPORT_H
#define DAQ_TRANSPORT_H

#include <stdint.h>

void DaqTransport_Init(void);

/* 返回 0: 已启动发送，完成时回调 DaqUsbTxDoneFromISR()
 * 返回 -1: 当前不可发送（总线忙/未配置） */
int DaqTransport_Send(const uint8_t *buf, uint16_t len);

#endif /* DAQ_TRANSPORT_H */

#ifndef DAQ_APP_H
#define DAQ_APP_H

#include <stdint.h>

/* 在 MX_FREERTOS_Init() 末尾调用一次（队列创建之后、调度器启动之前） */
void DaqStart(void);

/* 由 freertos.c 中 CubeMX 生成的三个任务入口调用 */
void DaqTaskUsb(void const *argument);
void DaqTaskAcq(void const *argument);
void DaqTaskCmd(void const *argument);

/* 由传输层（UART DMA / USB CDC）在中断里调用 */
void DaqUsbRxFromISR(uint8_t *buf, uint32_t len);

/* 调试器观察用 */
extern volatile uint32_t g_daq_seq;
extern volatile uint32_t g_daq_fs_hz;
extern volatile uint32_t g_daq_overrun_total;
extern volatile uint32_t g_daq_acq_cycles_last;
extern volatile uint32_t g_daq_acq_cycles_max;

#endif /* DAQ_APP_H */

#ifndef DAQ_CONFIG_H
#define DAQ_CONFIG_H

/* ============================================================
 * 传输层选择
 *   默认：USART1（PA9=TX, PA10=RX, 921600），需要 USB-TTL
 *   可选：USB CDC 虚拟串口（需先在 CubeMX 里启用 USB_DEVICE -> CDC）
 * ============================================================ */
/* #define DAQ_TRANSPORT_UART */
#define DAQ_TRANSPORT_USB_CDC

#define DAQ_UART_BAUD        921600U
#define DAQ_TX_TIMEOUT_MS    20U
#define DAQ_UART_TX_DMA_CH   DMA1_Channel4
#define DAQ_UART_TX_IRQn     DMA1_Channel4_IRQn
#define DAQ_UART_IRQn        USART1_IRQn

#endif /* DAQ_CONFIG_H */

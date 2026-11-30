/* 传输层：把一帧数据发出去，并保证"返回 0 时缓冲区可复用"。
 *
 * 默认：USART1 + DMA1_Channel4（PA9=TX, PA10=RX, 921600），寄存器级实现。
 * 可选：USB CDC 虚拟串口（需先在 CubeMX 里启用 USB_DEVICE -> CDC）。
 *
 * 两种实现的契约一致：
 *   DaqTransport_Send() 返回 0  -> 调用者的 buf 已经完成使命，可以复用
 *   DaqTransport_Send() 返回 -1 -> 超时/不可用，调用者应丢弃这一帧
 */

#include "daq_transport.h"
#include "daq_config.h"
#include "daq_app.h"
#include "main.h"

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#if defined(DAQ_TRANSPORT_USB_CDC)

#include "usb_device.h"
#include "usbd_cdc_if.h"
#include "usbd_cdc.h"
#include "usbd_def.h"

/* usb_device.h 在这个模板里没有声明，usbd_cdc_if.c 也是本地 extern 的 */
extern USBD_HandleTypeDef hUsbDeviceFS;

/* 这版 ST USB 库的 CDC 接口没有 TransmitCplt 回调，而且 CDC_Transmit_FS
 * 不拷贝数据（只保存指针）。所以必须在发送后轮询 TxState，归零才返回。 */
int DaqTransport_Send(const uint8_t *buf, uint16_t len)
{
    USBD_CDC_HandleTypeDef *hcdc;
    TickType_t t0;

    if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED)
    {
        return -1;
    }

    hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if (hcdc == NULL)
    {
        return -1;
    }

    /* 等上一次传输结束，把本帧交给 USB 栈 */
    t0 = xTaskGetTickCount();
    while (CDC_Transmit_FS((uint8_t *)buf, len) != USBD_OK)
    {
        if ((xTaskGetTickCount() - t0) > pdMS_TO_TICKS(DAQ_TX_TIMEOUT_MS))
        {
            return -1;
        }
        vTaskDelay(1);
    }

    /* 等本帧真正发完，buf 才能被调用者复用 */
    t0 = xTaskGetTickCount();
    while (hcdc->TxState != 0U)
    {
        if ((xTaskGetTickCount() - t0) > pdMS_TO_TICKS(DAQ_TX_TIMEOUT_MS))
        {
            return -1;
        }
        vTaskDelay(1);
    }

    return 0;
}

void DaqTransport_Init(void)
{
    /* CDC 的初始化由 CubeMX 生成的 MX_USB_DEVICE_Init() 完成 */
}

#else  /* DAQ_TRANSPORT_UART：寄存器级 USART1 + DMA1_Channel4 */

/* 72 MHz / (16 * 921600) = 4.8828 -> BRR = 0x4E */
#define DAQ_USART1_BRR   0x4EU

static SemaphoreHandle_t s_tx_done;

void DaqTransport_Init(void)
{
    s_tx_done = xSemaphoreCreateBinary();
    configASSERT(s_tx_done != NULL);

    /* 时钟：GPIOA(APB2)、USART1(APB2)、DMA1(AHB) */
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_USART1EN;
    RCC->AHBENR  |= RCC_AHBENR_DMA1EN;

    /* PA9: 复用推挽输出 50MHz (CNF=10, MODE=11 -> 0xB) */
    GPIOA->CRH &= ~(0xFU << 4);
    GPIOA->CRH |=  (0xBU << 4);

    /* PA10: 上拉输入 (CNF=10, MODE=00 -> 0x8)，ODR=1 选上拉 */
    GPIOA->CRH &= ~(0xFU << 8);
    GPIOA->CRH |=  (0x8U << 8);
    GPIOA->ODR |=  (1U << 10);

    /* 8N1, 使能收发和 RXNE 中断 */
    USART1->BRR = DAQ_USART1_BRR;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;

    /* DMA1_Channel4: USART1_TX, 内存->外设, 字节, 内存递增, 最高优先级 */
    DMA1_Channel4->CCR   = 0U;
    DMA1_Channel4->CPAR  = (uint32_t)&USART1->DR;
    DMA1_Channel4->CMAR  = 0U;
    DMA1_Channel4->CNDTR = 0U;
    DMA1_Channel4->CCR   = DMA_CCR_DIR | DMA_CCR_MINC |
                           DMA_CCR_PL_0 | DMA_CCR_PL_1 | DMA_CCR_TCIE;

    NVIC_SetPriority(DAQ_UART_TX_IRQn, 5);
    NVIC_EnableIRQ(DAQ_UART_TX_IRQn);
    NVIC_SetPriority(DAQ_UART_IRQn, 5);
    NVIC_EnableIRQ(DAQ_UART_IRQn);
}

int DaqTransport_Send(const uint8_t *buf, uint16_t len)
{
    if ((DMA1_Channel4->CCR & DMA_CCR_EN) != 0U)
    {
        return -1;                      /* 上一帧还在发 */
    }

    /* 清掉可能残留的完成信号 */
    while (xSemaphoreTake(s_tx_done, 0U) == pdTRUE)
    {
    }

    DMA1_Channel4->CCR  &= ~DMA_CCR_EN;
    DMA1_Channel4->CMAR  = (uint32_t)buf;
    DMA1_Channel4->CNDTR = len;
    DMA1_Channel4->CCR  |= DMA_CCR_EN;
    USART1->CR3 |= USART_CR3_DMAT;

    /* DMA 读的是调用者的 buf，必须等传完才能返回 */
    return (xSemaphoreTake(s_tx_done,
                           pdMS_TO_TICKS(DAQ_TX_TIMEOUT_MS)) == pdTRUE) ? 0 : -1;
}

void USART1_IRQHandler(void)
{
    uint32_t sr = USART1->SR;

    if ((sr & (USART_SR_RXNE | USART_SR_ORE)) != 0U)
    {
        uint8_t b = (uint8_t)USART1->DR;   /* 读 DR 同时清 RXNE/ORE */
        if ((sr & USART_SR_RXNE) != 0U)
        {
            DaqUsbRxFromISR(&b, 1);
        }
    }
}

void DMA1_Channel4_IRQHandler(void)
{
    if ((DMA1->ISR & DMA_ISR_TCIF4) != 0U)
    {
        BaseType_t woken = pdFALSE;

        DMA1->IFCR = DMA_IFCR_CTCIF4;
        DMA1_Channel4->CCR &= ~DMA_CCR_EN;
        USART1->CR3 &= ~USART_CR3_DMAT;

        (void)xSemaphoreGiveFromISR(s_tx_done, &woken);
        portYIELD_FROM_ISR(woken);
    }
    if ((DMA1->ISR & (DMA_ISR_TEIF4 | DMA_ISR_HTIF4)) != 0U)
    {
        DMA1->IFCR = DMA_IFCR_CTEIF4 | DMA_IFCR_CHTIF4;
    }
}

#endif /* DAQ_TRANSPORT_* */

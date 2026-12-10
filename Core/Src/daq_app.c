/* 采集应用层：任务逻辑、协议封装、DMA 中断入口。
 *
 * 队列/任务由 CubeMX 在 freertos.c 里创建，这里只使用它们的句柄：
 *   s_q_block  (uint8_t, 2)   DMA 半块索引 0/1
 *   s_q_free   (uint8_t, 2)   空闲发送槽号
 *   s_q_filled (uint8_t, 2)   已填充发送槽号
 *   s_q_cmd    (uint8_t,128)  PC 下行命令字节
 *
 * 传输层的契约：
 *   DaqTransport_Send() 返回 0 时，传入的缓冲区已经"可以复用"
 *   （UART: DMA 发完；CDC: TxState 归零）。
 *   所以 usb 任务拿到 0 之后直接归还槽即可，不需要额外等信号量。
 */

#include "daq_app.h"
#include "daq_config.h"
#include "daq_transport.h"
#include "protocol.h"
#include "crc16.h"

#include "main.h"
#include "adc.h"
#include "tim.h"
#include "cmsis_os.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include <string.h>

extern osMessageQId s_q_blockHandle;
extern osMessageQId s_q_freeHandle;
extern osMessageQId s_q_filledHandle;
extern osMessageQId s_q_cmdHandle;

const uint32_t g_frame_rates[FRAME_RATE_COUNT] = {
    1000U, 2000U, 5000U, 10000U, 20000U, 50000U, 100000U
};

volatile uint32_t g_daq_seq;
volatile uint32_t g_daq_fs_hz = DEFAULT_FS;
volatile uint32_t g_daq_overrun_total;
volatile uint32_t g_daq_acq_cycles_last;
volatile uint32_t g_daq_acq_cycles_max;

/* DMA 乒乓：两个 256 点块 */
static uint16_t s_adc_dma[BLOCK_SAMPLES * 2];

/* 发送槽：每槽 16B 帧头 + 512B 数据 */
static uint8_t s_tx[TX_SLOTS][HEADER_SIZE + BLOCK_SAMPLES * 2];

static volatile uint32_t s_overrun_pending;
static volatile uint8_t  s_paused;
static volatile uint8_t  s_ack_bit;

static void daq_dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

/* TIM3: PSC=71 -> 1 MHz 计数; fs = 1 MHz / (ARR+1) */
static void daq_apply_rate(uint32_t fs)
{
    uint32_t arr;

    if (fs < 1000U)   fs = 1000U;
    if (fs > 500000U) fs = 500000U;

    arr = 1000000U / fs;
    if (arr == 0U) arr = 1U;
    arr -= 1U;

    taskENTER_CRITICAL();
    (void)HAL_TIM_Base_Stop(&htim3);
    __HAL_TIM_SET_PRESCALER(&htim3, 71);
    __HAL_TIM_SET_AUTORELOAD(&htim3, arr);
    __HAL_TIM_SET_COUNTER(&htim3, 0);
    htim3.Instance->EGR = TIM_EGR_UG;          /* 立即装载 PSC */
    __HAL_TIM_CLEAR_FLAG(&htim3, TIM_FLAG_UPDATE);
    g_daq_fs_hz = 1000000 / (arr + 1);
    (void)HAL_TIM_Base_Start(&htim3);
    taskEXIT_CRITICAL();
}

static void daq_build_frame(uint8_t slot, const uint16_t *src)
{
    header_t h;
    uint8_t *dst = s_tx[slot];
    uint32_t ov  = s_overrun_pending;

    if (ov != 0)
    {
        s_overrun_pending -= ov;
        g_daq_overrun_total += ov;
    }

    memcpy(dst + HEADER_SIZE, src, BLOCK_SAMPLES * sizeof(uint16_t));

    h.magic   = FRAME_HEAD;
    h.version = FRAME_VERSION;
    h.flags   = 0;
    if (ov != 0)  h.flags |= FRAME_FLAG_OVERRUN;
    if (s_paused)  h.flags |= FRAME_FLAG_PAUSED;
    if (s_ack_bit) h.flags |= FRAME_FLAG_ACK;
    h.seq     = g_daq_seq++;
    h.fs_hz   = g_daq_fs_hz;
    h.count   = BLOCK_SAMPLES;
    h.crc16   = crc16_ccitt(dst + HEADER_SIZE, BLOCK_SAMPLES * 2);

    memcpy(dst, &h, HEADER_SIZE);
}

static void daq_handle_cmd(uint8_t cmd, uint8_t param)
{
    switch (cmd)
    {
    case CMD_PING:
        s_ack_bit ^= 1;
        break;
    case CMD_SET_RATE:
        if (param < FRAME_RATE_COUNT)
        {
            daq_apply_rate(g_frame_rates[param]);
        }
        break;
    case CMD_PAUSE:
        s_paused = 1;
        break;
    case CMD_RESUME:
        s_paused = 0;
        break;
    case CMD_RESET_SEQ:
        g_daq_seq = 0;
        break;
    default:
        break;
    }
}

/* ---------------- 任务 ---------------- */

void DaqTaskAcq(void const *argument)
{
    uint8_t  half;
    uint8_t  slot;
    uint32_t t0, dt;
    (void)argument;

    for (;;)
    {
        /* 等 DMA 交来一个半块（0=前半，1=后半） */
        if (xQueueReceive(s_q_blockHandle, &half, portMAX_DELAY) != pdTRUE)
        {
            continue;
        }

        if (s_paused)
        {
            continue;   /* 暂停时丢弃，不占发送槽 */
        }

        /* 没空闲槽说明下游堵了，这个半块只能丢 */
        if (xQueueReceive(s_q_freeHandle, &slot, 0) != pdTRUE)
        {
            s_overrun_pending++;
            continue;
        }

        t0 = DWT->CYCCNT;
        daq_build_frame(slot, &s_adc_dma[half * BLOCK_SAMPLES]);
        dt = DWT->CYCCNT - t0;

        g_daq_acq_cycles_last = dt;
        if (dt > g_daq_acq_cycles_max)
        {
            g_daq_acq_cycles_max = dt;
        }

        /* 填充槽队列满了说明下游堵了，失败也要归还槽 */
        if (xQueueSend(s_q_filledHandle, &slot, 0) != pdTRUE)
        {
            s_overrun_pending++;
            (void)xQueueSend(s_q_freeHandle, &slot, 0);
        }
    }   
}

void DaqTaskUsb(void const *argument)
{
    uint8_t slot;
    const uint16_t len = (uint16_t)(HEADER_SIZE + BLOCK_SAMPLES * 2);
    (void)argument;

    for (;;)
    {
        if (xQueueReceive(s_q_filledHandle, &slot, portMAX_DELAY) != pdTRUE)
        {
            continue;
        }

        /* 传输层内部会等到缓冲区可复用才返回：
         *   UART: DMA 传完
         *   CDC : TxState 归零
         * 所以拿到 0 之后，槽就可以安全归还。 */
        if (DaqTransport_Send(s_tx[slot], len) != 0)
        {
            s_overrun_pending++;
            vTaskDelay(pdMS_TO_TICKS(5));
        }

        (void)xQueueSend(s_q_freeHandle, &slot, 0);
    }
}

void DaqTaskCmd(void const *argument)
{
    static uint8_t  rb[64];
    static uint32_t rn;
    uint8_t  b;
    uint32_t i;
    (void)argument;

    for (;;)
    {
        if (xQueueReceive(s_q_cmdHandle, &b, pdMS_TO_TICKS(20)) == pdTRUE)
        {
            if (rn >= sizeof(rb))
            {
                rn = 0;                     /* 异常堆积，丢弃重来 */
            }
            rb[rn++] = b;
        }

        i = 0;
        while ((i + CMD_LEN) <= rn)
        {
            if ((rb[i] == CMD_HEAD0) && (rb[i + 1] == CMD_HEAD1))
            {
                uint16_t crc = (uint16_t)rb[i + 4] |
                               (uint16_t)((uint16_t)rb[i + 5] << 8);
                if (crc16_ccitt(&rb[i], 4) == crc)
                {
                    daq_handle_cmd(rb[i + 2], rb[i + 3]);
                    i += CMD_LEN;
                    continue;
                }
            }
            i++;                            /* 只前移 1 字节，可能是假 head */
        }

        if (i != 0)
        {
            memmove(rb, &rb[i], rn - i);
            rn -= i;
        }
    }
}

/* ---------------- 中断回调 ---------------- */

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
    BaseType_t woken = pdFALSE;
    uint8_t half = 0;

    if (hadc->Instance != ADC1)
    {
        return;
    }

    if (xQueueSendFromISR(s_q_blockHandle, &half, &woken) != pdTRUE)
    {
        s_overrun_pending++;
    }
    portYIELD_FROM_ISR(woken);
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    BaseType_t woken = pdFALSE;
    uint8_t half = 1;

    if (hadc->Instance != ADC1)
    {
        return;
    }

    if (xQueueSendFromISR(s_q_blockHandle, &half, &woken) != pdTRUE)
    {
        s_overrun_pending++;
    }
    portYIELD_FROM_ISR(woken);
}

void DaqUsbRxFromISR(uint8_t *buf, uint32_t len)
{
    uint32_t i;

    for (i = 0; i < len; i++)
    {
        if (xQueueSendFromISR(s_q_cmdHandle, &buf[i], NULL) != pdTRUE)
        {
            break;                      /* 命令缓冲满，丢弃多余 */
        }
    }
}

/* ---- 初始化 ---- */

void DaqStart(void)
{
    uint8_t i;

    crc16_init();
    daq_dwt_init();

    for (i = 0; i < TX_SLOTS; i++)
    {
        (void)xQueueSend(s_q_freeHandle, &i, 0U);
    }

    DaqTransport_Init();

    daq_apply_rate(DEFAULT_FS);

    (void)HAL_ADCEx_Calibration_Start(&hadc1);   /* F1 必须先校准 */
    (void)HAL_ADC_Start_DMA(&hadc1, (uint32_t *)s_adc_dma,
                            (uint32_t)(BLOCK_SAMPLES * 2));
}

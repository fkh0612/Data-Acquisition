#ifndef DAQ_PROTOCOL_H
#define DAQ_PROTOCOL_H

#include <stdint.h>

/* ---------- 设备 -> PC 数据帧（16 字节小端帧头） ---------- */
#define FRAME_HEAD              0xA55A   /* 线上字节: 5A A5 */
#define FRAME_VERSION            0x02
#define HEADER_SIZE        16
#define BLOCK_SAMPLES      256      /* 每个 DMA 半缓冲的采样点数 */
#define DEFAULT_FS         10000    /* 默认 10 kS/s */
#define TX_SLOTS           2        /* 发送缓冲槽数 */
#define USB_TIMEOUT_MS     20       /* 单帧发送超时 */

/* flags 位定义 */
#define FRAME_FLAG_OVERRUN       0x01
#define FRAME_FLAG_PAUSED        0x02
#define FRAME_FLAG_U8            0x04     /* 8-bit 压缩：payload 每字节 = 12bit 码值 >> 4 */
#define FRAME_FLAG_ACK           0x08     /* PING 回显 */

#if defined(__CC_ARM)
  #define FRAME_PACKED_BEGIN __packed
  #define FRAME_PACKED_END
#else
  #define FRAME_PACKED_BEGIN
  #define FRAME_PACKED_END __attribute__((packed))
#endif

typedef FRAME_PACKED_BEGIN struct 
{
    uint16_t magic;
    uint8_t  version;
    uint8_t  flags;
    uint32_t seq;
    uint32_t fs_hz;
    uint16_t count;
    uint16_t crc16;      /* 对 payload 计算 CRC16-CCITT-FALSE */
} FRAME_PACKED_END header_t;

typedef char header_size_check[(sizeof(header_t) == HEADER_SIZE) ? 1 : -1];

/* ---------- PC -> 设备 命令帧（6 字节） ---------- */
#define CMD_HEAD0         0xA5
#define CMD_HEAD1         0x5C
#define CMD_LEN            6

enum
{
    CMD_PING       = 0x01,
    CMD_SET_RATE   = 0x02,
    CMD_PAUSE      = 0x03,
    CMD_RESUME     = 0x04,
    CMD_RESET_SEQ  = 0x05,
    CMD_SET_FORMAT = 0x06    /* param: 0=12bit(2B/点), 1=8bit(1B/点) */
};

#define FRAME_RATE_COUNT   7
extern const uint32_t g_frame_rates[FRAME_RATE_COUNT];

#endif /* PROTOCOL_H */

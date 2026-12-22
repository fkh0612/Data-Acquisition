# wave\_detector 项目详解（简历与面试素材）

> 仓库：<https://github.com/fkh0612/Data-Acquisition>
> 最新提交：`f3f12e7 feat: 实现上位机两点校准与 12-bit/U8 发送模式切换`
> 状态：性能与两点校准精度均已实测；校准点误差 <0.03%，2.16 V 外推点 -0.55%。

***

## 1. 项目一句话

基于 **STM32F103C8T6 + FreeRTOS** 的实时数据采集与波形/频谱显示系统：TIM3 硬件触发 ADC1，DMA 乒乓双缓冲采集，USB CDC 虚拟串口上传，PC 端（PySide6 + pyqtgraph）实时显示波形、FFT 频谱、链路统计，并支持上位机两点校准与 12-bit/U8 传输模式切换。

**简历项目名建议**：
`STM32F103 + FreeRTOS 高速数据采集与 USB CDC 传输系统`

**关键词**：STM32F103、FreeRTOS、TIM 触发、ADC、DMA 双缓冲、USB CDC、CRC16、二进制协议、U8 压缩、PySide6、pyqtgraph、FFT、两点校准。

***

## 2. 硬件平台

| 项目   | 内容                                                                        |
| ---- | ------------------------------------------------------------------------- |
| MCU  | STM32F103C8T6（Cortex-M3，72 MHz，64 KB Flash，20 KB RAM）                     |
| 开发板  | BluePill 最小系统板                                                            |
| 调试   | ST-Link V2，SWD（PA13/PA14）                                                 |
| 通信   | 板载 USB（PA11=DM，PA12=DP），USB Full Speed CDC                                |
| 模拟输入 | PA0（ADC1\_IN0），0\~3.3 V，建议 1.65 V 偏置                                      |
| 备用串口 | USART1（PA9=TX，PA10=RX），921600，代码保留但当前未启用                                  |
| 时钟   | HSE 8 MHz → PLL ×9 = 72 MHz；USB = PLL/1.5 = 48 MHz；ADC = PCLK2/6 = 12 MHz |

### 输入建议

### 新板 USB 排查

***

## 3. 系统架构

### 数据流（设备 → PC）

```
TIM3 TRGO(默认 10 kHz) → ADC1(PA0) → DMA1_Channel1(512 点循环)
                                        │ 半满(256)/全满(512)
                                        ▼
                          HAL_ADC_ConvHalfCplt/CpltCallback
                                        │ q_block 传半块索引 0/1
                                        ▼
        acq 任务(优先级 4)：取空闲槽 → 按模式封帧（12-bit/U8）→ CRC16
                                        │ q_filled 传槽号
                                        ▼
        usb 任务(优先级 5)：DaqTransport_Send → 等发送完成 → 归还槽
                                        ▼
                          USB CDC (FS) → PC 虚拟串口
```

### 命令流（PC → 设备）

```
PC 6 字节命令帧 → CDC_Receive_FS → DaqUsbRxFromISR → q_cmd(128B)
   → cmd 任务(优先级 3) → 解析/校验 CRC16 → 执行（切采样率/暂停/格式/PING）
```

### 任务与队列

| 任务  | 入口                            |            优先级（FreeRTOS） | 栈（word） | 职责                    | 阻塞点                 |
| --- | ----------------------------- | -----------------------: | ------: | --------------------- | ------------------- |
| usb | `daq_task_usb` → `DaqTaskUsb` |        5（osPriorityHigh） |     384 | 取已填充槽，发送并等待完成，归还槽     | `s_q_filled`        |
| acq | `daq_task_acq` → `DaqTaskAcq` | 4（osPriorityAboveNormal） |     256 | 取 DMA 半块，封帧/CRC，投递发送槽 | `s_q_block`         |
| cmd | `daq_task_cmd` → `DaqTaskCmd` |      3（osPriorityNormal） |     320 | 解析下行命令并执行             | `s_q_cmd`（20 ms 超时） |

| 队列/对象        |  长度 |               item | 生产者         | 消费者 |
| ------------ | --: | -----------------: | ----------- | --- |
| `s_q_block`  |   2 | uint8\_t（半块索引 0/1） | DMA 半满/全满中断 | acq |
| `s_q_free`   |   2 |     uint8\_t（发送槽号） | 初始化 + usb   | acq |
| `s_q_filled` |   2 |     uint8\_t（发送槽号） | acq         | usb |
| `s_q_cmd`    | 128 |     uint8\_t（命令字节） | USB 接收中断    | cmd |

### FreeRTOS 配置

| 参数                                             | 值                                                         |
| ---------------------------------------------- | --------------------------------------------------------- |
| 内核                                             | FreeRTOS V10.0.1（CubeMX CMSIS\_V1 封装）                     |
| 内存管理                                           | heap\_4                                                   |
| `configTOTAL_HEAP_SIZE`                        | 8192 B                                                    |
| `configMAX_PRIORITIES`                         | 7                                                         |
| `configMINIMAL_STACK_SIZE`                     | 128 word                                                  |
| `configCHECK_FOR_STACK_OVERFLOW`               | 2                                                         |
| `configUSE_TRACE_FACILITY`                     | 1                                                         |
| `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY` | 5                                                         |
| 中断优先级                                          | DMA1\_Channel1 = 5；USB\_LP\_CAN1\_RX0 = 5；TIM4（HAL 时基）= 0 |

> 调用 `xQueueSendFromISR` 的中断优先级数值必须 ≥ 5（`configMAX_SYSCALL_INTERRUPT_PRIORITY`），否则会触发断言或破坏内核。

### 资源占用（实测构建）

```
FLASH: 29264 B / 64 KB  (44.65%)
RAM:   16648 B / 20 KB  (81.29%)
```

RAM 组成大致：

***

## 4. 固件设计

### 4.1 外设配置

| 外设             | 配置                                                                              |
| -------------- | ------------------------------------------------------------------------------- |
| TIM3           | PSC=71（1 MHz 计数），ARR=99（默认 10 kHz），TRGO=Update Event，不使能 TIM3 中断                |
| ADC1           | IN0(PA0)，External Trigger = TIM3 TRGO，Continuous=Disabled，Right 对齐，采样时间 13.5 周期 |
| DMA1\_Channel1 | ADC1 → 内存，Circular，Half Word，Memory Increment，Priority High                     |
| USB            | USB\_DEVICE → CDC（Virtual Port Com），Full Speed，48 MHz                           |
| USB 缓冲         | `APP_RX_DATA_SIZE=64`，`APP_TX_DATA_SIZE=64`                                     |

### 4.2 数据帧（16 字节帧头，小端）

| 偏移 |              长度 | 字段        | 说明                               |
| -: | --------------: | --------- | -------------------------------- |
|  0 |               2 | `magic`   | `0xA55A`（线上 `5A A5`）             |
|  2 |               1 | `version` | `0x02`                           |
|  3 |               1 | `flags`   | 见下                               |
|  4 |               4 | `seq`     | 帧序号，用于丢帧统计                       |
|  8 |               4 | `fs_hz`   | 实际采样率                            |
| 12 |               2 | `count`   | **采样点数**（默认 256，永远不是字节数）         |
| 14 |               2 | `crc16`   | 对 payload 字节计算 CRC16-CCITT-FALSE |
| 16 | `count × width` | `payload` | 12-bit：uint16；U8：uint8           |

**flags 位**：

|  位 | 名称                   | 含义                                    |
| -: | -------------------- | ------------------------------------- |
|  0 | `FRAME_FLAG_OVERRUN` | 发生过溢出/发送超时                            |
|  1 | `FRAME_FLAG_PAUSED`  | 处于暂停状态                                |
|  2 | `FRAME_FLAG_U8`      | payload 为 8-bit（每字节 = 12-bit 码值 >> 4） |
|  3 | `FRAME_FLAG_ACK`     | PING 回显                               |

**关键不变量**：

```
width   = flags.U8 ? 1 : 2
payload = count × width          # 256 或 512 字节
帧长    = 16 + payload           # U8: 272 B；12-bit: 528 B
CRC16   = 对 payload 字节计算
```

### 4.3 下行命令帧（6 字节）

`A5 5C cmd param crc16`，CRC 对前 4 字节计算。

|    cmd | 名称          | param                     |
| -----: | ----------- | ------------------------- |
| `0x01` | PING        | 忽略，下一帧 flags 的 ACK 位翻转    |
| `0x02` | SET\_RATE   | 采样率表索引 0\~6               |
| `0x03` | PAUSE       | 忽略                        |
| `0x04` | RESUME      | 忽略                        |
| `0x05` | RESET\_SEQ  | 忽略                        |
| `0x06` | SET\_FORMAT | 0=12-bit(2B/点)，1=U8(1B/点) |

### 4.4 U8 模式

### 4.5 USB CDC 传输层

`daq_transport.c` 抽象成两个函数：

```c
void DaqTransport_Init(void);
int  DaqTransport_Send(const uint8_t *buf, uint16_t len); // 0=缓冲区可复用
```

CDC 分支实现要点：

### 4.6 启动顺序

```
main():
  HAL_Init / SystemClock_Config
  MX_GPIO_Init / MX_DMA_Init / MX_ADC1_Init / MX_TIM3_Init
  MX_FREERTOS_Init():
     创建 4 个队列 + 3 个任务
     USER CODE RTOS_THREADS:
        DaqStart()           # crc16_init, DWT init, 填 q_free, DaqTransport_Init, 设置采样率, ADC 校准, HAL_ADC_Start_DMA
  osKernelStart()
      usb 任务先运行：MX_USB_DEVICE_Init() → 进入 DaqTaskUsb
```

***

## 5. 上位机设计（`host/`）

### 5.1 文件

| 文件                    | 作用                                                |
| --------------------- | ------------------------------------------------- |
| `daq_host.py`         | PySide6 + pyqtgraph 主界面、串口读取线程、显示、测量、校准对话框、CSV 导出 |
| `protocol.py`         | 帧解析 `FrameParser`、命令构造 `build_cmd`、常量（CRC/格式/速率表） |
| `calibration.py`      | 两点校准模型、`cal.json` 读写、校验、`apply()`                 |
| `test_protocol.py`    | 粘包/拆包/坏 CRC/丢帧/U8 解析测试                            |
| `test_calibration.py` | 两点反解、非法输入、持久化、损坏文件测试                              |
| `requirements.txt`    | pyserial / numpy / pyqtgraph / PySide6            |

### 5.2 读取与解析

### 5.3 显示与测量

### 5.4 两点校准（主机侧）

模型：`V(µV) = gain_uv_per_code × code + offset_uv`。

### 5.5 控制面板

***

## 6. 关键设计取舍

| 问题   | 选择                   | 原因                                                                                |
| ---- | -------------------- | --------------------------------------------------------------------------------- |
| 采样时钟 | TIM3 TRGO 硬件触发       | 间隔只受晶振影响，无软件循环抖动                                                                  |
| 缓冲   | DMA 循环 + 半满/全满双缓冲    | 一块被 CPU 处理时另一块被 DMA 填充                                                            |
| 队列内容 | 1 字节索引/槽号            | 避免拷贝 512 字节；队列短（深度 2）暴露拥塞                                                         |
| 传输   | USB CDC 而非 HID/UART  | HID 中断端点 64 B/ms 上限 64 KB/s 不够；CDC bulk 200\~400 KB/s、免驱；UART 921600 上限 44.7 kS/s |
| 发送等待 | 轮询 `TxState`         | 该版 ST USB 库无 TransmitCplt 回调且 `CDC_Transmit_FS` 不拷贝                               |
| CRC  | CRC16-CCITT-FALSE 查表 | F103 硬件 CRC32 多项式/反射不匹配 Zlib；CRC16 512B 约 28 µs                                   |
| U8   | 12-bit → 8-bit 量化    | 100 kS/s 下带宽 206→106 KB/s；代价 13 mV/LSB；与 12-bit 互补                                |
| 校准位置 | 主机侧（`cal.json`）      | 不改 MCU 协议/Flash，零风险；设备自包含可后续加 Flash 存储                                            |
| 任务数  | 3 个（不盲目加）            | 任务数不是指标；加任务会吃 heap，且无独立时序域                                                        |

***

## 7. 实测数据

信号源：1 kHz 正弦，Vpp ≈ 2.87 V；上位机未校准（默认 3.3V/4095 换算）。

### 7.1 12-bit @ 100 kS/s（早期测试）

| 指标            | 实测                    |
| ------------- | --------------------- |
| fs            | 100.00 kS/s           |
| 帧率            | 390.6 fps             |
| 有效采样          | 99.99 kS/s            |
| 丢帧 / CRC      | 0 / 0                 |
| overrun       | 2（上电初值）               |
| Vpp / RMS(AC) | 2873.7 mV / 1014.2 mV |
| f\_peak       | 1000.2 Hz             |
| 频谱噪底          | 约 -60\~-80 dBV        |

### 7.2 U8 @ 100 kS/s（压测）

| 指标            | 实测                       |
| ------------- | ------------------------ |
| fs            | 100.00 kS/s              |
| 帧率            | 391.1 fps                |
| 有效采样          | 100.12 kS/s              |
| 丢帧 / CRC      | 0 / 0                    |
| overrun       | 1（上电初值，之后不变）             |
| Vpp / RMS(AC) | 2862.4 mV / 1012.9 mV    |
| f\_peak       | 1000.2 Hz                |
| 频谱噪底          | 约 -50\~-60 dBV（8-bit 量化） |

### 7.3 12-bit @ 50 kS/s（对照）

| 指标            | 实测                    |
| ------------- | --------------------- |
| fs            | 50.00 kS/s            |
| 帧率            | 195.5 fps             |
| 有效采样          | 50.04 kS/s            |
| 丢帧 / CRC      | 0 / 0                 |
| overrun       | 1（上电初值，之后不变）          |
| Vpp / RMS(AC) | 2868.9 mV / 1012.5 mV |
| f\_peak       | 999.9 Hz              |

### 7.4 带宽对比

| 模式                |    帧长 |        帧率 |       链路带宽 |
| ----------------- | ----: | --------: | ---------: |
| 12-bit @ 100 kS/s | 528 B | 390.6 fps | ≈ 206 KB/s |
| U8 @ 100 kS/s     | 272 B | 391.1 fps | ≈ 106 KB/s |
| 12-bit @ 50 kS/s  | 528 B | 195.5 fps | ≈ 103 KB/s |

> U8\@100k 与 12-bit\@50k 带宽相近（约 100 KB/s），前者采样率翻倍。
> 压测全程无波动，`overrun` 上电后不再增长；压测时长按实际记录补填。

### 7.5 两点校准精度（实测）

校准点：低点 B=1.081 V，高点 A=1.615 V（万用表 2 V 档）；验证点 C=2.160 V（20 V 档）。

| 点         | 万用表 (mV) | 校准前 Vmean | 误差     | 校准后 Vmean | 误差     |
| --------- | --------: | ---------: | ------ | ---------: | ------ |
| A 1.615 V |      1615 |       1652 | +2.29% |     1615.4 | +0.02% |
| B 1.081 V |      1081 |       1101 | +1.85% |     1080.7 | -0.03% |
| C 2.160 V |      2160 |       2203 | +1.99% |     2148.1 | -0.55% |

- 校准系数：`gain = 779.4 µV/code`，`offset = 16.48 mV`（`host/cal.json`）。
- 校准点附近误差 <0.05%；C 是外推点，且万用表 20 V 档精度较差，-0.55% 属正常。
- 结论：校准前误差 +1.85%~+2.29%，校准后校准点约 ±0.03%，1.08~2.16 V 范围最大残差 0.55%。

***

## 8. 开发中解决的问题（面试可讲）

***

## 9. 复用的开源组件

| 组件                             | 来源                 | 协议      | 用途                 |
| ------------------------------ | ------------------ | ------- | ------------------ |
| STM32Cube HAL / CMSIS          | STMicroelectronics | SLA0044 | 外设驱动、启动文件          |
| FreeRTOS V10.0.1               | Amazon / FreeRTOS  | MIT     | RTOS 内核（CubeMX 集成） |
| STM32 USB Device Library (CDC) | STMicroelectronics | SLA0044 | USB CDC 类实现        |
| numpy                          | NumPy 社区           | BSD-3   | 上位机数组/FFT          |
| pyqtgraph                      | pyqtgraph 作者       | MIT     | 实时绘图               |
| PySide6                        | Qt Company         | LGPL    | 上位机 GUI            |
| pyserial                       | pyserial 作者        | BSD-3   | 串口访问               |

**设计参考**（仅参考思路，代码自行编写）：

***

## 10. 当前限制与后续计划

| 限制                    | 说明                                               |
| --------------------- | ------------------------------------------------ |
| 无触发功能                 | 边沿/单次触发已评估，因复杂度和时间跳过；可在 acq 中加 5 个状态变量实现         |
| 无模拟前端                 | 目前直接进 PA0；可加 MCP6002 缓冲 + 偏置 + RC + 钳位           |
| 无看门狗                  | 存活检测已按需求移除；可单点喂 IWDG                             |
| 100 kS/s 接近 USB FS 上限 | U8 已缓解；12-bit\@100k 贴边                           |
| RAM 余量 \~2 KB         | 20 KB 中占 81.3%；加大缓冲/U8 外功能前需核算                   |
| 绝对精度已测                | 两点校准后校准点误差 <0.05%，2.16 V 外推点 -0.55%（万用表 20 V 档限制） |
| 协议 CRC 只覆盖 payload    | 帧头由 magic/version/count 检查保护；可扩展为 header+payload |
| U8 精度有限               | 13 mV/LSB，仅用于高速预览，不用于精度测量                        |

后续可做（按性价比）：

***

## 11. 简历素材

### 项目描述（可直接用）

> 基于 STM32F103C8T6 + FreeRTOS 的实时数据采集与 USB CDC 传输系统。TIM3 硬件触发 ADC1，DMA 乒乓双缓冲，USB CDC 上传至 PC；上位机基于 PySide6 + pyqtgraph 实现实时波形、FFT 频谱、链路统计与两点校准。

### 简历条目（数字均为实测）

- 基于 **TIM3 TRGO + ADC1 + DMA 乒乓双缓冲**实现 **100 kS/s** 连续采集，USB CDC 上传；实测 **391.1 fps、丢帧 0、CRC 错误 0**，1 kHz 信号频率测量误差 **<0.02%**。
- 实现 **U8 压缩传输模式**（12-bit 码值打包为 8-bit，帧长 528→272 B），100 kS/s 下链路带宽从约 **206 KB/s 降至 106 KB/s**；12-bit@50 kS/s 对照同样丢帧 0。
- 基于 FreeRTOS 划分采集/发送/命令 **3 个任务**（优先级 5/4/3，栈 384/256/320 word），以队列传递槽号/半块索引；20 KB RAM 占用 **81.3%**、64 KB Flash 占用 **44.6%**。
- 设计 16 字节二进制帧协议（magic/seq/fs/flags/count/CRC16）与 6 字节命令帧；上位机实现帧同步、丢帧/CRC/overrun 统计、实时波形与 FFT、CSV 导出。
- 实现上位机两点校准（采点、计算、`cal.json` 持久化、应用），1.081/1.615 V 校准点误差 **<0.03%**，2.16 V 验证点残差 **-0.55%**（万用表 20 V 档限制）。

### 技术栈关键词

STM32F103、FreeRTOS、C、TIM、ADC、DMA、USB CDC、CRC16、二进制协议、PySide6、pyqtgraph、numpy、FFT、两点校准、U8 量化。

***

## 12. 面试问答（要点）

**Q1：为什么用 TIM 触发 ADC，不用软件循环？**
采样间隔由硬件定时器决定，不受主循环/中断延迟影响，抖动小；软件循环无法保证 100 kS/s 的精确间隔。

**Q2：DMA 乒乓双缓冲怎么工作？**
`HAL_ADC_Start_DMA(&hadc1, buf, 512)`，DMA 循环搬 512 个半字；半满（256）触发 `ConvHalfCpltCallback`，全满触发 `ConvCpltCallback`；回调只把半块索引 0/1 投递到队列，acq 任务处理时 DMA 正在填另一半。

**Q3：任务优先级为什么是 usb=5、acq=4、cmd=3？**
USB 端点积压就会丢帧，必须最先排空；acq 次之，晚于 DMA 半满会被覆盖；cmd 是低频命令，可以等。栈大小按最坏调用链估算，再用高水位验证。

**Q4：队列为什么长度 2、传 1 字节？**
流水线深度就是两个半缓冲/两个发送槽；队列再长只会在消费端落后时累积延迟。传槽号/半块索引而不是 512 字节数据，避免拷贝；真正的拷贝只在 acq 里做一次。

**Q5：`count`** **是什么？为什么不是字节数？**
`count` 是采样点数（256）；每点字节数由 `flags.U8` 决定（1 或 2）；帧长 = 16 + count×width。这样 12-bit/U8 共用同一套长度逻辑，上位机只改 width。

**Q6：U8 的代价？为什么 100 kS/s 用 U8？**
U8 是 8-bit 量化（`code>>4`），量化步长约 12.9 mV，SNR 降约 24 dB；100 kS/s 下 12-bit 需要约 206 KB/s，接近 USB FS 上限，U8 降到约 106 KB/s，留出余量。精度测量用 12-bit，高速流式用 U8。

**Q7：为什么用 USB CDC 而不是 HID 或 UART？**
HID 中断端点每 1 ms 最多 64 字节，上限约 64 KB/s，不够 100 kS/s；UART 921600 上限约 44.7 kS/s；CDC 走 bulk 端点，F103 实测约 200\~400 KB/s，且系统免驱。

**Q8：为什么 CDC 发送要轮询** **`TxState`？**
这版 ST USB 库的 CDC 接口没有 TransmitCplt 回调，而且 `CDC_Transmit_FS` 只保存调用者指针、不拷贝数据；所以发送后必须等 `hcdc->TxState` 归零，调用者的缓冲区才能复用。

**Q9：CRC 为什么用 CRC16 而不是 CRC32？覆盖哪些字段？**
F103 硬件 CRC32 的多项式/反射与 Zlib 不一致，软件 CRC32 更慢；CRC16-CCITT-FALSE 查表实现 512 B 约 28 µs。目前覆盖 payload；帧头由 magic/version/count 范围检查保护，可扩展为 header+payload。

**Q10：`overrun`** **和** **`drops`** **区别？上电** **`overrun=1`** **正常吗？**
`overrun` 是设备端统计（acq 取不到空闲槽、usb 发送超时/失败）；`drops` 是上位机按 se之后不再增长就正q 算出的帧丢失。上电时主机还没连上，设备发第一帧会失败一次，`overrun` 从 1 开始，之后不再增长就正常。

**Q11：20 KB RAM 怎么分配的？**
FreeRTOS heap 8192 B（任务栈/TCB/队列）、ADC DMA 1024 B、发送槽 1056 B、USB 缓冲 128 B、HAL/全局/主栈等；总计 16648 B（81.3%），余量约 2 KB。

**Q12：两点校准修什么？修不了什么？**
修增益和偏置（线性模型 `V = a×code + b`）；修不了 INL/DNL、VDDA 温漂、基准误差。两点校准的精度还受参考表/基准源精度限制。

**Q13：U8 模式和两点校准能一起用吗？**
可以，但 U8 的 13 mV 量化误差远大于校准收益，所以精度测试用 12-bit；U8 只做高速预览/流式。

**Q14：如果采样率要 200 kS/s 怎么办？**
F103 ADC 理论约 461 kS/s，但 USB FS 带宽（U8 也要约 212 KB/s）和当前 1 ms 轮询粒度是瓶颈；需要 U8、加大块长/减帧头开销，或换 USB HS 的 MCU/F4/F7，或在 MCU 侧抽取降速。

**Q15：为什么没做触发/OLED？**
触发属于功能增强，评估后认为时间性价比低于 U8/校准，跳过；OLED 会额外占 1 KB 帧缓冲 + 任务栈，RAM 会从 81% 推到 86% 以上，风险高、收益低，故不做。

**Q16：上位机 FFT 怎么做的？**
Hann 窗 → `np.fft.rfft` → 单边幅度 `2|X|/(N·cg)`（DC/Nyquist 减半）→ dBV；频率分辨率 `fs/N`，补零不能提高真实分辨率；峰值用抛物线插值提高频率测量精度。

***

## 13. 构建与运行

固件（VSCode + EIDE，arm-none-eabi-gcc）：

上位机：

```bash
cd host
pip install -r requirements.txt
python daq_host.py
```

压测/校准文档：

***

## 14. 目录结构

```
Core/            应用与外设初始化（daq_app.c、daq_transport.c、protocol.h、crc16.c）
USB_DEVICE/      USB CDC 类与 usbd_cdc_if.c 接收补丁
Middlewares/     FreeRTOS + ST USB Device Library
Drivers/         STM32 HAL / CMSIS
host/            上位机（daq_host.py、protocol.py、calibration.py、测试）
docs/            文档（FRAMEWORK.md、U8_STRESS_TEST.md、本文件）
wave_detector.ioc  CubeMX 配置
README.md        项目简介（待万用表精度数据后更新）
```


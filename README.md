# wave_detector

基于 **STM32F103C8T6 + FreeRTOS** 的实时数据采集与波形/频谱显示。

TIM3 硬件触发 ADC，DMA 乒乓缓冲采集，USB CDC 虚拟串口上传；PC 端实时显示波形、FFT 频谱和链路统计。

## 已实现

- **采集**：TIM3 TRGO 触发 ADC1（PA0），DMA 循环 + 半满/全满双缓冲，默认 10 kS/s
- **采样率**：可通过命令在 1k / 2k / 5k / 10k / 20k / 50k / 100k 之间切换
- **传输**：USB CDC（虚拟串口），16 字节二进制帧头 + uint16 采样 + CRC16
- **RTOS**：3 个任务
  - `usb`（优先级 5，384 word）：发送并等待传输完成
  - `acq`（优先级 4，256 word）：封帧、CRC，投递发送槽
  - `cmd`（优先级 3，320 word）：解析下行命令
- **可靠性**：帧序号、CRC16、overrun 标志、上位机丢帧/CRC 错误统计
- **上位机**：PySide6 + pyqtgraph，实时波形、FFT 频谱、峰值频率、Vpp/RMS、CSV 导出

## 硬件

| 信号 | 引脚 | 说明 |
|---|---|---|
| 模拟输入 | PA0（ADC1_IN0） | 0~3.3V，建议偏置到 1.65V |
| USB | PA11 / PA12 | 板载 USB，枚举为虚拟串口 |
| 调试 | PA13 / PA14 | SWD（ST-Link） |

建议在输入前加 `1k + 10nF` RC 抗混叠，ADC 输入加钳位保护。

## 目录结构

```
Core/           应用代码与外设初始化（daq_app、daq_transport、协议、CRC）
USB_DEVICE/     USB CDC 类与收发回调
Middlewares/    FreeRTOS 内核 + ST USB Device Library
Drivers/        STM32 HAL / CMSIS
host/           PC 上位机（波形 + FFT + 统计 + CSV）
docs/           框架说明与排障
wave_detector.ioc  CubeMX 工程配置
```

## 构建与运行

固件（VSCode + EIDE，arm-none-eabi-gcc）：

1. 打开工程，点 **Rebuild**
2. ST-Link 烧录
3. 插 USB，PC 出现 `USB Serial Device (COMx)`

上位机：

    cd host
    pip install -r requirements.txt
    python daq_host.py

选择串口 → 连接。CDC 不看波特率。

当前构建占用：Flash 约 44.5%，RAM 约 81.6%（20 KB）。

## 当前限制

- 无触发功能（边沿/单次捕获）
- 无软件滤波（建议硬件 RC 抗混叠 + PC 端显示滤波）
- 未启用看门狗
- 100 kS/s 已接近 USB FS 上限，建议先验证 50 kS/s
- RAM 余量约 2 KB，加 U8 压缩或更大缓冲前需要重新核算

## 复用的开源组件

| 组件 | 来源 | 协议 | 用途 |
|---|---|---|---|
| STM32Cube HAL / CMSIS | STMicroelectronics | SLA0044 | 外设驱动、启动文件 |
| FreeRTOS V10.0.1 | Amazon / FreeRTOS | MIT | RTOS 内核（随 CubeMX 集成） |
| STM32 USB Device Library (CDC) | STMicroelectronics | SLA0044 | USB CDC 类实现 |
| numpy | NumPy 社区 | BSD-3 | 上位机数组/FFT |
| pyqtgraph | pyqtgraph 作者 | MIT | 实时绘图 |
| PySide6 | Qt Company | LGPL | 上位机 GUI |
| pyserial | pyserial 作者 | BSD-3 | 串口访问 |

### 设计参考

以下项目**仅参考设计思路**，本项目代码为自行编写：

- gouhailong/stm32-usb-daq-logic-analyzer（MIT）：
  参考了 TIM 触发 ADC + DMA 双缓冲 + 帧协议的整体结构；协议和任务代码为本项目重写。

另外阅读过 dodekm/dso138-firmware（MIT）的 USB 协议文档，未使用其代码。

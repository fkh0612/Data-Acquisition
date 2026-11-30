# wave_detector 当前状态（基础功能可用）

构建实测：

```
FLASH: 29168 B / 64 KB  (44.5%)
RAM:   16704 B / 20 KB  (81.6%)
```

## 1. 架构

```
TIM3 TRGO(默认 10 kHz) -> ADC1(PA0) -> DMA1_Ch1(512 点循环)
                              | 半满/全满中断
                              v
                    HAL_ADC_ConvHalfCplt/CpltCallback
                              | q_block 传 0/1（半块索引）
                              v
      acq 任务(prio 4, 256 word): 取空闲槽 -> memcpy 512B -> 帧头+CRC16
                              | q_filled 传槽号
                              v
      usb 任务(prio 5, 384 word): DaqTransport_Send -> 等真正发完 -> 归还槽
                              v
                    USB CDC (FS) -> PC 虚拟串口
```

反向：CDC 接收中断 -> `q_cmd` -> `cmd` 任务(prio 3, 320 word) -> 切采样率/暂停/PING。

**传输层契约**：`DaqTransport_Send()` 返回 0 时，传入的缓冲区已经可以复用。

- UART 实现：启动 DMA 后等完成信号量。
- CDC 实现：`CDC_Transmit_FS` 不拷贝数据、且本版库没有 `TransmitCplt` 回调，所以内部轮询 `hcdc->TxState` 直到归零。

## 2. 已实现的基础功能

| 功能 | 状态 |
|---|---|
| 10 kS/s 连续采集（TIM 硬件触发 + ADC + DMA 乒乓） | ✅ |
| 16 字节帧头 + uint16 采样 + CRC16 | ✅ |
| USB CDC 虚拟串口输出 | ✅ |
| 上位机实时波形 | ✅ |
| 上位机 FFT 频谱 + 峰值频率 | ✅ |
| 丢帧 / CRC 错误 / overrun 统计 | ✅ |
| 命令：切采样率（1k~100k）、暂停/恢复、PING | ✅ |
| CSV 导出 | ✅ |
| 看门狗 / 存活检测 | ❌ 按需求已移除 |

## 3. 上板第一次测试（按顺序）

1. 烧录后插 USB，PC 应出现 **USB Serial Device (COMx)**。
   - 不出现 → 先查 BluePill 的 D+ 1.5k 上拉（R10）。
2. 打开上位机：

```bash
cd host
pip install -r requirements.txt
python daq_host.py
```

3. 选 COM 口 → 连接（CDC 不看波特率）。
4. PA0 接 1 kHz 正弦（手机耳机口：1µF 隔直 + 10k/10k 偏置到 1.65V）。
5. 期望：波形跟随、频谱峰值在 **1000 Hz**、Vpp 0.5~2 V。
6. 切采样率，状态栏 `fs` 应变化；暂停后波形停住。
7. 连续跑 30 分钟：`丢帧=0`、`CRC 错=0`、`overrun` 不持续增长。

## 4. 已知限制

| 项 | 说明 |
|---|---|
| 默认 10 kS/s | 可用命令切到 20/50/100 k |
| 100 kS/s | USB FS 理论够，但接近上限；先用 50 k 验证 |
| RAM 81.6% | 只剩约 2 KB 余量，加 U8/大缓冲前先算清楚 |
| 无触发 | 边沿触发/单次捕获待做 |
| 无滤波 | 建议硬件 RC 抗混叠 + PC 端显示滤波 |
| 无看门狗 | 已按需求移除，后续可单点喂狗 |

## 5. 关键文件

| 文件 | 作用 |
|---|---|
| `Core/Src/daq_app.c` | 3 个任务、帧封装、DMA 中断、`DaqStart()` |
| `Core/Src/daq_transport.c` | UART DMA / USB CDC 两种传输实现 |
| `Core/Inc/daq_config.h` | 传输层选择（当前 `DAQ_TRANSPORT_USB_CDC`） |
| `Core/Inc/protocol.h` | 帧格式、命令码、采样率表 |
| `Core/Src/freertos.c` | CubeMX 任务/队列创建 + 任务入口 + `DaqStart`/USB 初始化 |
| `USB_DEVICE/App/usbd_cdc_if.c` | CDC 收发回调（已接 `DaqUsbRxFromISR`） |
| `host/` | 上位机（波形/FFT/统计/CSV） |

## 6. 注意

- **EIDE 必须 Rebuild**：`srcDirs` 新增了 `USB_DEVICE`，增量编译不会自动扫描新目录。
- `MX_USB_DEVICE_Init()` 放在 `MX_FREERTOS_Init()` 末尾，确保队列已创建，USB 中断不会在队列为空指针时进来。
- `APP_RX_DATA_SIZE/APP_TX_DATA_SIZE = 64`：CDC 发送用调用者缓冲，RX 一个 FS 包最多 64B。
- `main.c` 不再调用 `MX_USB_PCD_Init()`；PCD 由 `usbd_conf.c` 管理。

## 7. 排障

| 现象 | 先查 |
|---|---|
| PC 显示"未知 USB 设备" | D+ 1.5k 上拉（R10）、晶振、USB 中断优先级是否 5 |
| 有 COM 口但没数据 | 是否连接、`DaqTransport_Send` 是否返回 0（调试器看 overrun） |
| 波形全 0 | PA0 是否接信号、是否共地、偏置是否 1.65V |
| `overrun` 持续增长 | 采样率过高/主机没读，降速或检查上位机 |
| `drops` 增长 | 看 seq，通常是上位机读取跟不上或 USB 卡顿 |
| 切采样率无效 | `cmd` 任务是否在跑，命令 CRC 是否正确 |

#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""F103 USB DAQ 上位机（PySide6 + pyqtgraph）

功能:
  - 读取 USB CDC 虚拟串口, 实时显示波形
  - Hann 窗 + rfft 幅度校准 + 抛物线插值, 显示频谱与峰值频率
  - 统计: 帧率 / 有效采样率 / 丢帧 / CRC 错误 / overrun
  - 下发命令帧: 切换采样率、暂停/恢复、PING
  - 两点校准（主机侧）: 采点、计算、保存到 cal.json、应用
  - 导出当前缓冲为 CSV（绝对电压 + 原始码值）

协议见 ../docs/PROTOCOL.md。
"""

import sys
import threading
import time
from collections import deque

import numpy as np
import serial
import serial.tools.list_ports
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore, QtWidgets

from calibration import Calibration
from protocol import (
    ADC_MAX, VREF_MV,
    CMD_PAUSE, CMD_PING, CMD_RESUME, CMD_SET_FORMAT, CMD_SET_RATE, RATES,
    FrameParser, build_cmd,
)


class Reader(QtCore.QThread):
    """串口读取 + 帧解析线程。缓存原始码值，校准在 UI 层做。"""

    error = QtCore.Signal(str)

    def __init__(self, port: str, parent=None):
        super().__init__(parent)
        self.port = port
        self._run = False
        self._lock = threading.Lock()
        self._chunks = deque(maxlen=256)      # 256 帧 × 256 点 ≈ 65k 点
        self._ser = None
        self._stats = {
            "frames": 0, "crc_err": 0, "drops": 0, "overrun": 0,
            "nbytes": 0, "fps": 0.0, "sps": 0.0, "fs": 0,
        }

    # ---------- UI 侧接口 ----------
    def stop(self):
        self._run = False

    def send(self, data: bytes):
        ser = self._ser
        if ser is not None and ser.is_open:
            try:
                ser.write(data)
            except Exception:
                pass

    def snapshot(self, max_points=None):
        """返回 (原始码值 float32 数组, 统计字典)。"""
        with self._lock:
            stats = dict(self._stats)
            if not self._chunks:
                return np.empty(0, dtype=np.float32), stats
            arr = np.concatenate(self._chunks) if len(self._chunks) > 1 else self._chunks[0]
        if max_points is not None and arr.size > max_points:
            arr = arr[-max_points:]
        return arr, stats

    # ---------- 线程主体 ----------
    def run(self):
        try:
            ser = serial.Serial(self.port, 921600, timeout=0.05)
            ser.reset_input_buffer()
        except Exception as exc:
            self.error.emit(f"打开串口失败: {exc}")
            return

        self._ser = ser
        self._run = True
        parser = FrameParser()
        win_frames = 0
        win_samples = 0
        last_t = time.monotonic()

        try:
            while self._run:
                try:
                    data = ser.read(4096)
                except (serial.SerialException, OSError) as exc:
                    if self._run:
                        self.error.emit(f"串口读取失败（设备断开或被占用）: {exc}")
                    break

                if data:
                    chunks = parser.feed(data)
                    if chunks:
                        with self._lock:
                            for arr in chunks:
                                self._chunks.append(arr)
                            self._stats.update(parser.stats())
                        win_frames += len(chunks)
                        win_samples += sum(int(a.size) for a in chunks)

                now = time.monotonic()
                dt = now - last_t
                if dt >= 0.5:
                    with self._lock:
                        self._stats["fps"] = win_frames / dt
                        self._stats["sps"] = win_samples / dt
                    win_frames = 0
                    win_samples = 0
                    last_t = now
        finally:
            try:
                ser.close()
            except Exception:
                pass
            self._ser = None


class CalibrationDialog(QtWidgets.QDialog):
    """两点校准：采集两个已知电压下的平均码值，算 gain/offset 并保存。"""

    def __init__(self, parent, get_mean_codes, current=None):
        super().__init__(parent)
        self.setWindowTitle("两点校准")
        self.setModal(True)
        self.resize(500, 300)

        self._get_mean = get_mean_codes
        self.c_low = None
        self.c_high = None
        self.v_low = None
        self.v_high = None
        self.result_cal = current

        root = QtWidgets.QVBoxLayout(self)

        hint = QtWidgets.QLabel(
            "标定请接稳定直流电压，输入万用表实测值。\n"
            "建议低点约 0.5 V、高点约 2.8 V，两点尽量拉开；避免顶到 0 V / 3.3 V。"
        )
        hint.setWordWrap(True)
        root.addWidget(hint)

        form = QtWidgets.QFormLayout()
        root.addLayout(form)

        self.spin_low = self._make_spin(500.0)
        self.btn_low = QtWidgets.QPushButton("采集低点")
        self.lbl_low = QtWidgets.QLabel("码值: -")
        form.addRow("低点电压", self._row(self.spin_low, self.btn_low, self.lbl_low))

        self.spin_high = self._make_spin(2800.0)
        self.btn_high = QtWidgets.QPushButton("采集高点")
        self.lbl_high = QtWidgets.QLabel("码值: -")
        form.addRow("高点电压", self._row(self.spin_high, self.btn_high, self.lbl_high))

        self.lbl_status = QtWidgets.QLabel()
        self.lbl_status.setWordWrap(True)
        root.addWidget(self.lbl_status)

        btns = QtWidgets.QHBoxLayout()
        self.btn_save = QtWidgets.QPushButton("计算并保存")
        self.btn_clear = QtWidgets.QPushButton("清除校准")
        self.btn_close = QtWidgets.QPushButton("关闭")
        btns.addWidget(self.btn_save)
        btns.addWidget(self.btn_clear)
        btns.addStretch(1)
        btns.addWidget(self.btn_close)
        root.addLayout(btns)

        self.btn_low.clicked.connect(self._capture_low)
        self.btn_high.clicked.connect(self._capture_high)
        self.btn_save.clicked.connect(self._save)
        self.btn_clear.clicked.connect(self._clear)
        self.btn_close.clicked.connect(self.reject)

        self._refresh_status()

    @staticmethod
    def _make_spin(value):
        sp = QtWidgets.QDoubleSpinBox()
        sp.setRange(0.0, 3300.0)
        sp.setDecimals(1)
        sp.setSingleStep(10.0)
        sp.setSuffix(" mV")
        sp.setValue(value)
        return sp

    @staticmethod
    def _row(*widgets):
        w = QtWidgets.QWidget()
        h = QtWidgets.QHBoxLayout(w)
        h.setContentsMargins(0, 0, 0, 0)
        for x in widgets:
            h.addWidget(x)
        return w

    def _capture_low(self):
        m = self._get_mean(4096)
        if m is None:
            QtWidgets.QMessageBox.warning(self, "提示", "没有数据，请先连接并确认有波形")
            return
        self.c_low = m
        self.v_low = float(self.spin_low.value())
        self.lbl_low.setText(f"码值: {m:.1f} @ {self.v_low:.1f} mV")

    def _capture_high(self):
        m = self._get_mean(4096)
        if m is None:
            QtWidgets.QMessageBox.warning(self, "提示", "没有数据，请先连接并确认有波形")
            return
        self.c_high = m
        self.v_high = float(self.spin_high.value())
        self.lbl_high.setText(f"码值: {m:.1f} @ {self.v_high:.1f} mV")

    def _save(self):
        if self.c_low is None or self.c_high is None:
            QtWidgets.QMessageBox.warning(self, "提示", "请先采集低点和高点")
            return
        try:
            cal = Calibration.compute(
                self.v_low, self.c_low,
                self.v_high, self.c_high)
            cal.save()
        except ValueError as exc:
            QtWidgets.QMessageBox.warning(self, "校准失败", str(exc))
            return
        except OSError as exc:
            QtWidgets.QMessageBox.critical(self, "保存失败", str(exc))
            return

        self.result_cal = cal
        self.accept()

    def _clear(self):
        try:
            Calibration.clear()
        except OSError as exc:
            QtWidgets.QMessageBox.critical(self, "清除失败", str(exc))
            return
        self.result_cal = None
        self.accept()

    def _refresh_status(self):
        if self.result_cal is not None:
            c = self.result_cal
            self.lbl_status.setText(
                f"当前校准: a = {c.gain_uv_per_code:.2f} uV/code, "
                f"b = {c.offset_uv:.0f} uV")
        else:
            self.lbl_status.setText("当前: 未校准（按 3.3 V / 4095 换算）")


class MainWindow(QtWidgets.QMainWindow):
    DISPLAY_POINTS = 4096
    FFT_POINTS = 2048

    def __init__(self):
        super().__init__()
        self.setWindowTitle("F103 USB DAQ — 实时波形 / 频谱")
        self.resize(1150, 780)

        self.reader = None
        self.cal = Calibration.load()
        self._fs = 0
        self._paused_view = False
        self._last_codes = np.empty(0, dtype=np.float32)
        self._last_mv_abs = np.empty(0, dtype=np.float64)
        self._peak_hz = 0.0
        self._span_key = None

        self._build_ui()

        self.timer = QtCore.QTimer(self)
        self.timer.setInterval(40)             # 25 fps
        self.timer.timeout.connect(self._refresh)
        self.timer.start()

    # ---------------- UI ----------------
    def _build_ui(self):
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        root = QtWidgets.QVBoxLayout(central)

        bar = QtWidgets.QHBoxLayout()
        self.cmb_port = QtWidgets.QComboBox()
        self.cmb_port.setMinimumWidth(280)
        self.btn_refresh = QtWidgets.QPushButton("刷新")
        self.btn_connect = QtWidgets.QPushButton("连接")
        self.cmb_rate = QtWidgets.QComboBox()
        for i, r in enumerate(RATES):
            self.cmb_rate.addItem(f"{r/1000:g} kS/s", i)
        self.cmb_rate.setCurrentIndex(3)       # 10 kS/s
        self.btn_apply_rate = QtWidgets.QPushButton("应用采样率")
        self.cmb_format = QtWidgets.QComboBox()
        self.cmb_format.addItem("12-bit", 0)
        self.cmb_format.addItem("8-bit (带宽减半)", 1)
        self.btn_apply_format = QtWidgets.QPushButton("应用格式")
        self.cmb_span = QtWidgets.QComboBox()
        for ms in (5, 10, 20, 50, 100, 200):
            self.cmb_span.addItem(f"{ms} ms", ms)
        self.cmb_span.setCurrentIndex(1)       # 默认 10 ms
        self.btn_cal = QtWidgets.QPushButton("校准")
        self.btn_ping = QtWidgets.QPushButton("PING")
        self.chk_pause = QtWidgets.QCheckBox("暂停显示")
        self.btn_export = QtWidgets.QPushButton("导出 CSV")

        for w in (QtWidgets.QLabel("串口:"), self.cmb_port, self.btn_refresh,
                  self.btn_connect, self.cmb_rate, self.btn_apply_rate,
                  self.cmb_format, self.btn_apply_format,
                  QtWidgets.QLabel("时间窗:"), self.cmb_span,
                  self.btn_cal, self.btn_ping, self.chk_pause, self.btn_export):
            bar.addWidget(w)
        bar.addStretch(1)
        root.addLayout(bar)

        self.t_plot = pg.PlotWidget()
        self.t_plot.setLabel("bottom", "时间", units="ms")
        self.t_plot.setLabel("left", "幅值", units="mV")
        self.t_plot.showGrid(x=True, y=True, alpha=0.3)
        self.t_plot.setYRange(-2000, 2000)
        self.t_curve = self.t_plot.plot(pen=pg.mkPen("#00e5ff", width=1))
        root.addWidget(self.t_plot, stretch=3)

        self.f_plot = pg.PlotWidget()
        self.f_plot.setLabel("bottom", "频率", units="Hz")
        self.f_plot.setLabel("left", "幅度", units="dBV")
        self.f_plot.showGrid(x=True, y=True, alpha=0.3)
        self.f_plot.setYRange(-100, 10)
        self.f_curve = self.f_plot.plot(pen=pg.mkPen("#ffb300", width=1))
        root.addWidget(self.f_plot, stretch=2)

        self.lbl_link = QtWidgets.QLabel("未连接")
        self.lbl_cal = QtWidgets.QLabel()
        self.lbl_meas = QtWidgets.QLabel("Vpp = -    RMS = -    f_peak = -")
        root.addWidget(self.lbl_link)
        root.addWidget(self.lbl_cal)
        root.addWidget(self.lbl_meas)

        self.btn_refresh.clicked.connect(self._refresh_ports)
        self.btn_connect.clicked.connect(self._toggle_connect)
        self.btn_apply_rate.clicked.connect(self._apply_rate)
        self.btn_apply_format.clicked.connect(self._apply_format)
        self.btn_cal.clicked.connect(self._open_calibration)
        self.btn_ping.clicked.connect(lambda: self._send_cmd(CMD_PING))
        self.chk_pause.toggled.connect(self._on_pause)
        self.btn_export.clicked.connect(self._export_csv)

        self._update_cal_label()
        self._refresh_ports()

    def _refresh_ports(self):
        self.cmb_port.clear()
        for p in serial.tools.list_ports.comports():
            self.cmb_port.addItem(f"{p.device}  {p.description}")

    def _port_name(self):
        text = self.cmb_port.currentText().strip()
        return text.split()[0] if text else ""

    # ---------------- 校准 ----------------
    def _codes_to_mv(self, codes):
        """原始码值 -> 绝对电压(mV)。"""
        if self.cal is not None:
            return self.cal.apply(codes)
        return codes.astype(np.float64) * (VREF_MV / ADC_MAX)

    def _mean_raw_codes(self, n):
        if self.reader is None:
            return None
        arr, _ = self.reader.snapshot(max_points=n)
        if arr.size == 0:
            return None
        return float(np.mean(arr))

    def _open_calibration(self):
        dlg = CalibrationDialog(self, self._mean_raw_codes, self.cal)
        if dlg.exec() == QtWidgets.QDialog.DialogCode.Accepted:
            self.cal = dlg.result_cal
            self._update_cal_label()

    def _update_cal_label(self):
        if self.cal is not None:
            self.lbl_cal.setText(
                f"校准: 已启用   a = {self.cal.gain_uv_per_code:.2f} uV/code   "
                f"b = {self.cal.offset_uv:.0f} uV")
        else:
            self.lbl_cal.setText("校准: 未校准（按 3.3 V / 4095 换算）")

    # ---------------- 连接 ----------------
    def _toggle_connect(self):
        if self.reader is not None:
            self.reader.stop()
            self.reader.wait(1500)
            self.reader = None
            self.btn_connect.setText("连接")
            self.lbl_link.setText("已断开")
            return

        port = self._port_name()
        if not port:
            QtWidgets.QMessageBox.warning(self, "提示", "没有可用串口")
            return

        self.reader = Reader(port, self)
        self.reader.error.connect(lambda m: QtWidgets.QMessageBox.critical(self, "错误", m))
        self.reader.finished.connect(self._on_reader_finished)
        self.reader.start()
        self.btn_connect.setText("断开")
        self.lbl_link.setText(f"已连接 {port}")

    def _on_reader_finished(self):
        """读取线程自己结束（串口断开/被占用）时，把 UI 恢复成未连接状态。"""
        if self.reader is not None and not self.reader.isRunning():
            self.reader = None
            self.btn_connect.setText("连接")
            self.lbl_link.setText("已断开（读取线程结束）")

    def _send_cmd(self, cmd, param=0):
        if self.reader is not None:
            self.reader.send(build_cmd(cmd, param))

    def _apply_rate(self):
        idx = int(self.cmb_rate.currentData())
        self._send_cmd(CMD_SET_RATE, idx)

    def _apply_format(self):
        fmt = int(self.cmb_format.currentData())
        self._send_cmd(CMD_SET_FORMAT, fmt)

    def _on_pause(self, checked):
        self._paused_view = checked
        self._send_cmd(CMD_PAUSE if checked else CMD_RESUME)

    def _export_csv(self):
        if self._last_codes.size == 0:
            QtWidgets.QMessageBox.information(self, "提示", "当前没有数据")
            return
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self, "导出 CSV", "daq_capture.csv", "CSV (*.csv)")
        if not path:
            return
        fs = self._fs if self._fs > 0 else 1.0
        t_ms = np.arange(self._last_codes.size) * (1000.0 / fs)
        data = np.column_stack((t_ms, self._last_mv_abs, self._last_codes))
        np.savetxt(path, data, delimiter=",", fmt="%.4f",
                   header="time_ms,value_mv,raw_code", comments="")
        QtWidgets.QMessageBox.information(self, "完成", f"已保存 {data.shape[0]} 点")

    # ---------------- 定时刷新 ----------------
    def _refresh(self):
        if self.reader is None:
            return

        codes, st = self.reader.snapshot(max_points=65536)
        self._update_status(st)
        if codes.size < 32:
            return

        mv_abs = self._codes_to_mv(codes)
        self._last_codes = codes
        self._last_mv_abs = mv_abs

        if self._paused_view:
            return

        fs = st.get("fs") or 0
        self._fs = fs
        span_ms = int(self.cmb_span.currentData())

        # 显示时把 1.65 V 中点移到 0，保持和原来一致的居中视图
        mv = mv_abs - (VREF_MV / 2.0)

        if fs > 0:
            n = max(32, int(fs * span_ms / 1000.0))
            disp = mv[-n:]
            self.t_curve.setData(np.arange(disp.size) * (1000.0 / fs), disp)
        else:
            disp = mv[-self.DISPLAY_POINTS:]
            self.t_curve.setData(disp)

        if (fs, span_ms) != self._span_key:
            self._span_key = (fs, span_ms)
            if fs > 0:
                self.t_plot.setXRange(0, span_ms, padding=0)
                self.f_plot.setXRange(0, fs / 2.0, padding=0)

        # 频谱固定用较长的窗口（2048 点），不随显示时间窗缩短
        self._update_spectrum(mv, fs)
        self._update_measurements(disp)

    def _update_spectrum(self, disp, fs):
        if fs <= 0 or disp.size < 128:
            return
        n = min(self.FFT_POINTS, disp.size)
        seg = disp[-n:]
        win = np.hanning(n)
        cg = float(win.mean())
        if cg <= 0:
            return

        spec = np.fft.rfft(seg * win)
        amp = 2.0 * np.abs(spec) / (n * cg)
        amp[0] *= 0.5
        if n % 2 == 0:
            amp[-1] *= 0.5

        dbv = 20.0 * np.log10(np.maximum(amp, 1e-9) / 1000.0)
        freqs = np.fft.rfftfreq(n, 1.0 / fs)
        self.f_curve.setData(freqs, dbv)

        k = int(np.argmax(amp[1:])) + 1 if amp.size > 1 else 0
        f_peak = float(freqs[k]) if k < freqs.size else 0.0
        if 1 <= k < amp.size - 1:
            a, b, c = dbv[k - 1], dbv[k], dbv[k + 1]
            den = a - 2.0 * b + c
            if abs(den) > 1e-9:
                d = 0.5 * (a - c) / den
                f_peak += d * (freqs[1] - freqs[0])
        self._peak_hz = f_peak

    def _update_measurements(self, disp):
        vmean = float(disp.mean()) + VREF_MV / 2.0
        vpp = float(disp.max() - disp.min())
        ac = disp - disp.mean()
        rms = float(np.sqrt(np.mean(ac * ac)))
        self.lbl_meas.setText(
            f"Vmean = {vmean:8.1f} mV    Vpp = {vpp:8.1f} mV    "
            f"RMS(AC) = {rms:8.1f} mV    f_peak = {self._peak_hz:9.1f} Hz")

    def _update_status(self, st):
        fs = st.get("fs") or 0
        self.lbl_link.setText(
            f"fs = {fs/1000.0:7.2f} kS/s   "
            f"帧率 = {st.get('fps', 0.0):6.1f} fps   "
            f"有效采样 = {st.get('sps', 0.0)/1000.0:7.2f} kS/s   "
            f"丢帧 = {st.get('drops', 0):5d}   "
            f"CRC 错 = {st.get('crc_err', 0):4d}   "
            f"overrun = {st.get('overrun', 0):4d}")

    def closeEvent(self, event):
        if self.reader is not None:
            self.reader.stop()
            self.reader.wait(1500)
        super().closeEvent(event)


def main():
    app = QtWidgets.QApplication(sys.argv)
    pg.setConfigOptions(antialias=True)
    win = MainWindow()
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()

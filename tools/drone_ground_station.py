#!/usr/bin/env python3
"""Moon Flight ground station. Run python tools/drone_ground_station.py [--demo]."""

import math
import re
import sys
import time
from datetime import datetime

from station_link import (
    GPS_FIX_LABELS,
    PID_FIELDS,
    RATE_DEFAULTS,
    AnoStream,
    Periodic,
    Recorder,
    SerialSession,
    ano_verify_checksum,
    decode_rate_pid,
    rate_commands,
    rate_packet,
)
from station_model import Telemetry

# Re-export the protocol helpers used by existing scripts and offline tests.
__all__ = ["AnoStream", "DroneGroundStation", "ano_verify_checksum", "decode_rate_pid", "rate_commands"]


class DroneGroundStation(Telemetry):
    def __init__(self):
        import tkinter as tk

        global layout
        import station_layout as layout

        self.root = tk.Tk()
        self.reset_data()
        self.session = self.serial_port = self.recorder = None
        self.is_connected = self.simulate_mode = self.closing = False
        self.editing = False
        self.pending = None
        self.ack = False
        self.pid_time = self.probe_start = 0
        self.mode = "姿态"
        self.manual = self.limit = None
        self.current_view = ""
        self._job = None
        self._refresh = Periodic(1 / 30)
        self._values = Periodic(0.1)
        self._samples = Periodic(0.02)
        self._metrics = Periodic(0.5)
        self.total = self.rate = self.frame_base = 0
        self.connected_at = self.rate_at = time.monotonic()
        self.last_failure = 0
        layout.build(self)
        self.switch("main")
        self.select_trace("姿态")
        self.log_message("选择串口并连接，或启动模拟查看仪表。")
        self._buttons()
        self._job = self.root.after(10, self._pump)

    def switch(self, view):
        if self.current_view:
            self.views[self.current_view].pack_forget()
        self.current_view = view
        self.views[view].pack(fill="both", expand=True, padx=18)
        layout.highlight(self.tabs, view)
        self._values.deadline = None
        self._refresh.deadline = None

    def show_main_view(self):
        self.switch("main")

    def show_tune_view(self):
        self.switch("tune")

    def select_trace(self, mode):
        self.mode = mode
        layout.highlight(self.modes, mode)
        layout.highlight(self.tune_modes, mode)
        self.set_range(True)
        self._values.deadline = None

    def set_range(self, auto=False):
        if auto:
            self.limit = None
            for field in self.bounds:
                field.delete(0, "end")
            return
        try:
            low, high = (float(e.get()) for e in self.bounds)
            if not -1e7 <= low < high <= 1e7 or high - low < 1e-6:
                raise ValueError()
            self.limit = low, high
        except ValueError:
            self.log_message("纵轴需要两个有效数字，下限须小于上限。", True)

    def pan(self, direction):
        if not direction or not self.history:
            self.manual = None
        else:
            span = float(self.span.get())
            end = self.history[-1][0]
            target = (self.manual if self.manual is not None else end) + direction * span * 0.5
            self.manual = max(self.history[0][0] + span, target)
            if self.manual >= end:
                self.manual = None
        self.pan_state.config(text="历史" if self.manual else "实时")

    def log_message(self, message, warn=False, *, notice=True):
        message = str(message).replace("\x00", "").strip()[:400]
        when = datetime.now().strftime("%H:%M:%S")
        log = self.log_text
        log.config(state="normal")
        log.insert("end", when + "   ", "when")
        log.insert("end", message + "\n", "problem" if warn else "normal")
        count = int(log.index("end-1c").split(".")[0])
        if count > 401:
            log.delete("1.0", f"{count - 400}.0")
        log.see("end")
        log.config(state="disabled")
        if notice:
            self.notice.config(text=message[:63], fg=layout.AMBER if warn else layout.MUTED)

    def clear_log(self):
        self.log_text.config(state="normal")
        self.log_text.delete("1.0", "end")
        self.log_text.config(state="disabled")

    def refresh_ports(self):
        try:
            from serial.tools.list_ports import comports

            self.port_entry.config(values=sorted(port.device for port in comports()))
        except (ImportError, OSError) as exc:
            self.log_message(f"串口枚举失败，请检查 pyserial 或手动输入端口。{exc}", True)

    def _buttons(self):
        online = self.session is not None and self.is_connected and not self.session.stop.is_set()
        busy = self.session is not None
        state = "normal" if online else "disabled"
        self.read_btn.config(state=state)
        self.probe.config(state=state)
        can_write = (
            online and self._last_pid and time.monotonic() - self.pid_time < 3 and not self.pending
        )
        self.write_btn.config(
            state="normal" if can_write else "disabled", bg=layout.CYAN if can_write else layout.TINT
        )
        for key in PID_FIELDS:
            getattr(self, key).config(
                state="disabled" if self.pending else "normal",
                disabledbackground=layout.BG,
                disabledforeground=layout.MUTED,
            )
        self.sim_btn.config(
            text="停止模拟" if self.simulate_mode else "启动模拟", state="disabled" if busy else "normal"
        )
        self.port_entry.config(state="disabled" if busy or self.simulate_mode else "normal")
        self.baud_box.config(state=self.port_entry.cget("state"))
        self.connect_btn.config(
            text="断开串口" if online else "取消连接" if busy else "连接串口",
            state="disabled" if self.simulate_mode else "normal",
            bg=layout.TINT if self.simulate_mode else layout.CYAN,
        )
        saving = self.recorder and self.recorder.stop.is_set()
        self.record_btn.config(
            state="normal" if self.is_connected and not saving else "disabled",
            fg=layout.PINK if self.recorder else layout.INK,
            text="正在保存" if saving else "●   停止记录" if self.recorder else "●   记录 CSV",
        )

    def _reset(self):
        self.reset_data()
        self.connected_at = self.rate_at = time.monotonic()
        self.rate = self.total = self.frame_base = 0
        self.pending = self.manual = None
        self.editing = False
        self.pid_time = self.probe_start = 0
        self.pan_state.config(text="实时")
        self.current_params_label.config(text="等待回读")
        self.tune_state.config(text="连接后先读取飞控参数", fg=layout.AMBER)
        self.probe_time.config(text="未读取")
        for name, default in zip(PID_FIELDS, RATE_DEFAULTS):
            field = getattr(self, name)
            field.delete(0, "end")
            field.insert(0, str(default))
        for field in self.diag_fields.values():
            field.config(text="—", fg=layout.INK)
        self._metrics.deadline = self._values.deadline = self._samples.deadline = None

    def toggle_simulate(self):
        if self.session:
            return
        if self.simulate_mode:
            self.disconnect_serial()
            return
        self._reset()
        self.is_connected = self.simulate_mode = True
        self.status_label.config(text="●  模拟数据", fg=layout.AMBER)
        self.log_message("模拟模式使用合成数据，串口和写入功能已关闭。")
        self.simulate(time.monotonic())
        self._buttons()

    def toggle_connection(self):
        if self.session:
            self.disconnect_serial()
            return
        self.connect_serial()

    def connect_serial(self):
        if self.session or self.simulate_mode:
            return
        try:
            port = self.port_entry.get().strip()
            baud = int(self.baud_box.get())
            if not port or not 1200 <= baud <= 3000000:
                raise ValueError()
        except ValueError:
            self.log_message("请选择串口并填写有效波特率。", True)
            return
        self._reset()
        self.session = SerialSession(port, baud)
        self.session.start()
        self.status_label.config(text="●  连接中", fg=layout.BLUE)
        self._buttons()

    def disconnect_serial(self):
        if self.session:
            self.session.close()
        if self.recorder:
            self.recorder.close()
        self.is_connected = self.simulate_mode = False
        self.status_label.config(text="●  未连接", fg=layout.MUTED)
        self._reset()
        self._buttons()
        self.log_message("已停止接收。")

    def _receive(self, now):
        session = self.session
        if not session:
            return
        if session.closed.is_set():
            self.session = None
            self.disconnect_serial()
            self.log_message(
                f"串口已断开，{session.error}" if session.error else "串口已关闭。", bool(session.error)
            )
            return
        if session.stop.is_set() or not session.opened.is_set():
            return
        if not self.is_connected:
            self.is_connected = True
            self.status_label.config(text="●  已连接", fg=layout.CYAN)
            self.log_message(f"{session.name} 已连接，等待有效数据。")
            self._buttons()
        self.total = session.frames
        for stamp, item in session.take():
            if now - stamp > 0.5:
                with session.lock:
                    session.dropped += 1
                continue
            if isinstance(item, bytes):
                if self.parse_ano_frame(item):
                    code = 3 if item[2] == 4 else item[2]
                    self.stamps[code] = stamp
                    if code == 3:
                        self.sample(stamp)
            else:
                self._text(item, stamp)

    def _text(self, line, stamp):
        if self.parse_pid_response(line):
            return
        if "Rejected:" in line:
            self.pending = None
            self.tune_state.config(text="写入被拒绝，请检查锁定状态和参数。", fg=layout.PINK)
            self.log_message(line, True)
            self._buttons()
            return
        if "Updated fc_rates" in line and self.pending and stamp >= self.pending[1]:
            self.ack = True
            self.log_message("飞控已接收整组命令，正在核对回读。")
        fields = re.findall(r"([a-z_]+)=(\d{1,10})\b", line)
        if fields and self.probe_start <= stamp <= self.probe_start + 2 and self.probe_start:
            allowed = set(self.diag_fields) | {
                "period_cycles",
                "mode",
                "armed",
                "nav",
                "heading",
                "hold_blocked",
            }
            for key, val in fields:
                if key in allowed:
                    self.diagnostics[key] = int(val)
            self._draw_status()
        self.log_message(line, notice=False)

    def _draw_status(self):
        status = self.diagnostics
        value = status.get("period_cycles")
        timed = ("max_cycles", "wake_max", "jitter_max", "response_max")
        for key, field in self.diag_fields.items():
            if key not in status:
                continue
            n = status[key]
            if key in timed:
                text = f"{125 * n / value:.1f} µs" if value else f"{n} cyc"
                alert = bool(value and n > value)
            else:
                text, alert = str(n), bool(n) and key != "imu_empty"
            field.config(text=text, fg=layout.AMBER if alert else layout.INK)
        complete = all(k in status for k in self.diag_fields) and bool(value)
        self.probe_time.config(
            text=datetime.now().strftime("%H:%M:%S") + ("  快照" if complete else "  部分字段"),
            fg=layout.CYAN if complete else layout.AMBER,
        )

    def _send(self, command):
        if self.session and self.is_connected:
            try:
                self.session.send(command)
                return True
            except OSError as exc:
                self.log_message(str(exc), True)
        return False

    def query_status(self):
        if self._send("fc_status\r\n"):
            self.probe_start = time.monotonic()
            self.diagnostics.clear()
            self.probe_time.config(text="等待读取")
            for field in self.diag_fields.values():
                field.config(text="—", fg=layout.MUTED)

    def mark_edit(self, event=None):
        self.editing = True
        self.tune_state.config(text="编辑中，自动回读不会覆盖输入。", fg=layout.AMBER)

    def restore(self):
        if self._last_pid and not self.pending:
            self.editing = False
            self._update_pid_display(*self._last_pid, force=True)

    def query_pid_params(self):
        if self._send("fc_show_rate_params\r\n"):
            self._pid_lines.clear()
            self.log_message("已请求飞控参数，编辑中的输入保持不变。")

    def _update_pid_display(self, *params, force=False):
        if not all(0 <= v <= 3.2767 for v in params[:9]) or not 1 <= params[9] <= 2000:
            return
        changed = self._last_pid != params
        self._last_pid = params
        self.pid_time = time.monotonic()
        if not hasattr(self, "current_params_label"):
            return
        values = [f"{n:.4f}" for n in params[:9]] + [f"{params[9]:.0f}"]
        expected = getattr(self, "pending", None)
        match = (
            expected
            and self.ack
            and tuple(round(n * 10000) for n in params[:9]) + (int(params[9]),) == expected[0]
        )
        if match:
            self.pending = None
            self.editing = False
            self._buttons()
            self.log_message("整组 PID 回读一致。")
        if not getattr(self, "editing", False) and (changed or match or force):
            for name, value in zip(PID_FIELDS, values):
                field = getattr(self, name)
                field.delete(0, "end")
                field.insert(0, value)
        rows = ["飞控回读"] + [
            term + "    " + "    ".join(values[i : i + 3])
            for term, i in zip(("Kp", "Ki", "Kd"), (0, 3, 6))
        ]
        self.current_params_label.config(text="\n".join(rows + [f"上限   {values[9]} °/s"]))
        if hasattr(self, "tune_state"):
            if not self.editing and not self.pending:
                self.tune_state.config(text="已收到飞控参数", fg=layout.CYAN)
            self._buttons()

    def send_tune_params(self):
        if self.pending or not self._last_pid:
            return
        try:
            cmd, scaled = rate_packet([getattr(self, k).get() for k in PID_FIELDS])
        except ValueError as exc:
            self.log_message(str(exc), True)
            return
        if time.monotonic() - self.pid_time >= 3:
            self.log_message("回读已过期，请先重新读取飞控参数。", True)
            return
        if self._send(cmd):
            self.ack = False
            self.pending = scaled, time.monotonic()
            self.tune_state.config(text="已发送，等待整组回读确认。", fg=layout.AMBER)
            self._buttons()
            self._send("fc_show_rate_params\r\n")

    def toggle_recording(self):
        if self.recorder:
            self.recorder.close()
        elif self.is_connected:
            from tkinter.filedialog import asksaveasfilename

            name = asksaveasfilename(
                parent=self.root,
                title="选择新的 CSV 文件",
                defaultextension=".csv",
                initialfile=datetime.now().strftime("moon-%Y%m%d-%H%M%S.csv"),
                filetypes=[("CSV", "*.csv")],
            )
            if name and self.is_connected:
                self.recorder = Recorder(name)
                self.record_start = time.monotonic()
                self.log_message("已开始记录，按姿态样本同步保存。")
        self._buttons()

    def _metrics_update(self, now):
        if now - self.rate_at >= 0.9:
            self.rate = round((self.total - self.frame_base) / (now - self.rate_at))
            self.frame_base, self.rate_at = self.total, now
        self.clock.config(text=datetime.now().strftime("%H:%M:%S"))
        last = max(self.stamps.values(), default=None)
        if self.simulate_mode:
            state = "仅模拟  ·  无串口输出"
        elif not self.is_connected:
            state = "等待连接"
        elif not last:
            state = "串口已打开  ·  等待 ANO 帧"
        else:
            state = f"{self.rate} 帧/s    ·    最新数据 {max(0, round(1000 * (now - last)))} ms 前"
        self.link_label.config(
            text=state, fg=layout.AMBER if last and now - last > 0.5 else layout.MUTED
        )
        s = self.session
        line = f"校验或格式异常 {s.rejected}    界面丢弃 {s.dropped}" if s else "Moon Flight   /   ANO"
        if self.recorder:
            line += f"     CSV  {self.recorder.count} 行"
        self.counter.config(text=line)
        if self.probe_start and now - self.probe_start > 2:
            if not self.diagnostics:
                self.probe_time.config(text="读取超时，请重试", fg=layout.AMBER)
            self.probe_start = 0
        if self.is_connected and self._last_pid and now - self.pid_time >= 3 and not self.pending:
            self.write_btn.config(state="disabled", bg=layout.TINT)
            self.tune_state.config(text="回读已过期，请重新读取。", fg=layout.AMBER)
        if self.pending and now - self.pending[1] > 3:
            self.pending = None
            self.tune_state.config(text="未确认写入，请重新读取。", fg=layout.PINK)
            self.log_message("未收到匹配的整组参数。请核对固件版本和飞控回读。", True)
            self._buttons()

    def _attitude(self, now):
        a = self.euler_angles
        self.craft.render((a["roll"], a["pitch"], a["yaw"]), self.fresh(3, now))

    def update_display(self, now=None, *, render_attitude=True):
        now = time.monotonic() if now is None else now
        if self.current_view == "log":
            return
        if self.current_view == "tune":
            if self.manual is not None and self.history and self.manual < self.history[0][0]:
                self.pan(0)
            self.tune_plot.render(
                self.history, self.mode, float(self.span.get()), self.manual or now, self.limit
            )
            return
        if render_attitude:
            self._attitude(now)
        att = self.fresh(3, now)
        self.att_state.config(
            text="相对航向" if att else "姿态未更新", fg=layout.MUTED if att else layout.AMBER
        )
        for item, key in zip(self.angles, ("roll", "pitch", "yaw")):
            item.config(text=f"{self.euler_angles[key]:+.1f}°" if att else "—")
        for i, item in enumerate(self.imu_labels):
            v = self.imu_raw["acc" if i < 3 else "gyro"][i % 3]
            item.config(text=(f"{v:.3f}" if i < 3 else f"{v:.1f}") if self.fresh(1, now) else "—")
        gps = self.gps_data
        fix = gps["fix_sta"] if self.fresh(48, now) else 0
        xy = fix in (2, 3, 4)
        z = fix in (3, 4)
        self.gps_fix_label.config(
            text=GPS_FIX_LABELS.get(fix, "未知"), fg=layout.CYAN if z else layout.MUTED
        )
        self.gps_snum_label.config(text=str(gps["s_num"]) if self.fresh(48, now) else "—")
        self.gps_lat_label.config(text=f"{gps['lat'] / 1e7:.6f} °" if xy else "—")
        self.gps_lng_label.config(text=f"{gps['lng'] / 1e7:.6f} °" if xy else "—")
        self.gps_alt_label.config(text=f"{gps['alt_gps'] / 1000:.1f} m" if z else "—")
        self.gps_speed.config(
            text=f"{math.hypot(gps['n_spe'], gps['e_spe']) / 100:.2f} m/s" if xy else "—"
        )
        self.gps_vertical.config(text=f"{-gps['d_spe'] / 100:+.2f} m/s" if z else "—")
        bar = self.sensor_data
        valid = self.fresh(2, now) and not bar["bar_sta"]
        blank = "无效" if self.fresh(2, now) else "—"
        self.alt_label.config(text=f"{bar['alt_bar'] / 100:.2f} m" if valid else blank)
        self.temp_label.config(text=f"{bar['temp']:.1f} °C" if valid else blank)
        rc = self.fresh(64, now)
        self.rc.render(self.rc_channels, rc, self.fresh(65, now))
        throttle = min(100, max(0, round((self.rc_channels[2] + 1000) / 20)))
        self.rc_label.config(text=f"油门  {throttle} %" if rc else "等待通道数据")
        self.plot.render(self.history, self.mode, 10, now)

    def step(self, now):
        self._receive(now)
        if self.recorder and not self.recorder.worker.is_alive():
            r, self.recorder = self.recorder, None
            self.log_message(
                f"记录失败，{r.error}" if r.error else f"已保存 {r.count} 行至 {r.path.name}",
                bool(r.error),
            )
            self._buttons()
        if self.is_connected and self._samples.due(now):
            if self.simulate_mode:
                self.simulate(now)
            if self.simulate_mode or not self.fresh(3, now):
                self.sample(now)
        if self.current_view == "main" and self._refresh.due(now):
            self._attitude(now)
        if self._values.due(now):
            self.update_display(now, render_attitude=False)
        if self._metrics.due(now):
            self._metrics_update(now)

    def _pump(self):
        self._job = None
        try:
            self.step(time.monotonic())
        except Exception as exc:  # noqa: BLE001 - keep the single Tk timer alive and report the failure
            now = time.monotonic()
            if now - self.last_failure >= 1:
                self.log_message(f"界面更新异常 {type(exc).__name__}  {exc}", True)
                self.last_failure = now
        finally:
            if not self.closing:
                self._job = self.root.after(8 if self.is_connected else 40, self._pump)

    def on_close(self):
        if self.closing:
            return
        self.closing = True
        if self._job:
            self.root.after_cancel(self._job)
            self._job = None
        if self.session:
            self.session.close()
        if self.recorder:
            self.recorder.close()
        self.root.destroy()

    def run(self):
        self.root.mainloop()


if __name__ == "__main__":
    app = DroneGroundStation()
    if "--demo" in sys.argv:
        app.toggle_simulate()
    app.run()

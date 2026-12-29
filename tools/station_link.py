"""Serial I/O, ANO framing and recording. No GUI imports or worker-to-Tk calls."""

import csv
import math
import queue
import struct
import threading
import time
from collections import deque
from decimal import Decimal, InvalidOperation
from pathlib import Path
from typing import ClassVar

# 0x30 的定位类型直接沿用 UBX-NAV-PVT fixType。
GPS_FIX_LABELS = {0: "无定位", 1: "航位推算", 2: "2D定位", 3: "3D定位", 4: "GNSS+推算", 5: "仅授时"}
RATE_DEFAULTS = (0.0017, 0.0017, 0.0025, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 360)
PID_FIELDS = tuple(
    f"{gain}_{axis}" for gain in ("kp", "ki", "kd") for axis in ("roll", "pitch", "yaw")
) + ("rate_limit",)


def ano_verify_checksum(frame):
    if len(frame) < 6 or frame[:2] != b"\xaa\xff" or len(frame) != frame[3] + 6:
        return False
    total = cumulative = 0
    for byte in frame[:-2]:
        total += byte
        cumulative += total
    return (total & 255, cumulative & 255) == (frame[-2], frame[-1])


class AnoStream:
    """串口混合流。返回通过校验的 ANO 帧(bytes)及完整文本行(str)。"""

    HEADER = b"\xaa\xff"
    LENGTHS: ClassVar = {1: 13, 2: 14, 3: 7, 4: 9, 0x30: 23, 0x40: 20, 0x41: 8, 0xF1: 20, 0xF4: 20}

    def __init__(self):
        self.rejected = 0
        self.buffer = bytearray()
        self.text = bytearray()
        self.wait_since = None

    def _drop_bad(self, count):
        # 错帧有可能吞掉后续帧头的一部分。优先保留后续 AA FF 或末尾的 AA。
        self.rejected += 1
        pos = self.buffer.find(self.HEADER, 1, count + 1)
        if pos < 0:
            pos = count - (count > 1 and self.buffer[count - 1] == 0xAA)
        del self.buffer[:pos]

    def feed(self, data, now=None):
        now = time.monotonic() if now is None else now
        events = []
        buf = self.buffer
        if self.wait_since is not None and now - self.wait_since >= 0.25:
            self._drop_bad(len(buf))
            self.wait_since = None
        buf.extend(data)
        while buf:
            header = buf.find(self.HEADER)
            if header != 0:
                # 只在帧外找换行。单独的 AA 可能是下一批数据的帧头。
                end = header if header > 0 else len(buf) - (buf[-1] == 0xAA)
                if end:
                    self.text.extend(buf[:end])
                    del buf[:end]
                    lines = self.text.split(b"\n")
                    self.text = lines.pop()[-2048:]
                    for raw in lines:
                        line = raw.decode("utf-8", errors="replace").strip()
                        if line:
                            events.append(line)
                    self.wait_since = None
                    continue
            if len(buf) >= 4:
                size = buf[3] + 6
                # 最长已支持的载荷为 23 字节。过大的未知长度可能来自连续两个帧头。
                if buf[3] > 64 or buf[3] != self.LENGTHS.get(buf[2], buf[3]):
                    self._drop_bad(min(len(buf), size))
                    self.wait_since = None
                    continue
                if len(buf) >= size:
                    frame = bytes(buf[:size])
                    if ano_verify_checksum(frame):
                        events.append(frame)
                        del buf[:size]
                    else:
                        self._drop_bad(size)
                    self.wait_since = None
                    continue
            if self.wait_since is None:
                self.wait_since = now
            break
        return events


def decode_rate_pid(frame):
    """F1 兼容百分之一精度，F4 使用万分之一。末项为整数 deg/s。"""
    if not ano_verify_checksum(frame) or frame[2] not in (0xF1, 0xF4) or frame[3] != 20:
        raise ValueError("PID 数据帧无效")
    values = struct.unpack_from("<10h", frame, 4)
    scale = 10000 if frame[2] == 0xF4 else 100
    return tuple(v / scale for v in values[:9]) + (values[9],)


def rate_commands(fields):
    """发送前校验全部输入，禁止把越界值或额外命令拼进串口。"""
    try:
        if len(fields) != 10 or any(len(text) > 20 for text in fields):
            raise ValueError("参数长度无效")
        gains = [Decimal(value.strip()) for value in fields[:9]]
        limit = Decimal(fields[9].strip())
    except (InvalidOperation, IndexError) as exc:
        raise ValueError("请填写完整的数字参数") from exc
    if any(
        not v.is_finite() or not 0 <= v <= Decimal("3.2767") or v != v.quantize(Decimal("0.0001"))
        for v in gains
    ):
        raise ValueError("增益范围 0 至 3.2767，最多四位小数")
    if not limit.is_finite() or not 1 <= limit <= 2000 or limit != int(limit):
        raise ValueError("角速度上限须为 1 至 2000 的整数")
    values = [f"{v:.4f}" for v in gains]
    commands = [
        f"fc_set_rate_{k} {' '.join(values[i : i + 3])}\r\n"
        for k, i in zip(("kp", "ki", "kd"), (0, 3, 6))
    ]
    return commands + [f"fc_set_rate_limit {int(limit)}\r\n"]


def rate_packet(fields):
    """一条命令发送整组参数，包含两字节 ANO 累加校验。"""
    rate_commands(fields)  # 与旧版单项命令共用边界检查
    values = tuple(int(Decimal(x.strip()) * 10000) for x in fields[:9]) + (int(Decimal(fields[9])),)
    body = "".join(f"{n:05d}" for n in values)
    total = check = 0
    for digit in body.encode("ascii"):
        total += digit
        check += total
    return f"fc_rates {body}{total % 256:03d}{check % 256:03d}\r\n", values


class SerialSession:
    """A fresh instance owns each connection, including its queue, commands and parser."""

    def __init__(self, name, baud, opener=None):
        self.name, self.baud, self.opener = name, baud, opener
        self.stop = threading.Event()
        self.opened = threading.Event()
        self.closed = threading.Event()
        self.tx = queue.Queue(4)
        self.events = deque(maxlen=512)
        self.lock = threading.Lock()
        self.dropped = self.frames = self.rejected = 0
        self.error = ""
        self.worker = threading.Thread(target=self._run, daemon=True, name="moon-serial")

    def start(self):
        self.worker.start()

    def send(self, cmd):
        if not self.opened.is_set() or self.closed.is_set() or self.stop.is_set():
            raise OSError("串口未连接")
        try:
            self.tx.put_nowait(cmd.encode("ascii"))
        except queue.Full:
            raise OSError("命令队列已满，请稍后再试") from None

    def close(self):
        self.stop.set()

    def _publish(self, items, now):
        with self.lock:
            for item in items:
                if len(self.events) == self.events.maxlen:
                    self.dropped += 1
                if isinstance(item, bytes):
                    self.frames += 1
                self.events.append((now, item))

    def take(self, limit=96):
        # Do not spend animator time replaying an old backlog after a modal dialog.
        with self.lock:
            while len(self.events) > limit:
                self.events.popleft()
                self.dropped += 1
            items = list(self.events)
            self.events.clear()
        return items

    def _run(self):
        port = None
        try:
            if self.opener is None:
                import serial

                self.opener = serial.Serial
            port = self.opener(self.name, self.baud, timeout=0.012, write_timeout=0.2)
            stream = AnoStream()
            next_write = 0
            self.opened.set()
            while not self.stop.is_set():
                if not port.is_open:
                    raise OSError("串口已关闭")
                if time.monotonic() >= next_write and not self.tx.empty():
                    cmd = self.tx.get_nowait()
                    if not self.stop.is_set() and port.write(cmd) != len(cmd):
                        raise OSError("串口写入不完整，请重新读取参数")
                    next_write = time.monotonic() + 0.07
                block = port.read(min(port.in_waiting, 2048) or 1)
                now = time.monotonic()
                items = stream.feed(block, now)
                self.rejected = stream.rejected
                if items:
                    self._publish(items, now)
        except (OSError, ValueError, ImportError, AttributeError, RuntimeError) as exc:
            if not self.stop.is_set():
                self.error = str(exc) or type(exc).__name__
        finally:
            try:
                if port is not None:
                    port.close()
            except (OSError, ValueError, ImportError, AttributeError, RuntimeError) as exc:
                self.error = self.error or str(exc)
            self.closed.set()


class Recorder:
    """Append snapshots outside the Tk thread. Never overwrite an existing log."""

    HEADER = (
        "timestamp",
        "roll",
        "pitch",
        "yaw",
        "acc_x",
        "acc_y",
        "acc_z",
        "gyro_x",
        "gyro_y",
        "gyro_z",
        "shock",
        *(f"CH{i}" for i in range(1, 15)),
        "baro_cm",
        "gps_fix",
        "latitude",
        "longitude",
        "source",
    )

    def __init__(self, path):
        self.path = Path(path)
        self.rows = queue.Queue(512)
        self.stop = threading.Event()
        self.error = ""
        self.count = 0
        self.worker = threading.Thread(target=self._write, name="moon-csv")
        self.worker.start()

    def put(self, row):
        if not self.stop.is_set():
            try:
                self.rows.put_nowait(row)
            except queue.Full:
                self.error = "磁盘写入滞后，已停止记录"
                self.close()

    def close(self):
        self.stop.set()

    def _write(self):
        try:
            with self.path.open("x", encoding="utf-8", newline="") as output:
                writer = csv.writer(output)
                writer.writerow(self.HEADER)
                while not self.stop.is_set() or not self.rows.empty():
                    try:
                        row = self.rows.get(timeout=0.1)
                    except queue.Empty:
                        continue
                    writer.writerow(row)
                    self.count += 1
                    if self.count % 50 == 0:
                        output.flush()
        except (OSError, ValueError, csv.Error) as exc:
            self.error = str(exc)
        finally:
            self.stop.set()


class Periodic:
    """Monotonic deadlines. Skip missed work after stalls instead of catching up."""

    def __init__(self, period):
        self.period = period
        self.deadline = None
        self.skipped = 0

    def due(self, now):
        if self.deadline is None:
            self.deadline = now + self.period
            return True
        if now < self.deadline:
            return False
        lost = max(0, math.floor((now - self.deadline) / self.period))
        self.skipped += lost
        self.deadline += (lost + 1) * self.period
        if self.deadline <= now:  # rounding at a whole multiple, e.g. 30 ms
            self.deadline += self.period
            self.skipped += 1
        return True

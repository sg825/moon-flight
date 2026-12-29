#!/usr/bin/env python3
"""
飞行数据回放工具
用于回放和分析之前记录的飞行数据
"""

import tkinter as tk
from tkinter import ttk, filedialog, scrolledtext
import csv
import math
import time
from bisect import bisect_right
from statistics import fmean
from datetime import datetime
import os

REQUIRED = ('timestamp', 'roll', 'pitch', 'yaw')
LEGACY = {'时间(s)': 'timestamp', '时间戳': 'timestamp', 'time': 'timestamp',
          'roll(°)': 'roll', 'pitch(°)': 'pitch', 'yaw(°)': 'yaw',
          **{f'acc{a}(g)': f'acc_{a}' for a in 'xyz'},
          **{f'gyro{a}(°/s)': f'gyro_{a}' for a in 'xyz'}}
IMU = tuple(f'{sensor}_{a}' for sensor in ('acc', 'gyro') for a in 'xyz')


def _number(value):
    try:
        n = float(value)
        return n if math.isfinite(n) else None
    except (TypeError, ValueError):
        return None


def read_recording(filename):
    """兼容旧版带单位的 CSV 和新版 Recorder。可选传感器缺失时保留姿态。"""
    rows, skipped = [], 0
    with open(filename, encoding='utf-8-sig', newline='') as csvfile:
        reader = csv.DictReader(csvfile)
        names = [name.strip().lower() for name in reader.fieldnames or ()]
        reader.fieldnames = [LEGACY.get(name, name) for name in names]
        if not all(reader.fieldnames.count(key) == 1 for key in REQUIRED):
            raise ValueError('需要唯一的时间、横滚、俯仰、偏航四列')
        for raw in reader:
            row = {key: _number(raw.get(key)) for key in REQUIRED + IMU}
            if (any(row[key] is None for key in REQUIRED)
                    or (rows and row['timestamp'] < rows[-1]['timestamp'])):
                skipped += 1
                continue
            rows.append(row)
    if not rows:
        raise ValueError('未找到有效的姿态记录')
    return rows, skipped

class DataPlayer:
    def __init__(self):
        self.data = []
        self.current_index = 0
        self.is_playing = False
        self.play_speed = 1.0
        self._timer = None
        self._position = 0.0
        self.time_data = []

        self.setup_gui()

    def setup_gui(self):
        """设置GUI界面"""
        import matplotlib.pyplot as plt
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        plt.rcParams['font.sans-serif'] = ['SimHei', 'Microsoft YaHei', 'Arial Unicode MS']
        plt.rcParams['axes.unicode_minus'] = False
        self.root = tk.Tk()
        self.root.title("飞行数据回放工具")
        self.root.geometry("1200x800")

        # 设置中文字体
        default_font = ('Microsoft YaHei', 9)
        self.root.option_add('*Font', default_font)

        # 主框架
        main_frame = ttk.Frame(self.root)
        main_frame.pack(fill=tk.BOTH, expand=True, padx=10, pady=10)

        # 控制区域
        control_frame = ttk.LabelFrame(main_frame, text="控制面板")
        control_frame.pack(fill=tk.X, pady=(0, 10))

        # 文件选择
        ttk.Button(control_frame, text="打开数据文件", command=self.load_data_file).grid(row=0, column=0, padx=5, pady=5)
        self.file_label = ttk.Label(control_frame, text="未选择文件")
        self.file_label.grid(row=0, column=1, padx=5, pady=5, sticky='w')

        # 播放控制
        ttk.Button(control_frame, text="播放/暂停", command=self.toggle_playback).grid(row=0, column=2, padx=5, pady=5)
        ttk.Button(control_frame, text="停止", command=self.stop_playback).grid(row=0, column=3, padx=5, pady=5)

        # 速度控制
        ttk.Label(control_frame, text="播放速度:").grid(row=0, column=4, padx=5, pady=5)
        self.speed_var = tk.StringVar(value="1.0")
        speed_combo = ttk.Combobox(control_frame, textvariable=self.speed_var,
                                  values=["0.25", "0.5", "1.0", "2.0", "4.0"], width=5, state="readonly")
        speed_combo.grid(row=0, column=5, padx=5, pady=5)
        speed_combo.bind('<<ComboboxSelected>>', self.update_play_speed)

        # 进度条
        self.progress_var = tk.DoubleVar()
        self.progress_scale = ttk.Scale(control_frame, from_=0, to=100, variable=self.progress_var,
                                       orient=tk.HORIZONTAL, command=self.seek_data)
        self.progress_scale.grid(row=1, column=0, columnspan=6, sticky='ew', padx=5, pady=5)

        # 数据显示区域
        display_frame = ttk.Frame(main_frame)
        display_frame.pack(fill=tk.BOTH, expand=True)

        # 左侧：数据显示
        left_frame = ttk.Frame(display_frame)
        left_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 5))

        # 当前数据显示
        data_frame = ttk.LabelFrame(left_frame, text="当前数据")
        data_frame.pack(fill=tk.X, pady=(0, 10))

        # 姿态角
        ttk.Label(data_frame, text="姿态角:").grid(row=0, column=0, sticky='w', padx=5, pady=2)
        self.roll_label = ttk.Label(data_frame, text="Roll: 0.00°", font=('Courier', 12))
        self.roll_label.grid(row=1, column=0, sticky='w', padx=10, pady=2)
        self.pitch_label = ttk.Label(data_frame, text="Pitch: 0.00°", font=('Courier', 12))
        self.pitch_label.grid(row=2, column=0, sticky='w', padx=10, pady=2)
        self.yaw_label = ttk.Label(data_frame, text="Yaw: 0.00°", font=('Courier', 12))
        self.yaw_label.grid(row=3, column=0, sticky='w', padx=10, pady=2)

        # 飞行状态
        ttk.Label(data_frame, text="数据状态:").grid(row=4, column=0, sticky='w', padx=5, pady=(10, 2))
        self.status_label = ttk.Label(data_frame, text="等待数据加载", font=('Courier', 10))
        self.status_label.grid(row=5, column=0, columnspan=3, sticky='w', padx=10, pady=1)

        # 传感器数据
        ttk.Label(data_frame, text="传感器数据:").grid(row=8, column=0, columnspan=3, sticky='w', padx=5, pady=(10, 2))
        self.acc_labels = []
        self.gyro_labels = []

        ttk.Label(data_frame, text="加速度计 (g):").grid(row=9, column=0, columnspan=3, sticky='w', padx=10, pady=1)
        for i, axis in enumerate(['X', 'Y', 'Z']):
            label = ttk.Label(data_frame, text=f"A{axis}: 0.000", font=('Courier', 9))
            label.grid(row=10, column=i, sticky='w', padx=5, pady=1)
            self.acc_labels.append(label)

        ttk.Label(data_frame, text="陀螺仪 (°/s):").grid(row=11, column=0, columnspan=3, sticky='w', padx=10, pady=1)
        for i, axis in enumerate(['X', 'Y', 'Z']):
            label = ttk.Label(data_frame, text=f"G{axis}: 0.000", font=('Courier', 9))
            label.grid(row=12, column=i, sticky='w', padx=5, pady=1)
            self.gyro_labels.append(label)

        # 右侧：图形显示
        right_frame = ttk.Frame(display_frame)
        right_frame.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True, padx=(5, 0))

        # 姿态角曲线
        fig = plt.figure(figsize=(10, 6))
        self.ax = fig.add_subplot(111)
        self.canvas = FigureCanvasTkAgg(fig, right_frame)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        # 初始化曲线
        self.current_line = None

        # 底部信息
        info_frame = ttk.LabelFrame(main_frame, text="文件信息")
        info_frame.pack(fill=tk.X, pady=(10, 0))

        self.info_text = scrolledtext.ScrolledText(info_frame, height=6, wrap=tk.WORD)
        self.info_text.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

    def load_data_file(self):
        """加载数据文件"""
        if self.is_playing:
            self.toggle_playback()
        filename = filedialog.askopenfilename(
            title="选择数据文件",
            filetypes=[("CSV文件", "*.csv"), ("所有文件", "*.*")]
        )

        if filename:
            try:
                rows, skipped = read_recording(filename)
                self.data = rows
                self.time_data = [row['timestamp'] - rows[0]['timestamp'] for row in rows]
                self.current_line = None
                self.progress_scale.config(to=len(rows)-1)
                self.stop_playback()
                self.file_label.config(text=os.path.basename(filename))
                self.plot_data()
                self.show_file_info(filename)
                self.info_text.insert(tk.END, f"有效记录 {len(rows)} 条，跳过异常记录 {skipped} 条\n")

            except Exception as e:
                self.info_text.insert(tk.END, f"加载文件失败: {e}\n")

    def show_file_info(self, filename):
        """显示文件信息"""
        try:
            file_size = os.path.getsize(filename)
            file_time = datetime.fromtimestamp(os.path.getmtime(filename))

            self.info_text.insert(tk.END, f"文件大小: {file_size:,} 字节\n")
            self.info_text.insert(tk.END, f"创建时间: {file_time.strftime('%Y-%m-%d %H:%M:%S')}\n")

            if self.data:
                # 计算时间范围
                start_time = float(self.data[0]['timestamp'])
                end_time = float(self.data[-1]['timestamp'])
                duration = end_time - start_time

                self.info_text.insert(tk.END, f"记录时长: {duration:.1f} 秒\n")
                if duration > 0:
                    self.info_text.insert(tk.END, f"平均采样率 {(len(self.data)-1)/duration:.1f} Hz\n")

                # 显示数据统计
                self.show_data_statistics()

        except Exception as e:
            self.info_text.insert(tk.END, f"获取文件信息失败: {e}\n")

    def show_data_statistics(self):
        """显示数据统计信息"""
        try:
            # 提取数据
            roll_values = [float(row['roll']) for row in self.data]
            pitch_values = [float(row['pitch']) for row in self.data]
            yaw_values = [float(row['yaw']) for row in self.data]

            self.info_text.insert(tk.END, "\n姿态角统计:\n")
            for name, values in [('Roll', roll_values), ('Pitch', pitch_values), ('Yaw', yaw_values)]:
                self.info_text.insert(tk.END, f"{name} 最小值 {min(values):.1f}°  最大值 {max(values):.1f}°  平均值 {fmean(values):.1f}°\n")

        except Exception as e:
            self.info_text.insert(tk.END, f"数据统计失败: {e}\n")

    def toggle_playback(self):
        """切换播放/暂停状态"""
        if not self.data:
            return

        if self.is_playing:
            self._position = self._playhead()
            self.is_playing = False
            self._cancel_timer()
        else:
            if self._position >= self.time_data[-1]:
                self._position = 0.0
            self._anchor = time.monotonic()
            self.is_playing = True
            self.play_data()

    def _cancel_timer(self):
        if self._timer is not None:
            self.root.after_cancel(self._timer)
            self._timer = None

    def _playhead(self):
        return self._position + (time.monotonic() - self._anchor) * self.play_speed

    def play_data(self):
        """保持一个回调，界面延迟时直接定位到记录时间对应的最新帧。"""
        self._timer = None
        if not self.is_playing or not self.data:
            return

        self.current_index = max(0, bisect_right(self.time_data, self._playhead() + 1e-9) - 1)
        self.progress_var.set(self.current_index)
        self.update_display()
        if self.current_index == len(self.data) - 1:
            self._position = self.time_data[-1]
            self.is_playing = False
            return
        remaining = (self.time_data[self.current_index + 1] - self._playhead()) / self.play_speed
        delay = max(1, math.ceil(min(remaining, 1.0) * 1000 - 1e-6))
        self._timer = self.root.after(delay, self.play_data)

    def stop_playback(self):
        """停止播放"""
        self.is_playing = False
        self._cancel_timer()
        self._position = 0.0
        self.current_index = 0
        self.progress_var.set(0)
        self.update_display()

    def seek_data(self, value):
        """跳转到指定位置"""
        if self.data:
            self.current_index = max(0, min(int(float(value)), len(self.data) - 1))
            self._position = self.time_data[self.current_index]
            if self.is_playing:
                self._cancel_timer()
                self._anchor = time.monotonic()
                self.play_data()
            else:
                self.update_display()

    def update_play_speed(self, event=None):
        """更新播放速度"""
        if self.is_playing:
            self._position = self._playhead()
            self._cancel_timer()
        speed = _number(self.speed_var.get())
        self.play_speed = speed if speed in (0.25, 0.5, 1, 2, 4) else 1.0
        if self.is_playing:
            self._anchor = time.monotonic()
            self.play_data()

    def update_display(self):
        """更新数据显示"""
        if not self.data or self.current_index >= len(self.data):
            return

        row = self.data[self.current_index]

        # 更新姿态角
        self.roll_label.config(text=f"Roll:  {float(row['roll']):7.2f}°")
        self.pitch_label.config(text=f"Pitch: {float(row['pitch']):7.2f}°")
        self.yaw_label.config(text=f"Yaw:   {float(row['yaw']):7.2f}°")

        # 更新状态
        self.status_label.config(text=f"数据点: {self.current_index + 1} / {len(self.data)}")

        # 更新传感器数据
        for i, axis in enumerate(['x', 'y', 'z']):
            acc_key = f'acc_{axis}'
            gyro_key = f'gyro_{axis}'

            acc = '—' if row[acc_key] is None else f"{row[acc_key]:7.3f}"
            gyro = '—' if row[gyro_key] is None else f"{row[gyro_key]:7.3f}"
            self.acc_labels[i].config(text=f"A{axis.upper()}: {acc}")
            self.gyro_labels[i].config(text=f"G{axis.upper()}: {gyro}")
        if self.current_line is not None:
            self.current_line.set_xdata([self.time_data[self.current_index]] * 2)
            self.canvas.draw_idle()

    def plot_data(self):
        """绘制数据曲线"""
        if not self.data:
            return

        self.ax.clear()

        # 准备数据
        time_values = self.time_data
        roll_values = []
        pitch_values = []
        yaw_values = []

        for row in self.data:
            roll_values.append(float(row['roll']))
            pitch_values.append(float(row['pitch']))
            yaw_values.append(float(row['yaw']))

        # 绘制曲线
        self.ax.plot(time_values, roll_values, 'r-', label='Roll', linewidth=2)
        self.ax.plot(time_values, pitch_values, 'g-', label='Pitch', linewidth=2)
        self.ax.plot(time_values, yaw_values, 'b-', label='Yaw', linewidth=2)

        # 绘制当前位置线
        if self.current_index < len(time_values):
            current_time = time_values[self.current_index]
            self.current_line = self.ax.axvline(x=current_time, color='black', linestyle='--', alpha=0.8)

        # 设置图形属性
        self.ax.set_xlabel('时间 (秒)')
        self.ax.set_ylabel('角度 (度)')
        self.ax.set_title('飞行姿态角曲线')
        self.ax.legend()
        self.ax.grid(True, alpha=0.3)
        self.ax.set_ylim([-180, 180])

        self.canvas.draw()

    def run(self):
        """运行数据播放器"""
        self.info_text.insert(tk.END, "飞行数据回放工具启动\n")
        self.info_text.insert(tk.END, "请打开一个数据文件开始分析\n")
        self.root.mainloop()

if __name__ == "__main__":
    try:
        app = DataPlayer()
        app.run()
    except Exception as e:
        print(f"启动失败: {e}")
        print("请确保已安装以下库:")
        print("pip install numpy matplotlib")

import math
import tkinter as tk
from collections import deque


class DroneTelemetry:
    """Responsive pitch/roll/yaw dashboard. Call update() on the Tk main thread."""

    BG = '#10151d'
    CARD = '#1b2430'
    GRID = '#344252'
    TEXT = '#e8f0f8'
    MUTED = '#9aabbc'
    PITCH = '#5fd6ff'
    ROLL = '#ffb74d'
    YAW = '#39d98a'

    AXES = (
        ('Pitch', PITCH, 90),
        ('Roll', ROLL, 90),
        ('Yaw', YAW, 180),
    )

    def __init__(self, root):
        self.root = root
        self.max_points = 60
        self.pitch_history = deque(maxlen=self.max_points)
        self.roll_history = deque(maxlen=self.max_points)
        self.yaw_history = deque(maxlen=self.max_points)
        self.dt_history = deque(maxlen=self.max_points)
        self.imu_dt = 0.01
        self.pitch = 0.0
        self.roll = 0.0
        self.yaw = 0.0
        self._redraw_pending = False

        root.configure(bg=self.BG)
        for column in range(len(self.AXES)):
            root.columnconfigure(column, weight=1, uniform='attitude')
        root.rowconfigure(1, weight=1)
        root.rowconfigure(2, weight=1)

        tk.Label(root, text='FLIGHT ATTITUDE', font=('DejaVu Sans', 13, 'bold'),
                 fg=self.TEXT, bg=self.BG, anchor='w').grid(
                     row=0, column=0, columnspan=len(self.AXES), sticky='ew',
                     padx=14, pady=(12, 5))

        self.canvases = {}
        self.readouts = {}
        for column, (name, color, _limit) in enumerate(self.AXES):
            card = tk.Frame(root, bg=self.CARD, highlightbackground=self.GRID,
                            highlightthickness=1)
            card.grid(row=1, column=column, sticky='nsew',
                      padx=(12 if column == 0 else 5,
                            12 if column == len(self.AXES) - 1 else 5), pady=6)
            card.columnconfigure(0, weight=1)
            card.rowconfigure(2, weight=1)
            tk.Label(card, text=name.upper(), fg=self.MUTED, bg=self.CARD,
                     font=('DejaVu Sans', 10, 'bold')).grid(row=0, column=0, pady=(10, 0))
            value = tk.Label(card, text='+0.0°', fg=color, bg=self.CARD,
                             font=('DejaVu Sans', 23, 'bold'))
            value.grid(row=1, column=0, pady=(0, 2))
            self.readouts[name] = value
            canvas = tk.Canvas(card, width=190, height=145, bg=self.CARD,
                               highlightthickness=0)
            canvas.grid(row=2, column=0, sticky='nsew', padx=8, pady=(0, 8))
            canvas.bind('<Configure>', self._schedule_redraw)
            self.canvases[name] = canvas

        for column, (name, color, limit) in enumerate(self.AXES):
            card = tk.Frame(root, bg=self.CARD, highlightbackground=self.GRID,
                            highlightthickness=1)
            card.grid(row=2, column=column, sticky='nsew',
                      padx=(12 if column == 0 else 5,
                            12 if column == len(self.AXES) - 1 else 5), pady=(5, 12))
            card.columnconfigure(0, weight=1)
            card.rowconfigure(1, weight=1)
            tk.Label(card, text=f'{name.upper()} HISTORY  ·  ±{limit}°', fg=self.MUTED,
                     bg=self.CARD, font=('DejaVu Sans', 9, 'bold'),
                     anchor='w').grid(row=0, column=0, sticky='ew', padx=12, pady=(10, 0))
            canvas = tk.Canvas(card, width=190, height=125, bg=self.CARD,
                               highlightthickness=0)
            canvas.grid(row=1, column=0, sticky='nsew', padx=6, pady=(2, 8))
            canvas.bind('<Configure>', self._schedule_redraw)
            self.canvases[name + 'History'] = canvas

        # IMU Timing Monitor
        timing_card = tk.Frame(
            root,
            bg=self.CARD,
            highlightbackground=self.GRID,
            highlightthickness=1
        )
        timing_card.grid(
            row=3, column=0, columnspan=len(self.AXES),
            sticky='nsew', padx=12, pady=(2, 12)
        )

        timing_card.columnconfigure(0, weight=1)
        timing_card.columnconfigure(1, weight=1)
        timing_card.columnconfigure(2, weight=2)
        timing_card.rowconfigure(1, weight=1)

        tk.Label(
            timing_card,
            text='IMU TIMING MONITOR',
            fg=self.MUTED,
            bg=self.CARD,
            font=('DejaVu Sans', 10, 'bold')
        ).grid(row=0, column=0, columnspan=3,
               sticky='w', padx=14, pady=(10, 5))

        # Current sample interval
        dt_frame = tk.Frame(timing_card, bg=self.CARD)
        dt_frame.grid(row=1, column=0, sticky='nsew', padx=14, pady=5)

        tk.Label(
            dt_frame, text='SAMPLE INTERVAL',
            fg=self.MUTED, bg=self.CARD,
            font=('DejaVu Sans', 8, 'bold')
        ).pack(anchor='w')

        self.dt_readout = tk.Label(
            dt_frame, text='10.00 ms',
            fg=self.PITCH, bg=self.CARD,
            font=('DejaVu Sans', 23, 'bold')
        )
        self.dt_readout.pack(anchor='w')

        # Calculated sampling frequency
        freq_frame = tk.Frame(timing_card, bg=self.CARD)
        freq_frame.grid(row=1, column=1, sticky='nsew', padx=14, pady=5)

        tk.Label(
            freq_frame, text='IMU FREQUENCY',
            fg=self.MUTED, bg=self.CARD,
            font=('DejaVu Sans', 8, 'bold')
        ).pack(anchor='w')

        self.freq_readout = tk.Label(
            freq_frame, text='100.0 Hz',
            fg=self.YAW, bg=self.CARD,
            font=('DejaVu Sans', 23, 'bold')
        )
        self.freq_readout.pack(anchor='w')

        # Timing status
        status_frame = tk.Frame(timing_card, bg=self.CARD)
        status_frame.grid(row=1, column=2, sticky='nsew', padx=14, pady=5)

        tk.Label(
            status_frame, text='TIMING STATUS',
            fg=self.MUTED, bg=self.CARD,
            font=('DejaVu Sans', 8, 'bold')
        ).pack(anchor='w')

        self.dt_status = tk.Label(
            status_frame, text='● NOMINAL',
            fg=self.YAW, bg=self.CARD,
            font=('DejaVu Sans', 12, 'bold')
        )
        self.dt_status.pack(anchor='w', pady=5)

        # Timing history graph
        self.dt_canvas = tk.Canvas(
            timing_card,
            height=65,
            bg=self.CARD,
            highlightthickness=0
        )
        self.dt_canvas.grid(
            row=2, column=0, columnspan=3,
            sticky='ew', padx=12, pady=(5, 10)
        )

        self.dt_canvas.bind('<Configure>', self._schedule_redraw)

        root.rowconfigure(3, weight=1)

        self._redraw()

    def _schedule_redraw(self, _event=None):
        if not self._redraw_pending:
            self._redraw_pending = True
            self.root.after_idle(self._redraw)

    def _redraw(self):
        self._redraw_pending = False
        self._draw_attitude(self.canvases['Pitch'], self.pitch, self.PITCH, 'pitch')
        self._draw_attitude(self.canvases['Roll'], self.roll, self.ROLL, 'roll')
        self._draw_attitude(self.canvases['Yaw'], self.yaw, self.YAW, 'yaw')
        self._draw_history(self.canvases['PitchHistory'], self.pitch_history, self.PITCH, 90)
        self._draw_history(self.canvases['RollHistory'], self.roll_history, self.ROLL, 90)
        self._draw_history(self.canvases['YawHistory'], self.yaw_history, self.YAW, 180)
        self._draw_dt_history()

    def _draw_attitude(self, canvas, angle, color, axis):
        canvas.delete('all')
        w, h = canvas.winfo_width(), canvas.winfo_height()
        if w < 30 or h < 30:
            return
        cx, cy = w / 2, h / 2
        radius = max(12, min(w * .37, h * .39))
        canvas.create_oval(cx-radius, cy-radius, cx+radius, cy+radius,
                           outline=self.GRID, width=2)
        canvas.create_line(cx-radius-7, cy, cx+radius+7, cy, fill=self.GRID, dash=(3, 4))
        canvas.create_line(cx, cy-radius-7, cx, cy+radius+7, fill=self.GRID, dash=(3, 4))
        radians = math.radians(angle)
        if axis == 'roll':
            # Rotating wings: positive roll lowers the right wing on screen.
            dx = math.cos(radians) * radius * .85
            dy = math.sin(radians) * radius * .85
            canvas.create_line(cx-dx, cy-dy, cx+dx, cy+dy,
                               fill=color, width=5, capstyle=tk.ROUND)
            canvas.create_oval(cx-5, cy-5, cx+5, cy+5, fill=self.TEXT, outline='')
            canvas.create_text(cx, h-7, text='LEFT  ←     →  RIGHT', fill=self.MUTED,
                               font=('DejaVu Sans', 8))
        elif axis == 'yaw':
            # Compass heading: 0° points up, positive yaw rotates counter-clockwise.
            dx = math.sin(radians) * radius * .85
            dy = -math.cos(radians) * radius * .85
            canvas.create_line(cx, cy, cx+dx, cy+dy,
                               fill=color, width=5, capstyle=tk.ROUND)
            canvas.create_text(cx, cy-radius-1, text='N', fill=self.MUTED,
                               font=('DejaVu Sans', 8, 'bold'))
            canvas.create_text(cx+radius+1, cy, text='E', fill=self.MUTED,
                               font=('DejaVu Sans', 8, 'bold'))
            canvas.create_text(cx, cy+radius+1, text='S', fill=self.MUTED,
                               font=('DejaVu Sans', 8, 'bold'))
            canvas.create_text(cx-radius-1, cy, text='W', fill=self.MUTED,
                               font=('DejaVu Sans', 8, 'bold'))
            canvas.create_oval(cx-5, cy-5, cx+5, cy+5, fill=self.TEXT, outline='')
            canvas.create_text(cx, h-7, text='LEFT  ←     →  RIGHT', fill=self.MUTED,
                               font=('DejaVu Sans', 8))
        else:
            # Side-view nose marker: positive pitch moves the nose upward.
            offset = math.sin(radians) * radius * .75
            canvas.create_line(cx-radius*.72, cy, cx+radius*.72, cy,
                               fill=self.GRID, width=2)
            canvas.create_line(cx-radius*.55, cy, cx+radius*.55, cy-offset,
                               fill=color, width=5, capstyle=tk.ROUND)
            canvas.create_oval(cx-5, cy-5, cx+5, cy+5, fill=self.TEXT, outline='')
            canvas.create_text(cx, h-7, text='NOSE DOWN  /  NOSE UP', fill=self.MUTED,
                               font=('DejaVu Sans', 8))

    def _draw_history(self, canvas, history, color, limit):
        canvas.delete('all')
        w, h = canvas.winfo_width(), canvas.winfo_height()
        if w < 60 or h < 50:
            return
        left, right, top, bottom = 33, w-10, 9, h-14
        if right <= left or bottom <= top:
            return
        ticks = (-limit, -limit / 2, 0, limit / 2, limit)
        for value in ticks:
            y = bottom - (value + limit) / (2 * limit) * (bottom-top)
            canvas.create_line(left, y, right, y, fill=self.GRID,
                               dash=(3, 3) if value else (), width=1)
            canvas.create_text(left-5, y, text=f'{value:+.0f}°' if value else '0°',
                               fill=self.MUTED, anchor='e', font=('DejaVu Sans', 8))
        if not history:
            return
        points = []
        # Fixed-width time axis: new measurements enter at the right edge.
        start = self.max_points - len(history)
        for index, value in enumerate(history):
            x = left + (start + index) / (self.max_points - 1) * (right-left)
            clipped = max(-limit, min(limit, value))
            y = bottom - (clipped + limit) / (2 * limit) * (bottom-top)
            points.extend((x, y))
        if len(points) >= 4:
            canvas.create_line(*points, fill=color, width=2, smooth=False)
        x, y = points[-2:]
        canvas.create_oval(x-3, y-3, x+3, y+3, fill=color, outline='')

    def update(self, roll, pitch, yaw, imu_dt):
        self.roll = float(roll)
        self.pitch = float(pitch)
        self.yaw = (-float(yaw)) % 360.0
        self.imu_dt = float(imu_dt)

        if not all(math.isfinite(v) for v in (
            self.roll, self.pitch, self.yaw, self.imu_dt
        )):
            return

        if self.imu_dt <= 0:
            return

        self.roll_history.append(self.roll)
        self.pitch_history.append(self.pitch)
        self.yaw_history.append(self.yaw)
        self.dt_history.append(self.imu_dt)

        self.readouts['Pitch'].configure(
            text=f'{self.pitch:+.1f}°'
        )
        self.readouts['Roll'].configure(
            text=f'{self.roll:+.1f}°'
        )
        self.readouts['Yaw'].configure(
            text=f'{self.yaw:.1f}°'
        )

        dt_ms = self.imu_dt * 1000.0
        frequency = 1.0 / self.imu_dt

        self.dt_readout.configure(
            text=f'{dt_ms:.3f} ms'
        )

        self.freq_readout.configure(
            text=f'{frequency:.1f} Hz'
        )

        # Sensor fusion timing limits
        if 1.0e-5 <= self.imu_dt <= 0.5:
            if 0.008 <= self.imu_dt <= 0.012:
                self.dt_status.configure(
                    text='● NOMINAL',
                    fg=self.YAW
                )
            else:
                self.dt_status.configure(
                    text='● VALID / NON-NOMINAL',
                    fg=self.ROLL
                )
        else:
            self.dt_status.configure(
                text='● OUT OF RANGE',
                fg='#ff5555'
            )

        self._schedule_redraw()

        
    def _draw_dt_history(self):
        canvas = self.dt_canvas
        canvas.delete('all')

        w = canvas.winfo_width()
        h = canvas.winfo_height()

        if w < 60 or h < 30:
            return

        left, right = 40, w - 10
        top, bottom = 8, h - 15

        # Display range: 0 to 15 ms
        max_dt_ms = 15.0

        for value in (0, 5, 10, 15):
            y = bottom - (value / max_dt_ms) * (bottom - top)

            canvas.create_line(
                left, y, right, y,
                fill=self.GRID,
                dash=(3, 3)
            )

            canvas.create_text(
                left - 5, y,
                text=f'{value}',
                fill=self.MUTED,
                anchor='e',
                font=('DejaVu Sans', 7)
            )

        if not self.dt_history:
            return

        points = []
        start = self.max_points - len(self.dt_history)

        for index, dt in enumerate(self.dt_history):
            dt_ms = dt * 1000.0
            clipped = max(0.0, min(max_dt_ms, dt_ms))

            x = left + (
                start + index
            ) / (self.max_points - 1) * (right - left)

            y = bottom - (
                clipped / max_dt_ms
            ) * (bottom - top)

            points.extend((x, y))

        # Nominal 10 ms reference
        nominal_y = bottom - (10.0 / max_dt_ms) * (bottom - top)

        canvas.create_line(
            left, nominal_y, right, nominal_y,
            fill=self.YAW,
            dash=(5, 3)
        )

        if len(points) >= 4:
            canvas.create_line(
                *points,
                fill=self.PITCH,
                width=2
            )

        x, y = points[-2:]

        canvas.create_oval(
            x - 3, y - 3,
            x + 3, y + 3,
            fill=self.PITCH,
            outline=''
        )


import tkinter as tk


class MotorVisual:
    BG = '#10151d'
    CARD = '#1b2430'
    BORDER = '#344252'
    TEXT = '#e8f0f8'
    MUTED = '#9aabbc'
    CYAN = '#5fd6ff'
    GREEN = '#39d98a'
    ORANGE = '#ffb74d'
    RED = '#ff6464'

    def __init__(self, root):
        self.root = root
        self.values = {
            'm1': 0.0,
            'm2': 0.0,
            'm3': 0.0,
            'm4': 0.0,
        }

        root.configure(bg=self.BG)
        root.rowconfigure(1, weight=1)
        root.columnconfigure(0, weight=1)

        header = tk.Frame(root, bg=self.BG)
        header.grid(row=0, column=0, sticky='ew', padx=14, pady=(12, 5))

        tk.Label(
            header,
            text='MOTOR OUTPUT',
            bg=self.BG,
            fg=self.TEXT,
            font=('DejaVu Sans', 13, 'bold')
        ).pack(side='left')

        tk.Label(
            header,
            text='LIVE  /  0.0 – 1.0',
            bg=self.BG,
            fg=self.MUTED,
            font=('DejaVu Sans', 8, 'bold')
        ).pack(side='right')

        self.canvas = tk.Canvas(
            root,
            bg=self.BG,
            highlightthickness=0,
            bd=0
        )
        self.canvas.grid(
            row=1,
            column=0,
            sticky='nsew',
            padx=12,
            pady=(4, 12)
        )

        self.canvas.bind('<Configure>', lambda event: self._draw())
        self._draw()

    def update(self, motors):
        """Update motor values. Must be called on the Tk main thread."""
        for name in self.values:
            try:
                value = float(motors[name])
                if not (value == value and abs(value) != float('inf')):
                    continue
                self.values[name] = max(0.0, min(1.0, value))
            except (KeyError, TypeError, ValueError):
                continue

        self._draw()

    def _draw(self):
        canvas = self.canvas
        canvas.delete('all')

        width = canvas.winfo_width()
        height = canvas.winfo_height()

        if width < 50 or height < 50:
            return

        gap = 10
        margin = 3
        card_width = (width - 2 * margin - 3 * gap) / 4
        card_height = height - 2 * margin

        for index, (name, value) in enumerate(self.values.items()):
            x = margin + index * (card_width + gap)
            y = margin

            # Motor card
            canvas.create_rectangle(
                x, y, x + card_width, y + card_height,
                fill=self.CARD,
                outline=self.BORDER,
                width=1
            )

            center = x + card_width / 2

            # Motor identifier
            canvas.create_text(
                center, y + 19,
                text=name.upper(),
                fill=self.MUTED,
                font=('DejaVu Sans', 9, 'bold')
            )

            # Large percentage readout
            canvas.create_text(
                center, y + 49,
                text=f'{value * 100:.0f}%',
                fill=self.TEXT,
                font=('DejaVu Sans', 16, 'bold')
            )

            # Vertical gauge dimensions
            bar_top = y + 75
            bar_bottom = y + card_height - 35
            bar_height = max(1, bar_bottom - bar_top)

            bar_width = min(22, card_width * 0.25)
            bar_left = center - bar_width / 2
            bar_right = center + bar_width / 2

            # Gauge background
            canvas.create_rectangle(
                bar_left, bar_top, bar_right, bar_bottom,
                fill=self.BG,
                outline=self.BORDER,
                width=1
            )

            # Filled gauge
            fill_height = bar_height * value
            fill_top = bar_bottom - fill_height

            if value >= 0.8:
                color = self.RED
            elif value >= 0.5:
                color = self.GREEN
            else:
                color = self.CYAN

            if fill_height > 0:
                canvas.create_rectangle(
                    bar_left + 2,
                    fill_top,
                    bar_right - 2,
                    bar_bottom - 2,
                    fill=color,
                    outline=''
                )

            # Scale labels
            canvas.create_text(
                center, bar_top - 10,
                text='100%',
                fill=self.MUTED,
                font=('DejaVu Sans', 7)
            )

            canvas.create_text(
                center, bar_bottom + 17,
                text='0%',
                fill=self.MUTED,
                font=('DejaVu Sans', 7)
            )

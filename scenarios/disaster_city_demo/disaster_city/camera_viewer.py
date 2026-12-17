"""Display the annotated frames produced by each simulated camera."""
from pathlib import Path
import sys
import time
import tkinter as tk
from PIL import Image, ImageTk


def main():
    count, first = map(int, sys.argv[1:]) if len(sys.argv) > 1 else (10, 0)
    cameras = range(first, count)
    columns = min(len(cameras), 2)
    rows = (len(cameras) + columns - 1) // columns
    root = Path(__file__).parent / 'runtime/cameras'
    window = tk.Tk()
    window.title('LIMO cameras | YOLO')
    window.geometry(f'{330 * columns}x{248 * rows}')
    window.bind('<Escape>', lambda event: window.destroy())
    panels = []
    for slot, robot in enumerate(cameras):
        row, column = divmod(slot, columns)
        window.grid_columnconfigure(column, weight=1, uniform='cameras')
        window.grid_rowconfigure(row, weight=1, uniform='cameras')
        panel = tk.Label(window, bg='#1e252b', fg='white', compound='top')
        panel.grid(row=row, column=column, sticky='nsew')
        panels.append(panel)

    def update():
        for robot, panel in zip(cameras, panels):
            path = root / f'robot{robot+1}.jpg'
            try:
                stamp = path.stat().st_mtime
                size = (max(1,panel.winfo_width()-6), max(1,panel.winfo_height()-26))
                with Image.open(path) as frame:
                    frame.thumbnail(size)
                    panel.image = ImageTk.PhotoImage(frame)
                panel.configure(image=panel.image, text=f'Robot {robot+1} | {time.time()-stamp:.1f}s ago')
            except (FileNotFoundError, OSError):
                panel.configure(text=f'Robot {robot+1} | waiting for camera')
        window.after(200, update)

    update()
    window.mainloop()


if __name__ == '__main__':
    main()

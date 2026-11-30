#!/usr/bin/env python3
"""Record the live RViz XWayland window, synchronized to mission start.

Automatic XComposite redirection permits capturing a covered RViz window.
The stop_recording file in the media directory finalizes both recordings.
"""
import argparse
import ctypes as C
import json
import re
import signal
import subprocess
import time
from pathlib import Path

import cv2
import numpy as np


class XImage(C.Structure):
    _fields_ = [("width", C.c_int), ("height", C.c_int),
                ("xoffset", C.c_int), ("format", C.c_int),
                ("data", C.c_void_p), ("byte_order", C.c_int),
                ("bitmap_unit", C.c_int), ("bitmap_bit_order", C.c_int),
                ("bitmap_pad", C.c_int), ("depth", C.c_int),
                ("bytes_per_line", C.c_int), ("bits_per_pixel", C.c_int)]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output', type=Path)
    parser.add_argument('--fps', type=int, default=6)
    parser.add_argument('--window', choices=['rviz', 'webots'], default='rviz')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    name = 'rviz_map' if args.window == 'rviz' else 'webots_sim'
    latest = Path(__file__).resolve().parents[1] / 'disaster_city/runtime/latest.json'
    opened = time.time()
    running = True
    def stop(*_):
        nonlocal running
        running = False
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    x = C.CDLL('libX11.so.6'); composite = C.CDLL('libXcomposite.so.1')
    x.XOpenDisplay.argtypes = [C.c_char_p]; x.XOpenDisplay.restype = C.c_void_p
    display = x.XOpenDisplay(None)
    if not display:
        raise RuntimeError('X display unavailable')
    composite.XCompositeRedirectWindow.argtypes = [C.c_void_p, C.c_ulong, C.c_int]
    composite.XCompositeNameWindowPixmap.argtypes = [C.c_void_p, C.c_ulong]
    composite.XCompositeNameWindowPixmap.restype = C.c_ulong
    composite.XCompositeUnredirectWindow.argtypes = [C.c_void_p, C.c_ulong, C.c_int]
    x.XGetImage.argtypes = [C.c_void_p, C.c_ulong, C.c_int, C.c_int, C.c_uint, C.c_uint, C.c_ulong, C.c_int]
    x.XGetImage.restype = C.POINTER(XImage)
    x.XDestroyImage.argtypes = [C.POINTER(XImage)]
    x.XFreePixmap.argtypes = [C.c_void_p, C.c_ulong]
    x.XSync.argtypes = [C.c_void_p, C.c_int]
    x.XCloseDisplay.argtypes = [C.c_void_p]
    writer = None; window = None; frames = 0; started = None
    trace = (args.output / (name+'_timestamps.jsonl')).open('w')
    try:
        while running and not (args.output / 'stop_recording').exists():
            tick = time.monotonic()
            try:
                state = json.loads(latest.read_text()) if latest.stat().st_mtime >= opened else {}
            except (OSError, ValueError):
                state = {}
            if writer and state.get('phase') in ('COMPLETE', 'TIME_LIMIT', 'BATTERY_FAILURE'):
                break
            if not writer and state.get('phase') != 'RUNNING':
                time.sleep(.1); continue
            if window is None:
                tree = subprocess.check_output(['xwininfo', '-root', '-tree'], text=True)
                pattern = (r'(0x[0-9a-f]+).*city\.rviz\*? - RViz.*\("rviz2" "rviz2"\)\s+(\d+)x(\d+)'
                           if args.window == 'rviz' else
                           r'(0x[0-9a-f]+) "Webots": \("webots-bin" "Webots"\)\s+(\d+)x(\d+)')
                match = re.search(pattern, tree)
                if not match:
                    time.sleep(.2); continue
                window, width, height = int(match[1], 16), int(match[2]), int(match[3])
                composite.XCompositeRedirectWindow(display, window, 0)
                x.XSync(display, 0); time.sleep(.2)
            pixmap = composite.XCompositeNameWindowPixmap(display, window)
            ptr = x.XGetImage(display, pixmap, 0, 0, width, height, 0xffffffff, 2)
            if not ptr:
                raise RuntimeError('RViz capture returned no image')
            try:
                im = ptr.contents
                if im.bits_per_pixel != 32:
                    raise RuntimeError(f'Unsupported capture depth: {im.bits_per_pixel}')
                raw = np.frombuffer(C.string_at(im.data, im.bytes_per_line*height), dtype=np.uint8)
                frame = raw.reshape(height, im.bytes_per_line)[:, :width*4].reshape(height, width, 4)[:, :, :3].copy()
            finally:
                x.XDestroyImage(ptr); x.XFreePixmap(display, pixmap)
            if writer is None:
                if frame.std() < 2:
                    time.sleep(.2); continue
                writer = cv2.VideoWriter(str(args.output/(name+'.mp4')), cv2.VideoWriter_fourcc(*'mp4v'), args.fps, (width, height))
                if not writer.isOpened():
                    raise RuntimeError('Map video encoder failed to open')
                started = time.monotonic()
                cv2.imwrite(str(args.output/(name+'_first_frame.png')), frame)
                print(name+' recording started', flush=True)
            writer.write(frame); frames += 1
            trace.write(json.dumps({'frame': frames, 'wall_s': time.monotonic()-started, 'mission_s': state.get('time_s')})+'\n'); trace.flush()
            if frames % args.fps == 0:
                (args.output/(name+'_recording_status.json')).write_text(json.dumps({'recording': True, 'frames': frames, 'mission_s': state.get('time_s')}))
            time.sleep(max(0, 1/args.fps-(time.monotonic()-tick)))
    finally:
        if writer: writer.release()
        if window: composite.XCompositeUnredirectWindow(display, window, 0)
        x.XCloseDisplay(display); trace.close()
        (args.output/(name+'_recording_status.json')).write_text(json.dumps({'recording': False, 'frames': frames, 'saved': writer is not None}))
        print(f'RViz recording finalized: {frames} frames', flush=True)


if __name__ == '__main__':
    main()

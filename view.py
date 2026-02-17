#!/usr/bin/env python3
"""
ESP32-P4 Camera Viewer — ASCII and Pixel modes

Usage:
  python3 view.py                  # Pixel window (default, 320x240 grayscale)
  python3 view.py --scale 2        # 2x upscale (640x480 window)
  python3 view.py --ascii          # ASCII art passthrough mode

The viewer sends 'a' or 'b' to the ESP32 to select the streaming mode.
In pixel mode, frames are base64-encoded grayscale lines:
  F<WWWW><HHHH><base64_data>\n
"""

import sys
import os
import signal
import argparse
import base64
import time
import threading

try:
    import serial
except ImportError:
    print("Install pyserial:  pip install pyserial")
    sys.exit(1)

DEFAULT_PORT = "/dev/ttyACM0"
DEFAULT_BAUD = 115200


def run_ascii_mode(ser):
    """Passthrough mode: pipe serial data directly to terminal."""
    # Request ASCII mode
    ser.write(b'a')

    # Try to resize terminal for 160x50
    sys.stdout.write("\033[8;50;160t")
    sys.stdout.flush()

    ts = os.get_terminal_size()
    if ts.columns < 160 or ts.lines < 50:
        print(f"Terminal is {ts.columns}x{ts.lines}, need 160x50")
        print("Resize your terminal or output may wrap.\n")

    print("ASCII mode — streaming. Ctrl+C to quit.\n")

    try:
        out = sys.stdout.buffer
        while True:
            n = ser.in_waiting or 1
            data = ser.read(n)
            if data:
                out.write(data)
                out.flush()
    except KeyboardInterrupt:
        pass
    finally:
        sys.stdout.write("\033[?25h\n")
        sys.stdout.flush()


def run_pixel_mode(ser, scale=4):
    """Pixel window mode: decode base64 frames and display in a GUI window."""
    try:
        from PIL import Image, ImageTk
        import tkinter as tk
    except ImportError:
        print("Pixel mode requires Pillow and tkinter:")
        print("  pip install Pillow")
        print("  (tkinter is usually included with Python)")
        sys.exit(1)

    # Request binary mode
    ser.write(b'b')

    # State shared between serial thread and GUI
    frame_lock = threading.Lock()
    latest_frame = [None]  # [PIL.Image or None]
    frame_count = [0]
    fps_val = [0.0]
    running = [True]

    def serial_reader():
        """Read serial lines in background, decode frame lines."""
        buf = b""
        fps_timer = time.time()
        local_count = 0

        while running[0]:
            try:
                chunk = ser.read(ser.in_waiting or 1)
                if not chunk:
                    continue
                buf += chunk

                # Process complete lines
                while b'\n' in buf:
                    line, buf = buf.split(b'\n', 1)
                    line = line.rstrip(b'\r')

                    # Frame line: F<WWWW><HHHH><base64>
                    if len(line) > 9 and line[0:1] == b'F':
                        try:
                            w = int(line[1:5], 16)
                            h = int(line[5:9], 16)
                            pixels = base64.b64decode(line[9:])
                            if len(pixels) == w * h:
                                img = Image.frombytes('L', (w, h), pixels)
                                with frame_lock:
                                    latest_frame[0] = img
                                local_count += 1

                                # FPS every 10 frames
                                if local_count % 10 == 0:
                                    now = time.time()
                                    dt = now - fps_timer
                                    if dt > 0:
                                        fps_val[0] = 10.0 / dt
                                    fps_timer = now
                                    frame_count[0] = local_count
                        except Exception:
                            pass  # skip malformed frames
            except Exception:
                if running[0]:
                    time.sleep(0.01)

    # Start serial reader thread
    reader = threading.Thread(target=serial_reader, daemon=True)
    reader.start()

    # GUI setup
    root = tk.Tk()
    root.title("ESP32-P4 Camera")
    root.configure(bg='black')

    # We don't know frame size yet; will configure on first frame
    label = tk.Label(root, bg='black')
    label.pack()

    status = tk.Label(root, text="Waiting for frames...",
                      fg='lime', bg='black', font=('monospace', 10))
    status.pack(side='bottom', fill='x')

    photo_ref = [None]  # prevent GC of PhotoImage

    def update_frame():
        if not running[0]:
            root.quit()
            return

        with frame_lock:
            img = latest_frame[0]
            latest_frame[0] = None

        if img is not None:
            # Upscale with nearest-neighbor for crisp pixels
            disp = img.resize((img.width * scale, img.height * scale),
                              Image.NEAREST)
            photo = ImageTk.PhotoImage(disp)
            label.configure(image=photo)
            photo_ref[0] = photo

            status.configure(
                text=f"  {img.width}x{img.height} | "
                     f"{scale}x -> {img.width*scale}x{img.height*scale} | "
                     f"{fps_val[0]:.1f} fps | "
                     f"frame {frame_count[0]}")

        root.after(16, update_frame)  # ~60 Hz GUI refresh

    def on_close():
        running[0] = False
        root.quit()

    root.protocol("WM_DELETE_WINDOW", on_close)

    # Bind 'q' and Escape to quit
    root.bind('<q>', lambda e: on_close())
    root.bind('<Escape>', lambda e: on_close())

    # Start GUI loop
    update_frame()

    try:
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        running[0] = False


def main():
    parser = argparse.ArgumentParser(
        description="ESP32-P4 Camera Viewer (ASCII + Pixel)")
    parser.add_argument("-p", "--port", default=DEFAULT_PORT)
    parser.add_argument("-b", "--baud", type=int, default=DEFAULT_BAUD)
    parser.add_argument("--ascii", action="store_true",
                        help="ASCII art mode instead of pixel window")
    parser.add_argument("--scale", type=int, default=2,
                        help="Pixel upscale factor (default: 2 -> 640x480)")
    args = parser.parse_args()

    def cleanup(*_):
        sys.stdout.write("\033[?25h\n")
        sys.stdout.flush()
        sys.exit(0)

    signal.signal(signal.SIGINT, cleanup)
    signal.signal(signal.SIGTERM, cleanup)

    print(f"Connecting to {args.port} @ {args.baud} ...")
    try:
        ser = serial.Serial(args.port, args.baud, timeout=1)
    except serial.SerialException as e:
        print(f"Error: {e}")
        sys.exit(1)

    print("Connected.")

    if args.ascii:
        run_ascii_mode(ser)
    else:
        run_pixel_mode(ser, scale=args.scale)

    ser.close()


if __name__ == "__main__":
    main()

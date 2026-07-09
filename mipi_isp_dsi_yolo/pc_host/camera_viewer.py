#!/usr/bin/env python3
"""
ESP32-P4 MIPI Camera Serial Viewer — RAW RGB565 mode

Binary frame protocol:
  [SYNC: 8B] AA 55 AA 55 00 FF 00 FF
  [SIZE: 4B] uint32 LE   (= 240*320*2 = 153600)
  [RAW:  SIZE bytes]      RGB565, 240×320

Dependencies:
  pip install pyserial opencv-python numpy
"""
import sys
import struct
import serial
import cv2
import numpy as np
import time

SYNC = bytes([0xAA, 0x55, 0xAA, 0x55, 0x00, 0xFF, 0x00, 0xFF])
SYNC_LEN = len(SYNC)
W, H = 240, 320
FRAME_SIZE = W * H * 2  # 153600 bytes
MAX_FRAME = FRAME_SIZE * 2


def rgb565_to_bgr(raw: bytes, swap_rb=False):
    """Convert raw RGB565 bytes to BGR numpy array for OpenCV."""
    pixels = np.frombuffer(raw, dtype=np.uint16).reshape((H, W))

    if swap_rb:
        # ISP outputs BGR565: B=high bits, R=low bits
        b = ((pixels >> 11) & 0x1F).astype(np.uint8)
        g = ((pixels >> 5) & 0x3F).astype(np.uint8)
        r = (pixels & 0x1F).astype(np.uint8)
    else:
        # Standard RGB565: R=high bits, B=low bits
        r = ((pixels >> 11) & 0x1F).astype(np.uint8)
        g = ((pixels >> 5) & 0x3F).astype(np.uint8)
        b = (pixels & 0x1F).astype(np.uint8)

    r8 = (r << 3) | (r >> 2)
    g8 = (g << 2) | (g >> 4)
    b8 = (b << 3) | (b >> 2)

    return np.stack([b8, g8, r8], axis=-1)


def find_com_port():
    import serial.tools.list_ports
    for p in serial.tools.list_ports.comports():
        if "CP210" in p.description or "Silicon Labs" in p.description:
            return p.device
    ports = list(serial.tools.list_ports.comports())
    return ports[0].device if ports else None


def main():
    if len(sys.argv) > 1:
        port = sys.argv[1]
    else:
        port = find_com_port()
        if port is None:
            print("Usage: python camera_viewer.py COM24")
            sys.exit(1)
        print(f"auto port -> {port}")

    print(f"Opening {port} @ 921600 ...")
    ser = serial.Serial(port, baudrate=921600, timeout=0.5)
    ser.reset_input_buffer()
    print(f"Opened. Waiting for frames...\n")

    cv2.namedWindow("ESP32 Camera", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("ESP32 Camera", W * 2, H * 2)

    buf = bytearray()
    frame_count = 0
    t_start = time.time()
    last_debug = time.time()

    try:
        while True:
            # Fill buffer
            if ser.in_waiting > 0:
                buf.extend(ser.read(ser.in_waiting))
            elif len(buf) == 0:
                ch = ser.read(1)
                if ch:
                    buf.extend(ch)

            # Search for sync
            while True:
                idx = buf.find(SYNC)
                if idx < 0:
                    if len(buf) > SYNC_LEN:
                        del buf[:len(buf) - SYNC_LEN]
                    break

                if idx > 0 and frame_count == 0:
                    print(f"[sync] skipped {idx} bytes")
                del buf[:idx + SYNC_LEN]

                if len(buf) < 4:
                    break
                size = struct.unpack("<I", bytes(buf[:4]))[0]
                del buf[:4]

                if size != FRAME_SIZE:
                    print(f"\n[skip] unexpected size {size} (expected {FRAME_SIZE})")
                    continue

                # Wait for full payload
                t_wait = time.time()
                while len(buf) < size:
                    if ser.in_waiting:
                        buf.extend(ser.read(min(size - len(buf), ser.in_waiting)))
                    else:
                        ch = ser.read(min(size - len(buf), 4096))
                        if ch:
                            buf.extend(ch)
                        elif time.time() - t_wait > 5.0:
                            print(f"\n[timeout] {len(buf)}/{size}")
                            break

                if len(buf) < size:
                    continue

                raw = bytes(buf[:size])
                del buf[:size]

                # Decode RGB565 (try both if first frame)
                if frame_count == 0:
                    with open("debug_raw.bin", "wb") as f:
                        f.write(raw)
                    print(f"\n[debug] saved debug_raw.bin ({len(raw)} bytes)")
                    # Try BGR565 extraction (swap_rb=True)
                    img = rgb565_to_bgr(raw, swap_rb=True)
                    print("[debug] using swap_rb=True (BGR565)")
                else:
                    img = rgb565_to_bgr(raw, swap_rb=True)
                frame_count += 1
                elapsed = time.time() - t_start
                fps = frame_count / elapsed if elapsed > 0 else 0
                kb = len(raw) / 1024.0

                cv2.imshow("ESP32 Camera", img)
                print(f"\rframe {frame_count:4d}  {kb:5.0f}KB  fps={fps:4.1f}  "
                      f"{W}x{H}  ", end="", flush=True)

            if frame_count == 0 and time.time() - last_debug > 3.0:
                print(f"\r[waiting] buf={len(buf)}b  in_waiting={ser.in_waiting}  ", end="", flush=True)
                last_debug = time.time()

            key = cv2.waitKey(1) & 0xFF
            if key == ord("q") or key == 27:
                break
            try:
                if cv2.getWindowProperty("ESP32 Camera", cv2.WND_PROP_VISIBLE) < 1:
                    break
            except:
                break

    except KeyboardInterrupt:
        print("\n[quit]")
    finally:
        ser.close()
        cv2.destroyAllWindows()
        elapsed = time.time() - t_start
        if frame_count:
            print(f"\nDone — {frame_count} frames in {elapsed:.1f}s "
                  f"({frame_count/elapsed:.1f} fps)")
        else:
            print(f"\nNo frames in {elapsed:.1f}s")


if __name__ == "__main__":
    main()

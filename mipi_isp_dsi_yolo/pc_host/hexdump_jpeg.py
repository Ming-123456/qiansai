"""Hex dump first 128 bytes of debug_frame.jpg to find corruption."""
import sys

fname = sys.argv[1] if len(sys.argv) > 1 else "debug_frame.jpg"
with open(fname, "rb") as f:
    data = f.read(128)

print(f"File: {fname}  ({len(data)} bytes shown)\n")
for i in range(0, len(data), 16):
    hex_str = " ".join(f"{b:02x}" for b in data[i:i+16])
    ascii_str = "".join(chr(b) if 32 <= b < 127 else "." for b in data[i:i+16])
    print(f"{i:04x}:  {hex_str:<48s}  {ascii_str}")

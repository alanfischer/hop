#!/usr/bin/env python3
"""Turns raw C64 hi-res bitmaps (8000 bytes each, as render_preview or the simulator
test writes them) into an animated GIF or a PNG, in the C64's colours: light blue on
blue, inside a light blue border.

    python3 preview.py frames.bin out.gif [ms_per_frame]
    python3 preview.py frames.bin out.png [frame]
"""
import sys
from PIL import Image

BLUE, LIGHT_BLUE = (0x35, 0x28, 0x79), (0x6C, 0x5E, 0xB5)   # VICE's palette
BORDER = 32

def frame_image(data):
	img = Image.new("RGB", (320 + 2 * BORDER, 200 + 2 * BORDER), LIGHT_BLUE)
	px = img.load()
	for y in range(200):
		for cx in range(40):
			b = data[(y >> 3) * 320 + cx * 8 + (y & 7)]
			for bit in range(8):
				px[BORDER + cx * 8 + bit, BORDER + y] = LIGHT_BLUE if b & (0x80 >> bit) else BLUE
	return img.resize((img.width * 2, img.height * 2), Image.NEAREST)

def main():
	raw = open(sys.argv[1], "rb").read()
	frames = [raw[i:i + 8000] for i in range(0, len(raw) - 7999, 8000)]
	out = sys.argv[2]
	if out.endswith(".gif"):
		ms = int(sys.argv[3]) if len(sys.argv) > 3 else 100
		imgs = [frame_image(f).convert("P", palette=Image.ADAPTIVE, colors=4) for f in frames]
		imgs[0].save(out, save_all=True, append_images=imgs[1:], duration=ms, loop=0)
	else:
		frame_image(frames[int(sys.argv[3]) if len(sys.argv) > 3 else -1]).save(out)
	print(f"{len(frames)} frames -> {out}")

main()

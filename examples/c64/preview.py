#!/usr/bin/env python3
"""Turns C64 frames, as render_preview writes them (an 8000-byte hi-res bitmap, then the
eight sprites: 26 register bytes and 63 bytes each), into an animated GIF or a PNG, in
the C64's colours: light blue on blue, inside a light blue border, the sprites light
blue too, or yellow while their body touches the trigger pad.

    python3 preview.py frames.bin out.gif [ms_per_frame]
    python3 preview.py frames.bin out.png [frame]
"""
import sys
from PIL import Image

BLUE, LIGHT_BLUE = (0x35, 0x28, 0x79), (0x6C, 0x5E, 0xB5)   # VICE's palette
COLOURS = {6: BLUE, 7: (0xB8, 0xC7, 0x6F), 14: LIGHT_BLUE}  # the sprites': yellow on the pad
BORDER = 32

BITMAP, SPRITES = 8000, 8
REGS = 3 * SPRITES + 2  # x, y each; x's ninth bits; doubled; a colour each
FRAME = BITMAP + REGS + 63 * SPRITES

def frame_image(data):
	img = Image.new("RGB", (320 + 2 * BORDER, 200 + 2 * BORDER), LIGHT_BLUE)
	px = img.load()
	for y in range(200):
		for cx in range(40):
			b = data[(y >> 3) * 320 + cx * 8 + (y & 7)]
			for bit in range(8):
				px[BORDER + cx * 8 + bit, BORDER + y] = LIGHT_BLUE if b & (0x80 >> bit) else BLUE
	# The sprites, in front: the VIC's x 24, y 50 is the bitmap's top left.
	regs = data[BITMAP:BITMAP + REGS]
	for i in range(SPRITES):
		x = regs[2 * i] | (256 if regs[2 * SPRITES] >> i & 1 else 0)
		y = regs[2 * i + 1]
		k = 2 if regs[2 * SPRITES + 1] >> i & 1 else 1
		colour = COLOURS[regs[2 * SPRITES + 2 + i]]
		sp = data[BITMAP + REGS + 63 * i:BITMAP + REGS + 63 * (i + 1)]
		for r in range(21):
			for c in range(24):
				if sp[r * 3 + (c >> 3)] & (0x80 >> (c & 7)):
					for dy in range(k):
						for dx in range(k):
							X, Y = x - 24 + k * c + dx, y - 50 + k * r + dy
							if 0 <= X < 320 and 0 <= Y < 200: # the border hides them
								px[BORDER + X, BORDER + Y] = colour
	return img.resize((img.width * 2, img.height * 2), Image.NEAREST)

def main():
	raw = open(sys.argv[1], "rb").read()
	frames = [raw[i:i + FRAME] for i in range(0, len(raw) - FRAME + 1, FRAME)]
	out = sys.argv[2]
	if out.endswith(".gif"):
		ms = int(sys.argv[3]) if len(sys.argv) > 3 else 100
		imgs = [frame_image(f).convert("P", palette=Image.ADAPTIVE, colors=4) for f in frames]
		imgs[0].save(out, save_all=True, append_images=imgs[1:], duration=ms, loop=0)
	else:
		frame_image(frames[int(sys.argv[3]) if len(sys.argv) > 3 else -1]).save(out)
	print(f"{len(frames)} frames -> {out}")

main()

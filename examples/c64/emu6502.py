"""A small NMOS 6502 (documented opcodes, no decimal mode: llvm-mos uses neither),
written to check bounce.prg without a C64 or VICE, with two machines around it:
  sim  -- llvm-mos's mos-sim: flat RAM, putchar at $FFF9, exit at $FFF8, cycles at $FFF0
  c64  -- just enough C64 to check the bounce program: the CPU port's banking (reads
          from absent ROMs fail loudly), a raster counter and the VIC's raster
          interrupt, VIC/CIA writes logged, and the VIC's bitmap and sprites captured
          each time $D018 is written. The KERNAL isn't here:
          a call to CHROUT, which the C runtime's startup makes, just returns.

It reproduces mos-sim's output on the physics benchmark (`sim` mode), and the C64
check caught the runtime's KERNAL call running after the ROM was mapped out.

    python3 emu6502.py sim build/bench_6502.sim 4e6
    python3 emu6502.py c64 build/bounce.prg build/preview.bin
"""
import os
import re
import sys

class CPU:
	def __init__(self, mem):
		self.m = mem
		self.a = self.x = self.y = 0
		self.sp = 0xFF
		self.pc = 0
		self.c = self.z = self.i = self.d = self.v = self.n = 0
		self.cycles = 0

	def rd(self, a): return self.m.read(a)
	def wr(self, a, v): self.m.write(a, v)
	def rw(self, a): return self.rd(a) | self.rd((a + 1) & 0xFFFF) << 8
	def rwz(self, a): return self.rd(a & 0xFF) | self.rd((a + 1) & 0xFF) << 8

	def push(self, v):
		self.wr(0x100 | self.sp, v)
		self.sp = (self.sp - 1) & 0xFF
	def pull(self):
		self.sp = (self.sp + 1) & 0xFF
		return self.rd(0x100 | self.sp)
	def flags(self, b):
		return self.c | self.z << 1 | self.i << 2 | self.d << 3 | b << 4 | 0x20 | self.v << 6 | self.n << 7
	def setflags(self, p):
		self.c, self.z, self.i, self.d, self.v, self.n = p & 1, p >> 1 & 1, p >> 2 & 1, p >> 3 & 1, p >> 6 & 1, p >> 7 & 1
	def nz(self, v):
		self.z = int(v == 0)
		self.n = v >> 7
		return v

	def step(self):
		op = self.rd(self.pc)
		mn, mode, cyc = OPS[op]
		pc = (self.pc + 1) & 0xFFFF
		# effective address
		if mode == 'imp' or mode == 'acc':
			ea = None
		elif mode == 'imm':
			ea = pc; pc += 1
		elif mode == 'zp':
			ea = self.rd(pc); pc += 1
		elif mode == 'zpx':
			ea = (self.rd(pc) + self.x) & 0xFF; pc += 1
		elif mode == 'zpy':
			ea = (self.rd(pc) + self.y) & 0xFF; pc += 1
		elif mode == 'abs':
			ea = self.rw(pc); pc += 2
		elif mode == 'abx':
			ea = (self.rw(pc) + self.x) & 0xFFFF; pc += 2
		elif mode == 'aby':
			ea = (self.rw(pc) + self.y) & 0xFFFF; pc += 2
		elif mode == 'izx':
			ea = self.rwz(self.rd(pc) + self.x); pc += 1
		elif mode == 'izy':
			ea = (self.rwz(self.rd(pc)) + self.y) & 0xFFFF; pc += 1
		elif mode == 'ind':
			p = self.rw(pc); pc += 2
			ea = self.rd(p) | self.rd((p & 0xFF00) | ((p + 1) & 0xFF)) << 8
		elif mode == 'rel':
			off = self.rd(pc); pc += 1
			ea = (pc + (off - 256 if off & 0x80 else off)) & 0xFFFF
		self.pc = pc & 0xFFFF
		self.cycles += cyc
		f = getattr(self, 'op_' + mn)
		f(ea, mode)

	# loads, stores, transfers
	def op_lda(self, ea, m): self.a = self.nz(self.rd(ea))
	def op_ldx(self, ea, m): self.x = self.nz(self.rd(ea))
	def op_ldy(self, ea, m): self.y = self.nz(self.rd(ea))
	def op_sta(self, ea, m): self.wr(ea, self.a)
	def op_stx(self, ea, m): self.wr(ea, self.x)
	def op_sty(self, ea, m): self.wr(ea, self.y)
	def op_tax(self, ea, m): self.x = self.nz(self.a)
	def op_tay(self, ea, m): self.y = self.nz(self.a)
	def op_txa(self, ea, m): self.a = self.nz(self.x)
	def op_tya(self, ea, m): self.a = self.nz(self.y)
	def op_tsx(self, ea, m): self.x = self.nz(self.sp)
	def op_txs(self, ea, m): self.sp = self.x
	def op_pha(self, ea, m): self.push(self.a)
	def op_php(self, ea, m): self.push(self.flags(1))
	def op_pla(self, ea, m): self.a = self.nz(self.pull())
	def op_plp(self, ea, m): self.setflags(self.pull())
	# arithmetic
	def adc(self, v):
		r = self.a + v + self.c
		self.v = int(((self.a ^ r) & (v ^ r) & 0x80) != 0)
		self.c = r >> 8
		self.a = self.nz(r & 0xFF)
	def op_adc(self, ea, m): self.adc(self.rd(ea))
	def op_sbc(self, ea, m): self.adc(self.rd(ea) ^ 0xFF)
	def cmp(self, r, v):
		t = r - v
		self.c = int(t >= 0)
		self.nz(t & 0xFF)
	def op_cmp(self, ea, m): self.cmp(self.a, self.rd(ea))
	def op_cpx(self, ea, m): self.cmp(self.x, self.rd(ea))
	def op_cpy(self, ea, m): self.cmp(self.y, self.rd(ea))
	def op_and(self, ea, m): self.a = self.nz(self.a & self.rd(ea))
	def op_ora(self, ea, m): self.a = self.nz(self.a | self.rd(ea))
	def op_eor(self, ea, m): self.a = self.nz(self.a ^ self.rd(ea))
	def op_bit(self, ea, m):
		v = self.rd(ea)
		self.z = int((self.a & v) == 0)
		self.n = v >> 7
		self.v = v >> 6 & 1
	def rmw(self, ea, m, fn):
		if m == 'acc':
			self.a = self.nz(fn(self.a))
		else:
			self.wr(ea, self.nz(fn(self.rd(ea))))
	def op_asl(self, ea, m):
		def f(v):
			self.c = v >> 7
			return (v << 1) & 0xFF
		self.rmw(ea, m, f)
	def op_lsr(self, ea, m):
		def f(v):
			self.c = v & 1
			return v >> 1
		self.rmw(ea, m, f)
	def op_rol(self, ea, m):
		def f(v):
			r = (v << 1 | self.c) & 0xFF
			self.c = v >> 7
			return r
		self.rmw(ea, m, f)
	def op_ror(self, ea, m):
		def f(v):
			r = v >> 1 | self.c << 7
			self.c = v & 1
			return r
		self.rmw(ea, m, f)
	def op_inc(self, ea, m): self.wr(ea, self.nz((self.rd(ea) + 1) & 0xFF))
	def op_dec(self, ea, m): self.wr(ea, self.nz((self.rd(ea) - 1) & 0xFF))
	def op_inx(self, ea, m): self.x = self.nz((self.x + 1) & 0xFF)
	def op_iny(self, ea, m): self.y = self.nz((self.y + 1) & 0xFF)
	def op_dex(self, ea, m): self.x = self.nz((self.x - 1) & 0xFF)
	def op_dey(self, ea, m): self.y = self.nz((self.y - 1) & 0xFF)
	# flags
	def op_clc(self, ea, m): self.c = 0
	def op_sec(self, ea, m): self.c = 1
	def op_cli(self, ea, m): self.i = 0
	def op_sei(self, ea, m): self.i = 1
	def op_clv(self, ea, m): self.v = 0
	def op_cld(self, ea, m): self.d = 0
	def op_sed(self, ea, m): raise RuntimeError("decimal mode at %04x" % self.pc)
	# branches and jumps
	def br(self, cond, ea):
		if cond:
			self.pc = ea
			self.cycles += 1
	def op_bcc(self, ea, m): self.br(not self.c, ea)
	def op_bcs(self, ea, m): self.br(self.c, ea)
	def op_bne(self, ea, m): self.br(not self.z, ea)
	def op_beq(self, ea, m): self.br(self.z, ea)
	def op_bpl(self, ea, m): self.br(not self.n, ea)
	def op_bmi(self, ea, m): self.br(self.n, ea)
	def op_bvc(self, ea, m): self.br(not self.v, ea)
	def op_bvs(self, ea, m): self.br(self.v, ea)
	def op_jmp(self, ea, m): self.pc = ea
	def op_jsr(self, ea, m):
		r = (self.pc - 1) & 0xFFFF
		self.push(r >> 8)
		self.push(r & 0xFF)
		self.pc = ea
	def op_rts(self, ea, m):
		lo = self.pull()
		self.pc = ((self.pull() << 8 | lo) + 1) & 0xFFFF
	def irq(self):
		self.push(self.pc >> 8)
		self.push(self.pc & 0xFF)
		self.push(self.flags(0))
		self.i = 1
		self.pc = self.rw(0xFFFE)
		self.cycles += 7
	def op_rti(self, ea, m):
		self.setflags(self.pull())
		lo = self.pull()
		self.pc = self.pull() << 8 | lo
	def op_brk(self, ea, m): raise RuntimeError("BRK at %04x" % ((self.pc - 1) & 0xFFFF))
	def op_nop(self, ea, m): pass

OPS = [None] * 256
_table = """
adc 69 imm 2 65 zp 3 75 zpx 4 6d abs 4 7d abx 4 79 aby 4 61 izx 6 71 izy 5
and 29 imm 2 25 zp 3 35 zpx 4 2d abs 4 3d abx 4 39 aby 4 21 izx 6 31 izy 5
asl 0a acc 2 06 zp 5 16 zpx 6 0e abs 6 1e abx 7
bcc 90 rel 2
bcs b0 rel 2
beq f0 rel 2
bit 24 zp 3 2c abs 4
bmi 30 rel 2
bne d0 rel 2
bpl 10 rel 2
brk 00 imp 7
bvc 50 rel 2
bvs 70 rel 2
clc 18 imp 2
cld d8 imp 2
cli 58 imp 2
clv b8 imp 2
cmp c9 imm 2 c5 zp 3 d5 zpx 4 cd abs 4 dd abx 4 d9 aby 4 c1 izx 6 d1 izy 5
cpx e0 imm 2 e4 zp 3 ec abs 4
cpy c0 imm 2 c4 zp 3 cc abs 4
dec c6 zp 5 d6 zpx 6 ce abs 6 de abx 7
dex ca imp 2
dey 88 imp 2
eor 49 imm 2 45 zp 3 55 zpx 4 4d abs 4 5d abx 4 59 aby 4 41 izx 6 51 izy 5
inc e6 zp 5 f6 zpx 6 ee abs 6 fe abx 7
inx e8 imp 2
iny c8 imp 2
jmp 4c abs 3 6c ind 5
jsr 20 abs 6
lda a9 imm 2 a5 zp 3 b5 zpx 4 ad abs 4 bd abx 4 b9 aby 4 a1 izx 6 b1 izy 5
ldx a2 imm 2 a6 zp 3 b6 zpy 4 ae abs 4 be aby 4
ldy a0 imm 2 a4 zp 3 b4 zpx 4 ac abs 4 bc abx 4
lsr 4a acc 2 46 zp 5 56 zpx 6 4e abs 6 5e abx 7
nop ea imp 2
ora 09 imm 2 05 zp 3 15 zpx 4 0d abs 4 1d abx 4 19 aby 4 01 izx 6 11 izy 5
pha 48 imp 3
php 08 imp 3
pla 68 imp 4
plp 28 imp 4
rol 2a acc 2 26 zp 5 36 zpx 6 2e abs 6 3e abx 7
ror 6a acc 2 66 zp 5 76 zpx 6 6e abs 6 7e abx 7
rti 40 imp 6
rts 60 imp 6
sbc e9 imm 2 e5 zp 3 f5 zpx 4 ed abs 4 fd abx 4 f9 aby 4 e1 izx 6 f1 izy 5
sec 38 imp 2
sed f8 imp 2
sei 78 imp 2
sta 85 zp 3 95 zpx 4 8d abs 4 9d abx 5 99 aby 5 81 izx 6 91 izy 6
stx 86 zp 3 96 zpy 4 8e abs 4
sty 84 zp 3 94 zpx 4 8c abs 4
tax aa imp 2
tay a8 imp 2
tsx ba imp 2
txa 8a imp 2
txs 9a imp 2
tya 98 imp 2
"""
for line in _table.strip().splitlines():
	p = line.split()
	for k in range(1, len(p), 3):
		OPS[int(p[k], 16)] = (p[0], p[k + 1], int(p[k + 2]))
for k in range(256):
	if OPS[k] is None:
		OPS[k] = ('ill', 'imp', 2)
def _ill(self, ea, m): raise RuntimeError("illegal opcode %02x at %04x" % (self.m.read((self.pc - 1) & 0xFFFF), (self.pc - 1) & 0xFFFF))
CPU.op_ill = _ill

class Exit(Exception):
	pass

class SimMem:
	def __init__(self, image):
		self.ram = bytearray(65536)
		self.out = []
		self.cpu = None
		i = 0
		while i + 4 <= len(image):
			addr = image[i] | image[i + 1] << 8
			n = image[i + 2] | image[i + 3] << 8
			self.ram[addr:addr + n] = image[i + 4:i + 4 + n]
			i += 4 + n
	def read(self, a):
		if 0xFFF0 <= a <= 0xFFF3:
			return (self.cpu.cycles >> (8 * (a - 0xFFF0))) & 0xFF
		return self.ram[a]
	def write(self, a, v):
		if a == 0xFFF9:
			self.out.append(chr(v))
		elif a == 0xFFF8:
			raise Exit(v)
		elif 0xFFF0 <= a <= 0xFFF7:
			pass
		else:
			self.ram[a] = v

SPRITES = 8
FRAME = 8000 + 2 * SPRITES + 2 + SPRITES + 63 * SPRITES  # a frame in render_preview's file: bitmap, then sprites

def label_font():
	"""The character ROM bytes the bounce program reads for its label: render.h's
	label_font, the same glyphs the host preview draws, at their places in the ROM's
	lower-case set ($D800 + 8 * screen code). The emulator has no ROM otherwise."""
	text = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "render.h")).read()
	table = text[text.index("label_font[] = {"):]
	table = table[:table.index("};")]
	rom = {}
	for c, rows in re.findall(r"\{ '(.)', \{([^}]*)\} \}", table):
		code = ord(c) - ord('a') + 1 if 'a' <= c <= 'z' else ord(c)
		for r, v in enumerate(int(x, 16) for x in rows.split(',') if x.strip()):
			rom[0xD800 + 8 * code + r] = v
	return rom

class C64Mem:
	"""RAM, the CPU port's banking, and the few registers the bounce program touches."""
	def __init__(self, prg):
		self.ram = bytearray(65536)
		load = prg[0] | prg[1] << 8
		self.ram[load:load + len(prg) - 2] = prg[2:]
		self.ram[1] = 0x37
		self.io = {0xDD00: 0x97, 0xD011: 0x1B, 0xD018: 0x15}
		self.cpu = None
		self.log = []
		self.frames = []
		self.line = 0
		self.irq_latch = 0  # $D019's raster bit
		self.chargen = label_font()
	def raster(self):
		return (self.cpu.cycles // 63) % 312
	def port(self):
		return self.ram[1] & 7
	def irq(self):
		"""Latches the raster interrupt as the beam reaches the compare line; whether
		the VIC's IRQ line is low."""
		line = self.raster()
		if line != self.line:
			self.line = line
			if line == self.io.get(0xD012, 0) | (self.io.get(0xD011, 0) & 0x80) << 1:
				self.irq_latch = 1
		return self.irq_latch and self.io.get(0xD01A, 0) & 1
	def read(self, a):
		p = self.port()
		if 0xD000 <= a <= 0xDFFF and p & 3 and p & 4:
			if a == 0xD012:
				return self.raster() & 0xFF
			if a == 0xD011:
				return (self.io.get(a, 0) & 0x7F) | (0x80 if self.raster() >= 256 else 0)
			if a == 0xD019:
				return 0x70 | self.irq_latch | (0x80 if self.irq_latch and self.io.get(0xD01A, 0) & 1 else 0)
			return self.io.get(a, 0)
		if 0xD000 <= a <= 0xDFFF and p & 3 and not p & 4 and a in self.chargen:
			return self.chargen[a]
		if (0xA000 <= a <= 0xBFFF and p & 3 == 3) or (0xE000 <= a <= 0xFFFF and p & 2) or (0xD000 <= a <= 0xDFFF and p & 3 and not p & 4):
			raise RuntimeError("read $%04x from a ROM (port %d) at pc %04x" % (a, p, self.cpu.pc))
		return self.ram[a]
	def write(self, a, v):
		p = self.port()
		if 0xD000 <= a <= 0xDFFF and p & 3 and p & 4:
			if a == 0xD019:
				self.irq_latch &= ~v & 1  # writing a 1 acknowledges
				return
			self.io[a] = v
			self.log.append((self.cpu.cycles, a, v))
			if a == 0xD018:
				self.capture()
			return
		self.ram[a] = v
	def capture(self):
		bank = 3 - (self.io[0xDD00] & 3)
		d018 = self.io[0xD018]
		base = bank * 0x4000
		bitmap = base + (0x2000 if d018 & 8 else 0)
		screen = base + (d018 >> 4) * 0x400
		# The sprites as the VIC will show them with this frame, in render_preview's form:
		# $D000-$D00F, $D010, $D017 (which $D01D must match), $D027-$D02E (the colours,
		# low nibble), then each one's 63 bytes, read where its pointer (the screen's
		# last bytes) points in this bank.
		io = self.io.get
		if io(0xD017, 0) != io(0xD01D, 0) or io(0xD015, 0) != (1 << SPRITES) - 1:
			raise RuntimeError("sprites: $D017 %02x, $D01D %02x, $D015 %02x" % (io(0xD017, 0), io(0xD01D, 0), io(0xD015, 0)))
		sprites = bytes([io(0xD000 + k, 0) for k in range(2 * SPRITES)] + [io(0xD010, 0), io(0xD017, 0)]
			+ [io(0xD027 + k, 0) & 15 for k in range(SPRITES)])
		for i in range(SPRITES):
			at = base + self.ram[screen + 0x3F8 + i] * 64
			if bank in (0, 2) and 0x1000 <= at - base < 0x2000:
				raise RuntimeError("sprite %d at $%04x: the VIC sees the character ROM there" % (i, at))
			sprites += bytes(self.ram[at:at + 63])
		self.frames.append((self.cpu.cycles, bitmap, screen, bytes(self.ram[bitmap:bitmap + 8000]), bytes(self.ram[screen:screen + 1000]), sprites))

def run_sim(path, limit):
	img = open(path, 'rb').read()
	mem = SimMem(img)
	cpu = CPU(mem)
	mem.cpu = cpu
	cpu.pc = mem.ram[0xFFFC] | mem.ram[0xFFFD] << 8
	try:
		while cpu.cycles < limit:
			cpu.step()
	except Exit as e:
		pass
	return ''.join(mem.out)

def run_c64(path, limit, frames):
	prg = open(path, 'rb').read()
	mem = C64Mem(prg)
	cpu = CPU(mem)
	mem.cpu = cpu
	# the BASIC stub: 10 SYS nnnn
	stub = prg[2:20]
	k = stub.index(0x9E)
	digits = bytes(c for c in stub[k + 1:k + 8] if 0x30 <= c <= 0x39)
	cpu.pc = int(digits)
	while cpu.cycles < limit and len(mem.frames) < frames:
		if cpu.pc == 0xFFD2 and mem.port() & 2:   # KERNAL CHROUT: no screen here, just return
			mem.log.append((cpu.cycles, 'CHROUT', cpu.a))
			cpu.op_rts(None, None)
			continue
		# The VIC latches the raster interrupt whether or not the CPU takes it now (an
		# interrupt handler still running, say): it is taken once the I flag clears.
		if mem.irq() and not cpu.i:
			cpu.irq()
		cpu.step()
	return mem, cpu

if __name__ == '__main__':
	if len(sys.argv) > 1 and sys.argv[1] == 'sim':
		# python3 emu6502.py sim program.sim cycles: run a mos-sim image, print its output
		print(run_sim(sys.argv[2], int(float(sys.argv[3]))), end='')
	elif len(sys.argv) > 1 and sys.argv[1] == 'c64':
		# python3 emu6502.py c64 bounce.prg host_frames.bin [flips]: run the .prg until it
		# has shown that many frames, and check them against the host preview's
		mem, cpu = run_c64(sys.argv[2], 10 ** 8, int(sys.argv[4]) if len(sys.argv) > 4 else 9)
		host = open(sys.argv[3], 'rb').read()
		frames = mem.frames
		print("%d frames shown in %d cycles, flipping between %s" % (len(frames), cpu.cycles,
			", ".join(sorted({"bitmap $%04x / screen $%04x" % (bm, sc) for _, bm, sc, _, _, _ in frames}))))
		bad = [k for k, f in enumerate(frames[1:]) if f[3] + f[5] != host[FRAME * k:FRAME * (k + 1)]]
		bad += ["colours"] if any(set(f[4]) != {0xE6} for f in frames) else []
		if len(frames) > 3:
			# the pace once running, from the second frame shown to the last
			per = (frames[-1][0] - frames[1][0]) / (len(frames) - 2)
			print("%d cycles a frame, %.1f frames a second, from the frames shown" % (per, 985248 / per))
		print("frames match the host preview's" if not bad else "frames DIFFER from the host preview's: %s" % bad)
		sys.exit(1 if bad else 0)
	else:
		print(__doc__)

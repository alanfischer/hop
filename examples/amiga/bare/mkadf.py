#!/usr/bin/env python3
"""mkadf.py — a bootable Amiga floppy image (ADF) of the bare-metal program.

  mkadf.py <boot.elf> <boot.bin> <prog.elf> <prog.bin> <prog_moved.bin> <moved_base>
           <out.adf> [heap_kb] [stack_kb]

Sector 0-1: boot.s, its four parameters filled in and its checksum set. From sector 2:
the program's image (prog.bin, linked at 0), then its relocation table: the image
offset of every longword holding an absolute address, as big-endian longwords. Those
are the longwords that differ by exactly moved_base between prog.bin and
prog_moved.bin, the same program linked at moved_base. The rest of the disk is zeros:
there is no filesystem, boot.s reads the sectors directly.
"""
import struct
import subprocess
import sys

NM = 'm68k-linux-gnu-nm'


def symbols(elf):
    out = {}
    undefined = set()
    for line in subprocess.check_output([NM, elf], text=True).splitlines():
        parts = line.split()
        if len(parts) == 2:
            undefined.add(parts[1])
        elif len(parts) == 3:
            out[parts[2]] = int(parts[0], 16)
    return out, undefined


def relocations(image, moved, delta):
    if len(image) != len(moved):
        sys.exit('the two links differ in size')
    offsets = []
    o = 0
    while o < len(image) - 1:
        if image[o] != moved[o] or image[o + 1] != moved[o + 1]:
            if o + 4 > len(image):
                sys.exit(f'difference at {o:#x} at the very end')
            a, = struct.unpack_from('>I', image, o)
            b, = struct.unpack_from('>I', moved, o)
            if (b - a) & 0xffffffff != delta:
                sys.exit(f'longword at {o:#x} differs by {(b - a) & 0xffffffff:#x}, not by the base')
            offsets.append(o)
            o += 4
        else:
            o += 2
    return offsets


def checksum(block):
    s = 0
    for (w,) in struct.iter_unpack('>I', block):
        s += w
        if s > 0xffffffff:
            s = (s & 0xffffffff) + 1
    return ~s & 0xffffffff


def main():
    boot_elf, boot_bin, prog_elf, prog_bin, moved_bin, moved_base, out = sys.argv[1:8]
    heap = int(sys.argv[8]) if len(sys.argv) > 8 else 128
    stack = int(sys.argv[9]) if len(sys.argv) > 9 else 64

    image = open(prog_bin, 'rb').read()
    syms, undefined = symbols(prog_elf)
    if undefined:
        sys.exit(f'undefined symbols: {sorted(undefined)}')
    if syms.get('__image_end') != len(image):
        sys.exit(f'prog.bin is {len(image)} bytes, __image_end says {syms.get("__image_end")}')
    relocs = relocations(image, open(moved_bin, 'rb').read(), int(moved_base, 0))
    end = (syms['_end'] + 7) & ~7
    memsize = end + 8 + heap * 1024 + stack * 1024
    table = b''.join(struct.pack('>I', o) for o in relocs)
    load = image + table
    load += b'\0' * (-len(load) % 512)
    if len(load) > memsize:
        sys.exit('image and table are bigger than the block')

    boot = bytearray(open(boot_bin, 'rb').read())
    if len(boot) > 1024:
        sys.exit('boot block over 1024 bytes')
    boot += b'\0' * (1024 - len(boot))
    bsyms, _ = symbols(boot_elf)
    for name, value in (('memsize', memsize), ('loadsize', len(load)), ('reloff', len(image)), ('nreloc', len(relocs))):
        struct.pack_into('>I', boot, bsyms[name], value)
    struct.pack_into('>I', boot, 4, checksum(bytes(boot)))

    disk = bytes(boot) + load
    if len(disk) > 901120:
        sys.exit(f'{len(disk)} bytes: more than a floppy holds')
    disk += b'\0' * (901120 - len(disk))
    open(out, 'wb').write(disk)
    print(f'{out}: image {len(image)} bytes, {len(relocs)} relocations, block {memsize // 1024} KB '
          f'(bss to {syms["_end"]:#x}, heap {heap} KB, stack {stack} KB)')


main()

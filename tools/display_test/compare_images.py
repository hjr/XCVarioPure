#!/usr/bin/env python3
"""Compare the rendered *.ppm images with the stored *.png images.

usage: compare_images.py RENDERED_DIR IMAGES_DIR [--update]
--update stores the rendered images. For each different image RENDERED_DIR gets NAME_diff.png: stored | rendered | changed pixels.
"""
import pathlib
import struct
import sys
import zlib


def read_ppm(path):
    magic, size, _, pixels = path.read_bytes().split(b'\n', 3)
    assert magic == b'P6'
    w, h = map(int, size.split())
    return w, h, pixels


def write_png(path, w, h, rgb):
    def chunk(tag, data):
        return struct.pack('>I', len(data)) + tag + data + struct.pack('>I', zlib.crc32(tag + data))
    raw = b''.join(b'\0' + rgb[y * w * 3:(y + 1) * w * 3] for y in range(h))
    path.write_bytes(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 2, 0, 0, 0))
                     + chunk(b'IDAT', zlib.compress(raw, 9)) + chunk(b'IEND', b''))


def read_png(path):
    """Only what write_png() writes: 8 bit RGB, no row filters."""
    data, pos, idat = path.read_bytes(), 8, b''
    while pos < len(data):
        n, tag = struct.unpack('>I4s', data[pos:pos + 8])
        body = data[pos + 8:pos + 8 + n]
        if tag == b'IHDR':
            w, h = struct.unpack('>II', body[:8])
        elif tag == b'IDAT':
            idat += body
        pos += n + 12
    raw = zlib.decompress(idat)
    row = w * 3 + 1
    assert not any(raw[y * row] for y in range(h)), f'{path}: row filters are not supported'
    return w, h, b''.join(raw[y * row + 1:(y + 1) * row] for y in range(h))


rendered, images = pathlib.Path(sys.argv[1]), pathlib.Path(sys.argv[2])
update = '--update' in sys.argv
ppms = sorted(rendered.glob('*.ppm'))
bad = 0 if ppms else 1
for ppm in ppms:
    w, h, new = read_ppm(ppm)
    png = images / (ppm.stem + '.png')
    if update:
        write_png(png, w, h, new)
        continue
    if not png.exists():
        print(f'FAIL: {ppm.stem}: no stored image')
        bad += 1
        continue
    _, _, old = read_png(png)
    changed = [i for i in range(0, len(new), 3) if new[i:i + 3] != old[i:i + 3]]
    if not changed:
        print(f'PASS: {ppm.stem}')
        continue
    bad += 1
    most = max(abs(a - b) for i in changed for a, b in zip(new[i:i + 3], old[i:i + 3]))
    print(f'FAIL: {ppm.stem}: {len(changed)} pixels differ, by up to {most}')
    marks = bytearray(len(new))
    for i in changed:
        marks[i:i + 3] = b'\xff\xff\xff'
    r = w * 3
    write_png(rendered / (ppm.stem + '_diff.png'), 3 * w, h,
              b''.join(old[y * r:(y + 1) * r] + new[y * r:(y + 1) * r] + marks[y * r:(y + 1) * r] for y in range(h)))
sys.exit(1 if bad else 0)

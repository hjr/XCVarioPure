"""Generate eglib fonts with 2 or 4 bit anti-aliased glyphs, like eglib's font_generator does with 1 bit:
the same pixel size, glyphs cropped to their inked pixels, the same metrics, high bits first, no row padding.

usage: aa_font.py TTF FAMILY SIZE:BLOCK[,BLOCK...][:ASCENT,DESCENT,LINE_SPACE] ... [--bits=2|4] [--header] > out.c
       e.g. aa_font.py FreeSansBold.ttf FreeFont_FreeSansBold 18:BasicLatin 20:BasicLatin,0xB0
A BLOCK is BasicLatin, Latin1Supplement, a code point like 0xB0 or a range like 0x30-0x39; at most 5 per font.
The fonts are named font_<FAMILY>_<SIZE>px_AA<BITS>, --header prints only their declarations. Given metrics replace
the face's, to stand in for another font; every glyph has to fit them.
Needs freetype-py (pip install freetype-py). The firmware's anti-aliased fonts, from components/eglib:

    python3 font_generator/aa_font.py fonts/freefont-20120503/FreeSansBold.ttf FreeFont_FreeSansBold --bits=2 \
        18:BasicLatin 20:BasicLatin,0xB0,0xB2 28:BasicLatin,0xB0 32:BasicLatin,0xB0 \
        48:0x20,0x2D-0x2E,0x30-0x39,0x6F > eglib/drawing/fonts/freefont/freesansbold_aa2.c
    python3 font_generator/aa_font.py fonts/liberation-fonts-ttf-2.1.2/LiberationSans-Bold.ttf Liberation_SansBold --bits=2 \
        17:BasicLatin:14,-4,18 > eglib/drawing/fonts/liberation/sans_bold_aa2.c

and eglib/drawing/fonts/aa2.h from the same arguments with --header, between its include guard.

The Liberation font stands in for font_Adobe_HelveticaBold_17px, a bitmap font without an outline, with its metrics.
Only the characters the firmware shows are generated: the 48px font is the large vario figure (sign, digits, '.', and
"oo"), the Latin-1 glyphs in use are the degree sign, and the superscript two of m/s² in the 20px menu font.
"""
import sys

import freetype

BLOCKS = {'BasicLatin': (32, 126), 'Latin1Supplement': (161, 255)}


def block_range(block):
    """A named block, a code point like 0xB0 or a range like 0x30-0x39, and the C name of its block."""
    if block in BLOCKS:
        return BLOCKS[block] + (block,)
    first, _, last = block.partition('-')
    first = int(first, 0)
    last = int(last, 0) if last else first
    if last < first:
        sys.exit(f'bad range {block}')
    return first, last, f'U{first:04X}' + (f'_{last:04X}' if last != first else '')

header = '--header' in sys.argv
bits = 4
for a in sys.argv[1:]:
    if a.startswith('--bits='):
        bits = int(a.split('=', 1)[1])
if bits not in (2, 4):
    sys.exit('--bits must be 2 or 4')
levels = (1 << bits) - 1
args = [a for a in sys.argv[1:] if a != '--header' and not a.startswith('--bits=')]
ttf, family = args[0], args[1]
face = freetype.Face(ttf)
out = [] if header else ['#include <eglib/drawing.h>', '']

for spec in args[2:]:
    parts = spec.split(':')
    size, block_names = int(parts[0]), parts[1].split(',')
    name = f'{family}_{size}px_AA{bits}'
    if header:
        out.append(f'extern const struct font_t font_{name};')
        continue
    face.set_pixel_sizes(0, size)
    override = len(parts) > 2
    if override:
        ascent, descent, line_space = (int(v) for v in parts[2].split(','))
    else:
        ascent, descent, line_space = face.size.ascender >> 6, face.size.descender >> 6, face.size.height >> 6
    blocks = [block_range(b) for b in block_names]
    if len(blocks) > 5:
        sys.exit(f'{name}: more than FONT_MAX_UNICODE_BLOCKS (5) blocks')
    for first, last, block in blocks:
        out += [f'static const struct glyph_unicode_block_t unicode_block_{name}_{block} = {{',
                f'  .charcode_start = {first},',
                f'  .charcode_end = {last},',
                '  .glyphs = (const struct glyph_t *[]){']
        for code in range(first, last + 1):
            face.load_char(chr(code), freetype.FT_LOAD_RENDER)
            g = face.glyph
            bm = g.bitmap
            nib = [[(bm.buffer[y * bm.pitch + x] * levels + 127) // 255 for x in range(bm.width)] for y in range(bm.rows)]
            ink = [(x, y) for y, row in enumerate(nib) for x, v in enumerate(row) if v]
            if ink:
                x0, x1 = min(p[0] for p in ink), max(p[0] for p in ink)
                y0, y1 = min(p[1] for p in ink), max(p[1] for p in ink)
            else:
                x0 = x1 = y0 = y1 = 0
                nib = [[0]]
            top = g.bitmap_top - y0
            if override and ink and (top > ascent or top - (y1 - y0 + 1) < descent):
                sys.exit(f'{name}: glyph {code} reaches out of ascent {ascent} / descent {descent}')
            pixels = [nib[y][x] for y in range(y0, y1 + 1) for x in range(x0, x1 + 1)]
            per_byte = 8 // bits
            pixels += [0] * (-len(pixels) % per_byte)
            data = [sum(pixels[i + k] << (8 - bits * (k + 1)) for k in range(per_byte))
                    for i in range(0, len(pixels), per_byte)]
            out += ['    &(const struct glyph_t){',
                    f'      .width = {x1 - x0 + 1},',
                    f'      .height = {y1 - y0 + 1},',
                    f'      .left = {g.bitmap_left + x0},',
                    f'      .top = {top},',
                    f'      .advance = {g.advance.x >> 6},',
                    '      .data = (const uint8_t []){' + ', '.join(hex(b) for b in data) + '},',
                    '    },']
        out += ['  },', '};', '']
    out += [f'const struct font_t font_{name} = {{',
            f'  .pixel_size = {size},',
            f'  .ascent = {ascent},',
            f'  .descent = {descent},',
            f'  .line_space = {line_space},',
            f'  .bits_per_pixel = {bits},',
            '  .unicode_blocks = (const struct glyph_unicode_block_t *[FONT_MAX_UNICODE_BLOCKS]){']
    out += [f'    &unicode_block_{name}_{block},' for _, _, block in blocks]
    out += ['  },', f'  .unicode_blocks_count = {len(blocks)},', '};', '']
print('\n'.join(out))

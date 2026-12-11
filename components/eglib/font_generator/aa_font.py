"""Generate eglib fonts with 4 bit anti-aliased glyphs, like eglib's font_generator does with 1 bit:
the same pixel size, glyphs cropped to their inked pixels, the same metrics, nibbles high first, no row padding.

usage: aa_font.py TTF FAMILY SIZE:BLOCK[,BLOCK...][:ASCENT,DESCENT,LINE_SPACE] ... [--header] > out.c
       e.g. aa_font.py FreeSansBold.ttf FreeFont_FreeSansBold 18:BasicLatin 20:BasicLatin,Latin1Supplement
The fonts are named font_<FAMILY>_<SIZE>px_AA4, --header prints only their declarations. Given metrics replace
the face's, to stand in for another font; every glyph has to fit them.
Needs freetype-py (pip install freetype-py). The firmware's anti-aliased fonts, from components/eglib:

    python3 font_generator/aa_font.py fonts/freefont-20120503/FreeSansBold.ttf FreeFont_FreeSansBold \
        18:BasicLatin 20:BasicLatin,Latin1Supplement 28:BasicLatin,Latin1Supplement \
        32:BasicLatin,Latin1Supplement 48:BasicLatin > eglib/drawing/fonts/freefont/freesansbold_aa4.c
    python3 font_generator/aa_font.py fonts/liberation-fonts-ttf-2.1.2/LiberationSans-Bold.ttf Liberation_SansBold \
        17:BasicLatin:14,-4,18 > eglib/drawing/fonts/liberation/sans_bold_aa4.c

and eglib/drawing/fonts/aa4.h from the same arguments with --header, between its include guard.

The Liberation font stands in for font_Adobe_HelveticaBold_17px, a bitmap font without an outline, with its metrics.
"""
import sys

import freetype

BLOCKS = {'BasicLatin': (32, 126), 'Latin1Supplement': (161, 255)}

header = '--header' in sys.argv
args = [a for a in sys.argv[1:] if a != '--header']
ttf, family = args[0], args[1]
face = freetype.Face(ttf)
out = [] if header else ['#include <eglib/drawing.h>', '']

for spec in args[2:]:
    parts = spec.split(':')
    size, block_names = int(parts[0]), parts[1].split(',')
    name = f'{family}_{size}px_AA4'
    if header:
        out.append(f'extern const struct font_t font_{name};')
        continue
    face.set_pixel_sizes(0, size)
    override = len(parts) > 2
    if override:
        ascent, descent, line_space = (int(v) for v in parts[2].split(','))
    else:
        ascent, descent, line_space = face.size.ascender >> 6, face.size.descender >> 6, face.size.height >> 6
    for block in block_names:
        first, last = BLOCKS[block]
        out += [f'static const struct glyph_unicode_block_t unicode_block_{name}_{block} = {{',
                f'  .charcode_start = {first},',
                f'  .charcode_end = {last},',
                '  .glyphs = (const struct glyph_t *[]){']
        for code in range(first, last + 1):
            face.load_char(chr(code), freetype.FT_LOAD_RENDER)
            g = face.glyph
            bm = g.bitmap
            nib = [[(bm.buffer[y * bm.pitch + x] * 15 + 127) // 255 for x in range(bm.width)] for y in range(bm.rows)]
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
            if len(pixels) % 2:
                pixels.append(0)
            data = [(pixels[i] << 4) | pixels[i + 1] for i in range(0, len(pixels), 2)]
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
            '  .bits_per_pixel = 4,',
            '  .unicode_blocks = (const struct glyph_unicode_block_t *[FONT_MAX_UNICODE_BLOCKS]){']
    out += [f'    &unicode_block_{name}_{block},' for block in block_names]
    out += ['  },', f'  .unicode_blocks_count = {len(block_names)},', '};', '']
print('\n'.join(out))

"""Render run.py's emulated page output using the production ASCII bitmap font.

Requires Pillow. Run tests/lcd_status/run.py first, then this script from the
repository root. PNGs use simulated feedback, not measurements from a board.
"""
from pathlib import Path
import json
import re

from PIL import Image

root = Path(__file__).resolve().parents[2]
build = root / 'build/verification_lcd_status'
source = (root / 'source/module/LCD/lcd_font.h').read_text(encoding='utf-8')
font = [[int(value, 16) for value in re.findall(r'0x[0-9a-fA-F]+', row)]
        for row in re.findall(r'\{((?:\s*0x[0-9A-Fa-f]+\s*,?\s*)+)\}', source)]
assert len(font) == 95 and all(len(glyph) == 16 for glyph in font)
for name in ('preview_page', 'preview_old_page', 'preview_rl_page'):
    data = json.loads((build / f'{name}.json').read_text())
    image = Image.new('RGB', (data['width'], data['height']), (0, 0, 0))
    for x in range(data['divider_x'], data['divider_x'] + data['divider_width']):
        image.putpixel((x, data['divider_y']), (132, 130, 132))
    for row, (text, color) in enumerate(zip(data['rows'], data['colors'])):
        rgb = (((color >> 11) & 31) * 255 // 31,
               ((color >> 5) & 63) * 255 // 63, (color & 31) * 255 // 31)
        for column, char in enumerate(text):
            for y, bits in enumerate(font[ord(char) - 32]):
                for x in range(8):
                    if bits & (1 << x):
                        image.putpixel((column * 8 + x, data['row_y'][row] + y), rgb)
    image.resize((data['width'] * 2, data['height'] * 2), Image.Resampling.NEAREST).save(build / f'{name}.png')
print('Rendered three simulated LCD pages from production font and ARM output.')

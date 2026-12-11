"""Original sign artwork for the sim (drawn here, no third-party images).

Run `python3 -m uamc_sim.sign_art <output dir>` to regenerate the PNGs in
`textures/`. The files are committed so a launch needs no imaging library.
Text uses DejaVu Sans Bold (free licence, a system font on Ubuntu).
"""
import math
from pathlib import Path
import sys

from PIL import Image, ImageDraw, ImageFont

SIZE = 256
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
RED = (200, 16, 24)
BLUE = (0, 84, 166)
WHITE = (250, 250, 250)


def _plate():
    image = Image.new('RGB', (SIZE, SIZE), WHITE)
    return image, ImageDraw.Draw(image)


def _polygon(cx, cy, r, sides, rotation):
    return [(cx + r * math.cos(rotation + 2 * math.pi * i / sides),
             cy + r * math.sin(rotation + 2 * math.pi * i / sides)) for i in range(sides)]


def stop():
    image, draw = _plate()
    draw.polygon(_polygon(128, 128, 122, 8, math.pi / 8), fill=WHITE)
    draw.polygon(_polygon(128, 128, 116, 8, math.pi / 8), fill=RED)
    draw.polygon(_polygon(128, 128, 104, 8, math.pi / 8), outline=WHITE, width=5)
    font = ImageFont.truetype(FONT, 62)
    draw.text((128, 130), 'STOP', font=font, fill=WHITE, anchor='mm')
    return image


def yield_sign():
    image, draw = _plate()
    draw.polygon(_polygon(128, 152, 132, 3, math.pi / 2), fill=RED)
    draw.polygon(_polygon(128, 152, 88, 3, math.pi / 2), fill=WHITE)
    return image


def roundabout():
    image, draw = _plate()
    draw.ellipse((6, 6, 250, 250), fill=BLUE)
    for i in range(3):
        start = 90 + 120 * i
        draw.arc((56, 56, 200, 200), start, start + 85, fill=WHITE, width=14)
        end = math.radians(start + 85)
        tip = (128 + 72 * math.cos(end), 128 + 72 * math.sin(end))
        tangent = end + math.pi / 2
        draw.polygon([
            (tip[0] + 26 * math.cos(tangent), tip[1] + 26 * math.sin(tangent)),
            (tip[0] + 22 * math.cos(end), tip[1] + 22 * math.sin(end)),
            (tip[0] - 22 * math.cos(end), tip[1] - 22 * math.sin(end))], fill=WHITE)
    return image


def parking():
    image, draw = _plate()
    draw.rounded_rectangle((8, 8, 248, 248), radius=28, fill=BLUE)
    draw.text((128, 134), 'P', font=ImageFont.truetype(FONT, 190), fill=WHITE, anchor='mm')
    return image


ART = {'stop': stop, 'yield': yield_sign, 'roundabout': roundabout, 'parking': parking}


def main(argv=None):
    out = Path((argv or sys.argv[1:])[0])
    out.mkdir(parents=True, exist_ok=True)
    for name, draw in ART.items():
        draw().save(out / f'{name}.png')


if __name__ == '__main__':
    main()

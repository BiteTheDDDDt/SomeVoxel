"""Project measured map-1 sand occupancy along Z onto a shared one-centimeter X/Y grid."""
import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from compare_occupancy import load, read_candidate


def font(size):
    for name in ("DejaVuSans.ttf", "arial.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    return ImageFont.load_default()


def project(cells, shape):
    nx, ny, nz = shape
    xy = (cells % nx) + nx * (cells // (nx * nz))
    return np.bincount(xy, minlength=nx * ny).reshape(ny, nx).astype(np.int32)


def colors(layer, limit, signed=False):
    value = np.clip(layer / limit, -1, 1)[:, :, None]
    paper = np.array([247, 247, 243])
    blue, dark, red = np.array([29, 97, 159]), np.array([31, 65, 78]), np.array([184, 67, 34])
    target = np.where(value < 0, blue, red) if signed else dark
    return (paper + (target - paper) * abs(value)).astype(np.uint8)


def render(start, cpu, gpu, out):
    layers = (start, cpu, gpu, gpu - cpu)
    occupied = np.argwhere((start + cpu + gpu) != 0)
    low_y, low_x = occupied.min(axis=0) - 4
    high_y, high_x = occupied.max(axis=0) + 5
    low_x, low_y = max(0, low_x), max(0, low_y)
    high_x, high_y = min(start.shape[1], high_x), min(start.shape[0], high_y)
    scale = min(480 / (high_x - low_x), 205 / (high_y - low_y))
    width, height = round(scale * (high_x - low_x)), round(scale * (high_y - low_y))
    limit = max(int(layer.max()) for layer in layers[:3])
    diff_limit = max(1, int(abs(layers[3]).max()))
    canvas = Image.new("RGB", (1070, 2 * (height + 78) + 80), "white")
    draw = ImageDraw.Draw(canvas)
    draw.text((32, 12), "Map 1   /   sand thickness along Z", font=font(23), fill="#172c39")
    draw.text((32, 45), "Same initial state at tick 24. Projected columns are 1 cm x 1 cm. All panels share the same axes.", font=font(14), fill="#455766")
    titles = ("Shared start  /  tick 24", "Production CPU  /  tick 64",
              "Vulkan, four face sweeps  /  tick 64", "Vulkan minus CPU  /  tick 64")
    for n, layer in enumerate(layers):
        x, y = 40 + 530 * (n % 2), 82 + (height + 78) * (n // 2)
        draw.text((x, y - 7), titles[n], font=font(16), fill="#203742")
        y += 19
        density = layer[low_y:high_y, low_x:high_x][::-1]
        image = Image.fromarray(colors(density, diff_limit if n == 3 else limit, n == 3))
        canvas.paste(image.resize((width, height), Image.Resampling.NEAREST), (x, y))
        for meter in range((low_x + 99) // 100, (high_x + 99) // 100):
            tick = round(x + scale * (100 * meter - low_x))
            draw.line((tick, y + height, tick, y + height + 3), fill="#455766")
            draw.text((tick, y + height + 4), f"{meter} m", font=font(10), fill="#455766")
        for meter in range((low_y + 99) // 100, (high_y + 99) // 100):
            tick = round(y + scale * (high_y - meter * 100))
            draw.text((x - 27, tick - 7), f"{meter} m", font=font(10), fill="#455766")
    draw.text((32, canvas.height - 22), f"Thickness: white 0 to dark {limit} cells. Difference: blue less, red more (scale +/-{diff_limit} cells).",
              font=font(13), fill="#374d59")
    canvas.save(out)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("start", "cpu", "gpu", "fixture", "output"):
        parser.add_argument(key, type=Path)
    args = parser.parse_args()
    bounds = json.loads(args.fixture.read_text(encoding="utf-8"))["world"]
    render(project(load(args.start, bounds), bounds), project(load(args.cpu, bounds), bounds),
           project(read_candidate(args.gpu, bounds, 1, args.fixture), bounds), args.output)

"""Render ROS occupancy grids for the operator console and workbench."""

from io import BytesIO

from PIL import Image


# 0–100 use a light-to-dark ramp. Palette index 101 represents unknown (-1).
FREE, OCCUPIED, UNKNOWN = (244, 246, 242), (41, 57, 49), (174, 184, 180)
PALETTE = bytes(round(start + (end - start) * probability / 100)
                for probability in range(101) for start, end in zip(FREE, OCCUPIED)) + bytes(UNKNOWN)


def render_grid_png(data, width, height):
    if not isinstance(data, list) or len(data) != width * height:
        raise ValueError("data 的长度须等于 width × height。")
    if any(type(cell) is not int or not -1 <= cell <= 100 for cell in data):
        raise ValueError("每格应是 -1（未知）或 0 到 100 的整数。")
    indices = bytes(101 if cell == -1 else cell for cell in data)
    image = Image.frombytes("P", (width, height), indices).transpose(Image.Transpose.FLIP_TOP_BOTTOM)
    image.putpalette(PALETTE)
    out = BytesIO()
    image.save(out, format="PNG")
    return out.getvalue()

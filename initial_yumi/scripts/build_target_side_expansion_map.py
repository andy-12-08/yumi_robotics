"""Visualize screened and physically confirmed target-side expansion evidence."""

import json
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


ROOT = Path(__file__).resolve().parents[2]
IMAGES = ROOT / "images"
BASE = IMAGES / "yumi_pickup_workspace_publication_map.png"
SCREEN = ROOT / "initial_yumi" / "target_side_pickup_frontier.json"
PHYSICAL = ROOT / "initial_yumi" / "target_side_frontier_physical_validation.json"
OUT = IMAGES / "yumi_pickup_workspace_target_side_expansion_experiment.png"


def font(size, bold=False):
    name = "arialbd.ttf" if bold else "arial.ttf"
    return ImageFont.truetype(f"C:/Windows/Fonts/{name}", size)


def project(point):
    left, top, right, bottom = 230, 205, 1700, 1295
    xmin, xmax, ymin, ymax = 0.265, 0.445, -0.295, -0.045
    x, y = point
    return (
        left + (x - xmin) / (xmax - xmin) * (right - left),
        bottom - (y - ymin) / (ymax - ymin) * (bottom - top),
    )


image = Image.open(BASE).convert("RGB")
draw = ImageDraw.Draw(image, "RGBA")
screen = json.loads(SCREEN.read_text(encoding="utf-8"))
physical = json.loads(PHYSICAL.read_text(encoding="utf-8"))
feasible = [tuple(item["xy_m"]) for item in screen.get("feasible", [])]

rows = physical.get("outcomes", [])
confirmed = []
for label in sorted(set(item["label"] for item in rows)):
    trials = [item for item in rows if item["label"] == label]
    if len(trials) == 3 and all(item.get("passed") for item in trials):
        confirmed.append(tuple(trials[0]["xy_m"]))

# Screened candidates: hollow violet squares.
for point in feasible:
    x, y = project(point)
    r = 10
    draw.rectangle((x-r, y-r, x+r, y+r), fill=(255,255,255,220), outline=(117, 78, 149, 255), width=4)

# The currently confirmed expansion segment and its measured points.
confirmed = sorted(confirmed)
if confirmed:
    segment = [(0.340, -0.105)] + confirmed + [(0.370, -0.095)]
    draw.line([project(point) for point in segment], fill=(0, 120, 95, 255), width=10, joint="curve")
for point in confirmed:
    x, y = project(point)
    r = 14
    star = []
    import math
    for index in range(10):
        angle = -math.pi / 2 + index * math.pi / 5
        radius = r if index % 2 == 0 else r * 0.44
        star.append((x + radius * math.cos(angle), y + radius * math.sin(angle)))
    draw.polygon(star, fill=(0,120,95,255), outline=(255,255,255,255), width=2)

draw.rounded_rectangle((965, 132, 1695, 194), radius=12, fill=(255,255,255,245), outline=(207,214,220), width=2)
draw.rectangle((990, 151, 1008, 169), fill=(255,255,255), outline=(117,78,149), width=4)
draw.text((1020, 143), f"IK/collision feasible (n={len(feasible)})", fill=(60,45,73), font=font(22))
draw.polygon([(1328,160),(1335,151),(1342,160),(1335,169)], fill=(0,120,95))
draw.text((1352, 143), f"Physical 3/3 (n={len(confirmed)})", fill=(0,100,79), font=font(22, True))

draw.rounded_rectangle((970, 1075, 1670, 1215), radius=12, fill=(255,255,255,235), outline=(207,214,220), width=2)
draw.multiline_text(
    (995, 1092),
    "Preliminary expansion evidence\n"
    "Center/right physical trials paused when\n"
    "the Isaac file bridge stopped responding.",
    fill=(70,80,88), font=font(22), spacing=7,
)

image.save(OUT, quality=96)
print(OUT)

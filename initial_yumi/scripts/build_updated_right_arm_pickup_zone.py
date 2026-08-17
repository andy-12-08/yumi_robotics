"""Build the single authoritative map from repeated physical validation results."""

import json
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


ROOT = Path(__file__).resolve().parents[2]
REPORT = ROOT / "initial_yumi" / "right_arm_workspace_expansion_physical_validation.json"
OUT = ROOT / "images" / "yumi_right_arm_pickup_zone_updated.png"
SUMMARY = ROOT / "images" / "yumi_right_arm_pickup_zone_updated.json"

OLD = [
    (0.285, -0.200), (0.290, -0.250), (0.330, -0.280), (0.360, -0.280),
    (0.380, -0.265), (0.395, -0.250), (0.410, -0.230), (0.430, -0.185),
    (0.425, -0.160), (0.415, -0.130), (0.400, -0.110), (0.385, -0.090),
    (0.375, -0.085), (0.370, -0.085), (0.360, -0.085), (0.345, -0.090),
    (0.330, -0.110), (0.310, -0.130), (0.305, -0.140),
]


def font(size, bold=False):
    return ImageFont.truetype(f"C:/Windows/Fonts/{'arialbd.ttf' if bold else 'arial.ttf'}", size)


d = json.loads(REPORT.read_text(encoding="utf-8"))
points = [tuple(q) for q in d["candidate_points"]]
outcomes = d["outcomes"]
qualified, unresolved = [], []
for i, point in enumerate(points, 1):
    rows = [r for r in outcomes if r["label"] == f"outside_{i:02d}"]
    if len(rows) == 3 and all(r["passed"] for r in rows):
        qualified.append(point)
    else:
        unresolved.append(point)

W, H = 1900, 1500
image = Image.new("RGB", (W, H), (250, 251, 252))
draw = ImageDraw.Draw(image, "RGBA")
plot = (210, 185, 1750, 1270)
xmin, xmax, ymin, ymax = 0.24, 0.46, -0.31, -0.035


def p(q):
    x, y = q
    return (plot[0] + (x-xmin)/(xmax-xmin)*(plot[2]-plot[0]),
            plot[3] - (y-ymin)/(ymax-ymin)*(plot[3]-plot[1]))


draw.text((plot[0], 35), "Updated right-arm pickup zone", fill=(25, 34, 42), font=font(51, True))
draw.text((plot[0], 102), "Repeated physical pickup–lift–place validation (3/3 per red cell)",
          fill=(83, 94, 103), font=font(27))
for i in range(24, 47):
    x = i / 100
    px, _ = p((x, 0))
    draw.line((px, plot[1], px, plot[3]), fill=(226, 230, 233), width=1)
    if i % 2 == 0:
        draw.text((px-24, plot[3]+14), f"{x:.2f}", fill=(76, 87, 96), font=font(19))
for i in range(-30, -2, 2):
    y = i / 100
    _, py = p((0, y))
    draw.line((plot[0], py, plot[2], py), fill=(226, 230, 233), width=1)
    draw.text((plot[0]-75, py-11), f"{y:.2f}", fill=(76, 87, 96), font=font(19))
draw.rectangle(plot, outline=(135, 145, 153), width=3)

# Old physical region remains neutral; each red 25 mm cell is newly and repeatedly validated.
old_px = [p(q) for q in OLD]
draw.polygon(old_px, fill=(120, 130, 138, 55))
half = 0.0125
for q in qualified:
    a = p((q[0]-half, q[1]-half)); b = p((q[0]+half, q[1]+half))
    draw.rectangle((a[0], b[1], b[0], a[1]), fill=(214, 64, 69, 120), outline=(174, 31, 38), width=3)

# Draw the previous boundary last so the exact expansion beyond it remains apparent.
draw.line(old_px + [old_px[0]], fill=(20, 25, 29), width=7, joint="curve")
for q in qualified:
    x, y = p(q)
    draw.ellipse((x-8, y-8, x+8, y+8), fill=(158, 23, 31), outline=(255, 255, 255), width=2)
for q in unresolved:
    x, y = p(q)
    draw.polygon([(x, y-12), (x+12, y), (x, y+12), (x-12, y)],
                 fill=(232, 151, 38), outline=(122, 76, 10))

target = (0.365, -0.060)
tx, ty = p(target)
draw.polygon([(tx, ty-14), (tx+14, ty), (tx, ty+14), (tx-14, ty)], fill=(0, 122, 92))
draw.text((tx+22, ty-18), "Placement target", fill=(0, 94, 71), font=font(22, True))

draw.text(((plot[0]+plot[2])//2-75, 1330), "x position (m)", fill=(25,34,42), font=font(27, True))
draw.text((30, (plot[1]+plot[3])//2), "y position (m)", fill=(25,34,42), font=font(27, True))
draw.rounded_rectangle((260, 1380, 1660, 1470), radius=14, fill=(255,255,255), outline=(205,211,216), width=2)
draw.rectangle((300, 1411, 326, 1437), fill=(214,64,69,120), outline=(174,31,38), width=3)
draw.text((340, 1408), "New physical expansion (3/3)", fill=(35,43,49), font=font(21))
draw.line((730,1424,770,1424), fill=(20,25,29), width=7)
draw.text((785, 1408), "Previous validated boundary", fill=(35,43,49), font=font(21))
draw.polygon([(1230,1411),(1243,1424),(1230,1437),(1217,1424)], fill=(232,151,38))
draw.text((1255, 1408), "Not qualified", fill=(35,43,49), font=font(21))

image.save(OUT, quality=96)
SUMMARY.write_text(json.dumps({
    "authoritative": True,
    "validation_rule": "three complete physical pickup-lift-transport-place successes",
    "previous_boundary_xy_m": OLD,
    "newly_qualified_expansion_cells_xy_m": qualified,
    "not_physically_qualified_cells_xy_m": unresolved,
    "qualified_count": len(qualified),
    "unresolved_count": len(unresolved),
    "source_report": str(REPORT.relative_to(ROOT)),
}, indent=2), encoding="utf-8")
print(OUT)

"""Build publication-style pickup workspace figures from recorded experiments."""

import json
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


ROOT = Path(__file__).resolve().parents[2]
IMAGES = ROOT / "images"
REGION_DATA = IMAGES / "yumi_validated_pickup_region.json"
CONTEXT_IMAGE = IMAGES / "yumi_validated_pickup_region.png"
FAILURE_REPORT = IMAGES / "failure_examples" / "failure_examples_report.json"
STATUS_DIR = IMAGES / "validated_boundary_frames"

MAP_OUT = IMAGES / "yumi_pickup_workspace_publication_map.png"
FIGURE_OUT = IMAGES / "yumi_pickup_workspace_publication_figure.png"
SVG_OUT = IMAGES / "yumi_pickup_workspace_publication_map.svg"

NAVY = (26, 48, 71)
TEAL = (28, 132, 126)
TEAL_FILL = (86, 184, 174, 78)
ORANGE = (213, 94, 0)
GREEN = (0, 120, 95)
GRID = (218, 224, 228)
TEXT = (35, 43, 50)
MUTED = (93, 105, 115)
PAPER = (250, 251, 252)


def font(size, bold=False):
    name = "arialbd.ttf" if bold else "arial.ttf"
    path = Path("C:/Windows/Fonts") / name
    return ImageFont.truetype(str(path), size) if path.exists() else ImageFont.load_default()


def load_records():
    polygon = json.loads(REGION_DATA.read_text(encoding="utf-8"))["qualified_polygon_world_xy_m"]
    successes = []
    for path in sorted(STATUS_DIR.glob("corner_*_status.json")):
        record = json.loads(path.read_text(encoding="utf-8"))
        if record.get("complete") and record.get("passed"):
            successes.append(tuple(record["corner_xy"]))
    failures = []
    if FAILURE_REPORT.exists():
        report = json.loads(FAILURE_REPORT.read_text(encoding="utf-8"))
        failures = [tuple(case["xy_m"]) for case in report.get("cases", []) if case.get("expected_failure")]
    return [tuple(point) for point in polygon], successes, failures


def make_map(size=(1800, 1500)):
    width, height = size
    image = Image.new("RGB", size, PAPER)
    draw = ImageDraw.Draw(image, "RGBA")
    left, top, right, bottom = 230, 205, width - 100, height - 205
    xmin, xmax = 0.265, 0.445
    ymin, ymax = -0.295, -0.045

    def project(point):
        x, y = point
        px = left + (x - xmin) / (xmax - xmin) * (right - left)
        py = bottom - (y - ymin) / (ymax - ymin) * (bottom - top)
        return px, py

    polygon, successes, failures = load_records()

    draw.text((left, 45), "Experimentally validated pickup workspace", fill=TEXT, font=font(50, True))
    draw.text(
        (left, 112),
        "YuMi right arm  |  world coordinates  |  35 mm cube",
        fill=MUTED,
        font=font(28),
    )

    for x_mm in range(270, 446, 10):
        x = x_mm / 1000.0
        px, _ = project((x, ymin))
        draw.line((px, top, px, bottom), fill=GRID, width=2)
        if x_mm % 20 == 0:
            label = f"{x:.2f}"
            box = draw.textbbox((0, 0), label, font=font(23))
            draw.text((px - (box[2] - box[0]) / 2, bottom + 20), label, fill=MUTED, font=font(23))
    for y_mm in range(-290, -44, 10):
        y = y_mm / 1000.0
        _, py = project((xmin, y))
        draw.line((left, py, right, py), fill=GRID, width=2)
        if y_mm % 20 == 0:
            label = f"{y:.2f}"
            box = draw.textbbox((0, 0), label, font=font(23))
            draw.text((left - 20 - (box[2] - box[0]), py - 13), label, fill=MUTED, font=font(23))

    draw.rectangle((left, top, right, bottom), outline=(145, 155, 164), width=3)
    projected = [project(point) for point in polygon]
    draw.polygon(projected, fill=TEAL_FILL)
    draw.line(projected + [projected[0]], fill=TEAL, width=8, joint="curve")

    for point in successes:
        px, py = project(point)
        radius = 10
        draw.ellipse((px-radius, py-radius, px+radius, py+radius), fill=NAVY, outline=(255, 255, 255), width=3)

    for point in failures:
        px, py = project(point)
        radius = 13
        draw.line((px-radius, py-radius, px+radius, py+radius), fill=ORANGE, width=7)
        draw.line((px-radius, py+radius, px+radius, py-radius), fill=ORANGE, width=7)
        draw.line((px, py+19, px, py+72), fill=ORANGE, width=3)
        draw.text((px-96, py+78), f"Exterior trial\n({point[0]:.3f}, {point[1]:.3f}) m", fill=ORANGE, font=font(22, True), align="center")

    place = (0.365, -0.060)
    px, py = project(place)
    radius = 14
    draw.polygon([(px, py-radius), (px+radius, py), (px, py+radius), (px-radius, py)], fill=GREEN)
    draw.text((px+24, py-18), "Placement target", fill=GREEN, font=font(23, True))

    draw.text(((left+right)//2-65, bottom+75), "x position (m)", fill=TEXT, font=font(28, True))
    y_label = Image.new("RGBA", (280, 50), (0, 0, 0, 0))
    ImageDraw.Draw(y_label).text((0, 0), "y position (m)", fill=TEXT, font=font(28, True))
    y_label = y_label.rotate(90, expand=True)
    image.paste(y_label, (42, (top+bottom)//2-135), y_label)

    legend_y = height - 105
    draw.rounded_rectangle((left, legend_y, right, height-30), radius=16, fill=(255,255,255,238), outline=GRID, width=2)
    x = left + 30
    draw.rectangle((x, legend_y+24, x+34, legend_y+50), fill=TEAL_FILL, outline=TEAL, width=4)
    draw.text((x+50, legend_y+21), "Validated region", fill=TEXT, font=font(23))
    x += 300
    draw.ellipse((x, legend_y+27, x+20, legend_y+47), fill=NAVY)
    draw.text((x+36, legend_y+21), f"Physical success (n={len(successes)})", fill=TEXT, font=font(23))
    x += 390
    draw.line((x, legend_y+27, x+20, legend_y+47), fill=ORANGE, width=5)
    draw.line((x, legend_y+47, x+20, legend_y+27), fill=ORANGE, width=5)
    draw.text((x+36, legend_y+21), f"Exterior failure (n={len(failures)})", fill=TEXT, font=font(23))
    x += 390
    draw.polygon([(x+10,legend_y+25),(x+21,legend_y+37),(x+10,legend_y+49),(x-1,legend_y+37)], fill=GREEN)
    draw.text((x+36, legend_y+21), "Placement target", fill=TEXT, font=font(23))
    return image


def make_figure(map_image):
    canvas = Image.new("RGB", (2400, 1400), (255, 255, 255))
    draw = ImageDraw.Draw(canvas)
    draw.text((90, 48), "Validated pickup workspace of the YuMi right arm", fill=TEXT, font=font(48, True))
    draw.text((90, 110), "Measured boundary trials and robot-relative context", fill=MUTED, font=font(28))

    map_panel = map_image.resize((1450, 1208), Image.Resampling.LANCZOS)
    canvas.paste(map_panel, (45, 165))
    draw.text((65, 180), "a", fill=TEXT, font=font(34, True))

    context = Image.open(CONTEXT_IMAGE).convert("RGB")
    context = context.crop((430, 0, 1600, 760))
    context.thumbnail((800, 800), Image.Resampling.LANCZOS)
    panel_x, panel_y = 1550, 220
    canvas.paste(context, (panel_x, panel_y))
    draw.rectangle((panel_x, panel_y, panel_x+context.width, panel_y+context.height), outline=GRID, width=3)
    draw.text((panel_x+18, panel_y+14), "b", fill=TEXT, font=font(34, True))
    draw.text((panel_x, panel_y+context.height+30), "Robot-relative context", fill=TEXT, font=font(30, True))
    draw.multiline_text(
        (panel_x, panel_y+context.height+82),
        "The top-down panel carries the quantitative\nresult; this view only establishes spatial context.",
        fill=MUTED,
        font=font(25),
        spacing=10,
    )
    draw.multiline_text(
        (panel_x, 1120),
        "Shaded interior: qualified workspace\n"
        "Blue markers: successful physical pick-place trials\n"
        "Orange cross: tested position outside the boundary",
        fill=TEXT,
        font=font(24),
        spacing=12,
    )
    return canvas


def write_svg(polygon, successes, failures):
    # Vector companion for manuscript layout; the PNG remains the review copy.
    def p(point):
        x = 150 + (point[0] - 0.265) / 0.180 * 750
        y = 710 - (point[1] + 0.295) / 0.250 * 570
        return x, y
    poly = " ".join(f"{p(q)[0]:.1f},{p(q)[1]:.1f}" for q in polygon)
    circles = "".join(f'<circle cx="{p(q)[0]:.1f}" cy="{p(q)[1]:.1f}" r="5" fill="#1a3047" stroke="white" stroke-width="1.5"/>' for q in successes)
    crosses = "".join(f'<path d="M {p(q)[0]-7:.1f} {p(q)[1]-7:.1f} L {p(q)[0]+7:.1f} {p(q)[1]+7:.1f} M {p(q)[0]-7:.1f} {p(q)[1]+7:.1f} L {p(q)[0]+7:.1f} {p(q)[1]-7:.1f}" stroke="#d55e00" stroke-width="4"/>' for q in failures)
    svg = f'''<svg xmlns="http://www.w3.org/2000/svg" width="1050" height="850" viewBox="0 0 1050 850">
<rect width="1050" height="850" fill="#fafbfc"/>
<text x="150" y="62" font-family="Arial" font-size="30" font-weight="700" fill="#232b32">Experimentally validated pickup workspace</text>
<text x="150" y="96" font-family="Arial" font-size="17" fill="#5d6973">YuMi right arm | world coordinates | 35 mm cube</text>
<rect x="150" y="140" width="750" height="570" fill="white" stroke="#919ba4"/>
<polygon points="{poly}" fill="#56b8ae" fill-opacity="0.32" stroke="#1c847e" stroke-width="4"/>
{circles}{crosses}
<text x="500" y="765" font-family="Arial" font-size="19" font-weight="700" fill="#232b32">x position (m)</text>
<text transform="translate(65 470) rotate(-90)" font-family="Arial" font-size="19" font-weight="700" fill="#232b32">y position (m)</text>
</svg>'''
    SVG_OUT.write_text(svg, encoding="utf-8")


def main():
    map_image = make_map()
    map_image.save(MAP_OUT, quality=96)
    make_figure(map_image).save(FIGURE_OUT, quality=96)
    write_svg(*load_records())
    print(MAP_OUT)
    print(FIGURE_OUT)
    print(SVG_OUT)


if __name__ == "__main__":
    main()

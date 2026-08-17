"""Create publication-ready annotations for the five task-space target captures."""

from pathlib import Path
import json
from PIL import Image, ImageDraw, ImageFont


ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / "images" / "task-space target images"
OUT = SOURCE
OUT.mkdir(parents=True, exist_ok=True)
CAPTURE = json.loads((SOURCE / "task_space_target_capture.json").read_text(encoding="utf-8"))

FONT = Path(r"C:\Windows\Fonts\arial.ttf")
BOLD = Path(r"C:\Windows\Fonts\arialbd.ttf")
ITALIC = Path(r"C:\Windows\Fonts\ariali.ttf")

WHITE = (255, 255, 255, 244)
INK = (25, 38, 55, 255)
BLUE = (0, 104, 183, 255)
CYAN = (0, 169, 224, 255)
GREEN = (0, 145, 110, 255)
ORANGE = (230, 126, 34, 255)
MAGENTA = (185, 45, 120, 255)
GRAY = (90, 102, 115, 255)


def font(size, bold=False, italic=False):
    path = BOLD if bold else ITALIC if italic else FONT
    return ImageFont.truetype(str(path), size)


def arrow(draw, start, end, color, width=6, head=16, both=False):
    import math
    draw.line([start, end], fill=color, width=width)
    def head_at(tip, tail):
        a = math.atan2(tip[1] - tail[1], tip[0] - tail[0])
        p1 = (tip[0] - head * math.cos(a - 0.55), tip[1] - head * math.sin(a - 0.55))
        p2 = (tip[0] - head * math.cos(a + 0.55), tip[1] - head * math.sin(a + 0.55))
        draw.polygon([tip, p1, p2], fill=color)
    head_at(end, start)
    if both:
        head_at(start, end)


def label(draw, xy, text, color=INK, size=31, bold=False, anchor="la", box=True):
    f = font(size, bold=bold)
    if box:
        box0 = draw.textbbox(xy, text, font=f, anchor=anchor, stroke_width=0)
        pad = 8
        draw.rounded_rectangle((box0[0]-pad, box0[1]-pad, box0[2]+pad, box0[3]+pad),
                               radius=8, fill=WHITE, outline=(210, 218, 226, 255), width=2)
    draw.text(xy, text, font=f, fill=color, anchor=anchor)


def target(draw, p, color=ORANGE):
    x, y = p
    draw.ellipse((x-18, y-18, x+18, y+18), fill=(255,255,255,230), outline=color, width=6)
    draw.line((x-28,y,x+28,y), fill=color, width=5)
    draw.line((x,y-28,x,y+28), fill=color, width=5)


def inset(draw, mode, show_clearance=True, stage=None):
    # Two orthographic views make the horizontal corrections and vertical clearance unambiguous.
    x0, y0, x1, y1 = 55, 605, 650, 945
    draw.rounded_rectangle((x0,y0,x1,y1), radius=18, fill=WHITE, outline=(175,188,200,255), width=3)
    draw.text((80,630), "TARGET CONSTRUCTION", font=font(26, bold=True), fill=INK)
    # Top view: horizontal x-y coordinates.
    draw.text((90,682), "TOP VIEW (x-y)", font=font(23, bold=True), fill=GRAY)
    c = (210,825); t = c if mode == "pick" else (300,760)
    draw.ellipse((c[0]-13,c[1]-13,c[0]+13,c[1]+13), fill=CYAN)
    target(draw,t,MAGENTA)
    if mode == "pick":
        label(draw,(260,850),"Δx_pick = 0;  Δy_pick = 0",BLUE,19,bold=True,anchor="ma",box=False)
        label(draw,(210,880),"TCP target coincides with perceived center",CYAN,17,anchor="ma",box=False)
    else:
        draw.line((c[0],c[1],t[0],c[1]), fill=BLUE, width=5)
        arrow(draw,(t[0],c[1]),t,MAGENTA,width=5,head=13)
        label(draw,(250,850),"Δx_place = +3.2 mm",BLUE,18,bold=True,anchor="ma",box=False)
        label(draw,(322,804),"Δy_place = −16.6 mm",MAGENTA,18,bold=True,anchor="lm",box=False)
        label(draw,(170,880),"marker center",CYAN,20,anchor="ma",box=False)
    # Side view: vertical z coordinate.
    draw.text((390,682), "SIDE VIEW (z)", font=font(23, bold=True), fill=GRAY)
    draw.line((385,874,590,874), fill=(170,180,190,255), width=4)
    low=(470,850); high=(470,745)
    # The lift figure shows only its current target; the lower level is a
    # distance reference rather than another displayed target marker.
    if stage != "lift_target":
        target(draw,low,GREEN)
    if show_clearance:
        target(draw,high,ORANGE)
        arrow(draw,(535,845),(535,750),ORANGE,width=5,head=13,both=True)
        label(draw,(555,798),"h",ORANGE,27,bold=True,anchor="lm",box=False)
        side_note = "start: p_pick; only z changes" if stage == "lift_target" else "same x-y; only z changes"
        draw.text((380,902), side_note, font=font(20), fill=GRAY)
    else:
        draw.text((400,902), "contact level", font=font(20), fill=GRAY)


SPECS = [
    ("approach_target", "01_approach_target.png", "01_approach_target_labeled.png", "APPROACH TARGET",
     "p_approach = [x_c + Δx_pick,  y_c + Δy_pick,  z_c + h]ᵀ",
     "Commanded TCP is h = 105 mm above the perceived contact target.", "pick"),
    ("pick_target", "02_pickup_contact_target.png", "02_pickup_contact_target_labeled.png", "PICKUP CONTACT TARGET",
     "p_pick = [x_c + Δx_pick,  y_c + Δy_pick,  z_c]ᵀ",
     "Pickup calibration is zero; the TCP target equals the perceived cube center.", "pick"),
    ("lift_target", "03_lift_target.png", "03_lift_target_labeled.png", "LIFT TARGET",
     "p_lift = p_pick + [0, 0, h]ᵀ",
     "After closure, the commanded TCP rises by h at unchanged task-space x-y.", "pick"),
    ("place_above_target", "04_above_placement_target.png", "04_above_placement_target_labeled.png", "ABOVE-PLACEMENT TARGET",
     "p_place-above = p_place + [0, 0, h]ᵀ",
     "Horizontal placement calibration and vertical clearance are shown separately.", "place"),
    ("place_target", "05_placement_contact_target.png", "05_placement_contact_target_labeled.png", "PLACEMENT CONTACT TARGET",
     "p_place = [x_place + Δx_place,  y_place + Δy_place,  z_place]ᵀ",
     "The release target includes +3.2 mm in x and −16.6 mm in y.", "place"),
]


for key, src, dst, title, equation, subtitle, mode in SPECS:
    im = Image.open(SOURCE/src).convert("RGBA")
    draw = ImageDraw.Draw(im, "RGBA")
    record = CAPTURE["saved"][key]
    px = record["geometry_pixel"]
    tcp = tuple(px[key if key in px else "pick_contact"])
    if key == "lift_target":
        tcp = tuple(px["approach"])
    elif key == "place_above_target":
        tcp = tuple(px["place_above"])
    elif key == "place_target":
        tcp = tuple(px["place_contact"])
    elif key == "approach_target":
        tcp = tuple(px["approach"])
    elif key == "pick_target":
        tcp = tuple(px["pick_contact"])
    show_clearance = key not in {"pick_target", "place_target"}
    # Header band
    draw.rectangle((0,0,1600,178), fill=(247,250,253,248))
    draw.line((0,178,1600,178), fill=(184,196,208,255), width=3)
    draw.text((55,30), title, font=font(40,bold=True), fill=INK)
    draw.text((55,86), equation, font=font(31,bold=True), fill=BLUE)
    draw.text((55,132), subtitle, font=font(25), fill=GRAY)

    # Rigorously projected points from the live capture manifest.
    target(draw,tcp,ORANGE)
    legend_items = [(ORANGE, "crosshair — commanded gripper_r_tcp")]

    if mode == "pick":
        cube = tuple(px["cube_center"])
        draw.ellipse((cube[0]-12,cube[1]-12,cube[0]+12,cube[1]+12), fill=GREEN, outline=INK, width=3)
        legend_items.append((GREEN, "dot — independently measured cube center"))
        low = tuple(px["pick_contact"]); high = tuple(px["approach"])
        if show_clearance:
            arrow(draw,low,high,ORANGE,width=5,head=14,both=True)
            label(draw,((low[0]+high[0])/2+25,(low[1]+high[1])/2),"h = 105 mm",ORANGE,24,bold=True,anchor="lm")
    else:
        marker = tuple(px["place_marker_at_contact_z"])
        contact = tuple(px["place_contact"]); above = tuple(px["place_above"])
        target(draw,marker,GREEN)
        legend_items.append((GREEN, "crosshair — placement-marker center reference"))
        arrow(draw,marker,contact,MAGENTA,width=5,head=13)
        legend_items.append((MAGENTA, "arrow — Δx_place = +3.2 mm; Δy_place = −16.6 mm"))
        if show_clearance:
            arrow(draw,contact,above,ORANGE,width=5,head=14,both=True)
            label(draw,((contact[0]+above[0])/2+25,(contact[1]+above[1])/2),"h = 105 mm",ORANGE,24,bold=True,anchor="lm")
    inset(draw,mode,show_clearance=show_clearance,stage=key)
    # Coordinate-frame reminder beside the physical reference.
    ox, oy = 700, 895
    arrow(draw,(ox,oy),(ox+75,oy),BLUE,width=5,head=13)
    arrow(draw,(ox,oy),(ox-45,oy-45),MAGENTA,width=5,head=13)
    arrow(draw,(ox,oy),(ox,oy-82),GREEN,width=5,head=13)
    draw.text((ox+82,oy-14),"x",font=font(23,bold=True),fill=BLUE)
    draw.text((ox-70,oy-68),"y",font=font(23,bold=True),fill=MAGENTA)
    draw.text((ox+12,oy-88),"z",font=font(23,bold=True),fill=GREEN)
    # Uncluttered legend in unused image space; colored symbols match the projected overlay.
    lx0, ly0, lx1 = 1110, 250, 1550
    lh = 45 + 34 * len(legend_items)
    draw.rounded_rectangle((lx0,ly0,lx1,ly0+lh), radius=14, fill=WHITE, outline=(175,188,200,255), width=3)
    draw.text((1135,270), "PROJECTED GEOMETRY", font=font(22,bold=True), fill=INK)
    for i, (color, item) in enumerate(legend_items):
        yy = 315 + 34*i
        draw.ellipse((1137,yy-8,1153,yy+8), fill=color, outline=INK, width=2)
        draw.text((1170,yy), item, font=font(17), fill=INK, anchor="lm")
    im.convert("RGB").save(OUT/dst, quality=96, subsampling=0, dpi=(300,300))

print(f"Wrote {len(SPECS)} labeled figures to {OUT}")

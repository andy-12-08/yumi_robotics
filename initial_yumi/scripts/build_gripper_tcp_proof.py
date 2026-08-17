"""Create a precise explanatory diagram of the fixed YuMi right-gripper TCP."""

from pathlib import Path
from PIL import Image, ImageDraw, ImageFont


ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "images" / "task-space target images" / "gripper_tcp_proof.png"
OUT.parent.mkdir(parents=True, exist_ok=True)

W, H = 1800, 1100
im = Image.new("RGB", (W, H), "#F7FAFD")
d = ImageDraw.Draw(im)

FONT = Path(r"C:\Windows\Fonts\arial.ttf")
BOLD = Path(r"C:\Windows\Fonts\arialbd.ttf")

INK = "#172637"
GRAY = "#5A6673"
LIGHT = "#DCE6EE"
BLUE = "#0068B7"
ORANGE = "#E67E22"
CYAN = "#00A9E0"
GREEN = "#00916E"
MAGENTA = "#B92D78"
WHITE = "#FFFFFF"


def f(size, bold=False):
    return ImageFont.truetype(str(BOLD if bold else FONT), size)


def arrow(start, end, color, width=6, head=18, both=False):
    import math
    d.line([start, end], fill=color, width=width)
    def cap(tip, tail):
        a = math.atan2(tip[1] - tail[1], tip[0] - tail[0])
        p1 = (tip[0] - head * math.cos(a - 0.55), tip[1] - head * math.sin(a - 0.55))
        p2 = (tip[0] - head * math.cos(a + 0.55), tip[1] - head * math.sin(a + 0.55))
        d.polygon([tip, p1, p2], fill=color)
    cap(end, start)
    if both:
        cap(start, end)


def cross(p, color, radius=20):
    x, y = p
    d.ellipse((x-radius, y-radius, x+radius, y+radius), fill=WHITE, outline=color, width=6)
    d.line((x-radius-13, y, x+radius+13, y), fill=color, width=5)
    d.line((x, y-radius-13, x, y+radius+13), fill=color, width=5)


def box(rect, radius=18, fill=WHITE, outline=LIGHT, width=3):
    d.rounded_rectangle(rect, radius=radius, fill=fill, outline=outline, width=width)


# Header
d.rectangle((0, 0, W, 160), fill="#EEF4F8")
d.text((65, 38), "WHERE gripper_r_tcp IS MEASURED FROM", font=f(45, True), fill=INK)
d.text((68, 102), "A fixed coordinate frame on the right gripper — not a point redefined by perception.", font=f(25), fill=GRAY)

# Left: simplified gripper geometry.
box((55, 205, 1055, 1015))
d.text((95, 242), "RIGHT GRIPPER: LOCAL GEOMETRY", font=f(29, True), fill=INK)
d.text((95, 285), "Illustration in the gripper's own coordinate system", font=f(22), fill=GRAY)

# Gripper body and wrist.
d.rounded_rectangle((350, 390, 750, 620), radius=42, fill="#C9D6E0", outline=INK, width=4)
d.rounded_rectangle((440, 335, 660, 410), radius=30, fill="#AEBFCD", outline=INK, width=4)
d.text((430, 475), "gripper_r_base", font=f(31, True), fill=INK)
d.text((454, 520), "fixed parent frame", font=f(23), fill=GRAY)

# Fingers and pads.
d.rounded_rectangle((385, 615, 490, 870), radius=35, fill="#D8E3EA", outline=INK, width=4)
d.rounded_rectangle((610, 615, 715, 870), radius=35, fill="#D8E3EA", outline=INK, width=4)
d.rounded_rectangle((395, 830, 480, 900), radius=20, fill="#7095AD", outline=INK, width=3)
d.rounded_rectangle((620, 830, 705, 900), radius=20, fill="#7095AD", outline=INK, width=3)
d.text((290, 918), "left finger tip", font=f(21), fill=GRAY)
d.text((660, 918), "right finger tip", font=f(21), fill=GRAY)

# Base frame origin and local axes.
base = (550, 505)
d.ellipse((base[0]-10, base[1]-10, base[0]+10, base[1]+10), fill=INK)
arrow(base, (690, 505), BLUE, 6, 16)
arrow(base, (470, 585), MAGENTA, 6, 16)
arrow(base, (550, 680), GREEN, 6, 16)
d.text((700, 490), "x", font=f(25, True), fill=BLUE)
d.text((440, 575), "y", font=f(25, True), fill=MAGENTA)
d.text((565, 675), "z", font=f(25, True), fill=GREEN)
d.text((305, 565), "origin of gripper_r_base", font=f(23, True), fill=INK)
arrow((445, 550), (535, 512), INK, 3, 12)

# TCP as fixed offset from base.
tcp = (550, 590)
cross(tcp, ORANGE, 20)
arrow((595, 520), (595, 575), ORANGE, 6, 15, both=True)
d.text((620, 525), "fixed local +z offset", font=f(23, True), fill=ORANGE)
d.text((620, 560), "36.861 mm", font=f(28, True), fill=ORANGE)
d.text((650, 585), "gripper_r_tcp", font=f(28, True), fill=ORANGE)
arrow((655, 605), (580, 592), ORANGE, 4, 13)

# Finger-tip midpoint.
mid = (550, 865)
d.ellipse((mid[0]-15, mid[1]-15, mid[0]+15, mid[1]+15), fill=CYAN, outline=INK, width=3)
d.line((480, 865, 620, 865), fill=CYAN, width=4)
d.text((600, 840), "live finger-tip midpoint", font=f(25, True), fill=CYAN)
d.text((600, 875), "calculated from both fingers", font=f(21), fill=GRAY)

# Right-side explanation.
box((1100, 205, 1745, 565))
d.text((1140, 250), "FIXED TCP DEFINITION", font=f(30, True), fill=INK)
d.text((1140, 315), "gripper_r_tcp is attached to", font=f(25), fill=GRAY)
d.text((1140, 352), "gripper_r_base by one fixed transform:", font=f(25), fill=GRAY)
d.rounded_rectangle((1140, 400, 1685, 490), radius=12, fill="#EEF4F8", outline=LIGHT, width=2)
d.text((1180, 422), "[0.077, 0.145, 36.861] mm", font=f(29, True), fill=BLUE)
d.text((1140, 515), "In the pickup pose, local +z points down toward the fingers.", font=f(20), fill=INK)

box((1100, 600, 1745, 1015))
d.text((1140, 645), "WHY THE CYAN POINT CAN DIFFER", font=f(30, True), fill=INK)
lines = [
    "• It is independently computed from the",
    "  two current finger-tip transforms.",
    "• It can vary with finger opening and the",
    "  modeled finger geometry.",
    "• It is used to validate the grasp; the IK",
    "  controller does not command this point directly.",
]
y = 705
for line in lines:
    d.text((1145, y), line, font=f(23), fill=GRAY)
    y += 40
d.text((1140, 940), "Perception supplies a TARGET WORLD POSITION;", font=f(21, True), fill=GREEN)
d.text((1140, 970), "it does not redefine gripper_r_tcp.", font=f(21, True), fill=GREEN)

# Footer statement.
d.text((65, 1040), "Orange: predefined motion-control frame    •    Cyan: separately measured physical reference", font=f(24, True), fill=INK)

im.save(OUT, dpi=(300, 300))
print(f"Wrote {OUT}")

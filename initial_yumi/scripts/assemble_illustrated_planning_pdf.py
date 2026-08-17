"""Insert five publication figure pages after Section 3 of the planning PDF."""

from io import BytesIO
from pathlib import Path
import shutil

from pypdf import PdfReader, PdfWriter
from reportlab.lib.colors import HexColor
from reportlab.lib.pagesizes import letter
from reportlab.lib.utils import ImageReader
from reportlab.pdfgen import canvas
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont


ROOT = Path(__file__).resolve().parents[2]
OUTPUT = ROOT / "initial_yumi" / "docs" / "YuMi_Planning_Explanation.pdf"
BACKUP = ROOT / "YuMi_Planning_Explanation_before_task_space_update.pdf"
TEMP_OUTPUT = OUTPUT.with_suffix(".tmp.pdf")
FIG_DIR = ROOT / "images" / "task-space target images"

FIGURES = [
    ("01_approach_target_labeled.png", "Figure 3.1 — Approach target"),
    ("02_pickup_contact_target_labeled.png", "Figure 3.2 — Pickup contact target"),
    ("03_lift_target_labeled.png", "Figure 3.3 — Lift target"),
    ("04_above_placement_target_labeled.png", "Figure 3.4 — Above-placement target"),
    ("05_placement_contact_target_labeled.png", "Figure 3.5 — Placement contact target"),
]

pdfmetrics.registerFont(TTFont("DejaVu", r"C:\Windows\Fonts\arial.ttf"))
pdfmetrics.registerFont(TTFont("DejaVu-Bold", r"C:\Windows\Fonts\arialbd.ttf"))


def wrapped(c, text, x, y, width, size=10.2, leading=15, font_name="DejaVu"):
    words = text.split()
    lines, current = [], ""
    for word in words:
        candidate = word if not current else current + " " + word
        if pdfmetrics.stringWidth(candidate, font_name, size) <= width:
            current = candidate
        else:
            lines.append(current)
            current = word
    if current:
        lines.append(current)
    c.setFont(font_name, size)
    for line in lines:
        c.drawString(x, y, line)
        y -= leading
    return y


def section_header(c, page_w, page_h, title):
    c.setFillColor(HexColor("#172637"))
    c.setFont("DejaVu-Bold", 18)
    c.drawString(43, page_h - 45, title)
    c.setStrokeColor(HexColor("#B8C4D0"))
    c.line(43, page_h - 57, page_w - 43, page_h - 57)
    return page_h - 86


def section_footer(c, page_w):
    c.setFillColor(HexColor("#5A6673"))
    c.setFont("DejaVu", 8.5)
    c.drawRightString(page_w - 43, 25, "YuMi Autonomous Pick-and-Place Simulation")


def add_tcp_and_calibration_pages(c, page_w, page_h):
    """Add the detailed TCP and placement-calibration explanation requested for Section 3."""
    y = section_header(c, page_w, page_h, "3.2 One fixed TCP; multiple commanded targets")
    c.setFillColor(HexColor("#172637"))
    y = wrapped(c, "There is one gripper_r_tcp frame throughout approach, pickup, lift, transport, and placement. It is a fixed point on the right gripper, attached to gripper_r_base by a constant local transform.", 50, y, page_w-100, 10.5, 16)
    y -= 10
    c.setFillColor(HexColor("#0068B7"))
    c.setFont("DejaVu-Bold", 13)
    c.drawCentredString(page_w / 2, y, "base-to-TCP offset = [0.077, 0.145, 36.861] mm")
    y -= 38
    c.setFillColor(HexColor("#172637"))
    y = wrapped(c, "This base-to-TCP offset never changes with cube location, approach height, or placement. The gripper base is a mounting/wrist frame; the TCP is the task reference point. For any TCP destination, inverse kinematics computes the gripper-base pose and arm joints required to put that same fixed TCP there.", 50, y, page_w-100, 10.2, 15)
    y -= 12
    c.setFont("DejaVu-Bold", 12)
    c.drawString(50, y, "The fixed TCP is commanded to different world-space targets:")
    y -= 30
    c.setFillColor(HexColor("#0068B7"))
    c.setFont("DejaVu-Bold", 12.5)
    c.drawCentredString(page_w / 2, y, "p_approach = [x_c, y_c, z_c + h]")
    y -= 28
    c.drawCentredString(page_w / 2, y, "p_pick = [x_c, y_c, z_c]")
    y -= 28
    c.drawCentredString(page_w / 2, y, "p_place = [x_marker + 3.2 mm, y_marker - 16.6 mm, z_place]")
    y -= 38
    c.setFillColor(HexColor("#172637"))
    y = wrapped(c, "Therefore, there is not an approach TCP and a placement TCP. The 36.861 mm base-to-TCP offset is always present; only the commanded world target changes. The clearance h = 105 mm is a world-z displacement from the contact target, not a change to the TCP definition.", 50, y, page_w-100, 10.2, 15)
    section_footer(c, page_w)
    c.showPage()

    y = section_header(c, page_w, page_h, "3.3 Placement reference and empirical calibration")
    c.setFillColor(HexColor("#172637"))
    y = wrapped(c, "The green placement marker is a fixed geometric reference. It does not move by the calibration values. The controller creates the destination for the same fixed gripper TCP by applying the calibrated horizontal correction to the marker centre.", 50, y, page_w-100, 10.5, 16)
    y -= 13
    c.setFillColor(HexColor("#0068B7"))
    c.setFont("DejaVu-Bold", 13)
    c.drawCentredString(page_w / 2, y, "p_place,TCP = p_marker + [+3.2, -16.6, 0] mm")
    y -= 32
    c.drawCentredString(page_w / 2, y, "p_above-place,TCP = p_marker + [+3.2, -16.6, +105] mm")
    y -= 40
    c.setFillColor(HexColor("#172637"))
    y = wrapped(c, "The correction is a marker-to-TCP destination offset, not a property of the marker and not a different TCP. In the figures, green denotes the marker reference; purple and orange denote the corrected TCP target in top-view and three-dimensional views respectively.", 50, y, page_w-100, 10.2, 15)
    y -= 12
    c.setFont("DejaVu-Bold", 12)
    c.drawString(50, y, "Why is placement correction non-zero, while pickup correction is zero?")
    y -= 25
    c.setFont("DejaVu", 10.2)
    y = wrapped(c, "The placement value [+3.2, -16.6] mm is a fixed empirical tool/object correction from repeated physical-contact placement trials against the marker centre. Possible systematic effects include grasp offset, TCP/tool geometry approximation, marker registration error, and contact or release behaviour. It is stored as a constant and is not recalculated online for each run.", 50, y, page_w-100, 10.2, 15)
    y -= 12
    y = wrapped(c, "Pickup deliberately uses delta_x,pick = 0 and delta_y,pick = 0 because no repeatable horizontal pickup offset has been calibrated into this controller. That does not prove physical pickup error is always zero; it means the pickup TCP target is the perceived cube position.", 50, y, page_w-100, 10.2, 15)
    y -= 12
    c.setFont("DejaVu-Bold", 12)
    c.drawString(50, y, "How would the placement correction be calculated?")
    y -= 25
    c.setFont("DejaVu", 10.2)
    y = wrapped(c, "Command several placements directly at the marker centre, measure each final systematic placement error, average the errors, then command the opposite mean offset on future trials: delta_place is approximately minus the mean placement error. The present script stores the final values, but does not contain the original trial data or an automatic fitting procedure.", 50, y, page_w-100, 10.2, 15)
    section_footer(c, page_w)
    c.showPage()


def make_legacy_figure_pdf():
    stream = BytesIO()
    c = canvas.Canvas(stream, pagesize=letter, pageCompression=1)
    page_w, page_h = letter
    # Explanatory page requested for Section 3.
    c.setFillColor(HexColor("#172637"))
    c.setFont("DejaVu-Bold", 18)
    c.drawString(43, page_h - 45, "3.1 TCP, object center, and calibrated targets")
    c.setStrokeColor(HexColor("#B8C4D0"))
    c.line(43, page_h - 57, page_w - 43, page_h - 57)
    y = page_h - 86
    bullets = [
        "The commanded TCP is the gripper_r_tcp frame. It is fixed to gripper_r_base with the local offset [0.00008, 0.00015, 0.03686] m (approximately).",
        "Conceptually, the TCP represents the central grasp point between the two fingers.",
        "For grasp validation, the controller separately calculates the actual midpoint between the two finger tips from the live USD transforms.",
        "The cube position (x_c, y_c, z_c) denotes the cube center. The controller treats the cube USD origin as centered.",
        "The placement reference is the geometric center of the green placement marker.",
    ]
    c.setFillColor(HexColor("#172637"))
    for item in bullets:
        c.setFont("DejaVu-Bold", 11)
        c.drawString(50, y, "•")
        y = wrapped(c, item, 68, y, page_w - 118, 10.2, 15)
        y -= 8
    c.setFillColor(HexColor("#F3F7FA"))
    c.roundRect(48, y-67, page_w-96, 57, 8, fill=1, stroke=0)
    c.setFillColor(HexColor("#172637"))
    c.setFont("DejaVu-Bold", 16)
    c.drawCentredString(page_w/2, y-34, "TCP and object-reference frames")
    y -= 92
    y = wrapped(c, "At contact, the TCP target is aligned with the perceived cube center plus the calibrated horizontal corrections:", 50, y, page_w-100, 10.5, 16)
    c.setFont("DejaVu-Bold", 13)
    c.setFillColor(HexColor("#0068B7"))
    c.drawCentredString(page_w/2, y-14, "x_TCP = x_c + Δx_pick       y_TCP = y_c + Δy_pick")
    y -= 45
    c.setFillColor(HexColor("#172637"))
    y = wrapped(c, "For pickup, the configured calibration corrections are Δx_pick = 0 and Δy_pick = 0. A small separation between the independently measured USD cube center and the commanded target is therefore a perception residual, not a pickup calibration offset.", 50, y, page_w-100, 10.2, 15)
    y -= 10
    y = wrapped(c, "For placement, Δx_place = +3.2 mm and Δy_place = −16.6 mm. The figures distinguish this horizontal marker-to-contact correction from the vertical clearance h = 105 mm.", 50, y, page_w-100, 10.2, 15)
    y -= 10
    wrapped(c, "In each annotated scene, the orange crosshair is the commanded TCP target and the green symbol is the independently projected cube or placement-marker reference.", 50, y, page_w-100, 10.2, 15)
    c.setFillColor(HexColor("#5A6673"))
    c.setFont("DejaVu", 8.5)
    c.drawRightString(page_w - 43, 25, "YuMi Autonomous Pick-and-Place Simulation")
    c.showPage()

    add_tcp_and_calibration_pages(c, page_w, page_h)

    for name, caption in FIGURES:
        path = FIG_DIR / name
        if not path.exists():
            raise FileNotFoundError(path)
        c.setFillColor(HexColor("#172637"))
        c.setFont("Helvetica-Bold", 16)
        c.drawString(43, page_h - 42, "3. Converting perception into task-space targets")
        c.setStrokeColor(HexColor("#B8C4D0"))
        c.line(43, page_h - 53, page_w - 43, page_h - 53)

        # Original figures are 1600 x 1000 (1.6:1); keep their full aspect ratio.
        draw_w = page_w - 70
        draw_h = draw_w / 1.6
        y = (page_h - draw_h) / 2 + 8
        c.drawImage(ImageReader(str(path)), 35, y, width=draw_w, height=draw_h,
                    preserveAspectRatio=True, mask="auto")
        c.setFillColor(HexColor("#172637"))
        c.setFont("Helvetica-Bold", 12)
        c.drawCentredString(page_w / 2, y - 24, caption)
        c.setFillColor(HexColor("#5A6673"))
        c.setFont("Helvetica", 9.5)
        c.drawCentredString(page_w / 2, y - 41,
                            "Crosshair: commanded TCP target  |  Top-view inset: horizontal calibration  |  Side-view inset: clearance h")
        c.setFont("Helvetica", 8.5)
        c.drawRightString(page_w - 43, 25, "YuMi Autonomous Pick-and-Place Simulation")
        c.showPage()
    c.save()
    stream.seek(0)
    return PdfReader(stream)


def make_figure_pdf():
    """Build only the current explanatory pages and the current rendered figures."""
    stream = BytesIO()
    c = canvas.Canvas(stream, pagesize=letter, pageCompression=1)
    page_w, page_h = letter
    add_tcp_and_calibration_pages(c, page_w, page_h)

    for name, caption in FIGURES:
        path = FIG_DIR / name
        if not path.exists():
            raise FileNotFoundError(path)
        c.setFillColor(HexColor("#172637"))
        c.setFont("Helvetica-Bold", 16)
        c.drawString(43, page_h - 42, "3. Converting perception into task-space targets")
        c.setStrokeColor(HexColor("#B8C4D0"))
        c.line(43, page_h - 53, page_w - 43, page_h - 53)
        draw_w = page_w - 70
        draw_h = draw_w / 1.6
        y = (page_h - draw_h) / 2 + 8
        c.drawImage(ImageReader(str(path)), 35, y, width=draw_w, height=draw_h,
                    preserveAspectRatio=True, mask="auto")
        c.setFillColor(HexColor("#172637"))
        c.setFont("Helvetica-Bold", 12)
        c.drawCentredString(page_w / 2, y - 24, caption)
        c.setFillColor(HexColor("#5A6673"))
        c.setFont("Helvetica", 9.5)
        c.drawCentredString(page_w / 2, y - 41,
                            "Crosshair: commanded TCP target  |  Top-view inset: horizontal calibration  |  Side-view inset: clearance h")
        section_footer(c, page_w)
        c.showPage()
    c.save()
    stream.seek(0)
    return PdfReader(stream)


if BACKUP.exists():
    source = PdfReader(str(BACKUP))
    source_pages = list(source.pages)
else:
    # The single consolidated PDF includes two generated explanation pages and
    # five generated figure pages after source page index 2. Recover the
    # original pages before rebuilding without recreating a second PDF.
    source = PdfReader(str(OUTPUT))
    generated_pages = 2 + len(FIGURES)
    source_pages = list(source.pages[:3]) + list(source.pages[3 + generated_pages:])
figures = make_figure_pdf()
writer = PdfWriter()

# Section 3 occupies source pages 2–3; Section 4 starts on page 4.
for index, page in enumerate(source_pages):
    writer.add_page(page)
    if index == 2:
        for figure_page in figures.pages:
            writer.add_page(figure_page)

if source.metadata:
    writer.add_metadata({k: str(v) for k, v in source.metadata.items() if v is not None})
writer.add_metadata({"/Title": "Planning in the YuMi Autonomous Pick-and-Place Simulation — Illustrated"})

with TEMP_OUTPUT.open("wb") as f:
    writer.write(f)
TEMP_OUTPUT.replace(OUTPUT)

print(f"Wrote {OUTPUT} ({len(writer.pages)} pages)")

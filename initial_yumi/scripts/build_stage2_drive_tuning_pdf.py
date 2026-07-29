from pathlib import Path
import html
import re

from pypdf import PdfReader, PdfWriter
from reportlab.lib.pagesizes import letter
from reportlab.lib.styles import ParagraphStyle, getSampleStyleSheet
from reportlab.lib.units import inch
from reportlab.platypus import Paragraph, Preformatted, SimpleDocTemplate, Spacer


ROOT = Path(__file__).resolve().parents[1]
SOURCE_MD = ROOT / "DRIVE_TUNING_EXPLANATION.md"
BASE_PDF = ROOT / "YuMi_Stage2_Gripper_Hold_Tuning_Manual.pdf"
ADDENDUM_PDF = Path("/tmp/yumi_drive_tuning_addendum.pdf")
OUTPUT_PDF = ROOT / "YuMi_Stage2_Gripper_Hold_Tuning_Manual_WITH_DRIVE_TUNING.pdf"


def inline_markup(text: str) -> str:
    escaped = html.escape(text)
    return re.sub(r"`([^`]+)`", r'<font name="Courier">\1</font>', escaped)


def build_addendum() -> None:
    styles = getSampleStyleSheet()
    styles.add(
        ParagraphStyle(
            name="CodeSmall",
            parent=styles["Code"],
            fontSize=8,
            leading=10,
            leftIndent=12,
            spaceBefore=6,
            spaceAfter=6,
        )
    )

    story = []
    code_lines = []
    in_code = False

    for raw in SOURCE_MD.read_text(encoding="utf-8").splitlines():
        line = raw.rstrip()

        if line.startswith("```"):
            if in_code:
                story.append(Preformatted("\n".join(code_lines), styles["CodeSmall"]))
                code_lines = []
                in_code = False
            else:
                in_code = True
            continue

        if in_code:
            code_lines.append(line)
            continue

        if not line:
            story.append(Spacer(1, 0.10 * inch))
        elif line.startswith("# "):
            story.append(Paragraph(inline_markup(line[2:]), styles["Title"]))
            story.append(Spacer(1, 0.15 * inch))
        elif line.startswith("## "):
            story.append(Paragraph(inline_markup(line[3:]), styles["Heading2"]))
        elif line.startswith("- "):
            story.append(Paragraph("&bull; " + inline_markup(line[2:]), styles["BodyText"]))
        else:
            story.append(Paragraph(inline_markup(line), styles["BodyText"]))

    if code_lines:
        story.append(Preformatted("\n".join(code_lines), styles["CodeSmall"]))

    SimpleDocTemplate(
        str(ADDENDUM_PDF),
        pagesize=letter,
        rightMargin=0.75 * inch,
        leftMargin=0.75 * inch,
        topMargin=0.75 * inch,
        bottomMargin=0.75 * inch,
    ).build(story)


def append_to_stage2() -> None:
    writer = PdfWriter()
    for page in PdfReader(str(BASE_PDF)).pages:
        writer.add_page(page)
    for page in PdfReader(str(ADDENDUM_PDF)).pages:
        writer.add_page(page)
    with OUTPUT_PDF.open("wb") as handle:
        writer.write(handle)


def main() -> None:
    build_addendum()
    append_to_stage2()
    print(OUTPUT_PDF)
    print(f"original_pages={len(PdfReader(str(BASE_PDF)).pages)}")
    print(f"new_pages={len(PdfReader(str(OUTPUT_PDF)).pages)}")


if __name__ == "__main__":
    main()

from pathlib import Path

from reportlab.lib import colors
from reportlab.lib.enums import TA_CENTER, TA_JUSTIFY, TA_LEFT
from reportlab.lib.pagesizes import LETTER
from reportlab.lib.styles import ParagraphStyle, getSampleStyleSheet
from reportlab.lib.units import inch
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import (
    BaseDocTemplate, Frame, KeepTogether, PageTemplate, Paragraph,
    Spacer, Table, TableStyle, Flowable,
)

from build_planning_explanation_doc import MATRIX_EQUATIONS, sections

OUT = Path("YuMi_Planning_Explanation.pdf")

font_dir = Path(r"C:\Windows\Fonts")
font_candidates = {
    "Body": font_dir / "arial.ttf",
    "Body-Bold": font_dir / "arialbd.ttf",
    "Body-Italic": font_dir / "ariali.ttf",
    "Math": font_dir / "cambria.ttc",
    "MonoMath": font_dir / "consola.ttf",
    "Symbols": font_dir / "seguisym.ttf",
}
for name, path in font_candidates.items():
    if path.exists():
        try:
            pdfmetrics.registerFont(TTFont(name, str(path), subfontIndex=0))
        except Exception:
            pass

body_font = "Body" if "Body" in pdfmetrics.getRegisteredFontNames() else "Helvetica"
bold_font = "Body-Bold" if "Body-Bold" in pdfmetrics.getRegisteredFontNames() else "Helvetica-Bold"
italic_font = "Body-Italic" if "Body-Italic" in pdfmetrics.getRegisteredFontNames() else "Helvetica-Oblique"
math_font = "MonoMath" if "MonoMath" in pdfmetrics.getRegisteredFontNames() else ("Math" if "Math" in pdfmetrics.getRegisteredFontNames() else body_font)

NAVY = colors.HexColor("#17365D")
BLUE = colors.HexColor("#2F5597")
PALE_BLUE = colors.HexColor("#EAF2F8")
PALE_YELLOW = colors.HexColor("#FFF2CC")
PALE_GREEN = colors.HexColor("#E2F0D9")
TEXT = colors.HexColor("#222222")

styles = getSampleStyleSheet()
S = {
    "title": ParagraphStyle("TitleX", fontName=bold_font, fontSize=22, leading=27, textColor=NAVY, alignment=TA_CENTER, spaceAfter=12),
    "subtitle": ParagraphStyle("SubtitleX", fontName=italic_font, fontSize=11.5, leading=16, textColor=colors.HexColor("#555555"), alignment=TA_CENTER, spaceAfter=22),
    "h1": ParagraphStyle("H1X", fontName=bold_font, fontSize=15.5, leading=19, textColor=NAVY, spaceBefore=13, spaceAfter=7, keepWithNext=True),
    "h2": ParagraphStyle("H2X", fontName=bold_font, fontSize=12.5, leading=16, textColor=BLUE, spaceBefore=9, spaceAfter=5, keepWithNext=True),
    "p": ParagraphStyle("BodyX", fontName=body_font, fontSize=9.8, leading=14.2, textColor=TEXT, alignment=TA_JUSTIFY, spaceAfter=6),
    "bullet": ParagraphStyle("BulletX", fontName=body_font, fontSize=9.6, leading=13.5, textColor=TEXT, leftIndent=18, firstLineIndent=-10, bulletIndent=7, spaceAfter=4),
    "eq": ParagraphStyle("EquationX", fontName=math_font, fontSize=12.2, leading=17, textColor=NAVY, alignment=TA_CENTER),
    "flow": ParagraphStyle("FlowX", fontName=bold_font, fontSize=8.8, leading=13, textColor=NAVY, alignment=TA_CENTER),
    "note": ParagraphStyle("NoteX", fontName=italic_font, fontSize=9.2, leading=13.2, textColor=colors.HexColor("#594300")),
    "quote": ParagraphStyle("QuoteX", fontName=italic_font, fontSize=9.7, leading=14.2, textColor=colors.HexColor("#1F4E2C"), alignment=TA_LEFT),
}

def safe(text):
    return text.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;").replace("\n", "<br/>")

def panel(text, style, background, pad=8):
    rendered = safe(text)
    if style.name == "EquationX":
        rendered = rendered.replace(" ", "&#160;")
    table = Table([[Paragraph(rendered, style)]], colWidths=[6.65 * inch])
    table.setStyle(TableStyle([
        ("BACKGROUND", (0, 0), (-1, -1), background),
        ("BOX", (0, 0), (-1, -1), 0.4, colors.HexColor("#B7C9DB")),
        ("LEFTPADDING", (0, 0), (-1, -1), pad),
        ("RIGHTPADDING", (0, 0), (-1, -1), pad),
        ("TOPPADDING", (0, 0), (-1, -1), pad - 1),
        ("BOTTOMPADDING", (0, 0), (-1, -1), pad - 1),
    ]))
    return table

class MatrixEquation(Flowable):
    """Draw an equation with true continuous square brackets around matrices."""
    def __init__(self, key, width=6.65 * inch):
        super().__init__()
        self.key = key
        self.width = width
        self.height = 66

    def wrap(self, availWidth, availHeight):
        self.width = min(self.width, availWidth)
        return self.width, self.height

    def draw(self):
        c = self.canv
        c.setFillColor(PALE_BLUE)
        c.setStrokeColor(colors.HexColor("#B7C9DB"))
        c.roundRect(0, 0, self.width, self.height, 2, fill=1, stroke=1)
        specs = MATRIX_EQUATIONS[self.key]
        size = 10.5

        def matrix_width(rows, font_size):
            return max(pdfmetrics.stringWidth(v, math_font, font_size) for v in rows) + 22

        def total_width(font_size):
            total = 0
            for kind, value in specs:
                total += (pdfmetrics.stringWidth(value, math_font, font_size)
                          if kind == "text" else matrix_width(value, font_size))
            return total

        while total_width(size) > self.width - 20 and size > 7.2:
            size -= 0.25
        x = (self.width - total_width(size)) / 2
        mid_y = self.height / 2
        c.setFont(math_font, size)
        c.setFillColor(NAVY)
        c.setStrokeColor(NAVY)
        for kind, value in specs:
            if kind == "text":
                c.drawString(x, mid_y - size * 0.35, value)
                x += pdfmetrics.stringWidth(value, math_font, size)
                continue
            rows = value
            mw = matrix_width(rows, size)
            top, bottom = mid_y + 23, mid_y - 23
            left, right = x + 3, x + mw - 3
            cap = 5
            c.setLineWidth(1.25)
            c.line(left, bottom, left, top)
            c.line(left, top, left + cap, top)
            c.line(left, bottom, left + cap, bottom)
            c.line(right, bottom, right, top)
            c.line(right - cap, top, right, top)
            c.line(right - cap, bottom, right, bottom)
            row_y = [mid_y + 15, mid_y, mid_y - 15]
            for label, y in zip(rows, row_y):
                tw = pdfmetrics.stringWidth(label, math_font, size)
                c.drawString(x + (mw - tw) / 2, y - size * 0.35, label)
            x += mw

story = []
for kind, text in sections:
    if kind in ("title", "subtitle", "h1", "h2", "p"):
        story.append(Paragraph(safe(text), S[kind]))
    elif kind == "bullet":
        story.append(Paragraph(safe(text), S["bullet"], bulletText="•"))
    elif kind == "eq":
        story.extend([Spacer(1, 3), panel(text, S["eq"], PALE_BLUE, 7), Spacer(1, 5)])
    elif kind == "matrixeq":
        story.extend([Spacer(1, 3), MatrixEquation(text), Spacer(1, 6)])
    elif kind == "flow":
        story.extend([Spacer(1, 4), panel(text, S["flow"], colors.HexColor("#D9EAF7"), 8), Spacer(1, 7)])
    elif kind == "note":
        story.extend([Spacer(1, 3), panel("Note: " + text, S["note"], PALE_YELLOW, 8), Spacer(1, 6)])
    elif kind == "quote":
        story.extend([Spacer(1, 3), panel(text, S["quote"], PALE_GREEN, 9), Spacer(1, 7)])

def decorate(canvas, doc):
    canvas.saveState()
    canvas.setStrokeColor(colors.HexColor("#D4DCE6"))
    canvas.setLineWidth(0.5)
    canvas.line(0.75 * inch, 0.58 * inch, 7.75 * inch, 0.58 * inch)
    canvas.setFont(body_font, 8)
    canvas.setFillColor(colors.HexColor("#666666"))
    canvas.drawString(0.75 * inch, 0.37 * inch, "YuMi Autonomous Pick-and-Place Simulation")
    canvas.drawRightString(7.75 * inch, 0.37 * inch, f"Page {doc.page}")
    canvas.restoreState()

doc = BaseDocTemplate(
    str(OUT), pagesize=LETTER,
    leftMargin=0.75 * inch, rightMargin=0.75 * inch,
    topMargin=0.68 * inch, bottomMargin=0.78 * inch,
    title="Planning in the YuMi Autonomous Pick-and-Place Simulation",
    author="YuMi Simulation Project",
    subject="Task planning, motion planning, calculations, and robotic pipeline",
)
frame = Frame(doc.leftMargin, doc.bottomMargin, doc.width, doc.height, id="main")
doc.addPageTemplates([PageTemplate(id="planning", frames=[frame], onPage=decorate)])
doc.build(story)
print(OUT.resolve())

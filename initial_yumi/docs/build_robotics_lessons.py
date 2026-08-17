import html
import json
from pathlib import Path

from markdown_it import MarkdownIt


SESSION = Path(r"C:\Users\okafo\.codex\sessions\2026\08\04\rollout-2026-08-04T20-35-29-019fcf8f-b4c6-70f2-aad5-d01403ca2638.jsonl")
DOCS = Path(__file__).resolve().parent


def original_messages() -> tuple[str, str]:
    lesson_one = None
    lesson_two = None
    with SESSION.open("r", encoding="utf-8") as stream:
        for line in stream:
            entry = json.loads(line)
            if entry.get("type") != "response_item":
                continue
            payload = entry.get("payload", {})
            if payload.get("type") != "message" or payload.get("role") != "assistant":
                continue
            content = payload.get("content", [])
            if not content or content[0].get("type") != "output_text":
                continue
            text = content[0].get("text", "")
            if lesson_one is None and text.startswith("The architecture has two layers:"):
                lesson_one = text
            if lesson_two is None and text.startswith(
                "The short answer is: your system already contains equivalents"
            ):
                lesson_two = text
    if lesson_one is None or lesson_two is None:
        raise RuntimeError("Could not find both original robotics lessons")
    return lesson_one, lesson_two


def build() -> None:
    lesson_one, lesson_two = original_messages()

    drive_equation = "\\[\n\\tau = K_p(q_{\\text{target}}-q) - K_d\\dot q\n\\]"
    drive_definitions = r"""where:

- \(\tau\) is the actuator torque produced by the joint drive.
- \(K_p\) is the proportional gain, or drive stiffness.
- \(q_{\text{target}}\) is the commanded target joint position.
- \(q\) is the current joint position.
- \(K_d\) is the derivative gain, or drive damping.
- \(\dot q\) is the current joint velocity."""
    lesson_two = lesson_two.replace(
        drive_equation,
        drive_equation + "\n\n" + drive_definitions,
        1,
    )

    raw = lesson_one + "\n\n---\n\n" + lesson_two
    (DOCS / "robotics_lessons.md").write_text(raw, encoding="utf-8")

    renderer = MarkdownIt("commonmark", {"html": False, "linkify": False})
    renderer.enable("table")
    rendered_one = renderer.render(lesson_one)
    rendered_two = renderer.render(lesson_two)

    # markdown-it deliberately leaves LaTeX untouched. Convert the small set of
    # equations used by these original notes into semantic, printable HTML while
    # preserving their mathematical meaning and surrounding prose verbatim.
    rendered_two = rendered_two.replace(
        "<p>[\n\\Delta q = J^{+}\\Delta x\n]</p>",
        '<div class="equation" aria-label="Delta q equals J pseudoinverse times Delta x">'
        '<i>Δq</i> = <i>J</i><sup>+</sup><i>Δx</i></div>',
    )
    rendered_two = rendered_two.replace(
        "<p>[\n\\tau = K_p(q_{\\text{target}}-q) - K_d\\dot q\n]</p>",
        '<div class="equation" aria-label="Tau equals K p times target position error minus K d times q dot">'
        '<i>τ</i> = <i>K</i><sub>p</sub>(<i>q</i><sub>target</sub> − <i>q</i>) '
        '− <i>K</i><sub>d</sub><i>q̇</i></div>',
    )
    inline_math = {
        "( \\Delta x )": '<span class="math"><i>Δx</i></span>',
        "(J)": '<span class="math"><i>J</i></span>',
        "(J^{+})": '<span class="math"><i>J</i><sup>+</sup></span>',
        "(\\Delta q)": '<span class="math"><i>Δq</i></span>',
        "(\\tau)": '<span class="math"><i>τ</i></span>',
        "(K_p)": '<span class="math"><i>K</i><sub>p</sub></span>',
        "(q_{\\text{target}})": '<span class="math"><i>q</i><sub>target</sub></span>',
        "(q)": '<span class="math"><i>q</i></span>',
        "(K_d)": '<span class="math"><i>K</i><sub>d</sub></span>',
        "(\\dot q)": '<span class="math"><i>q̇</i></span>',
    }
    for source, formatted in inline_math.items():
        rendered_two = rendered_two.replace(source, formatted)

    page = f"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>Robotic Notes</title>
<style>
  @page {{ size: Letter; margin: 0.67in 0.65in 0.7in; }}
  * {{ box-sizing: border-box; }}
  html {{ background: #edf2f5; }}
  body {{ margin: 0 auto; max-width: 8.5in; background: #fff; color: #182538;
          font: 11.25pt/1.58 "Segoe UI", Arial, sans-serif; }}
  .cover {{ min-height: 9.2in; padding: 0.72in; display: flex; flex-direction: column;
            justify-content: center; color: white;
            background: linear-gradient(145deg, #102d4a 0%, #176273 70%, #287f7e 100%);
            page-break-after: always; }}
  .cover .kicker {{ color: #a8e3dc; font-size: 10pt; font-weight: 700;
                    letter-spacing: .18em; text-transform: uppercase; }}
  .cover h1 {{ color: white; border: 0; margin: 18px 0 12px; padding: 0;
               font-size: 36pt; line-height: 1.08; }}
  .cover .rule {{ width: 92px; height: 7px; margin: 10px 0 22px; background: #f0a258; }}
  .cover p {{ max-width: 620px; color: #e2f1f2; font-size: 15pt; line-height: 1.48; }}
  .lesson {{ padding: 0; page-break-before: always; }}
  .lesson-banner {{ margin: 0 0 30px; padding: 18px 24px; color: white; background: #17496f;
                    border-left: 10px solid #e58e45; font-size: 17pt; font-weight: 700; }}
  .content {{ padding: 0 3px; }}
  h1, h2, h3 {{ color: #123f66; font-family: "Segoe UI Semibold", "Segoe UI", Arial, sans-serif;
                 break-after: avoid-page; page-break-after: avoid; }}
  h1 {{ margin: 30px 0 12px; padding-bottom: 7px; font-size: 23pt; line-height: 1.2;
        border-bottom: 3px solid #67aaa7; }}
  h2 {{ margin: 26px 0 9px; padding-bottom: 5px; font-size: 17.5pt; line-height: 1.25;
        border-bottom: 1px solid #aecacc; }}
  h3 {{ margin: 20px 0 7px; font-size: 13.5pt; }}
  p {{ margin: 6px 0 11px; }}
  ul, ol {{ margin: 7px 0 13px 25px; padding: 0; }}
  li {{ margin: 3px 0; padding-left: 2px; }}
  strong {{ color: #103d5f; }}
  code {{ padding: 1px 4px; border-radius: 3px; background: #edf3f5; color: #8b3f16;
          font: 9.6pt Consolas, "Cascadia Mono", monospace; }}
  pre {{ margin: 12px 0 16px; padding: 15px 18px; overflow: hidden; white-space: pre-wrap;
         break-inside: avoid-page; page-break-inside: avoid; border: 1px solid #bdd3d6;
         border-left: 6px solid #4e9d99; border-radius: 4px; background: #eef7f7;
         color: #17384a; font: 9.6pt/1.52 Consolas, "Cascadia Mono", monospace; }}
  pre code {{ padding: 0; background: transparent; color: inherit; font: inherit; }}
  blockquote {{ margin: 12px 0 15px; padding: 9px 17px; border-left: 5px solid #e58e45;
                background: #fff5e9; color: #35475b; font-style: italic; }}
  blockquote p {{ margin: 0; }}
  .equation {{ margin: 14px auto 17px; padding: 14px 24px; width: fit-content; min-width: 48%;
               text-align: center; color: #123f66; background: #f2f8f8;
               border-top: 1px solid #9fc4c5; border-bottom: 1px solid #9fc4c5;
               font-family: Cambria, "Times New Roman", serif; font-size: 18pt; line-height: 1.4;
               break-inside: avoid-page; page-break-inside: avoid; }}
  .equation i, .math i {{ font-family: Cambria, "Times New Roman", serif; }}
  .equation sup, .equation sub, .math sup {{ font-size: 70%; line-height: 0; }}
  .math {{ white-space: nowrap; color: #123f66; font-family: Cambria, "Times New Roman", serif;
           font-size: 110%; }}
  table {{ width: 100%; margin: 13px 0 21px; border-collapse: collapse; table-layout: auto;
           font-size: 9.25pt; line-height: 1.38; }}
  thead {{ display: table-header-group; }}
  tr {{ break-inside: avoid-page; page-break-inside: avoid; }}
  th {{ padding: 9px 10px; text-align: left; vertical-align: bottom; color: white;
        background: #17496f; border: 1px solid #17496f; }}
  td {{ padding: 8px 10px; vertical-align: top; border: 1px solid #c6d4dd; }}
  tbody tr:nth-child(even) {{ background: #f2f7f8; }}
  a {{ color: #126c8a; text-decoration: none; overflow-wrap: anywhere; }}
  hr {{ margin: 30px 0; border: 0; border-top: 2px solid #b8cbd4; }}
  .source-note {{ margin: 28px 0 0; padding: 12px 15px; color: #526477; background: #f4f7f9;
                  border: 1px solid #d5e0e5; font-size: 9pt; }}
  @media print {{
    html, body {{ background: white; max-width: none; }}
    .lesson-banner {{ margin-top: 0; }}
    a {{ color: #145a72; }}
  }}
</style>
</head>
<body>
<section class="cover">
  <h1>Robotic Notes</h1>
</section>
<section class="lesson">
  <div class="lesson-banner">Lesson One — Autonomous Pick-and-Place Architecture</div>
  <main class="content">{rendered_one}</main>
</section>
<section class="lesson">
  <div class="lesson-banner">Lesson Two — Isaac Sim Robotics Concepts</div>
  <main class="content">{rendered_two}</main>
</section>
</body>
</html>"""
    (DOCS / "robotics_lessons.html").write_text(page, encoding="utf-8")
    print(f"Lesson one characters: {len(lesson_one)}")
    print(f"Lesson two characters: {len(lesson_two)}")
    print(DOCS / "robotics_lessons.html")


if __name__ == "__main__":
    build()

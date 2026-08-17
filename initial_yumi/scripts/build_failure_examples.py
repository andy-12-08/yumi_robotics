"""Run five failures beyond the expanded adaptive-tilt boundary and report them."""

import json
import os
import shutil
import subprocess
import time
import zipfile
from pathlib import Path
from xml.sax.saxutils import escape

from ideal_robotic_system.bridge_client import send


ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT.parent / "images" / "failure_examples"
FRAMES = OUT / "frames"
OVERRIDE = ROOT / "ideal_robotic_system_experiment_config.json"
CONFIG = ROOT / "failure_capture_config.json"
CAPTURE = ROOT / "scripts" / "capture_failure_example.py"
STOP = ROOT / "scripts" / "ideal_robotic_system" / "stop_timeline.py"
CASES = [
    dict(gif_name="01_unreachable_beyond_top.gif", xy_m=[0.370, -0.080],
         category="Perception-boundary failure", short_reason="cube is outside reliable RGB-D segmentation",
         display_title="Beyond expanded top boundary (0.370, -0.080) m",
         fixability="The cube is outside the reliable RGB-D envelope; gripper tilt cannot help because planning never receives a valid target."),
]


def atomic_json(path, value):
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(value, indent=2), encoding="utf-8")
    os.replace(temporary, path)


def wait_status(path, timeout=300):
    deadline = time.time() + timeout
    while time.time() < deadline:
        if path.exists():
            try:
                value = json.loads(path.read_text(encoding="utf-8"))
                if value.get("complete"):
                    return value
            except (OSError, json.JSONDecodeError):
                pass
        time.sleep(0.5)
    raise TimeoutError(path)


def ffmpeg_path():
    found = shutil.which("ffmpeg")
    if found:
        return found
    local_app_data = Path(os.environ.get("LOCALAPPDATA", Path.home() / "AppData/Local"))
    package_root = local_app_data / "Microsoft/WinGet/Packages"
    known = package_root / "Gyan.FFmpeg_Microsoft.Winget.Source_8wekyb3d8bbwe" / "ffmpeg-9.0-full_build" / "bin" / "ffmpeg.exe"
    if known.exists():
        return str(known)
    matches = [path for path in package_root.rglob("ffmpeg.exe") if "Gyan.FFmpeg" in str(path)]
    if not matches:
        raise RuntimeError("ffmpeg not found")
    return str(matches[-1])


def encode_gif(ffmpeg, frame_dir, output):
    subprocess.run([
        ffmpeg, "-y", "-framerate", "20", "-i", str(frame_dir / "frame_%05d.png"),
        "-vf", "fps=10,scale=800:-1:flags=lanczos,split[s0][s1];[s0]palettegen=max_colors=160[p];[s1][p]paletteuse=dither=bayer",
        "-loop", "0", str(output),
    ], check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def paragraph(text, bold=False):
    prop = "<w:rPr><w:b/></w:rPr>" if bold else ""
    return f'<w:p><w:r>{prop}<w:t xml:space="preserve">{escape(str(text))}</w:t></w:r></w:p>'


def cell(text, bold=False):
    return f'<w:tc><w:tcPr><w:tcW w:w="2400" w:type="dxa"/></w:tcPr>{paragraph(text, bold)}</w:tc>'


def write_docx(path, results):
    headers = ["GIF file", "Test coordinate (m)", "Observed failure", "What it means / fixability"]
    rows = ["<w:tr>" + "".join(cell(value, True) for value in headers) + "</w:tr>"]
    for result in results:
        reason = result.get("failure_reason") or "No controller result"
        if "segmentation found only 0" in reason:
            observed = "RGB-D saw zero valid cube pixels; motion was never attempted."
        elif "Sequential Cartesian IK failed" in reason or "multi-start IK failed" in reason:
            observed = "Camera observation reached planning, but no pickup pose satisfied IK position/orientation tolerances."
        else:
            observed = reason[:240]
        rows.append("<w:tr>" + "".join([
            cell(result["gif_name"]), cell(", ".join(f"{v:.3f}" for v in result["xy_m"])),
            cell(observed), cell(result["fixability"]),
        ]) + "</w:tr>")
    document = f'''<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<w:document xmlns:w="http://schemas.openxmlformats.org/wordprocessingml/2006/main"><w:body>
{paragraph("YuMi Outside-Boundary Failure Examples", True)}
{paragraph("These trials lie beyond the physically validated 17-vertex adaptive-tilt pickup boundary. Each run uses the current controller and exhausts its upright and small-tilt grasp candidates. Camera evidence is valid, but no contact pose satisfies IK before joint-drive commands; lift therefore does not begin.")}
<w:tbl><w:tblPr><w:tblBorders><w:top w:val="single" w:sz="6"/><w:left w:val="single" w:sz="6"/><w:bottom w:val="single" w:sz="6"/><w:right w:val="single" w:sz="6"/><w:insideH w:val="single" w:sz="4"/><w:insideV w:val="single" w:sz="4"/></w:tblBorders></w:tblPr>{''.join(rows)}</w:tbl>
{paragraph("Scope: all 17 vertices of the expanded boundary passed full autonomous pick/place experiments. These farther-out examples demonstrate the current controller's fail-closed behavior beyond representative edges.")}
<w:sectPr><w:pgSz w:w="12240" w:h="15840"/><w:pgMar w:top="720" w:right="720" w:bottom="720" w:left="720"/></w:sectPr></w:body></w:document>'''
    content_types = '''<?xml version="1.0" encoding="UTF-8"?><Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="xml" ContentType="application/xml"/><Override PartName="/word/document.xml" ContentType="application/vnd.openxmlformats-officedocument.wordprocessingml.document.main+xml"/></Types>'''
    rels = '''<?xml version="1.0" encoding="UTF-8"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Id="rId1" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/officeDocument" Target="word/document.xml"/></Relationships>'''
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as archive:
        archive.writestr("[Content_Types].xml", content_types)
        archive.writestr("_rels/.rels", rels)
        archive.writestr("word/document.xml", document)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    FRAMES.mkdir(parents=True, exist_ok=True)
    encoder = ffmpeg_path()
    results = []
    try:
        for index, case in enumerate(CASES, 1):
            case_dir = FRAMES / f"case_{index}"
            status_path = OUT / f"case_{index}_result.json"
            gif_path = OUT / case["gif_name"]
            if status_path.exists() and gif_path.exists():
                completed = json.loads(status_path.read_text(encoding="utf-8"))
                if completed.get("complete") and completed.get("expected_failure"):
                    results.append(completed)
                    print(f"case {index}/{len(CASES)} retained: {case['gif_name']}", flush=True)
                    continue
            if status_path.exists():
                status_path.unlink()
            atomic_json(OVERRIDE, {"forced_initial_cube_xy": case["xy_m"]})
            atomic_json(CONFIG, {**case, "diagnostic_replay": True,
                                 "frame_dir": str(case_dir), "status_path": str(status_path)})
            send(ROOT, "run_file", STOP, timeout_s=10)
            time.sleep(0.3)
            response = send(ROOT, "run_file", CAPTURE, timeout_s=30)
            if not response.get("ok"):
                raise RuntimeError(response)
            result = wait_status(status_path)
            if not result["expected_failure"]:
                raise RuntimeError(f"Case unexpectedly passed: {case['gif_name']}")
            encode_gif(encoder, case_dir, gif_path)
            results.append(result)
            print(f"case {index}/{len(CASES)} captured: {case['gif_name']}", flush=True)
        write_docx(OUT / "YuMi_outside_boundary_failure_reasons.docx", results)
        atomic_json(OUT / "failure_examples_report.json", {"complete": True, "cases": results})
    finally:
        for path in (OVERRIDE, CONFIG):
            if path.exists():
                path.unlink()
        try:
            send(ROOT, "run_file", STOP, timeout_s=10)
        except Exception:
            pass


if __name__ == "__main__":
    main()

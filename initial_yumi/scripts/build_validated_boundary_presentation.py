"""Host orchestrator: capture the verified boundary runs and encode MP4 plus GIF."""

import json
import os
import shutil
import subprocess
import time
from pathlib import Path

from ideal_robotic_system.bridge_client import send


ROOT = Path(__file__).resolve().parents[1]
WORKSPACE = ROOT.parent
IMAGES = WORKSPACE / "images"
FRAMES = IMAGES / "validated_boundary_frames"
OVERRIDE = ROOT / "ideal_robotic_system_experiment_config.json"
CAPTURE_CONFIG = ROOT / "validated_boundary_capture_config.json"
CAPTURE_SCRIPT = ROOT / "scripts" / "capture_validated_boundary_run.py"
STOP_SCRIPT = ROOT / "scripts" / "ideal_robotic_system" / "stop_timeline.py"
BOUNDARY_POINTS = [
    (0.285, -0.200), (0.290, -0.250), (0.330, -0.280), (0.360, -0.280),
    (0.380, -0.265), (0.395, -0.250), (0.410, -0.230), (0.430, -0.185),
    (0.425, -0.160), (0.415, -0.130), (0.400, -0.110), (0.390, -0.100),
    (0.370, -0.095), (0.340, -0.105), (0.330, -0.110), (0.310, -0.130),
    (0.305, -0.140),
]


def atomic_json(path, payload):
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    os.replace(temporary, path)


def wait_for_status(path, timeout_s=180):
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        if path.exists():
            try:
                value = json.loads(path.read_text(encoding="utf-8"))
                if value.get("complete"):
                    return value
            except (OSError, json.JSONDecodeError):
                pass
        time.sleep(0.5)
    raise TimeoutError(f"Capture did not finish: {path}")


def encode(ffmpeg):
    concat = FRAMES / "frames.txt"
    lines = []
    for corner_number in range(1, len(BOUNDARY_POINTS) + 1):
        for frame in sorted((FRAMES / f"corner_{corner_number}").glob("frame_*.png")):
            lines.append(f"file '{frame.as_posix()}'")
            lines.append("duration 0.05")
    lines.append(lines[-2])
    concat.write_text("\n".join(lines) + "\n", encoding="utf-8")

    mp4 = IMAGES / "yumi_validated_boundary_pick_place.mp4"
    gif = IMAGES / "yumi_validated_boundary_pick_place.gif"
    staged_mp4 = IMAGES / "yumi_validated_boundary_pick_place.new.mp4"
    staged_gif = IMAGES / "yumi_validated_boundary_pick_place.new.gif"
    subprocess.run([
        ffmpeg, "-y", "-f", "concat", "-safe", "0", "-i", str(concat),
        "-vf", "format=yuv420p", "-movflags", "+faststart", "-c:v", "libx264", "-crf", "20", str(staged_mp4),
    ], check=True)
    subprocess.run([
        ffmpeg, "-y", "-f", "concat", "-safe", "0", "-i", str(concat),
        "-vf", "fps=10,scale=800:-1:flags=lanczos,split[s0][s1];[s0]palettegen=max_colors=160[p];[s1][p]paletteuse=dither=bayer",
        "-loop", "0", str(staged_gif),
    ], check=True)
    os.replace(staged_mp4, mp4)
    os.replace(staged_gif, gif)
    return mp4, gif


def main():
    IMAGES.mkdir(parents=True, exist_ok=True)
    FRAMES.mkdir(parents=True, exist_ok=True)
    results = []
    try:
        for number, xy in enumerate(BOUNDARY_POINTS, 1):
            status_path = FRAMES / f"corner_{number}_status.json"
            frame_dir = FRAMES / f"corner_{number}"
            if frame_dir.exists():
                shutil.rmtree(frame_dir)
            if status_path.exists():
                status_path.unlink()
            atomic_json(OVERRIDE, {"forced_initial_cube_xy": list(xy)})
            atomic_json(CAPTURE_CONFIG, {
                "corner_number": number,
                "total_corners": len(BOUNDARY_POINTS),
                "corner_xy": list(xy),
                "frame_dir": str(frame_dir),
                "status_path": str(status_path),
            })
            send(ROOT, "run_file", STOP_SCRIPT, timeout_s=10)
            time.sleep(0.3)
            response = send(ROOT, "run_file", CAPTURE_SCRIPT, timeout_s=30)
            if not response.get("ok"):
                raise RuntimeError(response)
            status = wait_for_status(status_path)
            send(ROOT, "run_file", STOP_SCRIPT, timeout_s=10)
            results.append(status)
            print(f"boundary {number}/{len(BOUNDARY_POINTS)} passed={status['passed']} frames={status['frame_count']}", flush=True)
            if not status["passed"]:
                raise RuntimeError(f"Corner {number} physical run failed: {status['failure_reason']}")

        ffmpeg = shutil.which("ffmpeg")
        if not ffmpeg:
            installed = list((Path.home() / "AppData/Local/Microsoft/WinGet/Packages").glob(
                "Gyan.FFmpeg_*/ffmpeg-*-full_build/bin/ffmpeg.exe"
            ))
            ffmpeg = str(installed[-1]) if installed else None
        if not ffmpeg:
            raise RuntimeError("ffmpeg is required to encode the captured frames")
        mp4, gif = encode(ffmpeg)
        report = {"passed": True, "runs": results, "mp4": str(mp4), "gif": str(gif)}
        (IMAGES / "yumi_validated_boundary_capture_report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
        print(json.dumps(report, indent=2))
    finally:
        for path in (OVERRIDE, CAPTURE_CONFIG):
            if path.exists():
                path.unlink()


if __name__ == "__main__":
    main()

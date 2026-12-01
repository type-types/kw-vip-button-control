"""Compare the two actual command paths and independently measure panel clearance."""
import argparse
import json
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path
from unittest.mock import patch

import mujoco
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parent
FPS = 30
SEED = 1000
FLOORS = (3, 4, 5)
STAGE = {"approach": "접근", "press": "누름", "retreat": "후퇴", "done": "종료"}


class PanelClearance:
    """Sample the signed distance to visible arm and finger solids after each step."""

    def __init__(self, model, data):
        self.model = model
        self.data = data
        self.scratch = mujoco.MjData(model)
        self.panel = model.geom("panel").id
        self.geoms = [
            i for i in range(model.ngeom)
            if re.fullmatch(r"base_link|link[1-8]", model.body(model.geom_bodyid[i]).name)
            and model.geom_rgba[i, 3] > 0 and model.geom_group[i] < 3
        ]
        if not self.geoms:
            raise ValueError("No visible arm geometries found")
        self.step_count = 0
        self.minimum = float("inf")
        self.worst_time = 0.0
        self.worst_geom = None
        self.sample()

    def sample(self):
        # Derived positions in the live MjData can lag its newly integrated qpos.
        m, d = self.model, self.scratch
        d.qpos[:] = self.data.qpos
        mujoco.mj_kinematics(m, d)
        distance, geom = min(
            (mujoco.mj_geomDistance(m, d, i, self.panel, 2, None), i)
            for i in self.geoms
        )
        if distance < self.minimum:
            self.minimum = float(distance)
            self.worst_time = float(self.data.time)
            self.worst_geom = geom

    def after(self, real_step):
        def observed(m, d, nstep=1):
            for _ in range(nstep):
                real_step(m, d)
                if d is self.data:
                    self.step_count += 1
                    self.sample()
        return observed


def video_encoder(path):
    cmd = ["ffmpeg", "-nostdin", "-v", "error", "-y", "-f", "rawvideo",
           "-pixel_format", "rgb24", "-video_size", "640x486", "-framerate", str(FPS),
           "-i", "pipe:0", "-an", "-c:v", "libx264", "-preset", "fast", "-crf", "19",
           "-pix_fmt", "yuv420p", str(path)]
    return subprocess.Popen(cmd, stdin=subprocess.PIPE)


def engine_run(version, floor, directory):
    # Each version runs in its own Python process so imports resolve to its own files.
    sys.path.insert(0, str(ROOT / "before" if version == "before" else ROOT))
    from run_simulation import execute, make_scene
    from record_demo import FONT_PATHS

    model, data, _ = make_scene(seed=SEED)
    gauge = PanelClearance(model, data)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = (0.33, -0.7, 1.0)
    cam.azimuth, cam.elevation, cam.distance = -153, -17, 1.23
    font = next(p for p in FONT_PATHS if Path(p).exists())
    bold, normal = [ImageFont.truetype(font, size) for size in (24, 19)]
    label = "개선 전" if version == "before" else "개선 후"
    text = f"{floor}층 버튼 눌러줘"
    stem = directory / f"{version}-{floor}"
    button = model.joint("button_3_slide")
    initial_anchor = data.geom_xpos[model.geom("button_3_geom").id].copy().tolist()
    initial = [float(data.joint(f"joint{i}").qpos[0]) for i in range(1, 7)]
    initial_axis = data.xaxis[button.id].copy().tolist()
    frame_path = stem.with_suffix(".mp4")
    encoder = video_encoder(frame_path)
    try:
        with mujoco.Renderer(model, height=360, width=640) as renderer:
            def frame(stage, peak, count=1):
                renderer.update_scene(data, camera=cam)
                image = Image.new("RGB", (640, 486), "#18282b")
                image.paste(Image.fromarray(renderer.render()), (0, 61))
                draw = ImageDraw.Draw(image)
                draw.text((14, 13), f'{label}   |   “{text}”', font=bold, fill="white")
                draw.text((14, 423), f"{stage}   |   접촉 중 최대 눌림 {peak:.1f} mm",
                          font=normal, fill="white")
                distance_mm = gauge.minimum * 1000
                clearance = (f"최대 겹침 {-distance_mm:.1f} mm" if distance_mm < 0
                             else f"최소 간격 {distance_mm:.1f} mm")
                draw.text((14, 451), f"팔/손가락과 패널 판   {clearance}", font=normal,
                          fill="#ffb4a1" if distance_mm < 0 else "#a7e2bc")
                raw = image.tobytes()
                for _ in range(count):
                    encoder.stdin.write(raw)

            frame("시작", 0, FPS)
            next_frame = 0.0

            def on_frame(sample):
                nonlocal next_frame
                while next_frame <= sample.time_s:
                    frame(STAGE.get(sample.stage, sample.stage), sample.max_contact_mm)
                    next_frame += 1 / FPS

            with patch.object(mujoco, "mj_step", gauge.after(mujoco.mj_step)):
                result = execute(model, data, text, on_frame=on_frame)
            outcome = "성공" if result["success"] else {
                "reject": "해당 층 버튼 없음", "timeout": "시간 초과",
            }.get(result["result"], result["result"])
            frame(outcome, result["peak_mm"], 2 * FPS)
    finally:
        encoder.stdin.close()
        status = encoder.wait()
    if status:
        raise RuntimeError("video encoding failed")
    row = {
        "version": version, "floor": floor, "seed": SEED,
        "command": text, "result": result["result"], "success": result["success"],
        "sim_s": result["sim_s"], "peak_contact_mm": result["peak_mm"],
        "min_panel_signed_distance_mm": gauge.minimum * 1000,
        "min_time_s": gauge.worst_time,
        "nearest_geom": model.geom(gauge.worst_geom).name or f"geom#{gauge.worst_geom}",
        "nearest_body": model.body(model.geom_bodyid[gauge.worst_geom]).name,
        "geometry_count": len(gauge.geoms), "physics_steps": gauge.step_count,
        "initial_arm_rad": initial, "button3_center_m": initial_anchor,
        "button3_axis": initial_axis,
        "panel_half_size_m": model.geom("panel").size.tolist(),
    }
    if version == "after":
        row["controller_min_plane_clearance_mm"] = result["min_panel_clearance_mm"]
        row["max_other_button_mm"] = result["max_other_mm"]
        row["forbidden_contact"] = result["forbidden_contact"]
        row["forbidden_pairs"] = result["forbidden_pairs"]
    stem.with_suffix(".json").write_text(json.dumps(row, ensure_ascii=False), encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT / "outputs")
    parser.add_argument("--record", choices=["before", "after"], help=argparse.SUPPRESS)
    parser.add_argument("--floor", type=int, choices=FLOORS, help=argparse.SUPPRESS)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    if args.record:
        engine_run(args.record, args.floor, args.output)
        return
    rows = []
    with tempfile.TemporaryDirectory(dir=args.output, prefix=".comparison-") as tmp:
        directory = Path(tmp)
        for floor in FLOORS:
            for version in ("before", "after"):
                subprocess.run([sys.executable, str(Path(__file__).resolve()), "--record",
                                version, "--floor", str(floor), "--output", tmp], check=True)
                rows.append(json.loads((directory / f"{version}-{floor}.json").read_text()))
            subprocess.run(["ffmpeg", "-nostdin", "-v", "error", "-y",
                            "-i", str(directory / f"before-{floor}.mp4"),
                            "-i", str(directory / f"after-{floor}.mp4"),
                            "-filter_complex", "hstack=inputs=2:shortest=0", "-an", "-c:v", "libx264",
                            "-crf", "19", "-pix_fmt", "yuv420p", str(directory / f"pair-{floor}.mp4")], check=True)
        (directory / "clips.txt").write_text("".join(f"file 'pair-{i}.mp4'\n" for i in FLOORS))
        subprocess.run(["ffmpeg", "-nostdin", "-v", "error", "-y", "-f", "concat", "-safe", "0",
                        "-i", str(directory / "clips.txt"), "-c", "copy", "-movflags", "+faststart",
                        str(directory / "before_after.mp4")], check=True)
        manifest = {"units": "millimeters for signed clearance and contact displacement",
                    "measurement": "Signed geometric distance to the solid panel plate from each visible arm/finger geometry, sampled at initial time and after every physics step. A negative value is overlap. Contact with the movable target button is separate.",
                    "conditions": "Fresh seed 1000 and identical six initial arm angles for each command. Improved panel shape and control may both differ.",
                    "trials": rows}
        (directory / "comparison.json").write_text(
            json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        for filename in ("before_after.mp4", "comparison.json"):
            os.replace(directory / filename, args.output / filename)


if __name__ == "__main__":
    main()

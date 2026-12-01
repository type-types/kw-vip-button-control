"""Replay evaluated MuJoCo trials as captioned MP4 files."""

import json
import math
import shutil
import subprocess
from pathlib import Path

import mujoco
from PIL import Image, ImageDraw, ImageFont

from run_simulation import execute, make_scene

ROOT = Path(__file__).resolve().parent
OUTPUT = ROOT / "outputs" / "multi"
FPS = 30
FONT_PATHS = (
    "/System/Library/Fonts/AppleSDGothicNeo.ttc",
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
)
STAGES = {"approach": "버튼에 접근", "press": "버튼 누르기", "retreat": "팔 회수",
          "done": "동작 종료", "timeout": "제한 시간 도달"}


def record(trial, destination, diagnostic):
    model, data, _ = make_scene(seed=trial["seed"], varied=trial["varied"])
    cam = mujoco.MjvCamera()
    cam.lookat[:] = (0.26, -0.63, 1.01)
    cam.distance, cam.azimuth, cam.elevation = 1.28, -145, -18
    font = next((p for p in FONT_PATHS if Path(p).is_file()), None)
    if not font:
        raise RuntimeError("한글 자막을 표시할 수 있는 글꼴이 필요합니다.")
    heading, body = (ImageFont.truetype(font, size) for size in (22, 16))
    condition = ("진단 시험" if diagnostic else
                 "변화 조건" if trial["varied"] else "기본 조건")
    limit = trial["timeout_s"]
    title = f'{condition}   |   시드 {trial["seed"]}   |   제한 {limit:g}초'
    if not shutil.which("ffmpeg"):
        raise RuntimeError("MP4 인코딩에 필요한 ffmpeg를 찾을 수 없습니다.")
    temporary = destination.with_suffix(".partial.mp4")
    cmd = ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
           "-video_size", "640x496", "-framerate", str(FPS), "-i", "-", "-an",
           "-c:v", "libx264", "-crf", "19", "-pix_fmt", "yuv420p", "-movflags",
           "+faststart", str(temporary)]
    encoder = subprocess.Popen(cmd, stdin=subprocess.PIPE)

    with mujoco.Renderer(model, height=360, width=640) as renderer:
        def frame(phase, seconds, mm, peak, contact):
            renderer.update_scene(data, camera=cam)
            im = Image.new("RGB", (640, 496), "#172132")
            im.paste(Image.fromarray(renderer.render()), (0, 72))
            draw = ImageDraw.Draw(im)
            draw.text((14, 6), title, font=body, fill="#a2d9d2")
            draw.text((14, 31), f'입력   “{trial["text"]}”', font=heading, fill="white")
            draw.text((14, 435), f'{phase}   |   {seconds:.2f}초   |   접촉 {contact}',
                      font=heading, fill="white")
            draw.text((14, 466), f'현재 변위 {mm:.1f} mm     접촉 중 최대 {peak:.1f} mm     성공 기준 10.0 mm',
                      font=body, fill="#a2d9d2")
            return im.tobytes()

        def write(raw, repeats=1):
            for _ in range(repeats):
                encoder.stdin.write(raw)

        last = None

        def on_frame(sample):
            nonlocal last
            last = sample
            write(frame(STAGES.get(sample.stage, sample.stage), sample.time_s,
                        sample.displacement_mm, sample.max_contact_mm,
                        "있음" if sample.contact else "없음"))

        try:
            write(frame("명령 입력", 0, 0, 0, "없음"), FPS)
            observed = execute(model, data, trial["text"], timeout_s=limit, on_frame=on_frame)
            if (observed["success"] != trial["success"] or
                    not math.isclose(observed["peak_mm"], trial["peak_mm"], abs_tol=0.001)):
                raise RuntimeError("녹화한 결과가 평가 기록과 다릅니다.")
            if last is None:
                raise RuntimeError("물리 시뮬레이션에서 기록할 프레임을 받지 못했습니다.")
            result = "성공" if observed["success"] else "실패"
            write(frame(f'결과   {result}', last.time_s, last.displacement_mm,
                        observed["peak_mm"], "있음" if last.contact else "없음"), 2 * FPS)
        except BaseException:
            encoder.stdin.close()
            encoder.wait()
            temporary.unlink(missing_ok=True)
            raise
    encoder.stdin.close()
    if encoder.wait():
        temporary.unlink(missing_ok=True)
        raise RuntimeError("ffmpeg 인코딩에 실패했습니다.")
    temporary.replace(destination)


def main():
    evaluation = json.loads((OUTPUT / "evaluation.json").read_text(encoding="utf-8"))
    trials = evaluation["trials"]
    success = next(t for t in trials if t["success"])
    failure = next((t for t in trials if not t["success"]), None)
    record(success, OUTPUT / "success.mp4", diagnostic=False)
    record(failure or evaluation["diagnostic"], OUTPUT / "failure.mp4",
           diagnostic=failure is None)


if __name__ == "__main__":
    main()

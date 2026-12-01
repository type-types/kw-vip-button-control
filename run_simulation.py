"""Run the original viewer or execute a Korean button request locally."""
import argparse
import json
import os
import queue
import sys
import threading
import time
from pathlib import Path

import mujoco
import numpy as np

from commands import parse_command
from press_control import press_button


ROOT = Path(__file__).resolve().parent


def make_scene(seed=None, varied=False):
    model = mujoco.MjModel.from_xml_string((ROOT / "wheelchair_piper_multi.xml").read_text())
    data = mujoco.MjData(model)
    offsets = np.zeros(3)
    if seed is not None:
        rng = np.random.default_rng(seed)
        for i in range(1, 7):
            joint = model.joint(f"joint{i}")
            lo, hi = joint.range
            angle = rng.uniform(max(-0.12, lo), min(0.12, hi))
            data.joint(f"joint{i}").qpos[0] = angle
            data.ctrl[model.actuator(f"joint{i}").id] = angle
        if varied:
            offsets[[0, 2]] = rng.choice([-1, 1], size=2) * rng.uniform(0.015, 0.04, size=2)
            model.body("elevator_panel").pos[:] += offsets
    mujoco.mj_forward(model, data)
    return model, data, offsets.tolist()


def execute(model, data, text, timeout_s=8.0, on_frame=None):
    started = time.perf_counter()
    command = parse_command(text)
    terminal = command["action"]
    peak = 0.0
    elapsed = 0.0
    clearance = None
    max_other = 0.0
    forbidden_pairs = ()
    if terminal == "press_button":
        for sample in press_button(model, data, floor=command["floor"], timeout_s=timeout_s):
            if on_frame:
                on_frame(sample)
        elapsed, peak = sample.time_s, sample.max_contact_mm
        clearance = sample.min_panel_clearance_mm
        max_other = sample.max_other_mm
        forbidden_pairs = sample.forbidden_pairs
        terminal = sample.stage
        if sample.forbidden_contact or clearance < 0:
            terminal = "forbidden_contact"
        elif max_other > 0.01:
            terminal = "other_button_moved"
    success = terminal == "done" and peak >= 10.0
    reason = {"done": "pressed" if success else "insufficient_displacement",
              "timeout": "timeout"}.get(terminal, terminal)
    return dict(text=text, command=command, result=reason, success=success,
                peak_mm=peak, min_panel_clearance_mm=clearance, max_other_mm=max_other,
                forbidden_contact=bool(forbidden_pairs) or terminal == "forbidden_contact",
                forbidden_pairs=forbidden_pairs, sim_s=elapsed,
                wall_s=time.perf_counter()-started)


def main():
    parser = argparse.ArgumentParser(description="로컬 MuJoCo 엘리베이터 버튼 시연")
    parser.add_argument("--command", help="예: 3층 버튼 눌러줘")
    parser.add_argument("--headless", action="store_true", help="화면 없이 명령 실행")
    args = parser.parse_args()
    model, data, _ = make_scene()
    if args.headless:
        if args.command is None:
            parser.error("--headless 실행에는 --command가 필요합니다.")
        print(json.dumps(execute(model, data, args.command), ensure_ascii=False, indent=2))
        return
    import mujoco.viewer as mjviewer
    with mjviewer.launch_passive(model, data) as viewer:
        with viewer.lock():
            viewer.opt.flags[mujoco.mjtVisFlag.mjVIS_CAMERA] = True
            viewer.opt.label = mujoco.mjtLabel.mjLABEL_CAMERA
        requests = queue.Queue()
        if args.command:
            requests.put(args.command)

        def read_terminal():
            # A separate stream lets the viewer close while a terminal read is pending.
            with os.fdopen(os.dup(sys.stdin.fileno()), encoding=sys.stdin.encoding or "utf-8") as stream:
                for line in stream:
                    requests.put(line.strip())

        threading.Thread(target=read_terminal, daemon=True).start()
        print("명령을 한 줄씩 입력하고 Enter를 누르세요. 3층, 4층, 5층 중 선택하세요. 예: 4층 버튼 눌러줘 (끝내려면 종료)", flush=True)
        origin = 0.0

        def display(sample):
            if not viewer.is_running():
                raise KeyboardInterrupt
            viewer.sync()
            time.sleep(max(0, origin + sample.time_s - time.monotonic()))

        try:
            while viewer.is_running():
                start = time.monotonic()
                try:
                    text = requests.get_nowait()
                except queue.Empty:
                    text = ""
                if text == "종료":
                    break
                if text:
                    origin = start
                    result = execute(model, data, text, on_frame=display)
                    print(json.dumps(result, ensure_ascii=False, indent=2), flush=True)
                    print("다음 명령을 입력하세요.", flush=True)
                    continue
                with viewer.lock():
                    mujoco.mj_step(model, data)
                viewer.sync()
                time.sleep(max(0, model.opt.timestep - (time.monotonic() - start)))
        except KeyboardInterrupt:
            return


if __name__ == "__main__":
    main()

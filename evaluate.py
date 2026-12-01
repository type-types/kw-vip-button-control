"""Run the preregistered local evaluation, keeping every trial."""
import argparse
import json
from collections import Counter
from pathlib import Path
from statistics import mean

import numpy as np
from commands import FLOORS
from run_simulation import make_scene, execute

PRESS = "3층 버튼 눌러줘"
SELECT = "엘리베이터 3층을 선택해 줘"


def trial(seed, varied, text, timeout_s=8.0):
    m, d, offsets = make_scene(seed, varied)
    start = d.qpos.copy()
    result = execute(m, d, text, timeout_s)
    return dict(seed=seed, varied=varied, offset_m=offsets, timeout_s=timeout_s,
                initial_qpos=start.tolist(), unchanged=bool(np.array_equal(start, d.qpos))) | result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, default=Path("outputs/multi/evaluation.json"))
    args = parser.parse_args()
    trials = [trial(seed, varied, [PRESS, SELECT][seed % 2].replace("3", str(floor)))
              for varied, first in [(False, 1000), (True, 2000)]
              for seed in range(first, first + 10) for floor in FLOORS]
    checks = []
    for i, (text, expected, floor) in enumerate([(PRESS, "press_button", 3), (SELECT, "press_button", 3),
            ("4번 버튼 눌러줘", "press_button", 4), ("오층 버튼 눌러줘", "press_button", 5),
            ("3층과 4층 눌러줘", "reject", None), ("5층 버튼 누르지 마", "wait", 5),
            ("잠시 대기해", "wait", None), ("3층 버튼 누르지 마", "wait", 3), ("7층 눌러줘", "reject", 7)]):
        row = trial(3000+i, False, text)
        row["expected"] = expected
        row["expected_floor"] = floor
        row["correct"] = row["command"]["action"] == expected and row["command"]["floor"] == floor and (
            row["success"] if expected == "press_button" else row["unchanged"])
        checks.append(row)
    good = [r for r in trials if r["success"]]
    summary = dict(basic_success=sum(r["success"] for r in trials if not r["varied"]),
                   varied_success=sum(r["success"] for r in trials if r["varied"]),
                   min_clearance_mm=min(r["min_panel_clearance_mm"] for r in trials),
                   max_other_mm=max(r["max_other_mm"] for r in trials),
                   forbidden_trials=sum(r["forbidden_contact"] for r in trials),
                   command_correct=sum(r["correct"] for r in checks),
                   wall_mean_success_s=mean(r["wall_s"] for r in good) if good else None,
                   sim_mean_success_s=mean(r["sim_s"] for r in good) if good else None,
                   failure_types=dict(Counter(r["result"] for r in trials if not r["success"])))
    diagnostic = trial(1000, False, PRESS, timeout_s=2.8) if len(good)==len(trials) else None
    result = dict(summary=summary, trials=trials, commands=checks, diagnostic=diagnostic)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2)+"\n")
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()

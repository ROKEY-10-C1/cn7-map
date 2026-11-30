"""cell_runtime/feedback.py 순수 시험 (Isaac 없이): 주기, 준비 전 상태, JSON 내용."""
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from cell_runtime.feedback import Feedback  # noqa: E402
from cell_runtime.robots import FakeRobot  # noqa: E402

NAMES = ("mount_left", "fasten_right", "rail_left")


def make(hz=10., joint_hz=50.):
    config = {"feedback": {"hz": hz, "joint_hz": joint_hz},
              "robots": {n: {"cmd_node": "Cmd_" + n, "fb_node": "Fb_" + n,
                             "joint_node": None if n.startswith("rail") else "JS_" + n} for n in NAMES}}
    robots = {"Cmd_" + n: (FakeRobot(n, {"default": 1.}), "State_" + n) for n in NAMES}
    return Feedback("/Graph", None, config, robots), robots


def run(fb, seconds, plant=None, dt=1. / 240):
    out, fired = [], 0
    for _ in range(round(seconds / dt)):
        fired += bool(fb.step(dt, plant, lambda node, text: out.append((node, json.loads(text)))))
    return out, fired


def test_feedback_rate_and_no_joints_before_plant():
    fb, _ = make()
    out, fired = run(fb, 1.)
    assert fired == 0                                   # 설비 전에는 joint_states를 내지 않는다
    assert len(out) % 3 == 0 and 9 <= len(out) // 3 <= 10   # 3칸 × 약 10 Hz × 1 s (부동소수 누적)
    assert {n for n, _ in out} == {"Fb_" + n for n in NAMES}
    assert out[0][1]["plant"] is None and out[0][1]["job"] is None


def test_job_shows_in_feedback():
    fb, robots = make()
    robots["Cmd_mount_left"][0].request("FL:pick")
    out, _ = run(fb, .2)
    jobs = {d["slot"]: d["job"] for _, d in out}
    assert jobs["mount_left"] == "FL:pick" and jobs["rail_left"] is None


def test_zero_hz_turns_off():
    fb, _ = make(hz=0., joint_hz=0.)
    out, fired = run(fb, 1.)
    assert out == [] and fired == 0

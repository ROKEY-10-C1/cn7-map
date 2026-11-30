"""두 번째 AMR(보이기용 운동학, CN7_TWO_AMR=1, 2026-11-30).

입고 칸 2의 차를 실어 셀 입구(게이트)까지 와서 기다리고, 1번 AMR이 언도크(셀 작업이 끝나 차가 나가기 시작)하면
B로 들어가 도킹한다. 2번 차의 장착·체결 물리는 하지 않는다(물리 설비는 Play마다 차 한 대 기준). ROS 발행 없음.
이동 규칙은 1번 AMR(amr.Amr)과 같다: 차체 방향 기준 속도(앞뒤 x, 옆 y), 리프트 0.05 m/s, 리프트 겹침(lift_tol).
"""
import math

from pxr import Sdf, Usd, UsdGeom

from .amr import CARS, LIFT_OFFSET
from .plan import clamp, lift_gap, wrap
from .session_xform import SessionXforms

AMR2 = "/World/RosAmr2"
CAR2 = CARS[1]                                   # 입고 칸 2(x 0)


def make_plan2(r):
    slot = (r["slot_x"][1], r["bay_y"], r["yaw"]["in"])
    aisle = (r["gate_x"], r["bay_y"], r["yaw"]["in"])
    aisle_fwd = (r["gate_x"], r["bay_y"], 0.)
    gate = (r["gate_x"], 0., 0.)

    def step(name, target, lift, **extra):
        return {"name": name, "target": target, "lift": lift, **extra}

    return [
        step("입고 칸 2 진입", slot, "entry"),
        step("차 집기", slot, "stand"),
        step("이송 높이", slot, "carry", lift_tol=lift_gap(r, "carry", "stand", .02)),
        step("입고 통로 복귀", aisle, "carry"),
        step("입고 통로 회전", aisle_fwd, "carry"),
        step("셀 입구 대기", gate, "carry", wait="leader_undocked"),   # 1번 차가 나가기 시작할 때까지
        step("B 정차", (r["stops"]["B"], 0., 0.), "work"),
    ]


class Amr2:
    def __init__(self, stage, route, leader):
        self.stage, self.route, self.leader = stage, route, leader
        self.plan = make_plan2(route)
        cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        prim = stage.GetPrimAtPath(CAR2)
        m = cache.GetLocalToWorldTransform(prim)
        t = m.ExtractTranslation()
        self.car_home = [t[0], t[1], t[2], math.atan2(m[0][1], m[0][0])]
        self.xf = SessionXforms(stage)
        layer = stage.GetSessionLayer()
        if layer.GetPrimAtPath(AMR2):
            edit = Sdf.BatchNamespaceEdit()
            edit.Add(AMR2, Sdf.Path.emptyPath)
            layer.Apply(edit)
        self.reset()

    def reset(self):
        self.pose = list(self.route["start"])
        self.lift = 0.
        self.index = 0
        self.carried = None                        # (dx, dy, dyaw) 차 → AMR
        self.car = list(self.car_home)
        self.waiting_noted = False
        self.write()

    def _carry(self):
        x, y, yaw = self.pose
        lift = self.route["lift"]
        if self.carried is None and self.lift >= lift["stand"]:
            cx, cy, cz, cyaw = self.car
            if math.hypot(cx - x, cy - y) < .10 and abs(wrap(cyaw - yaw)) < math.radians(2.):
                cs, sn = math.cos(-yaw), math.sin(-yaw)
                self.carried = (cs * (cx - x) - sn * (cy - y), sn * (cx - x) + cs * (cy - y), wrap(cyaw - yaw))
        if self.carried is None:
            return
        dx, dy, dyaw = self.carried
        cs, sn = math.cos(yaw), math.sin(yaw)
        z = max(self.lift - LIFT_OFFSET, -.09)
        self.car = [x + cs * dx - sn * dy, y + sn * dx + cs * dy, z, yaw + dyaw]

    def step(self, dt):
        if not 0. < dt <= .1 or self.index >= len(self.plan):
            return
        st = self.plan[self.index]
        target, lift = st["target"], self.route["lift"][st["lift"]]
        speed, tol = self.route["speed"], self.route["tol"]
        # 대기 단계도 셀 입구까지는 간다. 거기서 1번 차가 나가기 시작할 때(언도크)까지 끝나지 않을 뿐
        # (2026-11-30: 예전엔 대기 단계에서 움직이지 않아 입고 통로 모퉁이에서 기다렸다)
        hold = st.get("wait") == "leader_undocked" and "undocked" not in self.leader.reported
        if True:
            x, y, yaw = self.pose
            dx, dy = target[0] - x, target[1] - y
            d_yaw = wrap(target[2] - yaw)
            c, s = math.cos(yaw), math.sin(yaw)
            bx, by = c * dx + s * dy, -s * dx + c * dy
            f = max(abs(bx) / (speed["x"] * dt), abs(by) / (speed["y"] * dt), 1.)
            self.pose[0] += dx / f
            self.pose[1] += dy / f
            self.pose[2] = wrap(yaw + clamp(d_yaw, speed["yaw"] * dt))
            done = (math.hypot(dx, dy) <= tol["pos"] and abs(d_yaw) <= tol["yaw"]
                    and abs(lift - self.lift) <= st.get("lift_tol", 1e-3)) and not hold
        self.lift += clamp(lift - self.lift, speed["lift"] * dt)
        self._carry()
        if done:
            self.index += 1
        self.write()

    def write(self):
        x, y, yaw = self.pose
        self.xf.set(AMR2, "xformOp:translate", (x, y, 0.))
        self.xf.set(AMR2, "xformOp:rotateZ", math.degrees(yaw))
        self.xf.set(AMR2 + "/Hanger", "xformOp:translate", (0., 0., self.lift - LIFT_OFFSET))
        cx, cy, cz, cyaw = self.car
        self.xf.set(CAR2, "xformOp:translate", (cx, cy, cz))
        self.xf.set(CAR2, "xformOp:rotateZ", math.degrees(cyaw))
        self.xf.flush()

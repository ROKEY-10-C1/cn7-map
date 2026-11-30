"""AMR 경로 상태머신 — 입고 칸 → A/B/C(셀 허가 대기) → 전방 출차 → 동쪽 복귀 → 출고 칸 → 빈 차 복귀.

운동학 이동이다(PhysX 힘 없음). 자세·차 위치는 session 레이어에만 쓰므로 Stop하면 되돌릴 수 있다.
물리 설비(plant, plant.CellPlant)가 붙어 있으면 B 도킹~언도크 구간은 물리 설비로 교대한다:
B에서 보이는 AMR·차를 숨기고 물리 차를 보이며, 언도크 때 다시 운동학 AMR로 돌아온다.
B 출발은 외부 허가(또는 자동 허가)에 더해 설비 인터록(can_leave)도 만족해야 한다.
한 스텝의 xformOp 쓰기는 SessionXforms에 모았다가 write() 끝에서 한 번에 쓴다.
발행 노드 입력은 GraphIO로 채우고, 이번 스텝에 바뀐 String/PoseStamped 발행 노드 이름을 `dirty`에 모은다.
"""
import json
import math
import time

import carb
from pxr import Sdf, Usd, UsdGeom

from .plan import clamp, make_plan, wrap
from .session_xform import SessionXforms

AMR = "/World/RosAmr"
CARS = [f"/World/Factory/LeftVehicleBuffer/Vehicle_{i}" for i in range(3)]
from cn7_common.contract import WHEELS as CORNERS
LIFT_OFFSET = .16
LOG_PERIOD = 2.
DIAG_PERIOD = 2.                           # 설비 진단 로그 주기(물리 시간 s)


def _json(text):
    try:
        data = json.loads(text or "{}")
    except (TypeError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}


class Amr:
    def __init__(self, stage, route, io):
        self.stage, self.route, self.io = stage, route, io
        self.plan = make_plan(route)
        self.home = {}
        cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        for path in CARS:
            prim = self.stage.GetPrimAtPath(path)
            if not prim:
                continue
            matrix = cache.GetLocalToWorldTransform(prim)
            t = matrix.ExtractTranslation()
            self.home[path] = [t[0], t[1], t[2], math.atan2(matrix[0][1], matrix[0][0])]
        self.dirty = set()
        self.plant = None                      # Runtime이 붙인다 (체결 설비가 없으면 None)
        self.xf = SessionXforms(stage)
        self.clear_session()
        self.reset()

    # ---- 장면 ----
    def clear_session(self):
        layer = self.stage.GetSessionLayer()
        edit, count = Sdf.BatchNamespaceEdit(), 0
        for path in (AMR, *CARS):
            if layer.GetPrimAtPath(path):
                edit.Add(path, Sdf.Path.emptyPath)
                count += 1
        if count:
            layer.Apply(edit)

    def place(self, path, value):
        x, y, z, yaw = value
        self.xf.set(path, "xformOp:translate", (x, y, z))
        self.xf.set(path, "xformOp:rotateZ", math.degrees(yaw))

    def reset(self):
        self.pose = list(self.route["start"])
        self.lift = 0.
        self.vel = (0., 0., 0.)
        self.index = 0
        self.elapsed = 0.
        self.carried = self.active_order = None
        self.reported = set()
        self.work, self.release = {}, {}
        self.log_at = 0.
        self.physical = False                  # True: B 작업 구간(물리 설비가 보임)
        self.hold_note = None                  # 인터록 대기 사유 (바뀔 때만 로그)
        self.auto_noted = False
        self.diag_t = 0.
        self.faulted = False
        self.cars = {path: list(value) for path, value in self.home.items()}
        self.io.set("StationPub", "inputs:data", "")
        self.io.set("StatePub", "inputs:data", "")
        self.dirty.clear()
        start_at = self.route.get("start_at")
        if start_at == "GATE" and CARS[0] in self.cars:
            # 셀 입구 앞에서 입고 칸 1의 차를 실은 채 시작(이송 높이, 셀 쪽 +x 방향)
            self.pose = [self.route["gate_x"], 0., 0.]
            self.lift = self.route["lift"]["carry"]
            self.carried = (CARS[0], 0., 0., 0.)
            self.carry()
        if start_at in ("A", "B") and CARS[0] in self.cars:
            # 시험용: 입고 칸 1의 차를 실은 채 정차점에서 시작 (작업 높이, AMR과 같은 방향)
            x = self.route["stops"][start_at]
            self.pose = [x, 0., 0.]
            self.lift = self.route["lift"]["work"]
            self.carried = (CARS[0], 0., 0., 0.)
            self.carry()
        for path, value in self.cars.items():
            self.place(path, value)
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            for path in (AMR, *self.cars):
                prim = self.stage.GetPrimAtPath(path)
                if prim:
                    UsdGeom.Imageable(prim).CreateVisibilityAttr().Set(UsdGeom.Tokens.inherited)
            for path in self.cars:
                fitted = self.stage.GetPrimAtPath(path + "/Fitted")
                for part in (fitted.GetChildren() if fitted else []):
                    UsdGeom.Imageable(part).GetVisibilityAttr().Set(UsdGeom.Tokens.invisible)
        self.write()

    # ---- 발행 ----
    def publish(self, node, value):
        if self.io.set(node, "inputs:data", value):
            self.dirty.add(node)

    def key(self, station):
        work = self.work
        return {"amr": work.get("amr", "amr_1"), "order": work.get("order", "SIM-1"),
                "cycle": work.get("cycle", "1"), "station": station}

    def report(self, code):
        self.reported.add(code)                # 두 번째 AMR이 'undocked'(셀 비움 시작)를 본다
        self.publish("StatePub", code)
        carb.log_warn("[CellGraph] AMR %s @ %s" % (code, self.plan[self.index]["name"]))

    def publish_station(self, station):
        x, y, yaw = self.pose
        self.publish("StationPub", json.dumps({**self.key(station), "pose": [x, y, yaw]}))
        now = time.time()
        fields = {
            "header:stamp:sec": int(now), "header:stamp:nanosec": int((now % 1) * 1e9),
            "header:frame_id": "map",
            "pose:position:x": x, "pose:position:y": y, "pose:position:z": 0.,
            "pose:orientation:x": 0., "pose:orientation:y": 0.,
            "pose:orientation:z": math.sin(yaw / 2.), "pose:orientation:w": math.cos(yaw / 2.),
        }
        if all([self.io.set("DockPosePub", "inputs:" + name, value) for name, value in fields.items()]):
            self.dirty.add("DockPosePub")

    def write(self):
        x, y, yaw = self.pose
        self.xf.set(AMR, "xformOp:translate", (x, y, 0.))
        self.xf.set(AMR, "xformOp:rotateZ", math.degrees(yaw))
        self.xf.set(AMR + "/Hanger", "xformOp:translate", (0., 0., self.lift - LIFT_OFFSET))
        self.xf.flush()
        q = [0., 0., math.sin(yaw / 2.), math.cos(yaw / 2.)]
        vx, vy, wz = self.vel
        for node in ("Truth", "Odom"):
            self.io.set(node, "inputs:position", [x, y, 0.])
            self.io.set(node, "inputs:orientation", q)
            self.io.set(node, "inputs:linearVelocity", [vx, vy, 0.])
            self.io.set(node, "inputs:angularVelocity", [0., 0., wz])
        self.io.set("Tf", "inputs:translation", [x, y, 0.])
        self.io.set("Tf", "inputs:rotation", q)

    # ---- 셀 신호 ----
    def release_ok(self, station):
        data = self.release
        if any(data.get(name) != value for name, value in self.key(station).items()):
            return False
        return all(data.get(flag) is True for flag in self.route["release_flags"])

    def cell_event(self, value):
        event = _json(value)
        if event.get("code") == "docked":
            self.active_order = event.get("order")
            return
        if not self.carried or not self.active_order or event.get("order") != self.active_order:
            return
        corner = event.get("corner")
        if corner not in CORNERS or event.get("code") not in ("seated", "complete"):
            return
        names = ["Wheel_" + corner]
        if event.get("code") == "complete":
            names += ["Nut_%s_%d" % (corner, k) for k in range(5)]
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            for name in names:
                prim = self.stage.GetPrimAtPath(self.carried[0] + "/Fitted/" + name)
                if prim:
                    UsdGeom.Imageable(prim).GetVisibilityAttr().Set(UsdGeom.Tokens.inherited)

    def carry(self):
        x, y, yaw = self.pose
        lift = self.route["lift"]
        if self.carried is None and self.lift >= lift["stand"]:
            for path, (cx, cy, cz, cyaw) in self.cars.items():
                if math.hypot(cx - x, cy - y) < .10 and abs(wrap(cyaw - yaw)) < math.radians(2.):
                    cs, sn = math.cos(-yaw), math.sin(-yaw)
                    self.carried = (path, cs * (cx - x) - sn * (cy - y),
                                    sn * (cx - x) + cs * (cy - y), wrap(cyaw - yaw))
                    break
        if self.carried is None:
            return
        path, dx, dy, dyaw = self.carried
        cs, sn = math.cos(yaw), math.sin(yaw)
        z = -.09 if self.lift < lift["stand"] - 1e-4 else max(self.lift - LIFT_OFFSET, -.09)
        self.cars[path] = [x + cs * dx - sn * dy, y + sn * dx + cs * dy, z, yaw + dyaw]
        self.place(path, self.cars[path])
        if self.lift < lift["stand"] - 1e-4:
            self.carried = self.active_order = None

    # ---- 체결 설비 교대 ----
    def _visible(self, paths, visible):
        token = UsdGeom.Tokens.inherited if visible else UsdGeom.Tokens.invisible
        for path in paths:
            prim = self.stage.GetPrimAtPath(path)
            if prim:
                UsdGeom.Imageable(prim).CreateVisibilityAttr().Set(token)

    def enter_plant(self):
        """A 도킹: 보이는 AMR·차 → 물리 설비."""
        self.plant.activate()
        self.physical = True
        self._visible([AMR] + ([self.carried[0]] if self.carried else []), False)

    def leave_plant(self):
        """언도크: 물리 AMR 자세에서 운동학 AMR로. 실린 차의 휠·너트 4개 코너를 모두 보인다."""
        x, y, yaw = self.plant.deck()
        self.plant.deactivate()
        self.physical = False
        self.pose = [x, y, yaw]
        self._visible([AMR] + ([self.carried[0]] if self.carried else []), True)
        if self.carried:
            names = [n for c in CORNERS for n in ["Wheel_" + c] + ["Nut_%s_%d" % (c, k) for k in range(5)]]
            paths = [self.carried[0] + "/Fitted/" + n for n in names]
            self._visible(paths, True)
            found = [p for p in paths if self.stage.GetPrimAtPath(p)]
            shown = [p for p in found
                     if UsdGeom.Imageable(self.stage.GetPrimAtPath(p)).ComputeVisibility() == UsdGeom.Tokens.inherited]
            car = UsdGeom.Imageable(self.stage.GetPrimAtPath(self.carried[0])).ComputeVisibility()
            phys = getattr(self.plant, "_diag_wheels", None)
            if phys:                                          # 진단(CN7_VIS_DIAG): 보이는 휠 사본 − 물리 휠 위치
                import omni.timeline
                now = Usd.TimeCode(omni.timeline.get_timeline_interface().get_current_time()
                                   * self.stage.GetTimeCodesPerSecond())
                xc = UsdGeom.XformCache(now)
                for c in CORNERS:
                    prim = self.stage.GetPrimAtPath(self.carried[0] + "/Fitted/Wheel_" + c)
                    if prim:
                        p = xc.GetLocalToWorldTransform(prim).ExtractTranslation()
                        hidden = [str(q.GetPath()).rsplit("/Fitted/", 1)[-1] for q in Usd.PrimRange(prim)
                                  if q.IsA(UsdGeom.Imageable) and UsdGeom.Imageable(q).ComputeVisibility(now) == "invisible"][:3]
                        carb.log_warn("[VISDIAG] 언도크 Fitted Wheel_%s t=%s 위치 %s, 물리 %s, 차이 %.0f mm, 보임(now) %s, 숨은 것 %s" % (
                            c, now.GetValue(), [round(v, 3) for v in p], [round(float(v), 3) for v in phys[c]],
                            1000 * math.dist(p, phys[c]), UsdGeom.Imageable(prim).ComputeVisibility(now), hidden))
            carb.log_warn("[CellGraph] 언도크: %s Fitted %d/%d개 찾음, 보임 %d개, 차 %s, 편집 대상 %s"
                          % (self.carried[0], len(found), len(paths), len(shown), car,
                             self.stage.GetEditTarget().GetLayer().identifier.rsplit("/", 1)[-1]))
        else:
            carb.log_warn("[CellGraph] 언도크: 실은 차 없음(carried=None) — Fitted 휠을 보일 대상이 없다")

    def gate(self, station):
        """설비 인터록. (ok, 사유)."""
        if self.plant is None:
            return True, ""
        if not self.physical:
            return False, "plant_not_ready"
        return self.plant.can_leave(station)

    def note(self, text):
        if text != self.hold_note:
            self.hold_note = text
            if text:
                carb.log_warn("[CellGraph] " + text)

    # ---- 매 물리 스텝 ----
    def step(self, dt, work=None, release=None, events=()):
        """work·release는 최신 문자열(없으면 그대로), events는 이번 스텝에 들어온 목록."""
        if work is not None:
            self.work = _json(work)            # 받을 때 한 번만 해석
        if release is not None:
            self.release = _json(release)
        for value in events:
            self.cell_event(value)
        if not 0. < dt <= .1:
            return
        if self.physical and self.plant.fault:
            if not self.faulted:
                self.faulted = True
                self.report("fault")
            self.vel = (0., 0., 0.)
            self.write()
            return
        if self.index >= len(self.plan):
            self.vel = (0., 0., 0.)
            self.write()
            return
        if self.physical:
            self.diag_t += dt
            if self.diag_t >= DIAG_PERIOD:
                self.diag_t = 0.
                carb.log_warn("[CellGraph] 설비 " + self.plant.diag())
        step = self.plan[self.index]
        target = step["target"]
        lift = self.route["lift"][step["lift"]]
        self.elapsed += dt
        if step["name"] == "게이트" and self.plant is not None and getattr(self.plant, "car_kinematic", None):
            # 셀 입구에 오면 물리 차·허브 물리를 켠다(물리는 셀 안에서만, 2026-11-30): 도킹 전에 차가 패드에 자리 잡는다
            self.plant.release_car()
            carb.log_warn("[CellGraph] 셀 입구: 물리 차·허브 물리 켬")

        if step.get("wait"):
            station = step["wait"]
            done = self.release_ok(station)
            timeout = self.route["auto_release_s"]
            if not done and timeout is not None and self.elapsed >= timeout:
                if not self.auto_noted:
                    carb.log_warn("[CellGraph] %s 자동 허가 (%.1f s) — 셀 미연결 시험용" % (station, timeout))
                    self.auto_noted = True
                done = True
            if self.plant is not None and not self.physical and self.plant.ready and self.plant.phase == "idle":
                self.enter_plant()                 # 설비가 AMR 도착 뒤에 준비된 경우
            if done:
                ok, why = self.gate(station)
                if not ok:
                    self.note("%s 출발 대기: %s" % (station, why))
                done = ok
            self.vel = (0., 0., 0.)
        else:
            x, y, yaw = self.pose
            speed, tol = self.route["speed"], self.route["tol"]
            dx, dy = target[0] - x, target[1] - y
            d_yaw = wrap(target[2] - yaw)
            # 속도 한계는 차체 방향 기준(KMP 1500: 앞뒤 1.0, 옆·대각 0.56 m/s, 2026-11-30). 예전에는 월드 x·y 축에 걸어서
            # 옆으로 가면서 1.0을 쓰는 구간이 있었다. 직선 경로를 지키게 두 성분을 같은 비율로 줄인다.
            c, s = math.cos(yaw), math.sin(yaw)
            bx, by = c * dx + s * dy, -s * dx + c * dy
            f = max(abs(bx) / (speed["x"] * dt), abs(by) / (speed["y"] * dt), 1.)
            mx_w, my_w = dx / f, dy / f
            mz = speed["yaw"] * dt
            self.pose[0] += mx_w
            self.pose[1] += my_w
            self.pose[2] = wrap(yaw + clamp(d_yaw, mz))
            self.vel = (mx_w / dt, my_w / dt, clamp(d_yaw, mz) / dt)
            done = (math.hypot(dx, dy) <= tol["pos"] and abs(d_yaw) <= tol["yaw"]
                    and abs(lift - self.lift) <= step.get("lift_tol", 1e-3))

        self.lift += clamp(lift - self.lift, self.route["speed"]["lift"] * dt)
        if step.get("wait"):
            done = done and abs(lift - self.lift) <= 1e-3
        self.carry()
        if done:
            report = step.get("report")
            if report == "docked" and self.plant is not None and self.plant.ready:
                self.enter_plant()
            if step.get("wait") and self.physical:
                self.leave_plant()                 # 작업 끝: 물리 설비 → 운동학 AMR
            if report == "docked":
                nxt = self.plan[self.index + 1] if self.index + 1 < len(self.plan) else {}
                self.publish_station(nxt.get("wait", "B"))   # /amr/dock_pose를 /amr/state보다 먼저
            if report:
                self.report(report)
            self.index += 1
            self.elapsed = 0.
            self.hold_note = None
            self.auto_noted = False
            if self.index < len(self.plan) and self.plan[self.index].get("wait"):
                self.publish_station(self.plan[self.index]["wait"])
        self.write()
        if time.monotonic() - self.log_at >= LOG_PERIOD:
            self.log_at = time.monotonic()
            carb.log_info("[CellGraph] %s pose=(%.3f, %.3f, %.1f deg) lift=%.3f carried=%s"
                          % (step["name"], self.pose[0], self.pose[1],
                             math.degrees(self.pose[2]), self.lift, bool(self.carried)))

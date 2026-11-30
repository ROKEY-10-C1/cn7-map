"""레일 셀 물리 설비 — 장착 로봇 2대(MountSide)·타이어 공급·AMR 위 차체(physics.Cell)와 체결 로봇 2대(FastenController).

standalone 검증(`wheel_mount_sim/mount_control.py --fasten`)과 같은 제어를 OmniGraph 런타임에 붙인다.
제어 로직은 여기 하나다(docs/RUNTIME_STRATEGY.md). 순서는 정하지 않는다: 외부 시퀀서가 로봇 칸 명령으로 정하고,
여기서는 각 단계가 물리적으로 가능한지(정차 위치·완료·적재 유지)만 확인한다.

수명 (Play 한 번):
    schedule_build()   첫 물리 스텝에서 예약 → 다음 앱 업데이트(물리 스텝 밖)에서 build()
    build()            physics.Cell을 session 아래 live 레이어에 만든다(차는 B에 주차, 숨김)
    bind()             PhysX가 몸체를 가진 뒤(물리 몇 스텝 뒤) 텐서 뷰·장착 로봇·체결 컨트롤러 생성
    step(dt)           매 물리 스텝: 이동 → 장착 로봇 → 체결 로봇 → 셀(컨베이어·스테이션)
    Stop               Runtime이 live 레이어를 떼어내면 설비가 사라진다. 다음 Play에 다시 만든다.

차는 B에 한 번 도킹하고 움직이지 않는다. 좌우 캐리지 하나에 장착 로봇(캐리지 원점)과
체결 로봇(+2.60 m)이 실려 레일로 움직인다. 너트 매거진은 P0 체결 로봇 옆 레일 바깥쪽에 고정돼 있다(재장전은 P0). 캐리지 위치 P+ = 전륜 장착, P0 = 후륜 장착 ‖ 전륜 체결·재장전,
P- = 후륜 체결. P0의 로봇–허브 배치는 고정 셀 B 정차와 같다(검증된 배치). 캐리지 이동은 rail_move()(로봇 칸 rail_*).
캐리지는 그 쪽 두 로봇이 쉬고 있고 팔이 차 옆을 벗어나 있을 때만 움직인다(can_move_rail).

AMR 교대: B 도킹 때 activate()로 보이는 AMR·차를 숨기고 물리 차를 보이고, 언도크 때 deactivate()로 되돌린다.
"""
import os

import carb
import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(_HERE))
BIND_AFTER_STEPS = 3                  # 설비를 만든 뒤 텐서 뷰를 만들기까지 기다리는 물리 스텝
from cn7_common.contract import WHEELS
STATION = "B"                         # 차가 도킹하는 유일한 정차점
CAR_CLEAR_Y = 1.06 + .05             # 차 통과 영역 |y| < 1.06 m(can_leave 주석) + 여유: 이 밖이면 팔이 비켜난 것
VIS_DIAG = float(os.environ.get("CN7_VIS_DIAG", "0") or 0)   # >0: 그 간격(물리 s)으로 휠·너트 보임/위치 진단 로그


def _imports():
    os.environ.setdefault("MOUNT_FIXED", "1")              # 고정 셀(티칭 + 레이저), 검증된 구성
    os.environ.setdefault("CELL_CONFIG", os.path.join(REPO, "wheel_mount_sim", "config", "fixed.json"))
    from cn7_common import fasten
    from cn7_common.mount import mount_control
    return mount_control, fasten


class CellPlant:
    def __init__(self, stage, config):
        self.stage, self.config = stage, config
        self.layer = None
        self.prev_edit_target = None
        self.env = None
        self.units = {}                   # "L"/"R" → MountSide
        self.fasten = {}                  # "L"/"R" → FastenController
        self.state = "new"                # new → scheduled → built → bound
        self.steps_built = 0
        self.active = False
        self.phase = "idle"               # idle → B → done
        self.fault = None
        self._sub = None
        self.rail_cfg = config["rail"]
        self.rail = {}                    # "L"/"R" → {"pos", "x", "gen", "view"}
        self.mount_last = {"L": None, "R": None}   # 장착 로봇이 마지막으로 끝낸 단계
        self.mount_job = {"L": None, "R": None}    # 장착 로봇이 지금 하는 단계 (judge 중에는 캐리지를 옮길 수 있다)
        self.mount_offset = {}            # 캐리지 원점 → 장착 로봇 베이스(World 축)
        self.premove = {}                 # "L"/"R" → 체결 로봇이 재장전 준비 자세로 미리 움직이는 중
        self.frail = {}                   # "L"/"R" → 체결 캐리지 {"pos" F|R, "x", "gen", "target", "view"}
        self.frozen = False               # 공정 끝난 차 짐을 비활성화했는가(freeze_payload)
        self.freeze_pending = False

    # ---- 만들기 (물리 스텝 밖) ----
    def schedule_build(self):
        if self.state != "new":
            return
        import omni.kit.app
        self.state = "scheduled"
        stream = omni.kit.app.get_app().get_update_event_stream()
        self._sub = stream.create_subscription_to_pop(lambda e: self._build_once(), name="cn7_cell_plant_build")

    def _build_once(self):
        self._sub = None
        try:
            self.build()
        except Exception as error:                        # 만들기 실패는 설비 오류로 남긴다
            import traceback
            traceback.print_exc()
            self.fail("build: %s" % error)

    def build(self):
        from pxr import Sdf, Usd, UsdGeom
        MC, _ = _imports()
        from cn7_common.cell import process                # 셀 치수 (MC.process와 같은 모듈)
        self.MC, self.UsdGeom = MC, UsdGeom
        session = self.stage.GetSessionLayer()
        self.layer = Sdf.Layer.CreateAnonymous("cn7_cell_plant.usda")
        session.subLayerPaths.insert(0, self.layer.identifier)
        out = os.path.join(self.config.get("out_dir") or "/tmp/cn7_cell_plant", "plant")
        with Usd.EditContext(self.stage, self.layer):
            # 캐리지는 시작 위치(rail.home, 평벨트: P+)에 있다(덧씌움 레이어). 장착 로봇도 처음부터 거기에 만든다.
            home = self.rail_cfg.get("home", "P0")
            self.env = MC.CellEnv(None, int(self.config.get("seed", 1)), stage=self.stage, car_dynamic=True,
                                  out=out, dock_x=process.INDEX_X,
                                  mount_dx=float(self.rail_cfg["positions"][home]))
            self._mount_on_carriages()
            # physics.Cell(start="gate")가 입고 칸 1의 차를 끈다 — 그 차는 보이는 AMR이 실어 온다
            waiting = self.stage.GetPrimAtPath(self.config["buffer_car"])
            if waiting:
                waiting.SetActive(True)
        if VIS_DIAG:                                         # 진단: 입고 칸 차의 차체(Body)·데칼 상태
            xc = UsdGeom.XformCache()
            for k in range(3):
                for part in ("Body", "Decal"):
                    prim = self.stage.GetPrimAtPath("/World/Factory/LeftVehicleBuffer/Vehicle_%d/%s" % (k, part))
                    if prim:
                        carb.log_warn("[VISDIAG] buffer Vehicle_%d/%s active=%s vis=%s instance=%s proto=%s pos=%s" % (
                            k, part, prim.IsActive(), UsdGeom.Imageable(prim).ComputeVisibility(), prim.IsInstance(),
                            prim.GetPrototype().GetPath() if prim.IsInstance() else None,
                            [round(v, 2) for v in xc.GetLocalToWorldTransform(prim).ExtractTranslation()]))
        with Usd.EditContext(self.stage, session):          # 앱 업데이트 콜백이라 편집 대상이 root일 수 있다
            self._show(False)
        # PhysX는 매 스텝 몸체 자세를 stage의 편집 대상에 쓴다(updateToUsd). 기본 편집 대상(root)은 설비를 만든
        # live 레이어보다 약해서, 써도 live 레이어의 처음 자세에 가려 GUI에서 로봇 팔이 멈춰 보였다(2026-11-29).
        # → 설비가 있는 동안 편집 대상을 live 레이어로 둔다. Runtime.clear_plant()가 되돌린다.
        self.prev_edit_target = self.stage.GetEditTarget()
        self.stage.SetEditTarget(Usd.EditTarget(self.layer))
        self.state = "built"
        carb.log_warn("[CellGraph] 물리 설비 생성 (장착 로봇 %d, 스테이션 %d)"
                      % (len(self.env.cell.mount_arms), len(self.env.cell.stations)))

    def _mount_on_carriages(self):
        """장착 로봇 root_joint(World 고정)를 캐리지에 붙인다. 물리 파싱 전(만든 직후)에 한다.
        관절 World 자세 = local1 · body1 (Gf 행벡터 순서), local0 = 관절 World 자세 · 캐리지⁻¹."""
        from pxr import Gf, UsdGeom, UsdPhysics
        cache = UsdGeom.XformCache()
        for label, info in self.env.cell.mount_arms.items():
            side = "L" if info["side"] > 0 else "R"
            car = self.rail_cfg["carriages"][side]
            joint = UsdPhysics.FixedJoint.Get(self.stage, info["root"] + "/root_joint")
            body1 = self.stage.GetPrimAtPath(joint.GetBody1Rel().GetTargets()[0])
            m1 = Gf.Matrix4d(1.)
            m1.SetRotateOnly(Gf.Quatd(joint.GetLocalRot1Attr().Get() or Gf.Quatf(1.)))
            m1.SetTranslateOnly(Gf.Vec3d(*(joint.GetLocalPos1Attr().Get() or Gf.Vec3f(0.))))
            world = m1 * cache.GetLocalToWorldTransform(body1).RemoveScaleShear()
            carriage = cache.GetLocalToWorldTransform(self.stage.GetPrimAtPath(car)).RemoveScaleShear()
            local0 = world * carriage.GetInverse()
            joint.CreateBody0Rel().SetTargets([car])
            joint.CreateExcludeFromArticulationAttr(True)   # 키네마틱 캐리지 → 관절 묶음 밖 고정 관절
            joint.CreateLocalPos0Attr().Set(Gf.Vec3f(*local0.ExtractTranslation()))
            joint.CreateLocalRot0Attr().Set(Gf.Quatf(local0.ExtractRotationQuat()))
            self.mount_offset[side] = np.array(info["base"], float) - np.array(carriage.ExtractTranslation(), float)
            # 바닥 고정 관절을 묶음에서 빼면 PhysX가 뿌리 링크를 스스로 골라 DOF 순서가 바뀐다(joint3, joint4, joint2…,
            # 2026-11-29). MountSide는 앞 6개가 joint1~6이라고 본다 → 뿌리 표시를 바닥 쪽 'world' 링크로 옮긴다.
            from pxr import PhysxSchema
            top = self.stage.GetPrimAtPath(info["root"])
            keep = {a.GetName(): a.Get() for a in top.GetAttributes()
                    if a.GetName().startswith("physxArticulation:") and a.HasAuthoredValue()}
            top.RemoveAPI(UsdPhysics.ArticulationRootAPI)
            top.RemoveAPI(PhysxSchema.PhysxArticulationAPI)
            UsdPhysics.ArticulationRootAPI.Apply(body1)
            PhysxSchema.PhysxArticulationAPI.Apply(body1)
            for name, value in keep.items():
                attr = body1.GetAttribute(name)
                if attr and value is not None:
                    attr.Set(value)
            info["root"] = str(body1.GetPath())             # MountSide의 articulation view 경로
            carb.log_warn("[CellGraph] 장착 로봇 %s → 캐리지 %s: local0 %s" % (
                label, car, [round(v, 4) for v in local0.ExtractTranslation()]))

    def bind(self):
        import omni.usd
        MC, F = _imports()
        env = self.env
        env.bind(omni.usd.get_context().get_stage_id())
        # 타이어를 든 이동 속도(관절 최대 속도 비율). 세 번째 손가락으로 무게를 받쳐 올려 시험(CN7_MOUNT_TRANSFER, 기본 0.45)
        prof = MC.Profile(False, transfer_speed=float(os.environ.get("CN7_MOUNT_TRANSFER", ".45")))
        front = env.stations(front=True)
        for label, info in env.cell.mount_arms.items():
            side = "L" if info["side"] > 0 else "R"
            self.units[side] = MC.MountSide(env, label, info, front[info["side"]], prof)
            self.units[side].command()
        for side in ("L", "R"):
            # 전륜 체결 뒤에도 PARK로 돌아간다: 그 다음이 캐리지 이동(P+ → P0)이라 팔이 차 옆에 남으면 안 된다
            self.fasten[side] = F.FastenController(F.FastenTask(self.stage, "F" + side), autostart=False,
                                                   return_to_park=True)
        self.stations = {s.name: s for s in env.cell.stations}
        for side, u in self.units.items():                 # 베이스가 IK 기준과 맞는지 (캐리지 고정 관절 검사)
            R, p = env.pose(u.prefix + "/Arm/base_link")
            err = float(np.linalg.norm(p - u.base)) * 1000
            yaw = float(np.degrees(np.arctan2(R[1, 0], R[0, 0])))
            # rs080n_onrobot_rg2.usd의 world2base가 -90°라 base_link yaw = 로봇 yaw - 90°
            carb.log_warn("[CellGraph] 장착 로봇 %s 베이스 오차 %.3f mm, base_link yaw %.2f° (기대 %.1f°)"
                          % (side, err, yaw, (u.yaw_deg - 90. + 180.) % 360. - 180.))
            if err > 1.:
                raise RuntimeError("mount base %s off by %.1f mm" % (side, err))
            R6, p6 = env.pose(u.prefix + "/Arm/link6")
            Rk, pk = u.fk(u.q[:6])
            names = list(u.dofs)
            carb.log_warn("[CellGraph] 장착 로봇 %s link6 실측-FK %.1f mm, dof %d개 %s, q %s" % (
                side, float(np.linalg.norm(p6 - pk)) * 1000, len(names), names[:7],
                [round(float(v), 3) for v in u.q[:7]]))
            if np.linalg.norm(p6 - pk) > .005:
                raise RuntimeError("mount %s link6 off its FK by %.0f mm (DOF order?)" % (
                    side, float(np.linalg.norm(p6 - pk)) * 1000))
        for side in ("L", "R"):
            paths = [self.rail_cfg["carriages"][side]]          # 매거진은 레일 바깥 고정
            home = self.rail_cfg.get("home", "P0")
            self.rail[side] = {"pos": home, "x": float(self.rail_cfg["positions"][home]), "gen": None, "target": None,
                               "view": env.sim_view.create_rigid_body_view(paths)}
            if "fasten_carriages" in self.rail_cfg:          # 체결 로봇 캐리지(같은 레일, 따로 움직임)
                fhome = self.rail_cfg["fasten_home"]
                self.frail[side] = {"pos": fhome, "x": float(self.rail_cfg["fasten_positions"][fhome]), "gen": None,
                                    "target": None, "view": env.sim_view.create_rigid_body_view(
                                        [self.rail_cfg["fasten_carriages"][side]])}
        self.state = "bound"
        if os.environ.get("CN7_CELL_ONLY_PHYSICS", "0") == "1":   # Fabric 실행기 기본 켬
            self.hold_car()
        carb.log_warn("[CellGraph] 물리 설비 준비: 장착 %s, 체결 %s" % (sorted(self.units), sorted(self.fasten)))

    def edit(self):
        """설비가 USD에 쓰는 값은 모두 설비 레이어에 쓴다(Stop 때 함께 지워짐). 편집 대상이 session이면 session의 값이
        설비 레이어의 명령·PhysX 자세를 가린다(2026-11-30: 재장전 너트가 매거진에 보임, 체결 스핀들이 안 돎)."""
        from pxr import Usd
        return Usd.EditContext(self.stage, self.layer)

    @property
    def ready(self):
        return self.state == "bound" and not self.fault

    # ---- 보이기 ----
    def _show(self, visible):
        token = self.UsdGeom.Tokens.inherited if visible else self.UsdGeom.Tokens.invisible
        root = self.env.ROOT
        for path in (root + "/CN7", root + "/DockedAMR", root + "/DockLift", root + "/HangerLocator"):
            prim = self.stage.GetPrimAtPath(path)
            if prim:
                self.UsdGeom.Imageable(prim).CreateVisibilityAttr().Set(token)

    def _hide_payload(self):
        """언도크 뒤: 물리 차와 그 위의 휠·체결 너트를 숨긴다(보이는 차가 대신 나간다)."""
        self._show(False)
        hide = [self.stations[w].wheel for w in WHEELS] + [self.stations[w].tire for w in WHEELS]
        for f in self.fasten.values():
            hide += list(f.task.nuts)
        for w in ("FL", "FR"):
            hide += [f"/World/{side}FastenRobot/Head/Axis_{i}/Nut" for side in ("Left", "Right") for i in range(5)]
        for path in hide:
            prim = self.stage.GetPrimAtPath(path)
            if prim:
                self.UsdGeom.Imageable(prim).CreateVisibilityAttr().Set(self.UsdGeom.Tokens.invisible)

    def _car_bodies(self):
        """도킹 전 키네마틱으로 둘 몸체: 차체와 각 코너의 너클·허브(벨트 위 바퀴·타이어는 셀 안 일이라 제외)."""
        from pxr import Usd, UsdPhysics
        root = self.env.ROOT
        out = []
        car = self.stage.GetPrimAtPath(root + "/CN7")
        if car and car.HasAPI(UsdPhysics.RigidBodyAPI):
            out.append(car)
        for w in WHEELS:
            top = self.stage.GetPrimAtPath(root + "/" + w)
            for prim in (Usd.PrimRange(top) if top else []):
                if prim.GetName() in ("Wheel", "Tire"):
                    continue
                if prim.HasAPI(UsdPhysics.RigidBodyAPI) and "/Wheel/" not in str(prim.GetPath()) \
                        and "/Tire/" not in str(prim.GetPath()):
                    out.append(prim)
        return out

    def hold_car(self):
        """셀 입구 전: 물리 차·허브를 키네마틱으로(물리는 셀 안에서만, 2026-11-30). AMR이 셀 입구(게이트 단계)에 오면
        amr.Amr가 release_car로 원래 값을 되돌린다(도킹 때도 한 번 더 확인)."""
        from pxr import UsdPhysics
        self.car_kinematic = {}
        with self.edit():
            for prim in self._car_bodies():
                attr = UsdPhysics.RigidBodyAPI(prim).GetKinematicEnabledAttr()
                self.car_kinematic[str(prim.GetPath())] = bool(attr.Get()) if attr else False
                UsdPhysics.RigidBodyAPI(prim).CreateKinematicEnabledAttr(True)
        carb.log_warn("[CellGraph] 도킹 전: 물리 차·허브 %d개 키네마틱" % len(self.car_kinematic))

    def release_car(self):
        from pxr import UsdPhysics
        with self.edit():
            for path, value in getattr(self, "car_kinematic", {}).items():
                prim = self.stage.GetPrimAtPath(path)
                if prim:
                    UsdPhysics.RigidBodyAPI(prim).CreateKinematicEnabledAttr(value)
        self.car_kinematic = {}

    def activate(self):
        self.release_car()                                  # 셀 안: 차·허브 물리 다시 켬
        self._show(True)
        self.active = True
        self.phase = STATION
        carb.log_warn("[CellGraph] B 도킹: 물리 설비로 교대")

    def _schedule_freeze(self):
        """물리 스텝 밖(다음 앱 업데이트)에서 freeze_payload를 한 번 부른다(스텝 안에서 prim을 지우면 위험)."""
        import omni.kit.app

        def once(_):
            self._freeze_sub = None
            try:
                self.freeze_payload()
            except Exception as error:
                carb.log_error("[CellGraph] 차 짐 멈춤 실패: %s" % error)
        self._freeze_sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(once)

    def freeze_payload(self):
        """AMR이 떠나고 체결이 모두 끝난 뒤(공정 결과 확정): 숨긴 물리 차·허브·바퀴·타이어·너트와 B의 물리 AMR을
        키네마틱으로 바꿔 PhysX가 더 계산하지 않게 한다. 보이는 차(Fitted 사본)는 AMR이 싣고 간다. 설비 레이어에 쓰므로 Stop 때
        되돌아간다(2026-11-30 결정 A: 공정이 끝난 물체만 멈춤, 결과 영향 없음 — 정지 상태에서도 0.15배였다)."""
        from pxr import Usd, UsdPhysics
        root = self.env.ROOT
        paths = [root + "/CN7", root + "/DockedAMR", root + "/DockLift", "/World/ReloadedNuts"]
        paths += [root + "/" + w for w in WHEELS]
        paths += [f"/World/{side}FastenRobot/Head/Axis_{i}/Nut" for side in ("Left", "Right") for i in range(5)]
        # prim을 지우면(비활성) 텐서 뷰(캐리지 이동)가 무효가 될 수 있어, 키네마틱으로만 바꾼다(속성 변경, 구조 변화 없음):
        # 키네마틱끼리·정적과는 접촉을 계산하지 않고 동역학도 풀지 않는다
        n = 0
        with Usd.EditContext(self.stage, self.layer):
            for path in paths:
                top = self.stage.GetPrimAtPath(path)
                if not top:
                    continue
                for prim in Usd.PrimRange(top):
                    if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                        UsdPhysics.RigidBodyAPI(prim).CreateKinematicEnabledAttr(True)
                        n += 1
        self.frozen = True
        carb.log_warn("[CellGraph] 공정 끝난 차 짐 몸체 %d개를 키네마틱으로(물리 계산 제외)" % n)

    def deactivate(self):
        if VIS_DIAG:
            self.__dict__["_diag_wheels"] = {w: self.env.pose(self.stations[w].wheel)[1] for w in WHEELS}
        self._hide_payload()
        self.active = False
        self.phase = "done"

    # ---- 상태 ----
    def deck(self):
        """물리 AMR (x, y, yaw)."""
        R, p = self.env.pose(self.env.ROOT + "/DockedAMR")
        return float(p[0]), float(p[1]), float(np.arctan2(R[1, 0], R[0, 0]))

    @property
    def stationary(self):
        return self.active and self.phase == STATION

    def result(self, wheel):
        for u in self.units.values():
            if wheel in u.results:
                return u.results[wheel]
        return None

    def diag(self):
        x, y, _ = self.deck()
        wheels = {w: self.result(w) for w in WHEELS if self.result(w)}
        return "deck=(%.4f, %.4f) phase=%s mount=%s fasten=%s" % (
            x, y, self.phase, wheels, {f.task.corner: f.state for f in self.fasten.values()}) + (
            " rail=%s" % {s: (r["pos"] if r["gen"] is None else "→") for s, r in self.rail.items()} if self.rail else "")

    def fail(self, message):
        self.fault = message
        for f in self.fasten.values():
            f.speed(np.zeros(5))
        carb.log_error("[CellGraph] 물리 설비 오류: " + message)

    def busy_units(self):
        return [s for s, u in self.units.items() if u.busy()]

    # ---- 레일 ----
    def rail_pos(self, side):
        r = self.rail.get(side)
        return None if r is None or r["gen"] is not None else r["pos"]

    def base_at(self, side, pos):
        """그 쪽 장착 로봇 베이스(World)가 캐리지 위치 pos에서 있을 자리."""
        car0 = np.array([self.rail_cfg["p0_x"], 2.5 if side == "L" else -2.5, 0.])
        return car0 + np.array([float(self.rail_cfg["positions"][pos]), 0., 0.]) + self.mount_offset.get(side, 0.)

    def rail_target(self, side):
        """이동 중이면 가는 위치, 아니면 None."""
        r = self.rail.get(side)
        return None if r is None or r["gen"] is None else r["target"]

    def pick_ready(self, side):
        """장착 로봇이 벨트 정지점에서 집을 수 있는 캐리지 위치인가(평벨트: P+)."""
        return self.rail_pos(side) == self.rail_cfg.get("pick", "P0")

    def hub_ready(self, kind, wheel, step):
        """그 로봇이 그 바퀴의 허브 쪽 작업을 지금 할 수 있는 위치인가."""
        if not self.stationary:
            return False
        if kind == "mount":
            need = "P+" if wheel.startswith("F") else "P0"
        else:
            side = wheel[-1]
            if self.frail:
                # 체결 캐리지(따로 움직임): F에서 전륜, R에서 후륜·재장전. 둘 다 -x 쪽(장착 로봇 쪽)으로 뻗어 체결한다
                need = self.fasten_need(wheel, step)
                if step != "reload" and not self.wheel_released(wheel):
                    return False                     # 장착 로봇이 그 바퀴를 놓고 팔이 차 옆을 벗어난 뒤
                return self.frail_pos(side) == need
            need = "P0" if step == "reload" else ("P+" if wheel.startswith("F") else "P0")
            if self.mount_job[side] in ("transfer", "align", "insert", "release"):
                return False
            if self.mount_last[side] == "release" and self.arm_clear_y(side, "mount") < CAR_CLEAR_Y:
                return False
        return self.rail_pos(wheel[-1]) == need

    # ---- 체결 캐리지 ----
    @staticmethod
    def fasten_need(wheel, step):
        return "R" if step == "reload" or wheel.startswith("R") else "F"

    def frail_pos(self, side):
        r = self.frail.get(side)
        return None if r is None or r["gen"] is not None else r["pos"]

    def wheel_released(self, wheel):
        """장착 로봇이 그 바퀴를 놓았고(놓기 끝·홈·판정 또는 판정 결과 있음) 팔이 차 통과 영역 밖인가."""
        side = wheel[-1]
        u = self.units[side]
        if wheel in u.results:
            return True
        if getattr(u.station, "name", None) != wheel or self.mount_last[side] not in ("release", "home", "judge"):
            return False
        return self.arm_clear_y(side, "mount") >= CAR_CLEAR_Y

    def _bases(self, side, mount_x=None, fasten_x=None):
        """(장착 베이스 x, 체결 베이스 x) — 캐리지 x(원점 기준 이동량)에서."""
        mx = self.rail[side]["x"] if mount_x is None else mount_x
        fx = self.frail[side]["x"] if fasten_x is None else fasten_x
        return self.rail_cfg["p0_x"] + mx, self.rail_cfg["fasten_p0_x"] + fx

    def gap_ok(self, side, mount_to=None, fasten_to=None):
        """같은 레일의 두 베이스가 이동 전후 모두 min_gap 이상 떨어지고 장착이 -x 쪽인가(가는 중인 목표도 포함)."""
        if not self.frail:
            return True
        pos = self.rail_cfg["positions"]
        fpos = self.rail_cfg["fasten_positions"]
        mounts = [self.rail[side]["x"]] + ([pos[self.rail[side]["target"]]] if self.rail[side]["gen"] is not None else [])
        fastens = [self.frail[side]["x"]] + ([fpos[self.frail[side]["target"]]] if self.frail[side]["gen"] is not None else [])
        if mount_to is not None:
            mounts.append(pos[mount_to])
        if fasten_to is not None:
            fastens.append(fpos[fasten_to])
        worst = min(self._bases(side, fasten_x=f)[1] for f in fastens) - max(self._bases(side, mount_x=m)[0] for m in mounts)
        return worst >= self.rail_cfg.get("min_gap", 2.5) - 1e-6

    def fasten_prepare(self, side, wheel, step):
        """체결 명령이 기다리는 동안 부른다: 체결 캐리지를 그 바퀴 위치로 옮긴다(로봇이 PARK·대기, 간격이 되면)."""
        if not self.frail or self.fault:
            return
        need = self.fasten_need(wheel, step)
        r = self.frail[side]
        if r["gen"] is not None or r["pos"] == need:
            return
        f = self.fasten[side]
        if not (f.state == "IDLE" or (f.state == "DONE" and (f.operation == "reload" or f.return_to_park))):
            return
        if not self.gap_ok(side, fasten_to=need):
            return
        self.frail_move(side, need)

    def frail_move(self, side, pos):
        r = self.frail[side]
        target = float(self.rail_cfg["fasten_positions"][pos])
        r["gen"] = self._frail_gen(side, r["x"], target, pos)
        r["target"] = pos
        if pos == "R":
            self._fasten_premove(side, target - r["x"], "P0")   # 재장전 위치(예전 P0 배치)로 가는 동안 매거진 위로
        carb.log_warn("[CellGraph] 체결 캐리지 %s %s → %s" % (side, r["pos"], pos))

    def _frail_gen(self, side, x0, x1, pos):
        r = self.frail[side]
        view = r["view"]
        start = np.array(view.get_transforms(), float)
        idx = np.arange(len(start), dtype=np.int32)
        T = max(float(self.rail_cfg.get("accel_s", 1.)), 1.875 * abs(x1 - x0) / float(self.rail_cfg["speed"]))
        n = max(1, int(T / self.env.DT))
        for i in range(1, n + 1):
            s = i / n
            s = 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5
            x = start.copy()
            x[:, 0] += (x1 - x0) * s
            view.set_kinematic_targets(x.astype(np.float32), idx)
            yield
        for _ in range(int(.2 / self.env.DT)):
            yield
        r["x"], r["pos"] = x1, pos

    def arm_clear_y(self, side, kind):
        """그 쪽 로봇(kind "mount"|"fasten") 팔·툴의 차 쪽 끝 |y| (PhysX 자세). 작을수록 차에 가깝다."""
        if kind == "mount":
            u = self.units[side]
            paths = [u.prefix + "/Arm/link%d" % i for i in (3, 4, 5, 6)] + [u.prefix + p for p in ("/Tool", "/JawR", "/JawL", "/JawB")]
        else:
            robot = self.fasten[side].task.robot
            paths = [robot + "/link_%d" % i for i in (3, 4, 5, 6)] + [self.fasten[side].task.tcp]
        ys = []
        for path in paths:
            r = self.env.cell.api.get_rigidbody_transformation(path)
            if r.get("ret_val"):
                ys.append(abs(float(r["position"][1])))
        return min(ys) if ys else 9.

    def can_move_rail(self, side):
        """(ok, 사유). 그 쪽 두 로봇이 쉬거나, 장착 로봇이 놓고 후퇴한 뒤 홈으로 가는 중(관절 이동만)이고 팔이 차 통과 영역
        밖일 때. 홈 복귀와 캐리지 이동을 겹친다(2026-11-30)."""
        if self.fault:
            return False, "fault"
        if not self.ready or side not in self.rail:
            return False, "not_ready"
        if self.rail[side]["gen"] is not None:
            return False, "moving"
        job, last = self.mount_job[side], self.mount_last[side]
        if self.units[side].busy() and job not in ("judge", "home", "stage"):
            return False, "mount_busy"                 # judge는 휠만 지켜보고, home은 관절 이동이라 캐리지 이동과 겹친다
        if job == "stage" and not getattr(self.units[side], "lifted", False):
            return False, "mount_busy"                 # stage: 타이어가 가이드 위로 올라간 뒤에 출발
        if last not in (None, "prepare", "wait_tire", "pick", "release", "home", "judge"):
            return False, "mount_at_hub"
        if (job == "home" or last == "release") and self.arm_clear_y(side, "mount") < CAR_CLEAR_Y:
            return False, "arm_not_clear"
        if self.frail:
            return True, ""                            # 체결 로봇은 다른 캐리지: 간격만 본다(rail_move 직전 gap_ok)
        f = self.fasten[side]
        if not (f.state == "IDLE" or (f.state == "DONE" and (f.operation == "reload" or f.return_to_park))):
            return False, "fasten_not_clear"
        return True, ""

    def rail_move(self, side, pos):
        r = self.rail[side]
        target = float(self.rail_cfg["positions"][pos])
        r["gen"] = self._rail_gen(side, r["x"], target, pos)
        r["target"] = pos
        if not self.frail:
            self._fasten_premove(side, target - r["x"], pos)
        carb.log_warn("[CellGraph] 캐리지 %s %s → %s" % (side, r["pos"], pos))

    def _fasten_premove(self, side, dx, pos):
        """캐리지가 P0(재장전 위치)로 가는 동안 체결 로봇이 매거진 위 준비 자세로 미리 간다. 자세는 도착할 베이스
        기준으로 풀고, 경로는 체결 컨트롤러의 계획기로 만든다(관절 이동, 매거진은 레일 바깥이라 차 쪽으로 가지 않음).
        재장전 명령이 오면 RELOAD_PLAN이 이 자세(self.q)에서 시작한다."""
        import dataclasses
        f = self.fasten[side]
        if pos != "P0" or f.state != "DONE" or f.operation != "fasten":
            return
        try:
            _, F = _imports()
            obs = f.task.observe()
            base = F.Pose(obs.base.xyz + np.array([dx, 0., 0.]), obs.base.rotation)
            dest = dataclasses.replace(obs, base=base)
            label = "Left" if f.task.side > 0 else "Right"
            cache = self.UsdGeom.XformCache()
            tops = []
            for i in range(5):
                outlet = self.UsdGeom.Cylinder.Get(self.stage, f"/World/{label}NutMagazine/Outlet_{i}")
                tops.append(f.task.get_world_pose(str(outlet.GetPath()), cache).point(
                    [0., 0., outlet.GetHeightAttr().Get() / 2]))
            tcp = np.mean(tops, axis=0) + np.array([0., 0., .015])
            rotation = np.diag([1., -1., -1.])
            reach = np.linalg.norm(obs.tcp.xyz - obs.flange.xyz)
            pre = tcp - rotation[:, 2] * reach + np.array([0., 0., .12])
            q_pre = f.solve(dest, pre, rotation, fallback=True)
            f.queue_motion(f.plan_motion(dest, q_pre, transit=True))
            self.premove[side] = True
            carb.log_warn("[CellGraph] 체결 %s 재장전 준비 자세로 미리 이동(캐리지 → %s)" % (side, pos))
        except Exception as error:                        # 미리 움직이기는 선택: 실패하면 원래대로 도착 뒤 계획
            carb.log_warn("[CellGraph] 체결 %s 미리 이동 생략: %s" % (side, error))

    def _lift_clear(self, u):
        """집기 직후(벨트 위 50 mm, 아직 V-stop·가이드 안)면 먼저 transfer 첫 동작처럼 250 mm 위로 올린다.
        그대로 옆으로 움직이면 가이드에 걸려 타이어가 그리퍼에서 빠졌다(2026-11-29, 휠이 컨베이어 끝에 남음)."""
        yield from u.move_line(u.R_pick, u.clear, u.up, .25)
        u.clear = np.array(u.up, float).copy()              # transfer의 clear → up 구간은 제자리

    def _rail_gen(self, side, x0, x1, pos):
        r = self.rail[side]
        u = self.units[side]
        if self.mount_last[side] == "pick" and getattr(u, "up", None) is not None and self.mount_job[side] != "stage":
            u.load(self._lift_clear(u))
            while u.busy():
                yield
        view = r["view"]
        start = np.array(view.get_transforms(), float)
        idx = np.arange(len(start), dtype=np.int32)
        d = abs(x1 - x0)
        # 타이어를 든 채 움직일 때는 느리게: 1.0 m/s에서 휠이 집게 안에서 이동 방향으로 2 mm 밀려 정렬이 안 됐다
        carrying = self.mount_last[side] == "pick"
        speed = float(self.rail_cfg.get("carry_speed", .5) if carrying else self.rail_cfg["speed"])
        T = max(float(self.rail_cfg.get("accel_s", 1.)), 1.875 * d / speed)
        n = max(1, int(T / self.env.DT))
        for i in range(1, n + 1):
            s = i / n
            s = 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5
            x = start.copy()
            x[:, 0] += (x1 - x0) * s
            view.set_kinematic_targets(x.astype(np.float32), idx)
            yield
        for _ in range(int(.2 / self.env.DT)):           # 정지 후 안정화
            yield
        r["x"], r["pos"] = x1, pos
        self.units[side].shift_world([x1 - x0, 0., 0.])     # 든 휠과 함께 저장된 World 점들도 옮긴다
        car0 = np.array([self.rail_cfg["p0_x"], 2.5 if side == "L" else -2.5, 0.])
        self.units[side].set_base(car0 + np.array([x1, 0., 0.]) + self.mount_offset.get(side, 0.))
        self.units[side].base_goal = None

    def can_leave(self, station):
        """(ok, 사유). 이동 전 완료·안전·적재 유지 조건 (AGENTS.md)."""
        if self.fault:
            return False, "fault"
        if not self.stationary or self.phase != station:
            return False, "not_docked"
        if self.busy_units():
            return False, "mount_busy"
        if not all(self.result(w) == "mounted" for w in WHEELS):
            return False, "mount"
        # 후륜 체결이 끝나 소켓이 물러났으면(PARK 이동·확인 중 포함) 팔이 차 통과 영역 밖인 순간 출발한다(2026-11-30)
        if not all(f.state in ("PARK", "VERIFY", "DONE") and f.operation == "fasten" and f.task.corner.startswith("R")
                   for f in self.fasten.values()):
            return False, "fasten"
        for side in self.fasten:
            if self.arm_clear_y(side, "fasten") < CAR_CLEAR_Y or self.arm_clear_y(side, "mount") < CAR_CLEAR_Y:
                return False, "arm_not_clear"
        # 캐리지는 P0로 돌아오지 않아도 된다: 두 로봇이 PARK·홈이면 팔이 차 통과 영역(|y| < 1.06 m) 밖이고,
        # 캐리지 줄(y ±2.5)은 전방 출차 경로와 겹치지 않는다. P0 복귀는 출차와 동시에 한다(사이클 단축).
        return True, ""

    # ---- 매 물리 스텝 ----
    def step(self, dt):
        if self.state == "built":
            self.steps_built += 1
            if self.steps_built >= BIND_AFTER_STEPS:
                from pxr import Usd
                try:
                    # bind가 만드는 값(체결 스핀들 TargetVelocity 등)도 step과 같은 설비 레이어에 써야 한다. session에
                    # 쓰면 step(설비 레이어)의 명령이 가려져 스핀들이 돌지 않았다(2026-11-30 RUN_DOWN timeout).
                    with Usd.EditContext(self.stage, self.layer):
                        self.bind()
                except Exception as error:
                    import traceback
                    traceback.print_exc()
                    self.fail("bind: %s" % error)
            return
        if not self.ready:
            return
        from pxr import Usd
        if self.frozen:
            # 차 짐을 멈춘 뒤: 캐리지 복귀만(차·바퀴·허브·너트는 비활성, 장착·체결 로봇은 쉼)
            with Usd.EditContext(self.stage, self.layer):
                self._motion()
            return
        if (self.phase == "done" and not self.freeze_pending and all(
                f.state in ("DONE", "IDLE", "FAILED") for f in self.fasten.values())
                and not self.busy_units()):
            self.freeze_pending = True
            self._schedule_freeze()
        try:
            # 제어가 만드는 prim(재장전 너트·체결 관절 등)은 설비 레이어에 쓴다. 편집 대상이 session이면 재장전 너트의
            # 처음 자세가 session(가장 강함)에 남아, PhysX가 설비 레이어에 쓰는 자세를 가려 GUI에서 너트가 매거진에
            # 머물렀다(2026-11-30 CN7_VIS_DIAG: USD−PhysX 3.3 m). Stop 때 설비 레이어와 함께 지워진다.
            with Usd.EditContext(self.stage, self.layer):
                self.env.graph_step([self._motion] + [u.tick for u in self.units.values()] + [self._fasten_tick])
        except Exception as error:
            import traceback
            traceback.print_exc()
            self.fail("step: %s" % error)
        if VIS_DIAG:
            self._vis_diag()

    def _vis_diag(self):
        """진단 전용(CN7_VIS_DIAG=1, 제어 영향 없음): 휠·너트가 GUI에 보이는지와 USD(렌더) 위치 − PhysX 위치."""
        t = self.env.t
        nuts = self.__dict__.setdefault("_diag_nuts", {})
        for f in self.fasten.values():
            for i, n in enumerate(f.task.nuts):
                nuts.setdefault(n, "%s_%d" % (f.task.corner, i))
        if t < self.__dict__.get("_diag_next", 0.):
            return
        self._diag_next = t + VIS_DIAG
        from pxr import Usd
        xc = self.UsdGeom.XformCache(Usd.TimeCode.Default())
        out = []
        items = [(w, self.stations[w].wheel) for w in WHEELS] + [(v, k) for k, v in nuts.items()]
        for name, path in items:
            prim = self.stage.GetPrimAtPath(path)
            if not prim:
                out.append("%s:없음" % name)
                continue
            shown = self.stage.GetPrimAtPath(path + "/Visual") or prim      # 휠은 Visual 자식이 그려진다
            vis = self.UsdGeom.Imageable(shown).ComputeVisibility()
            pu = np.array(xc.GetLocalToWorldTransform(prim).ExtractTranslation())
            r = self.env.cell.api.get_rigidbody_transformation(path)
            d = (float(np.linalg.norm(pu - np.array(r["position"]))) * 1000) if r.get("ret_val") else -1.
            out.append("%s:%s%s,d%.0f" % (name, "V" if vis == "inherited" else "H", "" if prim.IsActive() else "(off)", d))
        for k, v in nuts.items():                          # 재장전 너트: 위치 값이 어느 레이어에 있는지 한 번
            if v.startswith("R") and not self.__dict__.setdefault("_diag_stack", {}).get(k):
                attr = self.stage.GetPrimAtPath(k).GetAttribute("xformOp:translate")
                if attr:
                    self._diag_stack[k] = True
                    carb.log_warn("[VISDIAG] session=%s plant=%s" % (
                        self.stage.GetSessionLayer().identifier, self.layer.identifier))
                    carb.log_warn("[VISDIAG] stack %s order=%s t=%s layers=%s edit=%s" % (
                        k, self.UsdGeom.Xformable(self.stage.GetPrimAtPath(k)).GetXformOpOrderAttr().Get(), attr.Get(),
                        [sp.layer.identifier.rsplit("/", 1)[-1] for sp in attr.GetPropertyStack()],
                        self.stage.GetEditTarget().GetLayer().identifier.rsplit("/", 1)[-1]))
        fs = {s: f.state for s, f in self.fasten.items()}
        carb.log_warn("[VISDIAG] t=%.1f fasten=%s %s" % (t, fs, " ".join(out)))
        # 펜스 진단: 캐리지 위치, 체결 헤드·장착 툴의 World 위치(x 범위가 펜스 x 6.62 / -4.55를 넘는지)
        arms = []
        for side in self.fasten:
            f, u = self.fasten[side], self.units[side]
            heads = {}
            for name, path in (("head", f.task.robot + "/Head"), ("f_l6", f.task.robot + "/link_6"),
                               ("tool", u.prefix + "/Tool"), ("m_l6", u.prefix + "/Arm/link6")):
                r = self.env.cell.api.get_rigidbody_transformation(path)
                if r.get("ret_val"):
                    heads[name] = [round(float(v), 2) for v in r["position"]]
            fr = self.frail.get(side, {})
            arms.append("%s rail=%s frail=%s %s" % (side, self.rail[side]["pos"] if self.rail[side]["gen"] is None else "->",
                                                     fr.get("pos") if fr.get("gen") is None else "->", heads))
        carb.log_warn("[VISDIAG] arms t=%.1f %s" % (t, " | ".join(arms)))

    def _motion(self):
        for side, r in self.rail.items():
            if r["gen"] is not None:
                try:
                    next(r["gen"])
                except StopIteration:
                    r["gen"] = None
                    carb.log_warn("[CellGraph] 캐리지 %s %s 도착 (x %+.3f)" % (side, r["pos"], r["x"]))
        for side, r in self.frail.items():
            if r["gen"] is not None:
                try:
                    next(r["gen"])
                except StopIteration:
                    r["gen"] = None
                    carb.log_warn("[CellGraph] 체결 캐리지 %s %s 도착 (x %+.3f)" % (side, r["pos"], r["x"]))
            # 후륜 체결이 끝나(PARK) 쉬면 시작 위치 F로 돌아간다(다음 차 전륜, 장착 캐리지가 P+로 돌아올 자리)
            f = self.fasten[side]
            home = self.rail_cfg.get("fasten_home", "F")
            if (r["gen"] is None and r["pos"] != home and f.state == "DONE" and f.operation == "fasten"
                    and f.task.corner.startswith("R") and self.gap_ok(side, fasten_to=home)):
                self.frail_move(side, home)

    def _fasten_tick(self):
        for side, f in self.fasten.items():
            if self.premove.get(side):
                if f.state == "DONE":
                    if f.move(self.env.DT):                 # 큐의 관절 경로를 끝까지
                        self.premove[side] = False
                else:
                    self.premove[side] = False              # 재장전이 시작되면 컨트롤러가 이어받는다
        for f in self.fasten.values():
            before = f.state
            f.update(self.env.DT)
            if f.state != before and f.state in ("DONE", "FAILED"):
                carb.log_warn("[CellGraph] 체결 %s %s %s %s" % (f.task.corner, f.operation, f.state, f.message))


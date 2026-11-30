"""셀 공정용 OmniGraph를 만든다 — 얇은 그래프 + 저장소 패키지 omnigraph/cell_runtime.

Isaac PC의 저장소 복제본에서 한 번 실행한다 (local PC에서는 amr_part/tools/isaac_run.py로 전송).
    python3 amr_part/tools/isaac_run.py omnigraph/build_cell_graph.py

만드는 파일 (scene/ 아래, wheel_cell.usda는 그대로):
    cell_overlay.usda   덧씌움 레이어: AMR·행거·Fitted 휠/너트·그래프 /World/CellGraph,
                        체결 로봇 2대·너트 매거진(wheel_fasten_sim/wheel_fasten_compact.usda 소형 헤드 참조), 물리 장면 /World/Live/Physics
    cell_scene.usda     여는 파일: subLayers = [cell_overlay.usda, wheel_cell.usda]
    장착 셀·차·AMR 물리 설비(physics.Cell)는 장면에 저장하지 않는다. Play 뒤 런타임이 만든다(cell_runtime/plant.py).
    cell_runtime.json   Runtime 설정: 경로(ROUTE)·로봇 칸·발행 노드 목록

그래프 /World/CellGraph (Play하면 물리 스텝마다 돈다):
    Tick(OnPhysicsStep, 없으면 OnPlaybackTick) → Clock, 구독 노드들, Runtime
    구독 노드 X의 execOut → Rx_X (ScriptNode): 받은 메시지를 cell_runtime.receive()로 넘김
    Runtime (ScriptNode): cell_runtime.tick() — AMR 경로 + 물리 설비 + 로봇 칸(장착 2대·체결 2대, 실제 로봇)
        execOut      → Truth, Odom, Tf (매 스텝)
        tx_<발행 노드>(bool) → Gate_<노드>(Branch) → StationPub, StatePub, DockPosePub, State_<로봇> (바뀔 때만)
    ScriptNode 본문은 scripts/node.py 하나이고, 로직은 저장소의 cell_runtime 패키지에 있다.
    코드를 고치면 Isaac PC 복제본에 올린 뒤 이 빌더를 다시 실행한다(VERSION이 바뀌어 모듈을 새로 읽음).

AUTO_RELEASE_S는 셀 노드 없이 경로만 확인하는 임시 값이다. 실제 인터록 검증 시 CN7_AUTO_RELEASE=none으로 빌드한다.
"""
import json
import math
import os
import sys
import time

import carb
import carb.settings
import omni.graph.core as og
import omni.kit.app
import omni.usd
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

try:
    HERE = os.path.dirname(os.path.abspath(__file__))
except NameError:
    HERE = None
# isaac_run.py로 코드만 보내면 __file__이 Isaac 확장 파일을 가리킨다.
# 실제 빌더 위치(omnigraph/cell_runtime이 있는 곳)를 확인해 저장소 경로를 고른다.
if not HERE or not os.path.isdir(os.path.join(HERE, "cell_runtime")):
    HERE = os.environ.get("CN7_OMNIGRAPH_DIR") or "/tmp/cn7_build/omnigraph"

REPO = os.path.dirname(HERE)
if REPO not in sys.path:
    sys.path.insert(0, REPO)
from cn7_common.contract import WHEELS, robot_slots  # noqa: E402  (순수 모듈)
SCENE_DIR = os.environ.get("CN7_SCENE_DIR") or os.path.join(REPO, "scene")
BASE = "wheel_cell.usda"
OVERLAY = "cell_overlay.usda"
WRAPPER = "cell_scene.usda"
CONFIG = "cell_runtime.json"
GRAPH = "/World/CellGraph"
# 같은 LAN(FastDDS 허용 10.10.0.x)에 다른 PC의 셀이 domain 102로 떠 있으면 /clock·상태 토픽이 섞인다(2026-11-29).
# 혼자 시험할 때는 CN7_ROS_DOMAIN으로 다른 domain을 쓴다(시퀀서도 같은 값: tools/cell_sequencer.sh).
DOMAIN_ID = int(os.environ.get("CN7_ROS_DOMAIN", "102"))
END_TIME_S = 1e6
# None이면 실제 /wheel_cell/amr_release만 기다림. 환경 변수 CN7_AUTO_RELEASE(초 또는 none)로 바꿀 수 있다.
# 자동 허가여도 시뮬레이터 내부 인터록(체결 완료·후륜 유지)은 그대로 확인한다.
_auto = os.environ.get("CN7_AUTO_RELEASE", "2.0").strip().lower()
AUTO_RELEASE_S = None if _auto in ("", "none", "off") else float(_auto)
EXTENSIONS = ("isaacsim.ros2.bridge", "isaacsim.ros2.nodes", "omni.graph.scriptnode")
VERSION = str(time.time())                      # 그래프 재생성 시 cell_runtime 모듈 다시 읽기
PHYSICS_TICK = "isaacsim.core.nodes.OnPhysicsStep"
PLAYBACK_TICK = "omni.graph.action.OnPlaybackTick"
SIM_TIME = "isaacsim.core.nodes.IsaacReadSimulationTime"
# 로봇 칸: 이름 → (cmd 토픽, state 토픽). 이름·명령 형식은 cn7_common/contract.py.
# 레일 셀: 차는 B에 한 번 도킹하고, 좌우 캐리지 하나에 장착·체결 로봇 2대가 실려 레일로 움직인다.
ROBOTS = robot_slots()                          # 장착·체결 좌우 + 레일 좌우 (cn7_common/contract.py)
RAIL_Y = 2.50                                   # process.ROBOT_BASE_Y (로봇 베이스 줄)
RAIL_X = (-4.2, 6.4)                            # 레일 길이(보이기)
CARRIAGE_P0_X = -0.33                           # 캐리지 원점 = P0의 장착 로봇 베이스(process.MOUNT_BASE_X)
CARRIAGES = {"L": "/World/RailLeft/Carriage", "R": "/World/RailRight/Carriage"}          # 장착 로봇 캐리지
# 체결 로봇은 같은 레일의 별도 캐리지(2026-11-30): 장착 로봇이 체결을 기다리지 않고 움직인다
FASTEN_CARRIAGES = {"L": "/World/RailLeft/FastenCarriage", "R": "/World/RailRight/FastenCarriage"}
FASTEN_P0_X = CARRIAGE_P0_X + 2.60                # 체결 캐리지 원점 = R 위치의 체결 로봇 베이스(예전 P0 배치)
MAGAZINE_OUT_Y = .75                            # 매거진을 레일 바깥쪽으로 옮기는 거리(m)
DOCK_PLATE_LEN = 4.95                           # wheel_cell/build.py DockPlate 한 대 분량(A~C면 +2×휠베이스)
FAKE_ROBOT_S = {"default": float(os.environ.get("CN7_FAKE_ROBOT_S", "2.0"))}   # 가짜 로봇 단계별 시간(s)
# 실제 로봇 칸(MountSide·FastenController). CN7_FAKE_ROBOTS=1이면 모두 가짜 로봇(경로·토픽만 시험)
REAL_ROBOTS = () if os.environ.get("CN7_FAKE_ROBOTS") == "1" else tuple(ROBOTS)
# 연속 신호 발행(cell_runtime/feedback.py): 장착·체결 팔 4대 joint_states, 6칸 feedback(JSON). 0이면 끈다
ARM_SLOTS = tuple(name for name in ROBOTS if not name.startswith("rail"))
JOINT_HZ = float(os.environ.get("CN7_JOINT_HZ", "50"))
FEEDBACK_HZ = float(os.environ.get("CN7_FEEDBACK_HZ", "10"))


def feedback_topic(state_topic):
    return state_topic.rsplit("/", 1)[0] + "/feedback"         # mount_robot/left/state → …/feedback
PLANT_SEED = int(os.environ.get("CN7_SEED", "1"))
# 체결 장면: 소형 5축 헤드(TCP 144 mm, jsy0605 2026-11-29 기본값). wheel_fasten.usda 위의 덧씌우기 레이어다.
FASTEN_SCENE = os.path.join(REPO, "wheel_fasten_sim", "wheel_fasten_compact.usda")
FASTEN_PARTS = [f"/World/{side}{kind}" for side in ("Left", "Right") for kind in ("FastenRobot", "NutMagazine")]
# 공장 장면의 보이기용 체결 로봇·매거진 (참조한 물리 로봇으로 대신함)
FACTORY_FASTEN = [f"/World/Factory/{side}{kind}" for side in ("Left", "Right")
                  for kind in ("FastenRobot", "NutMagazine")]
CELL_PHYSICS = "/World/Live/Physics"            # physics.Cell이 쓰는 물리 장면 경로(같은 값으로 미리 만든다)
AMR = "/World/RosAmr"
AMR2 = "/World/RosAmr2"                         # 두 번째 AMR(CN7_TWO_AMR=1, 보이기용)
AMR_SOURCE = "/World/Orders/CN7_001/Carrier/AMR"
CARS = [f"/World/Factory/LeftVehicleBuffer/Vehicle_{i}" for i in range(3)]
CORNERS = WHEELS

# generic ROS2 노드의 QoS 문자열 (latched publisher/subscriber와 맞춤)
LATCHED_QOS = '{"history":"keepLast","depth":10,"reliability":"reliable","durability":"transientLocal","deadline":0.0,"lifespan":0.0,"liveliness":"systemDefault","leaseDuration":0.0}'


def load_route_config():
    """cn7_common.cell.process 값을 그래프 ScriptNode에 그대로 주입한다."""
    from cn7_common.cell import process as cell_process
    from cn7_common.cell.physical_data import AMR_ACCELERATION, AMR_LIFT_SPEED, AMR_SPEED_X, AMR_SPEED_Y

    offset = -cell_process.AMR_LIFT_ENTRY       # URDF lift_joint = 행거 높이 - entry
    route = {
        "gate_x": cell_process.AMR_GATE_X,
        "bay_y": cell_process.AMR_BAY_Y,
        "slot_x": list(cell_process.BUFFER_SLOT_X),
        "stops": {"B": cell_process.CELL_DOCK_X},       # 레일 셀: B에 한 번 도킹
        "exit_x": cell_process.EXIT_X,
        "return_x": cell_process.RETURN_X,
        # 공정 끝 주차: 서쪽 통로(-bay_y)에 가장 가까운 충전 칸
        "charge": (cell_process.CHARGE_BAY_X,
                   min(cell_process.CHARGE_BAY_YS, key=lambda y: abs(y + cell_process.AMR_BAY_Y))),
        "lift": {"entry": 0., "carry": cell_process.AMR_LIFT_CARRY + offset,
                 "work": offset, "stand": cell_process.BUFFER_CAR_Z + offset},
        "yaw": {"in": -math.pi / 2, "out": math.pi / 2},
        # 직진 1.0·옆 0.56 m/s·리프트 50 mm/s는 KUKA KMP 1500 카탈로그 최대값. 제자리 회전은 카탈로그에 없다(추정):
        # Fabric 실행기는 0.5 rad/s(CN7_AMR_YAW, 메카넘 바퀴 속도 1 m/s ÷ 회전 팔 약 1.1 m ≈ 0.9 rad/s의 절반,
        # 적재 차 끝(2.35 m) 원심 0.59 m/s² ≪ 견인 0.4 g), USD 실행기는 예전 0.2 그대로
        # CN7_AMR_SPEED_X/Y·CN7_AMR_LIFT: 셀 밖 운동학 이동만 빨라진다(차는 보이기로 실림, B 도킹 뒤 물리 설비 교대라
        # 물리 결과는 그대로). Fabric 실행기는 실제 사양을 넘겨 빠르게(2026-11-30 요청), USD 실행기는 카탈로그 값
        "speed": {"x": float(os.environ.get("CN7_AMR_SPEED_X", AMR_SPEED_X)),
                  "y": float(os.environ.get("CN7_AMR_SPEED_Y", AMR_SPEED_Y)),
                  "yaw": float(os.environ.get("CN7_AMR_YAW", ".20")),
                  "lift": float(os.environ.get("CN7_AMR_LIFT", AMR_LIFT_SPEED)), "accel": AMR_ACCELERATION},
        "tol": {"pos": .005, "yaw": math.radians(.2)},
        "release_flags": ["work_complete", "robots_clear", "load_retained", "route_clear"],
        # 시험용 시작 위치: CN7_START=B(레일 셀)·A(고정 셀)이면 차를 실은 AMR이 그 정차점에서 시작한다
        "start_at": os.environ.get("CN7_START", "buffer").strip().upper() or None,
        # AMR 두 대(2026-11-30): 1번은 셀 입구(게이트)에서 1번 차를 싣고 시작, 2번은 입고 칸 2의 차를 실어 와 입구에서
        # 대기하다가 1번 차가 나가기 시작하면(언도크) B로 들어간다(2번 차 장착·체결 물리는 없음)
        "amr2": os.environ.get("CN7_TWO_AMR") == "1",
        "auto_release_s": AUTO_RELEASE_S,
    }
    route["start"] = (route["gate_x"], route["bay_y"], route["yaw"]["in"])
    if route["amr2"]:
        route["start_at"] = "GATE"                  # 1번 AMR은 셀 입구에서 차를 싣고 시작
    return route


ROUTE = load_route_config()
ROUTE_WHEELBASE = 2.72                          # fitment.WHEELBASE (캐리지 P± 이동량)


def node_script(role):
    """ScriptNode 본문(scripts/node.py)에 저장소 경로·VERSION·설정 경로·역할을 채운다."""
    with open(os.path.join(HERE, "scripts", "node.py"), encoding="utf-8") as handle:
        text = handle.read()
    for key, value in (("@OMNIGRAPH_DIR@", HERE), ("@VERSION@", VERSION),
                       ("@CONFIG@", os.path.join(SCENE_DIR, CONFIG)), ("@ROLE@", role)):
        text = text.replace(key, value)
    return text


def write_config(tx_nodes):
    config = {
        "version": VERSION,
        "route": ROUTE,
        "robots": {name: {"cmd_node": "Cmd_" + name, "state_node": "State_" + name,
                          "cmd_topic": cmd, "state_topic": state, "durations": FAKE_ROBOT_S,
                          "real": name in REAL_ROBOTS,
                          "fb_node": "Fb_" + name if FEEDBACK_HZ > 0 else None,
                          "joint_node": "JS_" + name if JOINT_HZ > 0 and name in ARM_SLOTS else None}
                   for name, (cmd, state) in ROBOTS.items()},
        "feedback": {"hz": FEEDBACK_HZ, "joint_hz": JOINT_HZ},
        "tx_nodes": list(tx_nodes),
        "plant": {"seed": PLANT_SEED, "buffer_car": CARS[0],
                  "out_dir": os.environ.get("CN7_OUT_DIR") or os.path.join(REPO, "omnigraph", "output"),
                  "rail": rail_config()}
        if REAL_ROBOTS else None,
    }
    path = os.path.join(SCENE_DIR, CONFIG)
    with open(path, "w", encoding="utf-8") as handle:
        json.dump(config, handle, ensure_ascii=False, indent=1)
    return path


def ensure_physics_scene(stage):
    """물리 스텝 틱은 PhysicsScene이 있어야 돈다. physics.Cell과 같은 경로·값으로 미리 만든다(하나만 있게)."""
    from pxr import PhysxSchema
    for prim in stage.Traverse():
        if prim.GetTypeName() == "PhysicsScene" and str(prim.GetPath()) != CELL_PHYSICS:
            raise RuntimeError("다른 PhysicsScene이 있음: %s" % prim.GetPath())
    scene = UsdPhysics.Scene.Define(stage, CELL_PHYSICS)
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr(9.81)
    options = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
    options.CreateEnableGPUDynamicsAttr(False)
    options.CreateBroadphaseTypeAttr("MBP")
    options.CreateTimeStepsPerSecondAttr(240)
    options.CreateEnableCCDAttr(True)
    return CELL_PHYSICS


def fresh_layer(path):
    layer = Sdf.Layer.FindOrOpen(path) if os.path.exists(path) else None
    if layer:
        layer.Clear()
        return layer
    return Sdf.Layer.CreateNew(path)


def make_layers():
    base = os.path.join(SCENE_DIR, BASE)
    if not os.path.exists(base):
        raise RuntimeError("main 장면이 없음: " + base)
    meta = Sdf.Layer.FindOrOpen(base)
    overlay, wrapper = (fresh_layer(os.path.join(SCENE_DIR, name)) for name in (OVERLAY, WRAPPER))
    if not os.path.exists(FASTEN_SCENE):
        raise RuntimeError("체결 장면이 없음: " + FASTEN_SCENE)
    fps = meta.timeCodesPerSecond or 24.
    wrapper.subLayerPaths = ["./" + OVERLAY, "./" + BASE]
    wrapper.defaultPrim = "World"
    # fastening.py는 최상위 레이어의 fastenNutAsset으로 재장전 너트를 고른다(소형 헤드는 CompactFastenNut)
    nut = Sdf.Layer.FindOrOpen(FASTEN_SCENE).customLayerData.get("fastenNutAsset")
    if nut:
        wrapper.customLayerData = dict(wrapper.customLayerData, fastenNutAsset=nut)
    wrapper.timeCodesPerSecond = wrapper.framesPerSecond = fps
    wrapper.startTimeCode, wrapper.endTimeCode = 0., END_TIME_S * fps
    root = wrapper.pseudoRoot
    root.SetInfo("upAxis", "Z")
    root.SetInfo("metersPerUnit", 1.)
    wrapper.Save()
    overlay.Save()
    return wrapper, overlay


def box(stage, path, center, size, color):
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    xform = UsdGeom.Xformable(cube)
    xform.AddTranslateOp().Set(Gf.Vec3d(*center))
    xform.AddScaleOp().Set(Gf.Vec3f(*size))
    cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])


def author(stage):
    """AMR·행거와 버퍼 칸 차의 Fitted 사본을 덧씌움 레이어에 만든다."""
    missing = [p for p in ("/World/Factory/LeftVehicleBuffer", *CARS) if not stage.GetPrimAtPath(p)]
    if missing:
        raise RuntimeError("장면에 없는 prim: " + ", ".join(missing))
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    bay_y = round(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(CARS[0])).ExtractTranslation()[1], 4)
    ROUTE["bay_y"] = bay_y
    ROUTE["start"] = (ROUTE["gate_x"], bay_y, ROUTE["yaw"]["in"])

    orders = stage.GetPrimAtPath("/World/Orders")
    if orders:
        UsdGeom.Imageable(orders).CreateVisibilityAttr().Set(UsdGeom.Tokens.invisible)

    author_amr(stage, AMR, ROUTE["start"])
    if ROUTE.get("amr2"):
        author_amr(stage, AMR2, ROUTE["start"])            # 두 번째 AMR(보이기용 운동학, 2026-11-30)

    author_fasten(stage)
    author_rail(stage)
    author_flat_belt(stage)
    author_lighting(stage)

    end = UsdGeom.XformCache(Usd.TimeCode(stage.GetEndTimeCode()))
    fitted = 0
    for index, path in enumerate(CARS, 1):
        car = stage.GetPrimAtPath(path)
        UsdGeom.Imageable(car).CreateVisibilityAttr().Set(UsdGeom.Tokens.inherited)
        ops = [op.GetOpName() for op in UsdGeom.Xformable(car).GetOrderedXformOps()]
        if ops != ["xformOp:translate", "xformOp:rotateZ"]:
            raise RuntimeError(f"{path} xformOp 순서가 다름: {ops}")
        vehicle = f"/World/Orders/CN7_{index:03}/Vehicle"
        if not stage.GetPrimAtPath(vehicle):
            continue
        base = end.GetLocalToWorldTransform(stage.GetPrimAtPath(vehicle)).GetInverse()
        UsdGeom.Xform.Define(stage, path + "/Fitted")
        for corner in CORNERS:
            sources = [(f"Wheel_{corner}", f"{vehicle}/Wheel_{corner}")]
            sources += [(f"Nut_{corner}_{k}", f"{vehicle}/{corner}/Nut_{k}") for k in range(5)]
            for name, source in sources:
                src = stage.GetPrimAtPath(source)
                if not src:
                    continue
                prim = stage.DefinePrim(f"{path}/Fitted/{name}", "Xform")
                prim.GetReferences().AddInternalReference(source)
                UsdGeom.Xformable(prim).MakeMatrixXform().Set(end.GetLocalToWorldTransform(src) * base)
                UsdGeom.Imageable(prim).CreateVisibilityAttr().Set(UsdGeom.Tokens.invisible)
                # 원본(Orders 휠·너트)이 인스턴스라 사본도 인스턴스였다. 처음에 숨긴 인스턴스를 실행 중에 보이게 하면
                # 렌더러가 그리지 않아, 언도크 뒤 USD로는 보임·제자리인데 화면에서 바퀴가 사라졌다(2026-11-30) → 일반 prim
                prim.SetInstanceable(False)
                fitted += 1
    return bay_y, fitted


def rail_config():
    """캐리지 위치는 P0 기준 x 이동량. P+ = 전륜 장착, P0 = 후륜 장착 ‖ 전륜 체결, P- = 후륜 체결."""
    return {"carriages": CARRIAGES, "p0_x": CARRIAGE_P0_X,
            "positions": {"P0": 0., "P+": ROUTE_WHEELBASE, "P-": -ROUTE_WHEELBASE},
            # 최고 속도(m/s). 2.72 m에 약 5 s(1.0) — 타이어를 든 이동도 최대 가속 약 0.6 m/s²
            "speed": float(os.environ.get("CN7_RAIL_SPEED", "1.0")), "accel_s": 1.0,
            # 타이어를 든 채 이동할 때 최고 속도(m/s). 두 집게만으로는 1.0에서 휠이 집게 안에서 2 mm 밀려 0.5였다.
            # 세 번째 손가락(아래 받침, 잠금)으로 무게를 받쳐 1.0으로 올린다(2026-11-30, at_hub transfer_slip_mm로 확인)
            "carry_speed": float(os.environ.get("CN7_RAIL_CARRY_SPEED", "1.0")),
            # 평벨트 정지점은 P+ 장착 로봇 앞(cell_layout.RAIL_PICK_X): 캐리지는 P+에서 시작해 두 타이어를 다 거기서 집는다
            "home": "P+", "pick": "P+",
            # 체결 캐리지: F = 전륜 체결(베이스 4.99, -x로 뻗음), R = 후륜 체결·재장전(베이스 2.27). 시작은 F
            "fasten_carriages": FASTEN_CARRIAGES, "fasten_p0_x": FASTEN_P0_X,
            "fasten_positions": {"F": ROUTE_WHEELBASE, "R": 0.}, "fasten_home": "F",
            "min_gap": 2.5}                       # 같은 레일의 두 베이스 사이 최소 간격(m), 장착이 항상 -x 쪽


def author_amr(stage, path, start):
    """보이는 AMR(운동학) 한 대: 몸체(주문 장면 AMR 참조)와 행거."""
    amr = UsdGeom.Xform.Define(stage, path)
    amr.AddTranslateOp().Set(Gf.Vec3d(*start[:2], 0.))
    amr.AddRotateZOp().Set(math.degrees(start[2]))
    body = UsdGeom.Xform.Define(stage, path + "/Body").GetPrim()
    if stage.GetPrimAtPath(AMR_SOURCE):
        body.GetReferences().AddInternalReference(AMR_SOURCE)
        body.SetInstanceable(True)
    else:
        box(stage, path + "/Body/Box", (0, 0, .18), (2.0, .8, .36), (.03, .43, .76))
    hanger = UsdGeom.Xform.Define(stage, path + "/Hanger")
    hanger.AddTranslateOp().Set(Gf.Vec3d(0., 0., -0.16))
    for side in (-1, 1):
        box(stage, path + f"/Hanger/SaddleRail_{side + 1}", (0, side * .29, .44),
            (3.60, .13, .14), (.6, .6, .62))
    for i, x in enumerate((-1.65, 1.65)):
        box(stage, path + f"/Hanger/Support_{i}", (x, 0, .51), (.25, .41, .62), (.6, .6, .62))
        box(stage, path + f"/Hanger/Crossmember_{i}", (x, 0, .83), (.31, .88, .072), (.85, .55, .1))


def author_lighting(stage):
    """공장 조명(보이기만, 2026-11-30): 해 같은 평행광을 끄고 천장 형광 스트립(5000 K)·채움광을 밝혀 그림자 없이 고르게.
    그림자를 모두 끄면 바퀴 아래 그림자가 없어지고 그림자 계산도 빠져 FPS가 내려가지 않는다."""
    from pxr import UsdLux
    sun = stage.GetPrimAtPath("/World/Ambient")
    if sun:
        sun.SetActive(False)                                   # 야외 느낌의 단단한 해 그림자
    fill = stage.GetPrimAtPath("/World/Fill")
    if fill:
        UsdLux.DomeLight(fill).GetIntensityAttr().Set(700.)
        UsdLux.ShadowAPI.Apply(fill).CreateShadowEnableAttr(False)
    lighting = stage.GetPrimAtPath("/World/Lighting")
    for prim in (lighting.GetChildren() if lighting else []):
        if not prim.GetName().startswith("Strip_"):
            continue
        light = UsdLux.RectLight(prim)
        light.GetIntensityAttr().Set(float(light.GetIntensityAttr().Get() or 500.) * 2.5)   # 더 밝게(2026-11-30)
        light.CreateEnableColorTemperatureAttr(True)
        light.CreateColorTemperatureAttr(5000.)
        UsdLux.ShadowAPI.Apply(prim).CreateShadowEnableAttr(False)


def author_flat_belt(stage):
    """레일 셀 공급 벨트: 롤러·V 정지판 대신 일체형 평벨트. 정지점은 P+ 장착 로봇 앞(cell_layout.RAIL_PICK_X).
    보이기와 형상만 덧씌움 레이어에 쓰고, 물리(키네마틱 몸체·표면 속도·끝 센서)는 런타임 cell_layout._EndStop이 붙인다.
    단독 장착 시험 장면(scene/wheel_cell.usda + overrides)은 그대로 V 정지판을 쓴다."""
    sys.path.insert(0, REPO)
    from cn7_common.cell import process as P
    from cn7_common.mount import cell_layout as L
    end_x = L.RAIL_PICK_X - L.TIRE_R - L.FLAT_END_GAP      # 벨트 끝(-x)
    x1 = L.FLAT_BELT_X1
    factory = stage.GetPrimAtPath("/World/Factory")
    for side, label in ((1, "Left"), (-1, "Right")):
        y0 = side * P.LINE_Y
        accum = stage.GetPrimAtPath(f"/World/Factory/{label}AccumEnd")
        if accum:
            accum.SetActive(False)                          # V 정지판 없음
        for prim in factory.GetChildren():
            n = prim.GetName()
            if not n.startswith(label + "Feed"):
                continue
            if "_roller" in n:
                prim.SetActive(False)                       # 롤러 대신 평벨트(롤러 축 구동도 만들지 않음)
            elif n.startswith(label + "Feed_rail"):
                _cut_box_x(prim, end_x)                     # 옆 레일을 벨트 끝까지만
        feed = stage.GetPrimAtPath(f"/World/Factory/{label}Feed")
        for part in feed.GetChildren():
            bb = UsdGeom.Imageable(part).ComputeWorldBound(Usd.TimeCode.Default(), "default").ComputeAlignedRange()
            if bb.GetMax()[0] < end_x:
                part.SetActive(False)                       # 벨트 끝 뒤의 다리·받침
            elif part.GetName() == "Bed":
                _cut_box_x(part, end_x)
        root = f"/World/Factory/{label}FlatBelt"
        belt = UsdGeom.Xform.Define(stage, root)
        for key, value in (("pickX", L.RAIL_PICK_X), ("endX", end_x), ("speed", L.FLAT_SPEED)):
            belt.GetPrim().CreateAttribute("cell:" + key, Sdf.ValueTypeNames.Double).Set(float(value))
        body = UsdGeom.Xform.Define(stage, root + "/Body")
        body.AddTranslateOp().Set(Gf.Vec3d((end_x + x1) / 2, y0, P.BELT_Z - .006))
        shape = UsdGeom.Cube.Define(stage, root + "/Body/Shape")       # 크기는 형상에만(몸체 프레임은 회전·축척 없음)
        shape.CreateSizeAttr(1.0)
        shape.AddScaleOp().Set(Gf.Vec3f(x1 - end_x, .62, .012))
        shape.CreateDisplayColorAttr([Gf.Vec3f(.06, .06, .07)])
        for k, x in enumerate((end_x, x1)):                 # 양 끝 드럼
            drum = UsdGeom.Cylinder.Define(stage, root + f"/Drum_{k}")
            drum.CreateAxisAttr("Y")
            drum.CreateRadiusAttr(.045)
            drum.CreateHeightAttr(.64)
            drum.AddTranslateOp().Set(Gf.Vec3d(x, y0, P.BELT_Z - .045))
            drum.CreateDisplayColorAttr([Gf.Vec3f(.06, .06, .07)])
        plate = UsdGeom.Cube.Define(stage, root + "/EndPlate")          # 정상 동작에서는 닿지 않는 끝 막이
        plate.CreateSizeAttr(1.0)
        plate.AddTranslateOp().Set(Gf.Vec3d(end_x - .02, y0, P.BELT_Z + .05))
        plate.AddScaleOp().Set(Gf.Vec3f(.02, .66, .10))
        plate.CreateDisplayColorAttr([Gf.Vec3f(.85, .75, .1)])


def _cut_box_x(prim, x0):
    """x 방향 상자(translate·scale)를 -x 끝이 x0이 되게 줄인다(+x 끝은 그대로)."""
    t = prim.GetAttribute("xformOp:translate").Get()
    sc = prim.GetAttribute("xformOp:scale").Get()
    if t is None or sc is None:
        return
    x1 = t[0] + sc[0] / 2
    if x1 <= x0:
        prim.SetActive(False)
        return
    prim.GetAttribute("xformOp:translate").Set(Gf.Vec3d((x0 + x1) / 2, t[1], t[2]))
    prim.GetAttribute("xformOp:scale").Set(type(sc)(x1 - x0, sc[1], sc[2]))


def author_rail(stage):
    """좌우 레일(보이기)과 캐리지(키네마틱 강체). 체결 로봇의 root_joint를 캐리지에 붙이고 매거진도 캐리지와 함께 움직인다.
    장착 로봇은 런타임에 physics.Cell이 만들므로 그때 붙인다(cell_runtime/plant.py).
    A~C 세 정차점용 도크 바닥판은 B 한 대 분량으로 줄인다(A·C 바닥 클램프는 런타임에 끈다)."""
    from pxr import PhysxSchema
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    plate = stage.GetPrimAtPath("/World/Factory/DockPlate")
    if plate:
        ops = {op.GetOpName(): op for op in UsdGeom.Xformable(plate).GetOrderedXformOps()}
        if "xformOp:scale" in ops:
            sx, sy, sz = ops["xformOp:scale"].Get()
            ops["xformOp:scale"].Set(Gf.Vec3f(DOCK_PLATE_LEN, sy, sz))
        if "xformOp:translate" in ops:
            tx, ty, tz = ops["xformOp:translate"].Get()
            ops["xformOp:translate"].Set(Gf.Vec3d(ROUTE["stops"]["B"], ty, tz))
    for side, label in ((1, "Left"), (-1, "Right")):
        y = side * RAIL_Y
        root = f"/World/Rail{label}"
        UsdGeom.Xform.Define(stage, root)
        for k, dy in enumerate((-.32, .32)):
            box(stage, f"{root}/Beam_{k}", ((RAIL_X[0] + RAIL_X[1]) / 2, y + dy, .03),
                (RAIL_X[1] - RAIL_X[0], .12, .06), (.35, .36, .38))
        car = CARRIAGES["L" if side > 0 else "R"]
        xf = UsdGeom.Xform.Define(stage, car)
        # 캐리지·체결 로봇은 시작 위치(rail.home, P+)에 둔다: 시뮬레이션을 켤 때부터 바퀴 다는 자리에 있다
        home_dx = rail_config()["positions"][rail_config()["home"]]
        xf.AddTranslateOp().Set(Gf.Vec3d(CARRIAGE_P0_X + home_dx, y, 0.))
        rigid = UsdPhysics.RigidBodyAPI.Apply(xf.GetPrim())
        rigid.CreateKinematicEnabledAttr(True)
        # 캐리지는 보이지 않는 키네마틱 몸체만 둔다(보이기용 판은 뺐다, 2026-11-29). 로봇 베이스가 레일 위를 움직인다.
        robot = f"/World/{label}FastenRobot"
        fcar = FASTEN_CARRIAGES["L" if side > 0 else "R"]
        fxf = UsdGeom.Xform.Define(stage, fcar)
        f_home = rail_config()["fasten_positions"][rail_config()["fasten_home"]]
        fxf.AddTranslateOp().Set(Gf.Vec3d(FASTEN_P0_X + f_home, y, 0.))
        UsdPhysics.RigidBodyAPI.Apply(fxf.GetPrim()).CreateKinematicEnabledAttr(True)
        joint = UsdPhysics.FixedJoint.Get(stage, robot + "/Joints/root_joint")
        pos0 = joint.GetLocalPos0Attr().Get()
        joint.CreateBody0Rel().SetTargets([fcar])
        joint.CreateExcludeFromArticulationAttr(True)       # 키네마틱 캐리지 → 관절 묶음 밖 고정 관절(PhysX 제약)
        joint.GetLocalPos0Attr().Set(Gf.Vec3f(pos0[0] - FASTEN_P0_X, pos0[1] - y, pos0[2]))
        top = stage.GetPrimAtPath(robot)                    # 체결 로봇 전체를 캐리지와 같이 시작 위치로
        t = top.GetAttribute("xformOp:translate").Get()
        top.GetAttribute("xformOp:translate").Set(Gf.Vec3d(t[0] + f_home, t[1], t[2]))
        # 너트 매거진: 레일 위(체결 로봇 앞 x+0.9)에 있으면 캐리지가 지나갈 수 없다 → 레일 바깥쪽에 고정한다.
        # P0의 체결 로봇 기준 앞 0.9 m·바깥 0.75 m(검증된 거리 0.9 m와 비슷). 재장전은 P0에서 한다.
        mag = stage.GetPrimAtPath(f"/World/{label}NutMagazine")
        stage.OverridePrim(mag.GetPath()).SetTypeName("Xform")
        mx = UsdGeom.Xformable(mag)
        if not mx.GetOrderedXformOps():
            mx.AddTranslateOp()
        mx.GetOrderedXformOps()[0].Set(Gf.Vec3d(0., side * MAGAZINE_OUT_Y, 0.))
    return list(CARRIAGES.values())


def author_fasten(stage):
    """체결 로봇 2대·너트 매거진을 체결 장면(B 정차 배치)에서 같은 /World 경로로 참조한다(FastenTask가 찾는 경로).
    공장 장면의 보이기용 사본은 숨긴다. 차·허브·휠은 런타임의 physics.Cell이 만든다."""
    rel = os.path.relpath(FASTEN_SCENE, SCENE_DIR)
    for path in FASTEN_PARTS:
        stage.DefinePrim(path).GetReferences().AddReference(rel, path)
        if not stage.GetPrimAtPath(path + ("/link_6" if "Robot" in path else "")):
            raise RuntimeError("체결 장면 참조 실패: " + path)
    for path in FACTORY_FASTEN:
        prim = stage.GetPrimAtPath(path)
        if prim:
            # 공장 쪽은 보이기용 사본이다. 매거진은 타입 없는 prim이라 visibility가 듣지 않아 레일 위에 그대로
            # 보였다(2026-11-29) → 비활성화한다.
            prim.SetActive(False)


def tick_ports(physics):
    """틱 노드의 exec 출력·dt 출력 이름과 시간 출력 경로를 실제 노드에서 읽는다."""
    node = og.get_node_by_path(GRAPH + "/Tick")
    outputs = [a for a in node.get_attributes() if a.get_name().startswith("outputs:")]
    exec_out = next(a.get_name() for a in outputs
                    if a.get_resolved_type().role == og.AttributeRole.EXECUTION)
    names = [a.get_name() for a in outputs]
    delta = next(n for n in names if n in ("outputs:deltaSimulationTime", "outputs:deltaSeconds"))
    # 앞 단계 edit에서 만든 노드라 다음 edit에서는 전체 경로로 연결해야 한다
    time_out = GRAPH + ("/SimTime.outputs:simulationTime" if physics else "/Tick.outputs:time")
    return GRAPH + "/Tick." + exec_out, GRAPH + "/Tick." + delta, time_out


def graph():
    keys = og.Controller.Keys
    node_type = og.get_node_type(PHYSICS_TICK)
    physics = bool(node_type) and node_type.is_valid()
    if not physics:
        carb.log_warn("[CellGraph] %s 없음 → %s로 대체(렌더 프레임 틱)" % (PHYSICS_TICK, PLAYBACK_TICK))
    spec = {"graph_path": GRAPH, "evaluator_name": "execution"}
    if physics:                                  # OnPhysicsStep은 물리 스텝이 그래프를 직접 평가해야 돈다
        spec["pipeline_stage"] = og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_ONDEMAND
    og.Controller.edit(
        spec,
        {keys.CREATE_NODES: [("Tick", PHYSICS_TICK if physics else PLAYBACK_TICK),
                             *([("SimTime", SIM_TIME)] if physics else [])]},
    )
    tick, delta, time_out = tick_ports(physics)

    # 구독: (노드, 토픽, 메시지). CmdVel은 Twist 전용 노드.
    string_subs = [("LiftCmd", "amr/lift_cmd", "Float64"),
                   ("WorkStation", "amr/work_station", "String"),
                   ("CellEvents", "wheel_cell/events", "String"),
                   ("Release", "wheel_cell/amr_release", "String"),
                   *[("Cmd_" + name, cmd, "String") for name, (cmd, _) in ROBOTS.items()]]
    subscribers = ["CmdVel", *[name for name, _, _ in string_subs]]
    # 바뀔 때만 발행하는 String 노드
    string_pubs = [("StationPub", "amr/work_station"), ("StatePub", "amr/state"),
                   *[("State_" + name, state) for name, (_, state) in ROBOTS.items()],
                   *[("Fb_" + name, feedback_topic(state)) for name, (_, state) in ROBOTS.items()
                     if FEEDBACK_HZ > 0]]
    tx_nodes = [*[name for name, _ in string_pubs], "DockPosePub"]
    pose_pubs = ("Truth", "Odom", "Tf")
    ros_nodes = ("Clock", *subscribers, *pose_pubs, *tx_nodes)
    latched = {"Release", "StationPub", "StatePub", "DockPosePub"}

    def message(name, package, folder, msg, topic):
        return [(f"{name}.inputs:messagePackage", package), (f"{name}.inputs:messageSubfolder", folder),
                (f"{name}.inputs:messageName", msg), (f"{name}.inputs:topicName", topic)]

    values = [
        ("Runtime.inputs:script", node_script("tick")),
        *[(f"Rx_{name}.inputs:script", node_script(name)) for name in subscribers],
        ("Context.inputs:useDomainIDEnvVar", False),
        ("Context.inputs:domain_id", DOMAIN_ID),
        ("Clock.inputs:topicName", "clock"),
        ("CmdVel.inputs:topicName", "cmd_vel"),
        *[v for name, topic, msg in string_subs for v in message(name, "std_msgs", "msg", msg, topic)],
        *[v for name, topic in string_pubs for v in message(name, "std_msgs", "msg", "String", topic)],
        *message("DockPosePub", "geometry_msgs", "msg", "PoseStamped", "amr/dock_pose"),
        *[(f"{name}.inputs:qosProfile", LATCHED_QOS) for name in sorted(latched)],
        ("Truth.inputs:topicName", "ground_truth"),
        ("Truth.inputs:odomFrameId", "map"),
        ("Truth.inputs:chassisFrameId", "base_link"),
        ("Truth.inputs:publishRawVelocities", True),
        ("Odom.inputs:topicName", "odom"),
        ("Odom.inputs:odomFrameId", "odom"),
        ("Odom.inputs:chassisFrameId", "base_link"),
        ("Odom.inputs:publishRawVelocities", True),
        ("Tf.inputs:topicName", "tf"),
        ("Tf.inputs:parentFrameId", "odom"),
        ("Tf.inputs:childFrameId", "base_link"),
    ]
    og.Controller.edit(
        GRAPH,
        {
            keys.CREATE_NODES: [
                ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                ("Clock", "isaacsim.ros2.bridge.ROS2PublishClock"),
                ("CmdVel", "isaacsim.ros2.bridge.ROS2SubscribeTwist"),
                *[(name, "isaacsim.ros2.bridge.ROS2Subscriber") for name, _, _ in string_subs],
                *[("Rx_" + name, "omni.graph.scriptnode.ScriptNode") for name in subscribers],
                ("Runtime", "omni.graph.scriptnode.ScriptNode"),
                ("Truth", "isaacsim.ros2.bridge.ROS2PublishOdometry"),
                ("Odom", "isaacsim.ros2.bridge.ROS2PublishOdometry"),
                ("Tf", "isaacsim.ros2.bridge.ROS2PublishRawTransformTree"),
                *[(name, "isaacsim.ros2.bridge.ROS2Publisher") for name in tx_nodes],
                *[("Gate_" + name, "omni.graph.action.Branch") for name in tx_nodes],
            ],
            keys.CREATE_ATTRIBUTES: [
                ("Runtime.inputs:deltaSeconds", "double"),
                *[(f"Runtime.outputs:tx_{name}", "bool") for name in tx_nodes],
            ],
            keys.SET_VALUES: values,
            keys.CONNECT: [
                *[(tick, n + ".inputs:execIn") for n in ("Clock", *subscribers, "Runtime")],
                *[(n + ".outputs:execOut", f"Rx_{n}.inputs:execIn") for n in subscribers],
                (delta, "Runtime.inputs:deltaSeconds"),
                *[("Runtime.outputs:execOut", n + ".inputs:execIn") for n in pose_pubs],
                # ScriptNode는 한 번에 실행 출력 1개만 켤 수 있다 → bool 출력 + Branch로 발행 여부 결정
                *[("Runtime.outputs:execOut", f"Gate_{n}.inputs:execIn") for n in tx_nodes],
                *[(f"Runtime.outputs:tx_{n}", f"Gate_{n}.inputs:condition") for n in tx_nodes],
                *[(f"Gate_{n}.outputs:execTrue", n + ".inputs:execIn") for n in tx_nodes],
                *[("Context.outputs:context", n + ".inputs:context") for n in ros_nodes],
                *[(time_out, n + ".inputs:timeStamp") for n in ("Clock", "Truth", "Odom", "Tf")],
            ],
        },
    )
    return physics, tx_nodes + joint_graph(time_out)


def joint_graph(time_out):
    """장착·체결 팔 4대의 관절 상태를 <kind>_robot/<side>/joint_states(sensor_msgs/JointState)로 발행한다.
    대상 로봇(targetPrim)은 설비가 만들어진 뒤 런타임이 건다(cell_runtime/feedback.py). 주기는 Runtime이 정한다.
    실패하면 발행만 빼고 경고한다(공정은 그대로)."""
    if JOINT_HZ <= 0:
        return []
    keys = og.Controller.Keys
    nodes = ["JS_" + name for name in ARM_SLOTS]
    try:
        og.Controller.edit(GRAPH, {
            keys.CREATE_NODES: [*[(n, "isaacsim.ros2.bridge.ROS2PublishJointState") for n in nodes],
                                *[("Gate_" + n, "omni.graph.action.Branch") for n in nodes]],
            keys.CREATE_ATTRIBUTES: [(f"{GRAPH}/Runtime.outputs:tx_{n}", "bool") for n in nodes],   # 앞 edit의 노드는 전체 경로
        })
        connect, values = [], []
        for name, n in zip(ARM_SLOTS, nodes):
            topic = ROBOTS[name][1].rsplit("/", 1)[0] + "/joint_states"
            values.append((f"{GRAPH}/{n}.inputs:topicName", topic))
            connect += [(f"{GRAPH}/Runtime.outputs:execOut", f"{GRAPH}/Gate_{n}.inputs:execIn"),
                        (f"{GRAPH}/Runtime.outputs:tx_{n}", f"{GRAPH}/Gate_{n}.inputs:condition"),
                        (f"{GRAPH}/Gate_{n}.outputs:execTrue", f"{GRAPH}/{n}.inputs:execIn"),
                        (f"{GRAPH}/Context.outputs:context", f"{GRAPH}/{n}.inputs:context"),
                        (time_out, f"{GRAPH}/{n}.inputs:timeStamp")]
        og.Controller.edit(GRAPH, {keys.CONNECT: connect, keys.SET_VALUES: values})
        print("joint states", ", ".join(ROBOTS[name][1].rsplit("/", 1)[0] + "/joint_states" for name in ARM_SLOTS),
              "%.0f Hz" % JOINT_HZ)
        return nodes
    except Exception as error:
        carb.log_warn("[CellGraph] JointState 발행 노드 실패(공정은 그대로): %s" % error)
        return []


def main():
    # Isaac을 ROS 환경 없이 띄웠어도 브리지 내장 라이브러리를 올려 켠다 (ros_env.py)
    sys.path.insert(0, HERE)
    sys.modules.pop("ros_env", None)
    sys.dont_write_bytecode = True               # Isaac 파이썬이 예전 pyc를 그대로 읽는 문제 방지
    import ros_env
    print("ros2 bridge", ros_env.ensure_bridge())
    ext = omni.kit.app.get_app().get_extension_manager()
    for name in EXTENSIONS:
        ext.set_extension_enabled_immediate(name, True)
    carb.settings.get_settings().set("/app/omni.graph.scriptnode/opt_in", True)

    ctx = omni.usd.get_context()
    opened = ctx.get_stage()
    if opened and opened.GetRootLayer().identifier.endswith(WRAPPER):
        ctx.new_stage()                          # 열린 채로 레이어를 다시 만들지 않게
    wrapper, overlay = make_layers()
    ctx.open_stage(wrapper.identifier)
    stage = ctx.get_stage()
    with Usd.EditContext(stage, overlay):
        bay_y, fitted = author(stage)
        scene = ensure_physics_scene(stage)
        physics, tx_nodes = graph()
    config = write_config(tx_nodes)              # author()가 ROUTE의 bay_y·start를 채운 뒤
    overlay.Save()
    # 열린 장면에서 조명 묶음 타입(Scope)을 바꾸면 RTX가 다음 프레임에 죽을 수 있다 → 저장한 장면을 다시 연다
    ctx.new_stage()
    ctx.open_stage(wrapper.identifier)
    print("saved", wrapper.identifier, overlay.identifier, config)
    print("graph", GRAPH, "domain", DOMAIN_ID, "bay_y", bay_y, "fitted parts", fitted)
    if "CN7_ROS_DOMAIN" not in os.environ:
        # 2026-11-29: 같은 LAN의 다른 셀(102)·비전 시험(101)과 /clock·로봇 명령이 섞여 시퀀서가 멈추고 설비가 오류로 섰다
        carb.log_warn("[CellGraph] ROS domain %d(기본값): 같은 LAN(10.10.0.x)에 다른 셀이 같은 domain으로 떠 있으면 "
                      "/clock·로봇 명령이 섞인다. 혼자 시험하면 CN7_ROS_DOMAIN으로 빈 domain을 쓴다(시퀀서도 같은 값)" % DOMAIN_ID)
    print("tick", PHYSICS_TICK if physics else PLAYBACK_TICK, "physics scene", scene)
    print("robots", ", ".join(ROBOTS), "version", VERSION, "auto release", AUTO_RELEASE_S)


main()

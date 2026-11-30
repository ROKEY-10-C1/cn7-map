"""OmniGraph 셀을 standalone으로 띄운다 — 같은 cell_scene.usda·같은 그래프·같은 ROS2 토픽.

GUI에서 Play하는 것과 그래프·런타임 코드가 같다. 차이는 시계를 이 스크립트 루프가 돌린다는 것뿐이다
(헤드리스 반복 시험, 자동 종료, 결과 출력). ROS2 송수신은 그래프의 C++ 노드가 맡는다(rclpy 없음).

실행은 launcher로 한다 (ROS2 브리지 라이브러리 경로를 프로세스 시작 전에 맞춤):
    ./omnigraph/run.sh                     # 헤드리스, 필요하면 장면 빌드, 바로 Play
    ./omnigraph/run.sh --build             # 장면·그래프 다시 빌드
    ./omnigraph/run.sh --gui               # 창 띄우고 Play 버튼은 사람이 누름 (--play면 바로 시작)
    CN7_AUTO_RELEASE=none ./omnigraph/run.sh --build   # 외부 허가(/wheel_cell/amr_release)만 기다림
다른 터미널에서 시퀀서:  ./omnigraph/tools/cell_sequencer.sh

끝나는 조건(헤드리스): AMR 경로 끝, 설비 오류, --t-max(물리 시간) 초과. 결과는 RESULT 줄(JSON).
"""
import argparse
import builtins
import json
import os
import runpy
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
SCENE = os.path.join(os.environ.get("CN7_SCENE_DIR") or os.path.join(REPO, "scene"), "cell_scene.usda")

ap = argparse.ArgumentParser(description="OmniGraph 셀 standalone 실행")
ap.add_argument("--gui", action="store_true", help="창을 띄운다 (Play는 직접, --play면 바로)")
ap.add_argument("--play", action="store_true", help="--gui에서도 바로 Play")
ap.add_argument("--build", action="store_true", help="장면·그래프를 다시 빌드한다")
ap.add_argument("--t-max", type=float, default=400., help="물리 시간 상한(s), 헤드리스")
ap.add_argument("--replay-file", help="docs/replay/*.npz 기록을 실제 시간으로 재생(장면을 열고 설비가 생기면 물리를 멈춤)")
ap.add_argument("--until-placed", action="store_true", help="출고 칸에 차를 내려놓으면 끝(빈 AMR 복귀 생략)")
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402

_extra = []
if os.environ.get("CN7_KIT_PROFILE"):
    # Kit CPU 프로파일러(측정만): 끝날 때 Chrome trace JSON을 CN7_KIT_PROFILE 경로에 쓴다. CN7_PROFILE_STOP_S(시뮬 s)에서 끝냄
    _extra = ["--/app/profilerBackend=cpu", "--/app/profileFromStart=true", "--/profiler/enabled=true",
              "--/app/profilerMask=1", "--/plugins/carb.profiler-cpu.plugin/saveProfile=true",
              "--/plugins/carb.profiler-cpu.plugin/compressProfile=false",
              "--/plugins/carb.profiler-cpu.plugin/filePath=" + os.environ["CN7_KIT_PROFILE"]]
app = SimulationApp({"headless": not args.gui, "multi_gpu": False,
                     "width": 1600, "height": 900, "extra_args": _extra})

import carb  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402

lib = os.path.join("isaacsim.ros2.bridge", "jazzy", "lib")
if lib not in os.environ.get("LD_LIBRARY_PATH", ""):
    carb.log_warn("LD_LIBRARY_PATH에 ROS2 브리지 lib가 없음 → omnigraph/run.sh로 실행하세요")
for name in ("isaacsim.ros2.bridge", "omni.graph.scriptnode"):
    enable_extension(name)
carb.settings.get_settings().set("/app/omni.graph.scriptnode/opt_in", True)
app.update()

_threads = carb.settings.get_settings().get("/persistent/physics/numThreads")
if os.environ.get("CN7_FABRIC") == "1" and os.environ.get("CN7_PHYSX_THREADS"):
    # Fabric 실행기(run_fabric.sh)만: PhysX CPU 작업 스레드 수(계산 방식은 같고 나눠 돌리기만 함).
    # 물리 장면이 만들어지기 전에 정한다. USD 실행기(run.sh)는 Isaac 기본값 그대로.
    carb.settings.get_settings().set_int("/persistent/physics/numThreads", int(os.environ["CN7_PHYSX_THREADS"]))
print("PHYSX threads %s -> %s" % (_threads, carb.settings.get_settings().get("/persistent/physics/numThreads")),
      flush=True)

ctx = omni.usd.get_context()
if args.build or not os.path.exists(SCENE):
    runpy.run_path(os.path.join(HERE, "build_cell_graph.py"), run_name="builder")   # 끝나면 장면을 연다
else:
    ctx.open_stage(SCENE)
for _ in range(10):
    app.update()
while ctx.get_stage_loading_status()[2]:
    app.update()
print("SCENE", ctx.get_stage().GetRootLayer().identifier, flush=True)

if os.environ.get("CN7_FABRIC") == "1":
    # PhysX → Fabric(omni.physx.fabric): 몸체 자세를 USD에 쓰지 않고 Fabric에만 쓴다. 화면은 Fabric을 그린다.
    # 제어 코드는 자세를 PhysX에서 직접 읽는다(USD 자세를 읽는 곳은 진단 로그뿐). omnigraph/run_fabric.sh
    enable_extension("omni.physx.fabric")
    s = carb.settings.get_settings()
    for key in ("/physics/updateToUsd", "/physics/updateVelocitiesToUsd", "/physics/updateParticlesToUsd",
                "/physics/updateResidualsToUsd"):
        s.set_bool(key, False)
    app.update()
    print("FABRIC on: PhysX → Fabric, USD writeback off", flush=True)

timeline = omni.timeline.get_timeline_interface()
FAST_VIEW = os.environ.get("CN7_FABRIC") == "1" and args.gui
if FAST_VIEW:
    # Fabric 실행기 GUI만: 물리(240 Hz)는 그대로 두고 화면 비용만 줄인다.
    # 1) 한 프레임에 물리 몇 스텝을 할지(타임라인 프레임 = 물리 스텝 × N). 1이면 매 스텝 그림(부드러움),
    #    크면 시뮬은 빨라지고 FPS는 낮아진다. 기본 앱은 1/60 s(=4스텝)마다 그려 10 FPS였다.
    _hz = 240.
    _n = max(1, int(os.environ.get("CN7_STEPS_PER_FRAME", "1")))
    print("TIMELINE before: fps %s, every frame %s" % (timeline.get_target_framerate(), timeline.get_play_every_frame()),
          flush=True)
    # 한 번의 app.update()가 진행하는 시뮬 시간은 Isaac 루프 러너의 고정 스텝(기본 1/60 s = 물리 4스텝)이 정한다
    # (isaacsim.core SimulationContext.set_simulation_dt와 같은 방법). 타임라인 프레임률만 바꿔서는 안 바뀌었다.
    import omni.kit.loop._loop as omni_loop
    _loop = omni_loop.acquire_loop_interface()
    _loop.set_manual_step_size(_n / _hz)
    _loop.set_manual_mode(True)
    carb.settings.get_settings().set_int("/persistent/simulation/minFrameRate", int(_hz / _n))
    timeline.set_target_framerate(_hz / _n)
    # 2) 렌더 설정 낮추기(보기만 바뀜): 기본은 끔. 도킹 뒤 FPS가 960x540·640x360 모두 42로 같아 렌더가 병목이
    #    아니었고(2026-11-30) 화질만 나빠져 되돌렸다. CN7_RENDER_LOW=1이면 켠다.
    if os.environ.get("CN7_RENDER_LOW") == "1":
        s = carb.settings.get_settings()
        for key, value in (("/rtx/shadows/enabled", False), ("/rtx/reflections/enabled", False),
                           ("/rtx/indirectDiffuse/enabled", False), ("/rtx/ambientOcclusion/enabled", False),
                           ("/rtx/translucency/enabled", False), ("/rtx/raytracing/subsurface/enabled", False),
                           ("/rtx/post/dlss/execMode", 0), ("/app/viewport/grid/enabled", False),
                           ("/persistent/omnihydra/useSceneGraphInstancing", True)):
            s.set(key, value)
        try:
            from omni.kit.viewport.utility import get_active_viewport
            _res = [int(v) for v in os.environ.get("CN7_RENDER_RES", "960x540").split("x")]
            get_active_viewport().set_texture_resolution(tuple(_res))
        except Exception as error:
            print("viewport resolution:", error, flush=True)
    app.update()
    print("TIMELINE after: fps %s (물리 %d스텝/프레임), 렌더 낮춤 %s" % (timeline.get_target_framerate(), _n,
          os.environ.get("CN7_RENDER_LOW") == "1"), flush=True)
if not args.gui or args.play:
    timeline.play()


def runtime():
    entry = builtins.__dict__.get("_cn7_runtime", {}).get("/World/CellGraph")
    return entry[1] if entry else None


def result(rt, reason):
    out = {"end": reason, "sim_s": round(timeline.get_current_time(), 2)}
    if rt is not None:
        amr = rt.amr
        out["amr_step"] = amr.plan[min(amr.index, len(amr.plan) - 1)]["name"]
        out["amr_done"] = amr.index >= len(amr.plan)
        plant = rt.plant
        if plant is not None:
            out["plant_state"] = plant.state
            out["phase"] = plant.phase
            out["fault"] = plant.fault
            if plant.state == "bound":
                out["wheels"] = {w: plant.result(w) for w in ("FL", "FR", "RL", "RR")}
                out["fasten"] = {f.task.corner: {k: v for k, v in f.result().items()
                                                 if k in ("state", "operation", "message", "seat_error_mm",
                                                          "attached_nuts", "loaded_nuts")}
                                 for f in plant.fasten.values()}
    return out


class PhysxProfile:
    """물리 프로파일링(CN7_PHYSX_PROFILE=1, 측정만): PhysX 장면 통계(형상 수·접촉 쌍·활성 몸체·구속)와 PhysX 내부
    구간별 ms, 처음 한 번 충돌체가 어디에 몰려 있는지(경로별 개수)."""

    def __init__(self):
        from omni.physx import get_physx_benchmarks_interface, get_physx_statistics_interface
        from omni.physx.bindings._physx import PhysicsSceneStats
        self.bench = get_physx_benchmarks_interface()
        self.bench.enable_profile(True)
        self.stats_if = get_physx_statistics_interface()
        self.stats_if.enable_carb_stats_upload(True)
        self.Stats = PhysicsSceneStats
        self.counted = False

    def _count_colliders(self, stage):
        from collections import Counter
        from pxr import Usd, UsdGeom, UsdPhysics
        kinds = Counter()
        where = Counter()
        for prim in Usd.PrimRange(stage.GetPseudoRoot()):
            if not prim.HasAPI(UsdPhysics.CollisionAPI):
                continue
            enabled = UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get()
            if enabled is False:
                continue
            kind = prim.GetTypeName()
            if prim.HasAPI(UsdPhysics.MeshCollisionAPI):
                kind += ":" + str(UsdPhysics.MeshCollisionAPI(prim).GetApproximationAttr().Get())
            kinds[kind] += 1
            parts = str(prim.GetPath()).split("/")
            key = "/".join(parts[:4]) if parts[2] in ("Live", "Factory") else "/".join(parts[:3])
            if "/MountSim/" in str(prim.GetPath()):
                key = "/".join(parts[:5])
            where[key] += 1
        print("PROFILE 충돌체 종류:", dict(kinds.most_common()), flush=True)
        print("PROFILE 충돌체 위치(상위 25):", where.most_common(25), flush=True)

    def report(self, sim, frames):
        import omni.usd
        from pxr import PhysicsSchemaTools
        ctx = omni.usd.get_context()
        stage = ctx.get_stage()
        if not self.counted and sim > 5.:
            self._count_colliders(stage)
            self.counted = True
        st = self.Stats()
        try:
            ok = self.stats_if.get_physx_scene_statistics(ctx.get_stage_id(), PhysicsSchemaTools.sdfPathToInt(
                "/World/Live/Physics"), st)
        except Exception:
            ok = None
        if ok:
            keys = ("nb_dynamic_rigids", "nb_active_dynamic_rigids", "nb_kinematic_rigids", "nb_articulations",
                    "nb_convex_shapes", "nb_trimesh_shapes", "nb_box_shapes", "nb_cylinder_shapes", "nb_capsule_shapes",
                    "nb_discrete_contact_pairs_total", "nb_discrete_contact_pairs_with_contacts",
                    "nb_discrete_contact_pairs_with_cache_hits", "nb_active_constraints", "nb_axis_solver_constaints",
                    "nb_partitions", "nb_new_pairs", "nb_lost_pairs")
            print("PROFILE 장면 sim %.0f:" % sim, {k.replace("nb_", ""): getattr(st, k) for k in keys}, flush=True)
        else:
            print("PROFILE 장면 통계 실패", flush=True)
        stats = self.bench.get_profile_stats()
        if stats:
            items = sorted(stats.items(), key=lambda kv: -float(kv[1]) if isinstance(kv[1], (int, float)) else 0)[:15]
            print("PROFILE 구간(ms 합, 10 s, 프레임 %d):" % frames,
                  [(k, round(float(v), 1)) for k, v in items if isinstance(v, (int, float))], flush=True)


wall0, last = time.perf_counter(), 0.
reason = "closed"
try:
    frames, f_wall, f_sim = 0, time.perf_counter(), 0.
    prof = PhysxProfile() if os.environ.get("CN7_PHYSX_PROFILE") == "1" else None
    rec = player = None
    replay_frames = None
    if args.gui and (os.environ.get("CN7_RECORD") == "1" or args.replay_file):
        sys.path.insert(0, HERE)
        from replay import Player, Recorder, load as load_replay, save as save_replay
        if args.replay_file:
            replay_frames, replay_meta = load_replay(args.replay_file)
            print("REPLAY file %s: %d frames, meta %s" % (args.replay_file, len(replay_frames), replay_meta), flush=True)
            if not timeline.is_playing():
                timeline.play()
        else:
            rec = Recorder(omni.usd.get_context().get_stage())
    while app.is_running():
        app.update()
        if replay_frames is not None and player is None:
            rt_ = runtime()
            if rt_ is not None and rt_.plant is not None and rt_.plant.state == "bound":
                timeline.pause()                       # 설비(물리 차·로봇)가 생겼으니 물리를 멈추고 파일을 재생
                player = Player(omni.usd.get_context().get_stage(), replay_frames,
                                float(os.environ.get("CN7_REPLAY_SPEED", "1.0")))
                replay_frames = None
            continue
        if player is not None:                         # 재생 중: 물리는 멈춤, 기록을 실제 시간으로
            if timeline.is_playing() or timeline.is_stopped():
                player.clear()                         # Play/Stop을 누르면 재생을 끝내고 장면을 되돌림
                player = None
                rec = Recorder(omni.usd.get_context().get_stage())
                continue
            player.update()
            continue
        if rec is not None and timeline.is_playing():
            rec.step(timeline.get_current_time())
            rt_ = runtime()
            if rt_ is not None and ("charging" in getattr(rt_.amr, "reported", ()) or
                                    timeline.get_current_time() >= float(os.environ.get("CN7_RECORD_MAX_S", "400"))):
                timeline.pause()                       # 공정 끝(충전 칸 주차): 물리 멈추고 재생
                print("RECORD done: %d frames, sim %.1f s" % (len(rec.frames), timeline.get_current_time()), flush=True)
                out_dir = os.environ.get("CN7_REPLAY_DIR") or os.path.join(REPO, "docs", "replay")
                os.makedirs(out_dir, exist_ok=True)
                out = os.path.join(out_dir, time.strftime("%Y%m%d-%H%M%S") + ".npz")
                meta = {k: v for k, v in os.environ.items() if k.startswith(("CN7_", "MOUNT_"))}
                meta["sim_s"] = round(timeline.get_current_time(), 2)
                save_replay(rec.frames, out, meta)
                print("RECORD saved: %s (%.1f MB)" % (out, os.path.getsize(out) / 1e6), flush=True)
                player = Player(omni.usd.get_context().get_stage(), rec.frames,
                                float(os.environ.get("CN7_REPLAY_SPEED", "1.0")))
                continue
        if os.environ.get("CN7_PROFILE_STOP_S") and timeline.get_current_time() >= float(os.environ["CN7_PROFILE_STOP_S"]):
            reason = "profile_done"
            break
        if args.gui:
            frames += 1
            now = time.perf_counter()
            if now - f_wall >= 10.:                  # 실제 FPS와 실시간 배수(GUI)
                sim_now = timeline.get_current_time()
                print("FPS %.1f, sim %.1f s, 실시간 x%.2f" % (frames / (now - f_wall), sim_now,
                      (sim_now - f_sim) / (now - f_wall)), flush=True)
                if prof is not None:
                    prof.report(sim_now, frames)
                frames, f_wall, f_sim = 0, now, sim_now
            continue
        sim = timeline.get_current_time()
        rt = runtime()
        if rt is not None and rt.amr.index >= len(rt.amr.plan):
            reason = "route_done"
            break
        if args.until_placed and rt is not None and any(
                s.get("report") == "placed" for s in rt.amr.plan[:rt.amr.index]):
            reason = "route_done"                   # 출고 칸에 내려놓음 (복귀 생략)
            break
        if rt is not None and rt.plant is not None and rt.plant.fault:
            reason = "fault"
            break
        if sim >= args.t_max:
            reason = "t_max"
            break
        if sim - last >= 10.:
            last = sim
            wall = time.perf_counter() - wall0
            print("SPEED sim %.1f s wall %.1f s x%.2f" % (sim, wall, sim / max(wall, 1e-9)), flush=True)
except KeyboardInterrupt:
    reason = "interrupted"

out = result(runtime(), reason)
out["wall_s"] = round(time.perf_counter() - wall0, 1)
print("RESULT", json.dumps(out, ensure_ascii=False, default=str), flush=True)
code = 0 if reason == "route_done" and not out.get("fault") else 1
timeline.stop()
app.update()
sys.stdout.flush()
if os.environ.get("CN7_KIT_PROFILE"):
    app.close()             # 프로파일 파일은 정상 종료 때 쓴다
os._exit(code)          # SimulationApp.close()는 종료 코드를 0으로 덮는다

"""녹화 후 재생(CN7_RECORD=1, GUI): 물리는 그대로 돌리면서 자세를 기록하고, 공정이 끝나면 물리를 멈추고 기록을 실제 시간
1.0배(CN7_REPLAY_SPEED)로 화면에 되돌려 보여 준다(반복). 물리 결과는 바꾸지 않는다(2026-11-30).

기록(시뮬 시간 REC_HZ마다):
  - 강체·관절 링크: PhysX 자세(위치·쿼터니언). 목록은 2 s마다 다시 찾는다(재장전 너트처럼 중간에 생기는 것).
  - 보이기용 운동학 물체(AMR 2대·행거·차): USD World 행렬(session 레이어에 런타임이 쓴 값).
  - 보이기 상태: 바퀴·타이어·차·바퀴 사본(Fitted)처럼 공정 중 숨기고 보이는 것.
재생: session 레이어(가장 강함)에 xformOp:transform·xformOpOrder·visibility를 쓴다. 런타임이 AMR·차 자세와 보이기를 session에
쓰므로 그 아래 레이어에 쓰면 가려진다(2026-11-30: 재생 시작부터 바퀴가 끼워져 보임). Stop/Play 때 clear()가 쓴 것만 지운다.
"""
import math
import time

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

REC_HZ = 30.
ROOTS = ("/World/Live", "/World/LeftFastenRobot", "/World/RightFastenRobot", "/World/RailLeft", "/World/RailRight",
         "/World/ReloadedNuts")
KINEMATIC = ("/World/RosAmr", "/World/RosAmr/Hanger", "/World/RosAmr2", "/World/RosAmr2/Hanger",
             *(f"/World/Factory/LeftVehicleBuffer/Vehicle_{i}" for i in range(3)))


def _quat_matrix(pos, quat):
    x, y, z, w = quat
    m = Gf.Matrix4d(1.)
    m.SetRotateOnly(Gf.Quatd(float(w), Gf.Vec3d(float(x), float(y), float(z))))
    m.SetTranslateOnly(Gf.Vec3d(*map(float, pos)))
    return m


class Recorder:
    def __init__(self, stage):
        from omni.physx import get_physx_interface
        self.stage = stage
        self.physx = get_physx_interface()
        self.bodies = []
        self.scale = {}                      # 몸체 prim의 축척(PhysX 자세에는 없음)
        self.frames = []                     # (t, {path: Matrix4d world}, {path: visibility})
        self.next_t = 0.
        self.scan_t = -1.
        self.watch_vis = []

    def _scan(self):
        cache = UsdGeom.XformCache()
        bodies = []
        for root in ROOTS:
            prim = self.stage.GetPrimAtPath(root)
            if not prim:
                continue
            for p in Usd.PrimRange(prim):
                if p.HasAPI(UsdPhysics.RigidBodyAPI):
                    path = str(p.GetPath())
                    bodies.append(path)
                    if path not in self.scale:
                        t = Gf.Transform(cache.GetLocalToWorldTransform(p))
                        self.scale[path] = Gf.Vec3d(t.GetScale())
        self.bodies = bodies
        vis = [p for p in KINEMATIC] + ["/World/Live/CN7", "/World/Live/DockedAMR", "/World/Live/DockLift"]
        for name in ("FL", "FR", "RL", "RR"):
            vis += [f"/World/Live/{name}/Wheel", f"/World/Live/{name}/Tire"]
        for i in range(3):
            fitted = self.stage.GetPrimAtPath(f"/World/Factory/LeftVehicleBuffer/Vehicle_{i}/Fitted")
            vis += [str(c.GetPath()) for c in (fitted.GetChildren() if fitted else [])]
        self.watch_vis = [p for p in vis if self.stage.GetPrimAtPath(p)]

    def step(self, t):
        if t + 1e-9 < self.next_t:
            return
        self.next_t = t + 1. / REC_HZ
        if t - self.scan_t >= 2.:
            self.scan_t = t
            self._scan()
        world = {}
        for path in self.bodies:
            r = self.physx.get_rigidbody_transformation(path)
            if r.get("ret_val"):
                s = self.scale.get(path, Gf.Vec3d(1.))
                m = Gf.Matrix4d(1.).SetScale(s) * _quat_matrix(r["position"], r["rotation"])
                world[path] = m
        cache = UsdGeom.XformCache()
        for path in KINEMATIC:
            prim = self.stage.GetPrimAtPath(path)
            if prim:
                world[path] = Gf.Matrix4d(cache.GetLocalToWorldTransform(prim))
        vis = {}
        for path in self.watch_vis:
            vis[path] = UsdGeom.Imageable(self.stage.GetPrimAtPath(path)).ComputeVisibility()
        self.frames.append((t, world, vis))


class Player:
    def __init__(self, stage, frames, speed=1.):
        self.stage, self.frames, self.speed = stage, frames, speed
        self.layer = stage.GetSessionLayer()
        self.authored = {}                                   # path → 원래 session에 있던 (order, visibility)
        self.wall0 = time.perf_counter()
        self.t0, self.t1 = frames[0][0], frames[-1][0]
        self.index = 0
        paths = set()
        for _, world, _ in frames:
            paths.update(world)
        # 부모가 기록된 몸체면 그 프레임 값, 아니면 정적 부모(처음 값)로 로컬 행렬을 만든다
        cache = UsdGeom.XformCache()
        self.paths = sorted(paths, key=lambda p: p.count("/"))
        self.parent = {}
        for path in self.paths:
            prim = stage.GetPrimAtPath(path)
            par = prim.GetParent() if prim else None
            anc = par
            while anc and str(anc.GetPath()) not in paths and anc.GetPath() != Sdf.Path.absoluteRootPath:
                anc = anc.GetParent()
            if anc and str(anc.GetPath()) in paths and anc == par:
                self.parent[path] = str(par.GetPath())
            else:
                self.parent[path] = Gf.Matrix4d(cache.GetLocalToWorldTransform(par)) if par else Gf.Matrix4d(1.)
        vis_paths = set()
        for _, _, vis in frames:
            vis_paths.update(vis)
        for path in set(self.paths) | vis_paths:
            spec = self.layer.GetPrimAtPath(path)
            old = {}
            for name in ("xformOpOrder", "xformOp:transform", "visibility"):
                a = spec.attributes.get(name) if spec else None
                old[name] = a.default if a is not None else None
            self.authored[path] = old
        with Sdf.ChangeBlock():
            for path in self.paths:
                spec = self.layer.GetPrimAtPath(path) or Sdf.CreatePrimInLayer(self.layer, path)
                order = spec.attributes.get("xformOpOrder") or Sdf.AttributeSpec(spec, "xformOpOrder",
                                                                                   Sdf.ValueTypeNames.TokenArray)
                order.default = ["xformOp:transform"]
        print("REPLAY %d frames, %.1f s of sim, %d prims, speed x%.1f" % (len(frames), self.t1 - self.t0,
              len(self.paths), speed), flush=True)

    def clear(self):
        """재생이 쓴 값을 지우고 원래 session 값으로 되돌린다(다음 Play가 원래 자세에서 시작하도록)."""
        with Sdf.ChangeBlock():
            for path, old in self.authored.items():
                spec = self.layer.GetPrimAtPath(path)
                if not spec:
                    continue
                for name, value in old.items():
                    a = spec.attributes.get(name)
                    if value is None:
                        if a is not None:
                            spec.RemoveProperty(a)
                    elif a is not None:
                        a.default = value

    def update(self):
        t = self.t0 + (time.perf_counter() - self.wall0) * self.speed
        if t > self.t1:                                       # 끝나면 처음부터
            self.wall0 = time.perf_counter()
            self.index = 0
            t = self.t0
        while self.index + 1 < len(self.frames) and self.frames[self.index + 1][0] <= t:
            self.index += 1
        _, world, vis = self.frames[self.index]
        with Sdf.ChangeBlock():
            for path in self.paths:
                m = world.get(path)
                if m is None:
                    continue
                par = self.parent[path]
                pw = world.get(par) if isinstance(par, str) else par
                if pw is None:
                    continue
                spec = self.layer.GetPrimAtPath(path) or Sdf.CreatePrimInLayer(self.layer, path)
                attr = spec.attributes.get("xformOp:transform")
                if attr is None:
                    attr = Sdf.AttributeSpec(spec, "xformOp:transform", Sdf.ValueTypeNames.Matrix4d)
                attr.default = m * pw.GetInverse()
            for path, token in vis.items():
                spec = self.layer.GetPrimAtPath(path) or Sdf.CreatePrimInLayer(self.layer, path)
                attr = spec.attributes.get("visibility")
                if attr is None:
                    attr = Sdf.AttributeSpec(spec, "visibility", Sdf.ValueTypeNames.Token)
                attr.default = token


# ---- 파일 저장·불러오기 (docs/replay/*.npz) ----
def save(frames, path, meta=None):
    """기록을 압축 npz로: 시각(N), 경로(P), World 행렬(N, P, 4, 4, 없으면 NaN), 보이기(N, V: 1 보임, 0 숨김, 255 없음)."""
    import json
    import numpy as np
    paths = sorted({p for _, w, _ in frames for p in w})
    vpaths = sorted({p for _, _, v in frames for p in v})
    pi = {p: i for i, p in enumerate(paths)}
    vi = {p: i for i, p in enumerate(vpaths)}
    mats = np.full((len(frames), len(paths), 4, 4), np.nan, np.float32)
    vis = np.full((len(frames), len(vpaths)), 255, np.uint8)
    for k, (_, world, v) in enumerate(frames):
        for p, m in world.items():
            mats[k, pi[p]] = np.array(m, np.float64)
        for p, token in v.items():
            vis[k, vi[p]] = 0 if token == "invisible" else 1
    np.savez_compressed(path, t=np.array([f[0] for f in frames]), paths=np.array(paths), mats=mats,
                        vpaths=np.array(vpaths), vis=vis, meta=np.array(json.dumps(meta or {}, ensure_ascii=False)))


def load(path):
    import json
    import numpy as np
    d = np.load(path, allow_pickle=False)
    paths, vpaths = [str(p) for p in d["paths"]], [str(p) for p in d["vpaths"]]
    mats, vis = d["mats"], d["vis"]
    frames = []
    for k, t in enumerate(d["t"]):
        world = {p: Gf.Matrix4d(*[float(v) for v in mats[k, i].ravel()])
                 for i, p in enumerate(paths) if not np.isnan(mats[k, i, 0, 0])}
        v = {p: ("invisible" if vis[k, i] == 0 else "inherited") for i, p in enumerate(vpaths) if vis[k, i] != 255}
        frames.append((float(t), world, v))
    return frames, json.loads(str(d["meta"]))

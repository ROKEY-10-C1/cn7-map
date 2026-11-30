"""로봇 칸 연속 신호 발행: 관절 상태(sensor_msgs/JointState)와 진행 상태(JSON String).

제어는 그대로다(cmd/state String 계약). 이 모듈은 Isaac 안에서 이미 쓰는 값을 밖으로 내보내기만 한다.

    <kind>_robot/<side>/joint_states   그래프 ROS2PublishJointState(장착·체결 4대). 관절각·속도·힘을 Isaac이 채운다
    <kind>_robot/<side>/feedback       칸마다 JSON(장착·체결·레일 6칸): 지금 단계, 제어 상태, 측정값, 캐리지 위치
    rail/<side>/feedback

joint_states 노드의 targetPrim은 설비가 만들어진 뒤(bind) 정해진다: 장착 로봇은 캐리지에 붙이며 뿌리 링크가
바뀐다(plant._mount_on_carriages). 그래서 빌드 때가 아니라 여기서 관계를 건다.
주기: CN7_JOINT_HZ(기본 50, 물리 240 Hz에서 솎음), CN7_FEEDBACK_HZ(기본 10). 0이면 끈다.
"""
import json


def _plain(value):
    if hasattr(value, "tolist"):
        return value.tolist()
    if isinstance(value, float):
        return round(value, 5)
    return str(value)


def _round(d):
    return {k: (round(v, 5) if isinstance(v, float) else v) for k, v in d.items()}


class Feedback:
    def __init__(self, graph, stage, config, robots):
        cfg = config.get("feedback", {})
        self.graph, self.stage = graph, stage
        self.joint_dt = 1. / cfg["joint_hz"] if cfg.get("joint_hz") else None
        self.fb_dt = 1. / cfg["hz"] if cfg.get("hz") else None
        # (칸 이름, RobotSlot, feedback 노드, joint_states 노드 또는 None)
        self.slots = [(name, robots[spec["cmd_node"]][0], spec.get("fb_node"), spec.get("joint_node"))
                      for name, spec in config["robots"].items()]
        self.joint_nodes = [j for _, _, _, j in self.slots if j]
        self.reset()

    def reset(self):
        self.t = 0.
        self.t_joint = self.t_fb = 0.
        self.bound = None                       # 관계를 건 plant (Play마다 새 plant)

    # ---- joint_states ----
    def _arm_path(self, plant, name):
        side = "L" if name.endswith("left") else "R"
        if name.startswith("mount"):
            for info in plant.env.cell.mount_arms.values():
                if ("L" if info["side"] > 0 else "R") == side:
                    return info["root"]          # 캐리지에 붙인 뒤 articulation 뿌리
            return None
        f = plant.fasten.get(side)
        return f.task.robot if f else None

    def _bind(self, plant):
        import carb
        from pxr import Sdf
        for name, _, _, node in self.slots:
            if not node:
                continue
            path = self._arm_path(plant, name)
            prim = self.stage.GetPrimAtPath("%s/%s" % (self.graph, node))
            if not path or not prim:
                carb.log_warn("[CellGraph] joint_states %s 연결 실패 (로봇 %s, 노드 %s)" % (name, path, bool(prim)))
                continue
            rel = prim.GetRelationship("inputs:targetPrim") or prim.CreateRelationship("inputs:targetPrim")
            rel.SetTargets([Sdf.Path(path)])
            # 실행 중에는 USD 관계만 바꾸면 그래프가 못 읽는다("Could not find target prim", 2026-11-30) → 그래프 값도 넣는다
            how = "usd"
            try:
                import omni.graph.core as og
                import usdrt
                og.Controller.set(og.Controller.attribute("%s/%s.inputs:targetPrim" % (self.graph, node)),
                                  [usdrt.Sdf.Path(path)])
                how = "og"
            except Exception as error:
                carb.log_warn("[CellGraph] joint_states %s 그래프 값 넣기 실패: %s" % (name, error))
            carb.log_warn("[CellGraph] joint_states %s ← %s (%s)" % (name, path, how))
        self.bound = plant

    # ---- feedback JSON ----
    def _payload(self, name, robot, plant):
        side = "L" if name.endswith("left") else "R"
        job = robot.job
        d = {"t": round(self.t, 4), "slot": name, "job": "%s:%s" % job if job else None,
             "busy": bool(robot.busy), "held": bool(getattr(robot, "held", False))}
        if plant is None or not plant.ready:
            d["plant"] = plant.state if plant is not None else None
            return d
        if name.startswith("rail"):
            r = plant.rail.get(side, {})
            d["rail"] = {"pos": r.get("pos"), "x": round(float(r.get("x", 0.)), 5),
                         "target": r.get("target"), "moving": r.get("gen") is not None}
        elif name.startswith("mount"):
            d["last"] = plant.mount_last.get(side)
            d["rail_x"] = round(float(plant.rail.get(side, {}).get("x", 0.)), 5)
        else:
            f = plant.fasten.get(side)
            if f is not None:
                d["ctrl"] = _round(f.result())
                d["elapsed"] = round(float(getattr(f, "elapsed", 0.)), 4)
            fr = plant.frail.get(side)
            if fr:
                d["rail"] = {"pos": fr.get("pos"), "x": round(float(fr.get("x", 0.)), 5),
                             "moving": fr.get("gen") is not None}
        return d

    def step(self, dt, plant, queue):
        """이번 스텝에 발행할 joint_states 노드 이름 집합. feedback JSON은 queue(node, text)로 넣는다."""
        fire = set()
        if dt <= 0.:
            return fire
        self.t += dt
        ready = plant is not None and plant.ready
        if ready and self.bound is not plant and self.joint_nodes:
            self._bind(plant)
        if self.joint_dt and ready and self.bound is plant:
            self.t_joint += dt
            if self.t_joint >= self.joint_dt:
                self.t_joint %= self.joint_dt
                fire.update(self.joint_nodes)
        if self.fb_dt:
            self.t_fb += dt
            if self.t_fb >= self.fb_dt:
                self.t_fb %= self.fb_dt
                for name, robot, node, _ in self.slots:
                    if node:
                        queue(node, json.dumps(self._payload(name, robot, plant), ensure_ascii=False,
                                               default=_plain))
        return fire

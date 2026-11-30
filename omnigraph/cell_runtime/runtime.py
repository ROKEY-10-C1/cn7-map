"""셀 런타임 — 매 물리 스텝: 받은 ROS 메시지 처리 → AMR → 로봇 칸 → 바뀐 발행 노드 목록.

수신은 구독 노드의 execOut마다(Rx 노드) receive()로 쌓인다. 같은 문자열이 다시 와도 새 메시지로 처리한다.
상태 토픽은 바뀔 때만 한 번 발행한다(노드마다 대기열, 스텝당 1개).

로봇 칸: 설정의 real=True 칸은 실제 로봇 — mount_* 는 장착(mount.MountRobot), fasten_* 는 체결(fasten.FastenRobot).
나머지(real=False)는 가짜 로봇. 실제 로봇이 쓰는 물리 설비(plant.CellPlant: 장착 셀·차·체결 컨트롤러)는
첫 물리 스텝에 만들기를 예약하고(물리 스텝 밖에서 만든다), Stop하면 그 레이어와 session 변경을 지운다.
매 스텝 순서: 받은 메시지 → AMR → 설비(이동·로봇 제어·셀) → 로봇 칸 상태 → 발행.
이 스텝의 USD 변경(관절·너트·drive 목표·보이기)은 모두 session 레이어에 쓴다.
"""
import time
from collections import deque

import carb
import omni.timeline
import omni.usd
from pxr import Sdf, Usd

from .amr import Amr
from .feedback import Feedback
from .graph_io import GraphIO
from .robots import FakeRobot

COST_PERIOD = 10.                          # 런타임 파이썬 시간 로그 주기(물리 s)
PRIME_STEPS = 2                            # 발행 노드 준비 실행 횟수 (아래 _step 참고)


class Runtime:
    def __init__(self, graph, config):
        self.io = GraphIO(graph)
        self.config = config
        self.stage = omni.usd.get_context().get_stage()
        self.amr = Amr(self.stage, config["route"], self.io)
        self.amr2 = None
        if config["route"].get("amr2"):                # 두 번째 AMR(보이기용): 입고 칸 2 → 셀 입구 대기 → B
            from .amr2 import Amr2
            self.amr2 = Amr2(self.stage, config["route"], self.amr)
        self.plant_cfg = config.get("plant")
        self.plant = None
        self.robots = {}                       # cmd 구독 노드 이름 → (RobotSlot, state 발행 노드 이름)
        self.real = []
        for name, spec in config["robots"].items():
            side = "L" if name.endswith("left") else "R"
            if spec.get("real") and self.plant_cfg and name.startswith("rail"):
                from .rail import RailSlot
                robot = RailSlot(name, side)
                self.real.append(robot)
            elif spec.get("real") and self.plant_cfg and name.startswith("mount"):
                from .mount import MountRobot
                robot = MountRobot(name, side)
                self.real.append(robot)
            elif spec.get("real") and self.plant_cfg:
                from .fasten import FastenRobot
                robot = FastenRobot(name, side)
                self.real.append(robot)
            else:
                robot = FakeRobot(name, spec["durations"])
            self.robots[spec["cmd_node"]] = (robot, spec["state_node"])
        self.feedback = Feedback(graph, self.stage, config, self.robots)   # joint_states·feedback 발행
        self.inbox = []
        self.outq = {}
        self.cost = self.cost_sim = 0.
        self.cmd = self.lift_cmd = None        # 받아 두기만 함(AMR은 정해진 경로를 따름)
        tl = omni.timeline.get_timeline_interface()
        tl.set_looping(False)
        self.stop_sub = tl.get_timeline_event_stream().create_subscription_to_pop_by_type(
            int(omni.timeline.TimelineEventType.STOP), lambda e: self.reset())
        self.reset()

    def close(self):
        self.stop_sub = None

    def clear_plant(self):
        """설비 live 레이어를 session에서 떼고, session에 남은 설비 쪽 변경을 지운다."""
        from .fasten import SESSION_ROOTS
        layer = self.stage.GetSessionLayer()
        if self.plant is not None and self.plant.layer is not None:
            if self.plant.prev_edit_target is not None:
                self.stage.SetEditTarget(self.plant.prev_edit_target)
            elif self.stage.GetEditTarget().GetLayer() == self.plant.layer:
                self.stage.SetEditTarget(Usd.EditTarget(self.stage.GetRootLayer()))
            ident = self.plant.layer.identifier
            paths = list(layer.subLayerPaths)
            if ident in paths:
                paths.remove(ident)
                layer.subLayerPaths = paths
        edit, count = Sdf.BatchNamespaceEdit(), 0
        for path in SESSION_ROOTS:
            if layer.GetPrimAtPath(path):
                edit.Add(path, Sdf.Path.emptyPath)
                count += 1
        if count:
            layer.Apply(edit)

    def reset(self):
        self.prime_left = PRIME_STEPS
        self.inbox.clear()
        self.outq.clear()
        self.cmd = self.lift_cmd = None
        if self.plant_cfg:
            self.clear_plant()                 # 설비·체결 관절·장전 너트·drive 목표·보이기를 원래대로
        self.plant = None                      # 다음 Play의 첫 물리 스텝에 새로 만든다
        self.amr.plant = None
        self.amr.reset()
        if self.amr2 is not None:
            self.amr2.reset()
        for robot, state_node in self.robots.values():
            robot.reset()
            self.io.set(state_node, "inputs:data", "")
        for robot in self.real:
            robot.plant = None
        self.feedback.reset()

    def ensure_plant(self):
        if self.plant is not None or not self.plant_cfg:
            return
        from .plant import CellPlant
        self.plant = CellPlant(self.stage, self.plant_cfg)
        self.plant.schedule_build()
        self.amr.plant = self.plant
        for robot in self.real:
            robot.bind(self.plant)
        carb.log_warn("[CellGraph] 물리 설비 만들기 예약 (실제 로봇 %d대)" % len(self.real))

    def receive(self, name, value):
        self.inbox.append((name, value))

    def queue(self, node, text):
        if text:
            self.outq.setdefault(node, deque()).append(text)

    def step(self, dt):
        """이번 스텝에 발행할 노드 이름 집합을 돌려준다."""
        tic = time.perf_counter()
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            fire = self._step(dt)
        self.cost += time.perf_counter() - tic
        self.cost_sim += max(dt, 0.)
        if self.cost_sim >= COST_PERIOD:
            carb.log_warn("[CellGraph] 런타임 파이썬 %.2f s / 물리 %.1f s" % (self.cost, self.cost_sim))
            self.cost = self.cost_sim = 0.
        return fire

    def _step(self, dt):
        if 0. < dt <= .1:
            self.ensure_plant()
        messages, self.inbox = self.inbox, []
        work = release = None
        events = []
        for name, value in messages:
            if name == "WorkStation":
                work = value
            elif name == "Release":
                release = value
            elif name == "CellEvents":
                events.append(value)
            elif name == "CmdVel":
                self.cmd = value
            elif name == "LiftCmd":
                self.lift_cmd = value
            elif name in self.robots:
                robot, state_node = self.robots[name]
                self.queue(state_node, robot.request(value))

        # 발행 노드 준비(처음 두 스텝) 동안은 AMR을 진행하지 않는다: B에서 바로 시작하면(CN7_START=B) 첫 스텝의
        # docked·work_station이 준비 전 발행 노드로 가서 사라졌다(시퀀서가 B 도착을 못 받음, 2026-11-29)
        self.amr.step(0. if self.prime_left else dt, work, release, events)
        if self.amr2 is not None:
            self.amr2.step(0. if self.prime_left else dt)
        if 0. < dt <= .1:
            if self.plant is not None:
                self.plant.step(dt)
            for robot, state_node in self.robots.values():
                self.queue(state_node, robot.update(dt))
        joints = set() if self.prime_left else self.feedback.step(dt, self.plant, self.queue)

        fire = set(self.amr.dirty) | joints
        self.amr.dirty.clear()
        if self.prime_left and 0. < dt <= .1:
            # generic ROS2Publisher는 처음 두 번 실행될 때 발행하지 않는다(Isaac 5.1에서 execOut 횟수로 확인:
            # 1·2회차 발행 0, 3회차부터 발행). 바뀔 때만 실행하면 노드마다 첫 두 메시지가 사라지므로,
            # 시작할 때 모든 발행 노드를 빈 값으로 두 번 실행해 둔다(그동안은 아무것도 나가지 않는다).
            self.prime_left -= 1
            # joint_states는 generic 노드가 아니고 설비 전에는 대상 로봇이 없어 빼고 실행한다
            fire |= set(self.config["tx_nodes"]) - set(self.feedback.joint_nodes)
        for node, pending in self.outq.items():
            if pending and self.io.set(node, "inputs:data", pending.popleft()):
                fire.add(node)
        return fire

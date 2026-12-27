"""Local web panel: one OpenCR owner, serialized motions, hold-to-walk input."""

import argparse
from collections import deque
import errno
import fcntl
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
from pathlib import Path
import secrets
import shutil
import signal
import struct
import subprocess
import threading
import time
from urllib.parse import urlsplit
from urllib.request import ProxyHandler, build_opener

import yaml


def serial_ports():
  from serial.tools.list_ports import comports

  ports = [
    dict(
      path=p.device,
      label=f"{p.device} · {p.description}",
      serial=p.serial_number,
      opencr=(
        "opencr" in f"{p.description} {p.product}".lower()
        or (p.vid, p.pid) == (0x0483, 0x5740)
      ),
    )
    for p in comports()
    if p.vid is not None or Path(p.device).name.startswith(("ttyACM", "ttyUSB"))
  ]
  if Path("/dev/opencr").exists():
    target = Path("/dev/opencr").resolve()
    known = any(Path(p["path"]).resolve() == target and p["opencr"] for p in ports)
    serial = next(
      (p.get("serial") for p in ports if Path(p["path"]).resolve() == target), None
    )
    ports.insert(
      0, dict(path="/dev/opencr", label="/dev/opencr", opencr=known, serial=serial)
    )
  return ports


class Process:
  def __init__(self, command, log, emit):
    self.command = list(map(str, command))
    self.process = subprocess.Popen(
      self.command,
      stdout=subprocess.PIPE,
      stderr=subprocess.STDOUT,
      text=True,
      bufsize=1,
      start_new_session=True,
    )

    def collect():
      with Path(log).open("w") as stream:
        for line in self.process.stdout:
          stream.write(line)
          stream.flush()
          emit(line.rstrip())

    threading.Thread(target=collect, daemon=True).start()

  def alive(self):
    return self.process.poll() is None

  def stop(self):
    if self.alive():
      os.killpg(self.process.pid, signal.SIGINT)
      try:
        self.process.wait(timeout=8)
      except subprocess.TimeoutExpired:
        os.killpg(self.process.pid, signal.SIGTERM)
        try:
          self.process.wait(timeout=4)
        except subprocess.TimeoutExpired:
          os.killpg(self.process.pid, signal.SIGKILL)
          self.process.wait(timeout=3)


class Monitor:
  def __init__(self):
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from sensor_msgs.msg import Imu, JointState
    from std_msgs.msg import Bool, String
    from std_srvs.srv import Trigger

    self.node = Node("shift_web_controller")
    self.joints, self.velocity = {}, {}
    self.joint_time = self.imu_time = self.policy_time = 0.0
    self.policy, self.fault = {}, {}
    self.tilt = None
    self.drive_pressed, self.drive_time = False, 0.0
    self.publisher = self.node.create_publisher(Bool, "/ch_policy/forward_hold", 1)
    self.node.create_subscription(
      JointState, "/hardware/joint_states", self.on_joints, 1
    )
    self.node.create_subscription(
      Imu, "/opencr/imu", self.on_imu, qos_profile_sensor_data
    )
    durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

    def status(msg):
      try:
        value = json.loads(msg.data)
        if isinstance(value, dict):
          self.policy, self.policy_time = value, time.monotonic()
      except ValueError:
        pass

    def fault(msg):
      try:
        value = json.loads(msg.data)
        if isinstance(value, dict):
          self.fault = value if value.get("fault") else {}
      except ValueError:
        pass

    self.node.create_subscription(String, "/ch_policy/status", status, durable)
    self.node.create_subscription(String, "/hardware/feedback_fault", fault, durable)
    self.clients = {
      key: self.node.create_client(Trigger, path)
      for key, path in (
        ("ready", "/ch_policy/ready"),
        ("stop", "/ch_policy/stop"),
        ("hold", "/dxl_joint_state_bridge/hold"),
      )
    }

    def pulse():
      if time.monotonic() - self.drive_time >= 0.2:
        self.drive_pressed = False
      self.publisher.publish(Bool(data=self.drive_pressed))

    self.node.create_timer(0.05, pulse)
    from rclpy.executors import SingleThreadedExecutor

    self.executor = SingleThreadedExecutor()
    self.executor.add_node(self.node)
    self.thread = threading.Thread(target=self.executor.spin, daemon=True)
    self.thread.start()

  def close(self):
    self.executor.shutdown(timeout_sec=2)
    self.thread.join(timeout=2)
    self.node.destroy_node()

  def on_joints(self, msg):
    if len(msg.name) != len(msg.position) or len(msg.velocity) != len(msg.name):
      return
    if not all(math.isfinite(v) for v in (*msg.position, *msg.velocity)):
      return
    self.joints = dict(zip(msg.name, msg.position))
    self.velocity = dict(zip(msg.name, msg.velocity))
    self.joint_time = time.monotonic()

  def on_imu(self, msg):
    from .policy.imu import ImuTransform

    if msg.orientation_covariance[0] < 0:
      return
    q = [msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w]
    if (
      not all(math.isfinite(v) for v in q)
      or not 0.9 < sum(v * v for v in q) ** 0.5 < 1.1
    ):
      return
    g = ImuTransform(-90, 0, 0, "pRy").projected_gravity(q)
    self.tilt = math.degrees(math.acos(max(-1, min(1, -float(g[2])))))
    self.imu_time = time.monotonic()

  def call(self, name, timeout=3):
    from std_srvs.srv import Trigger

    client = self.clients[name]
    if not client.wait_for_service(timeout_sec=timeout):
      raise RuntimeError(f"{name} 서비스에 연결할 수 없습니다")
    future = client.call_async(Trigger.Request())
    deadline = time.monotonic() + timeout
    while not future.done() and time.monotonic() < deadline:
      time.sleep(0.01)
    if not future.done() or future.result() is None:
      raise RuntimeError(f"{name} 서비스 응답 시간 초과")
    if not future.result().success:
      raise RuntimeError(future.result().message)


class Controller:
  def __init__(self, share, policy, log_root, demo=False):
    self.share, self.policy_path = Path(share), str(policy)
    self.demo = demo
    self.logs = deque(maxlen=140)
    self.lock = threading.RLock()
    self.abort = threading.Event()
    self.busy, self.message, self.posture = "", "하드웨어를 연결해 주세요.", "offline"
    self.error = False
    self.bridge = self.policy = self.motion = None
    self.worker = self.tool = None
    self.demo_policy = False
    self.demo_return_until = 0.0
    self.demo_pressed_time = 0.0
    self.drive_sequence = -1
    self.run = Path(log_root) / (
      time.strftime("%Y-%m-%d_%H-%M-%S_web_") + str(os.getpid())
    )
    self.run.mkdir(parents=True, exist_ok=True)
    self.monitor = None if demo else Monitor()
    self.runtime_config = self.run / "hardware.yaml"

  def emit(self, line):
    with self.lock:
      self.logs.append(line)
    print(line, flush=True)

  def status(self):
    with self.lock:
      state = self.posture
      if self.demo:
        if state == "walking" and time.monotonic() - self.demo_pressed_time > 0.2:
          self.posture = state = "returning"
          self.demo_return_until = time.monotonic() + 2
        if state == "returning" and time.monotonic() >= self.demo_return_until:
          self.posture = state = "policy_ready"
      elif self.bridge and self.bridge.alive():
        if state == "offline":
          state = "waiting_feedback"
        if self.monitor.fault:
          state = "fault"
        elif self.policy and self.policy.alive():
          pstate = self.monitor.policy.get("state", "preparing")
          state = "policy_ready" if pstate == "ready" else pstate
        elif time.monotonic() - self.monitor.joint_time > 0.5:
          state = "waiting_feedback"
      elif self.bridge:
        state = "offline"
      return dict(
        state=state,
        busy=self.busy,
        message=self.message,
        error=self.error,
        demo=self.demo,
        policy_path=self.policy_path,
        logs=list(self.logs),
        ports=serial_ports(),
        tilt_deg=None if self.demo else self.monitor.tilt,
        joint_age_ms=None
        if self.demo or not self.monitor.joint_time
        else round((time.monotonic() - self.monitor.joint_time) * 1000),
        imu_age_ms=None
        if self.demo or not self.monitor.imu_time
        else round((time.monotonic() - self.monitor.imu_time) * 1000),
        policy_active=self.demo_policy
        if self.demo
        else bool(self.policy and self.policy.alive()),
      )

  def start_action(self, name, data):
    actions = {
      "connect": self.connect,
      "ready": self.ready,
      "transform": self.transform,
      "revert": self.revert,
      "policy": self.prepare_policy,
      "disconnect": self.disconnect,
    }
    if name not in actions:
      raise ValueError("알 수 없는 동작입니다")
    with self.lock:
      if self.busy:
        raise RuntimeError("현재 동작이 끝난 뒤 실행해 주세요")
      self.busy = name
      self.error = False
      self.abort.clear()

    def work():
      try:
        if self.demo:
          self.demo_action(name, data)
        else:
          actions[name](data)
      except Exception as exc:
        self.error = True
        self.message = str(exc)
        self.emit("ERROR: " + str(exc))
      finally:
        with self.lock:
          self.busy = ""

    self.worker = threading.Thread(target=work, daemon=True)
    self.worker.start()

  def wait(self, predicate, timeout, message):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
      if self.abort.is_set():
        raise RuntimeError("사용자 정지로 작업을 중단했습니다")
      if self.monitor.fault:
        raise RuntimeError(
          "하드웨어 오류: " + json.dumps(self.monitor.fault, ensure_ascii=False)
        )
      if self.bridge and not self.bridge.alive():
        raise RuntimeError("하드웨어 브릿지가 종료됐습니다. 실행 로그를 확인해 주세요.")
      if predicate():
        return
      time.sleep(0.025)
    raise RuntimeError(message)

  def require_bridge(self):
    if not self.bridge or not self.bridge.alive():
      raise RuntimeError("먼저 하드웨어를 연결해 주세요")
    if self.monitor.fault:
      raise RuntimeError(
        "정지 또는 하드웨어 오류 상태입니다. 연결을 다시 시작해 주세요."
      )
    if time.monotonic() - min(self.monitor.joint_time, self.monitor.imu_time) > 0.3:
      raise RuntimeError("관절 또는 IMU 피드백이 오래됐습니다")

  def spawn(self, name, args):
    if self.abort.is_set():
      raise RuntimeError("작업이 취소됐습니다")
    return Process(args, self.run / f"{name}_{time.time_ns()}.log", self.emit)

  def probe_firmware(self, port, baudrate):
    from dynamixel_sdk import COMM_SUCCESS, PacketHandler, PortHandler

    handle = PortHandler(port)
    try:
      if not handle.openPort() or not handle.setBaudRate(baudrate):
        raise RuntimeError("OpenCR 포트를 열 수 없습니다")
      time.sleep(0.3)
      block, comm, error = PacketHandler(2.0).readTxRx(handle, 200, 100, 68)
      if comm != COMM_SUCCESS or error or len(block) != 68:
        return False
      q = struct.unpack_from("<4f", bytes(block), 4)
      return (
        all(math.isfinite(v) for v in q) and 0.9 < sum(v * v for v in q) ** 0.5 < 1.1
      )
    finally:
      handle.closePort()

  def connect(self, data):
    if self.bridge and self.bridge.alive():
      raise RuntimeError("이미 연결돼 있습니다")
    if time.monotonic() - self.monitor.joint_time < 0.5:
      raise RuntimeError(
        "다른 하드웨어 브릿지가 실행 중입니다. 해당 터미널에서 먼저 종료해 주세요."
      )
    ports = serial_ports()
    port = data.get("port") or next((p["path"] for p in ports if p["opencr"]), None)
    if port not in {p["path"] for p in ports}:
      raise ValueError("목록에서 OpenCR 포트를 선택해 주세요")
    selected = next(p for p in ports if p["path"] == port)
    result = subprocess.run(
      ["fuser", port], capture_output=True, text=True, check=False
    )
    if result.stdout.strip():
      raise RuntimeError(
        "포트를 다른 프로그램이 사용 중입니다. Wizard·시리얼 모니터·기존 브릿지를 종료해 주세요."
      )
    config = yaml.safe_load((self.share / "config/hardware.yaml").read_text())
    config["bus"]["device"] = port
    self.runtime_config.write_text(yaml.safe_dump(config, sort_keys=False))
    with open("/tmp/shift_ostrich_calibration.lock", "w") as lease:
      fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
      self.message = "OpenCR 펌웨어를 확인하고 있습니다."
      responding = self.probe_firmware(port, config["bus"]["baudrate"])
      if data.get("flash") or not responding:
        if not any(p["path"] == port and p["opencr"] for p in ports) and not responding:
          raise RuntimeError(
            "OpenCR로 확인되지 않은 장치에는 펌웨어를 업로드하지 않습니다. USB 포트를 확인해 주세요."
          )
        cli = shutil.which("arduino-cli")
        if not cli:
          raise RuntimeError(
            "arduino-cli가 없습니다. Arduino CLI와 OpenCR 보드 패키지를 설치해 주세요."
          )
        sketch = self.share / "arduino/opencr_dxl_bridge_with_imu"
        output = self.run / "firmware"
        output.mkdir(exist_ok=True)
        self.message = "OpenCR 펌웨어를 컴파일하고 있습니다."
        proc = self.spawn(
          "compile",
          [
            cli,
            "compile",
            "--fqbn",
            "OpenCR:OpenCR:OpenCR",
            "--output-dir",
            output,
            sketch,
          ],
        )
        self.tool = proc
        if proc.process.wait(timeout=180) != 0:
          raise RuntimeError("펌웨어 컴파일 실패. 실행 로그를 확인해 주세요.")
        self.message = "OpenCR 펌웨어를 업로드하고 있습니다."
        proc = self.spawn(
          "upload",
          [
            cli,
            "upload",
            "--fqbn",
            "OpenCR:OpenCR:OpenCR",
            "--port",
            port,
            "--input-dir",
            output,
            sketch,
          ],
        )
        self.tool = proc
        if proc.process.wait(timeout=60) != 0:
          raise RuntimeError("펌웨어 업로드 실패. 실행 로그를 확인해 주세요.")
        time.sleep(2)
        if selected.get("serial"):
          matches = {
            str(Path(p["path"]).resolve())
            for p in serial_ports()
            if p.get("serial") == selected["serial"] and p["opencr"]
          }
          if len(matches) != 1:
            raise RuntimeError("업로드 후 동일한 OpenCR USB 장치를 확인하지 못했습니다")
          port = matches.pop()
          config["bus"]["device"] = port
          self.runtime_config.write_text(yaml.safe_dump(config, sort_keys=False))
        if not self.probe_firmware(port, config["bus"]["baudrate"]):
          raise RuntimeError("업로드 후 OpenCR IMU 응답을 확인하지 못했습니다")
    self.monitor.fault = {}
    self.message = "하드웨어 브릿지와 피드백을 연결하고 있습니다."
    self.bridge = self.spawn(
      "bridge",
      [
        "ros2",
        "launch",
        "shift_ostrich",
        "ch_policy_hardware.launch.py",
        "rviz:=false",
        f"config_path:={self.runtime_config}",
      ],
    )
    self.wait(
      lambda: (
        self.bridge.alive()
        and time.monotonic() - min(self.monitor.joint_time, self.monitor.imu_time) < 0.2
      ),
      25,
      "브릿지 연결 실패. 모터 전원·포트·실행 로그를 확인해 주세요.",
    )
    self.posture = "connected"
    from .ready_posture import ready_targets
    from .trajectory import load_motion
    from .hardware_motion import hardware_waypoints

    names, values = ready_targets(self.share)
    ready = {n: v for n, v in zip(names, values) if not n.endswith("wheel")}
    bike = hardware_waypoints(
      self.share, "transform", load_motion(self.share, "transform")
    )
    bike = dict(zip(bike["joint_names"], bike["stages"][-1]["positions"]))
    for label, pose in (("ready", ready), ("bike", bike)):
      if all(
        n in self.monitor.joints and abs(self.monitor.joints[n] - v) < math.radians(8)
        for n, v in pose.items()
      ):
        self.posture = label
    self.message = "연결됐습니다. READY를 실행해 주세요."
    if self.posture == "bike":
      self.message = "바이크 자세를 감지했습니다. 역변신으로 READY에 돌아가세요."

  def stop_policy(self):
    self.monitor.drive_pressed = False
    if self.policy and self.policy.alive():
      if not self.monitor.fault and self.monitor.policy.get("state") != "fault":
        requested = time.monotonic()
        self.monitor.call("ready")
        self.wait(
          lambda: (
            self.monitor.policy_time > requested
            and self.monitor.policy.get("state") == "ready"
          ),
          15,
          "정책용 READY 복귀 시간 초과",
        )
      self.policy.stop()
    self.policy = None

  def motion_command(self, executable, expected, duration):
    started = time.monotonic()
    self.motion = self.spawn(executable, ["ros2", "run", "shift_ostrich", executable])
    self.wait(
      lambda: not self.motion.alive(), duration + 10, "동작 실행 시간이 초과됐습니다"
    )
    if self.motion.process.returncode != 0:
      raise RuntimeError("동작 실행 실패. 실행 로그를 확인해 주세요.")
    self.wait(
      lambda: (
        time.monotonic() - started >= duration
        and time.monotonic() - self.monitor.joint_time < 0.2
        and all(
          n in self.monitor.joints
          and abs(self.monitor.joints[n] - v) < math.radians(8)
          and abs(self.monitor.velocity.get(n, math.inf)) < 0.2
          for n, v in expected.items()
        )
      ),
      duration + 8,
      "목표 자세 도달을 확인하지 못했습니다",
    )

  def ready(self, data):
    from .ready_posture import ready_targets

    self.require_bridge()
    if self.posture == "bike":
      raise RuntimeError("바이크 자세에서는 역변신을 먼저 실행해 주세요")
    self.stop_policy()
    self.message = "READY로 이동하고 있습니다."
    names, values = ready_targets(self.share)
    expected = {n: v for n, v in zip(names, values) if not n.endswith("wheel")}
    self.motion_command("ready_posture.py", expected, 3)
    self.posture = "ready"
    self.message = "READY입니다. 변신 또는 보행 준비를 선택해 주세요."

  def transform(self, data):
    from .trajectory import load_motion
    from .hardware_motion import hardware_waypoints

    self.require_bridge()
    if self.posture != "ready":
      raise RuntimeError("READY 자세에서 변신을 실행해 주세요")
    if self.policy and self.policy.alive():
      self.ready({})
    saved = hardware_waypoints(
      self.share, "transform", load_motion(self.share, "transform")
    )
    expected = dict(zip(saved["joint_names"], saved["stages"][-1]["positions"]))
    self.message = "바이크 자세로 변신하고 있습니다."
    self.motion_command("transform.py", expected, 20)
    self.posture = "bike"
    self.message = "변신 완료. 역변신으로 READY에 돌아갈 수 있습니다."

  def revert(self, data):
    self.require_bridge()
    if self.posture != "bike":
      raise RuntimeError("변신을 완료한 뒤 역변신을 실행해 주세요")
    from .ready_posture import ready_targets

    names, values = ready_targets(self.share)
    self.message = "READY로 역변신하고 있습니다."
    self.motion_command(
      "revert.py", {n: v for n, v in zip(names, values) if not n.endswith("wheel")}, 20
    )
    self.posture = "ready"
    self.message = "역변신 완료. READY입니다."

  def prepare_policy(self, data):
    self.require_bridge()
    if self.posture != "ready":
      raise RuntimeError("READY 자세에서 보행을 준비해 주세요")
    if self.policy and self.policy.alive():
      raise RuntimeError("이미 보행 정책이 실행 중입니다")
    path = Path(data.get("policy") or self.policy_path).expanduser().resolve()
    if not path.is_file() or path.suffix not in (".pt", ".npz"):
      raise ValueError("사용할 .pt 또는 .npz 정책 파일을 지정해 주세요")
    self.policy_path = str(path)
    self.monitor.policy = {}
    self.monitor.drive_pressed = False
    self.message = "정책용 READY를 준비하고 있습니다."
    self.policy = self.spawn(
      "policy",
      [
        "ros2",
        "run",
        "shift_ostrich",
        "j146_policy.py",
        "--policy",
        path,
        "--web-control",
        "--arm",
        "--duration",
        "0",
        "--hardware-config",
        self.runtime_config,
      ],
    )
    self.wait(
      lambda: self.policy.alive() and self.monitor.policy.get("state") == "ready",
      40,
      "보행 준비 실패. 정책 파일과 실행 로그를 확인해 주세요.",
    )
    self.message = "보행 준비 완료. W 또는 ↑를 누르고 있으면 전진합니다."

  def drive(self, pressed, event="press", sequence=None):
    with self.lock:
      if sequence is not None:
        if sequence <= self.drive_sequence:
          return
        self.drive_sequence = sequence
      self._drive(pressed, event)

  def _drive(self, pressed, event):
    if self.demo:
      if (
        pressed
        and self.posture in ("policy_ready", "walking")
        and (event == "press" or self.posture == "walking")
      ):
        self.posture = "walking"
        self.demo_pressed_time = time.monotonic()
      elif not pressed and self.posture == "walking":
        self.posture = "returning"
        self.demo_return_until = time.monotonic() + 2
      return
    allowed = (
      self.policy
      and self.policy.alive()
      and not self.busy
      and not self.monitor.fault
      and not self.abort.is_set()
    )
    allowed = (
      allowed
      and self.monitor.policy.get("state") in ("ready", "walking")
      and time.monotonic() - self.monitor.policy_time < 0.5
    )
    allowed = allowed and (event == "press" or self.monitor.drive_pressed)
    self.monitor.drive_pressed = bool(pressed and allowed)
    self.monitor.drive_time = time.monotonic()

  def emergency(self):
    self.abort.set()
    if self.demo:
      self.posture = "fault"
    else:
      self.monitor.drive_pressed = False
      if self.motion and self.motion.alive():
        os.killpg(self.motion.process.pid, signal.SIGINT)
      if self.bridge and self.bridge.alive():
        self.monitor.call("hold")
    self.message = (
      "정지했습니다. 토크는 유지됩니다. 로봇을 지지하고 연결을 다시 시작해 주세요."
    )

  def disconnect(self, data):
    try:
      self.stop_policy()
    except Exception as exc:
      self.emit("READY 복귀 확인 실패; 연결 해제 요청에 따라 종료합니다: " + str(exc))
    # The explicit disconnect action requests torque OFF even if feedback or
    # policy recovery failed. Never leave an owned policy/uploader behind.
    for child in (self.policy, self.motion, self.bridge, self.tool):
      if child:
        child.stop()
    self.bridge = self.policy = self.motion = None
    self.posture = "offline"
    self.message = "연결을 해제했습니다."

  def shutdown(self):
    self.abort.set()
    self.monitor.drive_pressed = False
    if self.motion and self.motion.alive():
      try:
        self.monitor.call("hold")
      except RuntimeError as exc:
        self.emit(str(exc))
      self.motion.stop()
    if self.tool and self.tool.alive() and self.tool.command[1] == "compile":
      self.tool.stop()
    if self.worker:
      self.worker.join(timeout=190)
    self.abort.clear()
    self.disconnect({})

  def demo_action(self, name, data):
    self.policy_path = data.get("policy") or self.policy_path
    transitions = {
      "connect": "connected",
      "ready": "ready",
      "transform": "bike",
      "revert": "ready",
      "policy": "policy_ready",
      "disconnect": "offline",
    }
    self.posture = transitions[name]
    self.demo_policy = name == "policy" or (
      self.demo_policy and name not in ("ready", "disconnect", "transform")
    )
    self.message = "미리보기: 실물 명령을 전송하지 않았습니다."


def serve(controller, html_path, host, port):
  token = secrets.token_urlsafe(24)

  class Handler(BaseHTTPRequestHandler):
    def log_message(self, *_):
      pass

    def respond(self, code, value, content="application/json; charset=utf-8"):
      body = (
        value.encode()
        if isinstance(value, str)
        else json.dumps(value, ensure_ascii=False).encode()
      )
      self.send_response(code)
      self.send_header("Content-Type", content)
      self.send_header("Cache-Control", "no-store")
      self.send_header("X-Content-Type-Options", "nosniff")
      self.send_header("Content-Length", str(len(body)))
      self.end_headers()
      self.wfile.write(body)

    def do_GET(self):
      if not self.valid_host():
        self.respond(403, dict(error="Invalid host"))
        return
      if self.path == "/":
        self.respond(
          200,
          Path(html_path).read_text().replace("__CONTROL_TOKEN__", token),
          "text/html; charset=utf-8",
        )
      elif self.path == "/api/status":
        self.respond(200, self.server.controller.status())
      else:
        self.respond(404, dict(error="Not found"))

    def do_POST(self):
      if not self.valid_host() or not secrets.compare_digest(
        self.headers.get("X-Control-Token", ""), token
      ):
        self.respond(403, dict(error="잘못된 제어 요청입니다"))
        return
      origin = self.headers.get("Origin")
      if origin and urlsplit(origin).netloc != self.headers.get("Host"):
        self.respond(403, dict(error="다른 페이지에서의 제어 요청은 허용하지 않습니다"))
        return
      try:
        length = int(self.headers.get("Content-Length", "0"))
        if not 0 <= length <= 8192:
          raise ValueError("요청이 너무 큽니다")
        data = json.loads(self.rfile.read(length) or "{}")
        if not isinstance(data, dict):
          raise ValueError("잘못된 요청입니다")
        action = self.path.removeprefix("/api/")
        if action == "drive":
          if not isinstance(data.get("pressed"), bool):
            raise ValueError("pressed must be boolean")
          if data.get("event") not in (
            "press",
            "heartbeat",
            "release",
          ) or not isinstance(data.get("sequence"), int):
            raise ValueError("잘못된 키 입력입니다")
          self.server.controller.drive(data["pressed"], data["event"], data["sequence"])
        elif action == "emergency":
          self.server.controller.emergency()
        else:
          self.server.controller.start_action(action, data)
        self.respond(200, dict(ok=True))
      except (ValueError, RuntimeError, OSError) as exc:
        self.respond(409, dict(error=str(exc)))

    def valid_host(self):
      hostname = urlsplit("//" + self.headers.get("Host", "")).hostname
      return hostname in (
        host,
        "127.0.0.1",
        "localhost",
        "::1",
        self.connection.getsockname()[0],
      )

  server = ThreadingHTTPServer((host, port), Handler)
  server.controller = controller
  return server


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--host", default="127.0.0.1")
  parser.add_argument("--port", type=int, default=8080)
  parser.add_argument(
    "--policy",
    type=Path,
    default=Path.home()
    / "mjlab/logs/shift_ostrich_hardware/exports/j146_ground_6700.npz",
  )
  parser.add_argument(
    "--log-dir",
    type=Path,
    default=Path.home() / "mjlab/logs/shift_ostrich_hardware/web",
  )
  parser.add_argument(
    "--demo",
    action="store_true",
    help="UI preview without ROS initialization, serial access or motor commands",
  )
  args = parser.parse_args()
  from ament_index_python.packages import get_package_share_directory

  share = Path(get_package_share_directory("shift_ostrich"))
  display_host = "127.0.0.1" if args.host == "0.0.0.0" else args.host
  url = f"http://{display_host}:{args.port}"
  # Reserve the port before creating ROS nodes or their executor thread.
  try:
    server = serve(None, share / "web/index.html", args.host, args.port)
  except OSError as exc:
    if exc.errno != errno.EADDRINUSE:
      raise
    try:
      opener = build_opener(ProxyHandler({}))
      with opener.open(url, timeout=2) as response:
        existing = "<title>ShiftOstrich · Control</title>" in response.read(65536).decode()
    except (OSError, ValueError, UnicodeError):
      existing = False
    if existing:
      print(f"이미 웹 컨트롤러가 실행 중입니다: {url}\n브라우저에서 위 주소를 열어주세요.", flush=True)
      return
    parser.exit(1, f"{args.port} 포트를 다른 프로그램이 사용 중입니다. --port 옵션으로 다른 포트를 지정해 주세요.\n")

  controller = None
  ros_initialized = False
  try:
    if not args.demo:
      import rclpy
      from rclpy.signals import SignalHandlerOptions

      rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
      ros_initialized = True
    controller = Controller(share, args.policy, args.log_dir, args.demo)
    server.controller = controller
    print(f"ShiftOstrich controller: {url}", flush=True)
    server.serve_forever(poll_interval=0.2)
  except KeyboardInterrupt:
    pass
  finally:
    server.server_close()
    try:
      if controller is not None and not args.demo:
        try:
          controller.shutdown()
        finally:
          controller.monitor.close()
    finally:
      if ros_initialized:
        rclpy.shutdown()


if __name__ == "__main__":
  main()

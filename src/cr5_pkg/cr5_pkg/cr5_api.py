"""
cr5_api.py - A beginner-friendly control API for the Dobot CR5 collaborative robot.

QUICK START
-----------
    from cr5_api import CR5

    with CR5("192.168.5.1") as robot:      # connects, clears errors, enables
        robot.set_speed(20)                # 20 % speed while testing!
        robot.move_to(400, 0, 300)         # go to X=400 mm, Y=0 mm, Z=300 mm
        print(robot.get_pose())
        print("Mode:", robot.get_mode())   # 5 = Idle, 7 = Running, 9 = Error

No robot nearby?  Use  CR5(simulate=True)  and every call works (it just prints).

CR5 CONVENTIONS
-----------------------------------------------------------------
- Positions are in MILLIMETRES, angles are in DEGREES (Dobot convention).
  Joint moves take degrees by default; pass degrees=False if you have radians.
- Pose = (x, y, z, rx, ry, rz): x/y/z in mm, rx/ry/rz in degrees, expressed in
  the robot BASE frame.
- Talks to the controller over TCP (dashboard port 29999, motion port 30003).
- Moves BLOCK until the robot has finished (wait=True). Pass wait=False for
  non-blocking streaming setpoints in ROS control loops.
- CR5 limits are enforced before anything is sent: joint 3 is limited to
  +/-160 deg, and the reach is ~900 mm.
"""

from __future__ import annotations

import math
import re
import socket
import threading
import time
from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import List, Optional, Sequence, Union

__all__ = [
    "CR5", "CR5Spec", "Pose", "Joints", "Wait", "Output",
    "CR5Error", "CR5ConnectionError", "CR5LimitError", "CR5CommandError",
]


# =============================================================================
# CR5 specification (the things that make a CR5 a CR5)
# =============================================================================
class CR5Spec:
    """Fixed facts about the CR5. Used for safety checks before moving."""

    NAME = "Dobot CR5"
    NUM_JOINTS = 6
    PAYLOAD_KG = 5.0
    MAX_REACH_MM = 900.0
    SHOULDER_HEIGHT_MM = 147.0          # approx. height of joint 2 above base plane

    # (min, max) in degrees for J1..J6
    JOINT_LIMITS_DEG = [
        (-357.5, 357.5),   # J1
        (-100.0, 100.0),   # J2
        (-160.0, 160.0),   # J3  <- notably smaller than the others
        (-140.0, 140.0),   # J4
        (-178.5, 178.5),   # J5
        (-357.5, 357.5),   # J6
    ]

    DEFAULT_IP = "192.168.5.1"
    DASHBOARD_PORT = 29999
    MOTION_PORT = 30003


# =============================================================================
# Errors - each one tells a beginner what to do next
# =============================================================================
class CR5Error(Exception):
    """Base class for all CR5 API errors."""


class CR5ConnectionError(CR5Error):
    """Could not talk to the robot (wrong IP, cable, controller off...)."""


class CR5LimitError(CR5Error):
    """A requested target is outside the CR5's joint limits or reach."""


class CR5CommandError(CR5Error):
    """The controller rejected a command (alarm active, robot not enabled...)."""


# =============================================================================
# Small data types so targets are readable
# =============================================================================
@dataclass(frozen=True)
class Pose:
    """A Cartesian target. Leave rx/ry/rz as None to keep the current orientation."""
    x: float
    y: float
    z: float
    rx: Optional[float] = None
    ry: Optional[float] = None
    rz: Optional[float] = None
    linear: bool = False     # True = straight-line path, False = fastest joint path

    def __str__(self) -> str:
        def f(v):
            return "keep" if v is None else f"{v:.1f}"
        return (f"Pose(x={self.x:.1f}, y={self.y:.1f}, z={self.z:.1f}, "
                f"rx={f(self.rx)}, ry={f(self.ry)}, rz={f(self.rz)})")


@dataclass(frozen=True)
class Joints:
    """A joint-space target in DEGREES: Joints(0, -20, 90, 0, 90, 0)."""
    j1: float
    j2: float
    j3: float
    j4: float
    j5: float
    j6: float

    def as_list(self) -> List[float]:
        return [self.j1, self.j2, self.j3, self.j4, self.j5, self.j6]


@dataclass(frozen=True)
class Wait:
    """Sequence step: pause for `seconds`."""
    seconds: float


@dataclass(frozen=True)
class Output:
    """Sequence step: set a digital output (e.g. a gripper). Output(1, True)."""
    index: int
    on: bool


Step = Union[Pose, Joints, Wait, Output]


# =============================================================================
# Backends: the "how do we actually talk to the robot" layer.
# =============================================================================
class _Backend(ABC):
    @abstractmethod
    def connect(self) -> None: ...
    @abstractmethod
    def close(self) -> None: ...
    @abstractmethod
    def clear_error(self) -> None: ...
    @abstractmethod
    def enable(self) -> None: ...
    @abstractmethod
    def disable(self) -> None: ...
    @abstractmethod
    def set_speed(self, percent: int) -> None: ...
    @abstractmethod
    def move_pose(self, pose6: Sequence[float], linear: bool) -> None: ...
    @abstractmethod
    def move_joints(self, joints_deg: Sequence[float]) -> None: ...
    @abstractmethod
    def sync(self) -> None: ...
    @abstractmethod
    def stop(self) -> None: ...
    @abstractmethod
    def get_pose(self) -> List[float]: ...
    @abstractmethod
    def get_joints(self) -> List[float]: ...
    @abstractmethod
    def get_mode(self) -> int: ...
    @abstractmethod
    def set_output(self, index: int, on: bool) -> None: ...


class _SimBackend(_Backend):
    """Pretend robot. Prints what a real one would do.

    It does NOT do kinematics: pose and joints are tracked independently.
    """

    def __init__(self, delay: float = 0.1):
        self.delay = delay
        self._pose = [400.0, 0.0, 300.0, 180.0, 0.0, 0.0]
        self._joints = [0.0] * 6
        self._mode = 5  # Default to IDLE

    def connect(self): print("[sim] connected")
    def close(self): print("[sim] closed")
    def clear_error(self): print("[sim] errors cleared")
    def enable(self):
        print("[sim] robot enabled")
        self._mode = 5
    def disable(self):
        print("[sim] robot disabled")
        self._mode = 4
    def set_speed(self, percent): print(f"[sim] speed = {percent}%")

    def move_pose(self, pose6, linear):
        kind = "MovL" if linear else "MovJ"
        print(f"[sim] {kind} -> " + ", ".join(f"{v:.1f}" for v in pose6))
        self._pose = list(pose6)
        time.sleep(self.delay)

    def move_joints(self, joints_deg):
        print("[sim] JointMovJ -> " + ", ".join(f"{v:.1f}" for v in joints_deg))
        self._joints = list(joints_deg)
        time.sleep(self.delay)

    def sync(self): pass
    def stop(self): print("[sim] STOP")
    def get_pose(self): return list(self._pose)
    def get_joints(self): return list(self._joints)
    def get_mode(self) -> int: return self._mode
    def set_output(self, index, on): print(f"[sim] DO{index} = {int(on)}")


class _DobotTcpBackend(_Backend):
    """Talks to the CR5 controller over Dobot's TCP/IP text protocol.

    protocol="v3": MovJ(x,y,z,rx,ry,rz)             (DobotStudio 2 / V3 firmware)
    protocol="v4": MovJ(pose={x,y,z,rx,ry,rz})      (DobotStudio Pro / V4 firmware)
    """

    def __init__(self, ip, dashboard_port, motion_port, protocol="v3",
                 timeout=5.0, move_timeout=180.0, debug=False):
        if protocol not in ("v3", "v4"):
            raise ValueError("protocol must be 'v3' or 'v4'")
        self.debug = debug
        self.ip, self.protocol = ip, protocol
        self.dashboard_port, self.motion_port = dashboard_port, motion_port
        self.timeout, self.move_timeout = timeout, move_timeout
        self._dash: Optional[socket.socket] = None
        self._motion: Optional[socket.socket] = None
        self._dash_lock = threading.Lock()
        self._motion_lock = threading.Lock()

    # ---- low level ---------------------------------------------------------
    def _open(self, port):
        try:
            return socket.create_connection((self.ip, port), timeout=self.timeout)
        except OSError as e:
            raise CR5ConnectionError(
                f"Cannot reach CR5 at {self.ip}:{port} ({e}). Check the IP address, "
                f"network cable, and that your PC is on the robot's subnet."
            ) from e

    def _send(self, sock, cmd, timeout=None) -> str:
        if sock is None:
            raise CR5ConnectionError("Not connected to the robot.")
        lock = self._motion_lock if sock is self._motion else self._dash_lock
        with lock:
            try:
                sock.settimeout(timeout or self.timeout)
                sock.sendall(cmd.encode("ascii"))
                buf = b""
                while b";" not in buf:
                    chunk = sock.recv(4096)
                    if not chunk:
                        raise CR5ConnectionError("Robot closed the connection.")
                    buf += chunk
            except socket.timeout as e:
                raise CR5ConnectionError(f"Timed out waiting for reply to {cmd}") from e
            except OSError as e:
                raise CR5ConnectionError(f"Network error while sending {cmd}: {e}") from e
        reply = buf.decode("ascii", errors="replace").strip()
        if self.debug:
            print(f"[tcp] {cmd}  =>  {reply}")
        m = re.match(r"\s*(-?\d+)", reply)
        code = int(m.group(1)) if m else -1
        if code != 0:
            raise CR5CommandError(
                f"Controller rejected {cmd} -> '{reply}'. Common causes: robot not "
                f"enabled (call robot.enable()), an active alarm (robot.clear_error()), "
                f"or target unreachable."
            )
        return reply

    @staticmethod
    def _numbers(reply) -> List[float]:
        m = re.search(r"\{([^}]*)\}", reply)
        if not m:
            raise CR5CommandError(f"Unexpected reply: {reply}")
        return [float(v) for v in m.group(1).split(",") if v.strip()]

    @staticmethod
    def _fmt(values) -> str:
        out = []
        for v in values:
            s = f"{v:.3f}"
            if float(s) == 0.0:
                s = "0.000"
            out.append(s)
        return ",".join(out)

    # ---- _Backend interface ------------------------------------------------
    def connect(self):
        self._dash = self._open(self.dashboard_port)
        self._motion = self._open(self.motion_port)

    def close(self):
        for s in (self._dash, self._motion):
            if s:
                try:
                    s.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
                try:
                    s.close()
                except OSError:
                    pass
        self._dash = self._motion = None

    def clear_error(self):
        self._send(self._dash, "ClearError()")

    def enable(self):
        self._send(self._dash, "EnableRobot()", timeout=self.move_timeout)
        deadline = time.time() + 15
        while time.time() < deadline:
            mode = self.get_mode()
            if mode in (5, 7):
                return
            if mode == 9:
                raise CR5CommandError("Robot is in ERROR state. Call clear_error() "
                                      "and check the alarm in DobotStudio.")
            time.sleep(0.3)
        raise CR5CommandError("Robot did not reach the enabled state within 15 s.")

    def disable(self):
        self._send(self._dash, "DisableRobot()")

    def set_speed(self, percent):
        self._send(self._dash, f"SpeedFactor({int(percent)})")

    def move_pose(self, pose6, linear):
        name = "MovL" if linear else "MovJ"
        args = (f"pose={{{self._fmt(pose6)}}}" if self.protocol == "v4"
                else self._fmt(pose6))
        self._send(self._motion, f"{name}({args})")

    def move_joints(self, joints_deg):
        if self.protocol == "v4":
            self._send(self._motion, f"MovJ(joint={{{self._fmt(joints_deg)}}})")
        else:
            self._send(self._motion, f"JointMovJ({self._fmt(joints_deg)})")

    def sync(self):
        """Blocks until every queued motion has finished."""
        self._send(self._motion, "Sync()", timeout=self.move_timeout)
        self._wait_idle()
        self._raise_if_alarm()

    def _wait_idle(self, settle=0.5):
        time.sleep(0.2)
        idle_since = None
        deadline = time.time() + self.move_timeout
        while time.time() < deadline:
            mode = self.get_mode()
            if mode == 9:
                return
            if mode == 5:
                idle_since = idle_since or time.time()
                if time.time() - idle_since >= settle:
                    return
            else:
                idle_since = None
            time.sleep(0.1)
        raise CR5CommandError("Timed out waiting for the motion to finish.")

    def _raise_if_alarm(self):
        mode = self.get_mode()
        if mode == 9:
            try:
                detail = self._send(self._dash, "GetErrorID()")
            except CR5Error:
                detail = "could not read alarm ID"
            raise CR5CommandError(
                f"The robot entered an ERROR state (red LED) during the move. "
                f"Controller says: {detail}. Fix the cause and call robot.clear_error()."
            )

    def stop(self):
        self._send(self._dash, "ResetRobot()")

    def get_pose(self):
        return self._numbers(self._send(self._dash, "GetPose()"))[:6]

    def get_joints(self):
        return self._numbers(self._send(self._dash, "GetAngle()"))[:6]

    def get_mode(self) -> int:
        """Query raw controller operating mode."""
        reply = self._send(self._dash, "RobotMode()")
        return int(self._numbers(reply)[0])

    def set_output(self, index, on):
        self._send(self._dash, f"DO({int(index)},{1 if on else 0})")


# =============================================================================
# THE API
# =============================================================================
class CR5:
    """High-level control of a Dobot CR5."""

    def __init__(self, ip: str = CR5Spec.DEFAULT_IP, *, simulate: bool = False,
                 protocol: str = "v3", check_workspace: bool = True,
                 verbose: bool = True, debug: bool = False):
        self.ip = ip
        self.verbose = verbose
        self.check_workspace = check_workspace
        self.home_joints: List[float] = [0.0] * 6
        self._connected = False
        self._stop_flag = threading.Event()
        self._backend: _Backend = (
            _SimBackend() if simulate else
            _DobotTcpBackend(ip, CR5Spec.DASHBOARD_PORT, CR5Spec.MOTION_PORT, protocol,
                             debug=debug)
        )

    # ------------------------------------------------------------------ utils
    def _log(self, msg: str):
        if self.verbose:
            print(f"[CR5] {msg}")

    def _require_connected(self):
        if not self._connected:
            raise CR5Error("Not connected. Call robot.connect() or use "
                           "'with CR5(...) as robot:'.")

    # ------------------------------------------------------------- connection
    def connect(self, *, auto_enable: bool = True) -> None:
        self._backend.connect()
        self._connected = True
        self._log(f"Connected to {CR5Spec.NAME} at {self.ip}")
        if auto_enable:
            self.clear_error()
            self.enable()

    def close(self, *, disable: bool = True) -> None:
        if self._connected:
            try:
                if disable:
                    self._backend.disable()
            finally:
                self._backend.close()
                self._connected = False
                self._log("Disconnected")

    def __enter__(self):
        self.connect()
        return self

    def __exit__(self, exc_type, exc, tb):
        if exc_type is not None and self._connected:
            try:
                self._backend.stop()
            except CR5Error:
                pass
        self.close()
        return False

    # ----------------------------------------------------------- robot state
    def enable(self) -> None:
        self._require_connected()
        self._backend.enable()
        self._log("Robot enabled")

    def disable(self) -> None:
        self._require_connected()
        self._backend.disable()
        self._log("Robot disabled")

    def clear_error(self) -> None:
        self._require_connected()
        self._backend.clear_error()
        self._log("Errors cleared")

    def set_speed(self, percent: int) -> None:
        self._require_connected()
        if not 1 <= percent <= 100:
            raise CR5LimitError("Speed must be between 1 and 100 (percent).")
        self._backend.set_speed(int(percent))
        self._log(f"Speed set to {int(percent)}%")

    def stop(self) -> None:
        self._require_connected()
        self._stop_flag.set()
        self._backend.stop()
        self._log("Stopped")

    # --------------------------------------------------------------- reading
    def get_pose(self) -> Pose:
        self._require_connected()
        x, y, z, rx, ry, rz = self._backend.get_pose()
        return Pose(x, y, z, rx, ry, rz)

    def get_joints(self) -> List[float]:
        self._require_connected()
        return self._backend.get_joints()

    def get_mode(self) -> int:
        """Current robot controller mode (5=Idle, 7=Running, 9=Error)."""
        self._require_connected()
        return self._backend.get_mode()

    # ------------------------------------------------------------- validation
    def _check_joints(self, joints_deg: Sequence[float]) -> List[float]:
        if len(joints_deg) != CR5Spec.NUM_JOINTS:
            raise CR5LimitError(f"The CR5 has {CR5Spec.NUM_JOINTS} joints; "
                                f"got {len(joints_deg)} values.")
        out = []
        for i, (v, (lo, hi)) in enumerate(zip(joints_deg, CR5Spec.JOINT_LIMITS_DEG), 1):
            v = float(v)
            if not math.isfinite(v) or not lo <= v <= hi:
                raise CR5LimitError(
                    f"Joint {i} target {v:.1f} deg is outside the CR5 limit "
                    f"[{lo:.0f}, {hi:.0f}] deg.")
            out.append(v)
        return out

    def _check_position(self, x: float, y: float, z: float) -> None:
        for name, v in (("x", x), ("y", y), ("z", z)):
            if not math.isfinite(v):
                raise CR5LimitError(f"{name} must be a finite number (got {v}).")
        if self.check_workspace:
            dist = math.sqrt(x * x + y * y + (z - CR5Spec.SHOULDER_HEIGHT_MM) ** 2)
            if dist > CR5Spec.MAX_REACH_MM:
                raise CR5LimitError(
                    f"Point ({x:.0f}, {y:.0f}, {z:.0f}) mm is ~{dist:.0f} mm from the "
                    f"shoulder; the CR5 reaches about {CR5Spec.MAX_REACH_MM:.0f} mm.")

    # ---------------------------------------------------------------- movement
    def _verify_position(self, x, y, z, tol_mm: float = 2.0) -> None:
        cur = self._backend.get_pose()
        err = math.dist((x, y, z), cur[:3])
        if err > tol_mm:
            raise CR5CommandError(
                f"The move finished but the tool is {err:.1f} mm from the target. "
                f"Check DobotStudio for alarms or wrong control mode.")

    def _verify_joints(self, target_deg, tol_deg: float = 1.0) -> None:
        cur = self._backend.get_joints()
        err = max(abs(a - b) for a, b in zip(target_deg, cur))
        if err > tol_deg:
            raise CR5CommandError(
                f"The move finished but a joint is {err:.1f} deg from the target. "
                f"Check DobotStudio for alarms or wrong control mode.")

    def move_to(self, x: float, y: float, z: float,
                rx: Optional[float] = None, ry: Optional[float] = None,
                rz: Optional[float] = None, *,
                linear: bool = False, wait: bool = True) -> None:
        self._require_connected()
        self._check_position(x, y, z)
        if rx is None or ry is None or rz is None:
            cur = self._backend.get_pose()
            rx = cur[3] if rx is None else rx
            ry = cur[4] if ry is None else ry
            rz = cur[5] if rz is None else rz
        self._log(f"{'Line' if linear else 'Move'} to "
                  f"({x:.1f}, {y:.1f}, {z:.1f}) mm, orient ({rx:.1f}, {ry:.1f}, {rz:.1f}) deg")
        self._backend.move_pose([x, y, z, rx, ry, rz], linear)
        if wait:
            self.wait()
            self._verify_position(x, y, z)

    def move_linear(self, x: float, y: float, z: float,
                    rx: Optional[float] = None, ry: Optional[float] = None,
                    rz: Optional[float] = None, *, wait: bool = True) -> None:
        self.move_to(x, y, z, rx, ry, rz, linear=True, wait=wait)

    def move_by(self, dx: float = 0, dy: float = 0, dz: float = 0, *,
                linear: bool = True, wait: bool = True) -> None:
        self._require_connected()
        p = self.get_pose()
        self.move_to(p.x + dx, p.y + dy, p.z + dz, p.rx, p.ry, p.rz,
                     linear=linear, wait=wait)

    def move_joints(self, angles: Sequence[float], *, degrees: bool = True,
                    wait: bool = True) -> None:
        self._require_connected()
        deg = [math.degrees(a) for a in angles] if not degrees else list(angles)
        deg = self._check_joints(deg)
        self._log("Joints to " + ", ".join(f"{v:.1f}" for v in deg) + " deg")
        self._backend.move_joints(deg)
        if wait:
            self.wait()
            self._verify_joints(deg)

    def set_home(self, angles: Sequence[float]) -> None:
        self.home_joints = self._check_joints(angles)

    def go_home(self, *, wait: bool = True) -> None:
        self._log("Going home")
        self.move_joints(self.home_joints, wait=wait)

    def wait(self) -> None:
        self._require_connected()
        self._backend.sync()

    # --------------------------------------------------------------------- I/O
    def set_output(self, index: int, on: bool) -> None:
        self._require_connected()
        self.wait()
        self._backend.set_output(index, on)
        self._log(f"DO{index} = {'ON' if on else 'OFF'}")

    # --------------------------------------------------------------- sequences
    def run_sequence(self, steps: Sequence[Step], *, repeat: int = 1) -> None:
        self._require_connected()
        for n, s in enumerate(steps, 1):
            try:
                if isinstance(s, Pose):
                    self._check_position(s.x, s.y, s.z)
                elif isinstance(s, Joints):
                    self._check_joints(s.as_list())
                elif not isinstance(s, (Wait, Output)):
                    raise CR5Error(f"Unknown step type {type(s).__name__}")
            except CR5Error as e:
                raise type(e)(f"Step {n}: {e}") from None

        self._stop_flag.clear()
        for r in range(repeat):
            self._log(f"Sequence pass {r + 1}/{repeat}")
            for n, s in enumerate(steps, 1):
                if self._stop_flag.is_set():
                    raise CR5Error("Sequence aborted by stop().")
                self._log(f"Step {n}/{len(steps)}")
                if isinstance(s, Pose):
                    self.move_to(s.x, s.y, s.z, s.rx, s.ry, s.rz, linear=s.linear)
                elif isinstance(s, Joints):
                    self.move_joints(s.as_list())
                elif isinstance(s, Wait):
                    self._stop_flag.wait(s.seconds)
                elif isinstance(s, Output):
                    self.set_output(s.index, s.on)

    # -------------------------------------------------- camelCase convenience
    moveTo = move_to
    moveLinear = move_linear
    moveBy = move_by
    moveJoints = move_joints
    goHome = go_home
    getPose = get_pose
    getJoints = get_joints
    getMode = get_mode
    setSpeed = set_speed
    setOutput = set_output
    runSequence = run_sequence

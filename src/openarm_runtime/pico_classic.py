"""Optional HTTPS WebXR entry point for Classic arms."""

import asyncio
from argparse import Namespace
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack, contextmanager, suppress
from functools import partial
from hashlib import sha256
from hmac import compare_digest
from importlib.resources import files
import json
import logging
import math
from pathlib import Path
import secrets
import sys
import threading
import time
from types import SimpleNamespace

from .config import Profile
from .joints import JOINT_LIMITS
from .table_return import DEFAULT_RETURN_VELOCITY, MAX_RETURN_VELOCITY, NoTableRoute, TableReturn, plan_table_return

LOG = logging.getLogger(__name__)
INPUT_TIMEOUT = 0.25
FIRST_INPUT_TIMEOUT = 2.0
CAMERA_PERIOD = 1 / 12
SIDES = ("left", "right")
TRACKING_LEAD = 0.15
TCP_POSITION_LEAD_M = .08
TCP_ROTATION_LEAD_RAD = math.radians(30)
CONTROL_START = "start/4"
RECONNECT_CODE = 4001
INPUT_LOSS_REASONS = {
    "No right controller tracking", "No controller tracking",
    "Controller input timed out during arm startup", "Controller input timed out",
}
PREFERRED_POSTURE_DEG = {
    "left": (0, -12, 0, 40, 0, 0, 0),
    "right": (0, 12, 0, 40, 0, 0, 0),
}


class InputSession:
    """One operator-approved connection, with a latest-only input slot."""

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.lock = threading.Lock()
        self.ready = threading.Event()
        self.arm_ready = threading.Event()
        self.preparation_sampling = threading.Event()
        self.preparation = None
        self.correction = None
        self.correction_status = None
        self.cancel_correction = threading.Event()
        self.observe = None
        self.stopped = False
        self.latest = None
        self.started_at = clock()
        self.last_input = None
        self.stop_reason = ""

    def input_expired(self, now):
        if self.last_input is None:
            return now - self.started_at >= FIRST_INPUT_TIMEOUT
        return now - self.last_input >= INPUT_TIMEOUT

    def submit(self, pose, grip, trigger=False, joystick_y=0.):
        with self.lock:
            if self.stopped or self.input_expired(self.clock()):
                return False
            self.latest = (pose, grip, trigger, joystick_y)
            self.last_input = self.clock()
            self.ready.set()
            return True

    def stop(self, reason=""):
        with self.lock:
            if not self.stopped:
                self.stop_reason = reason
            self.stopped = True
            self.ready.set()

    def cancelled(self):
        with self.lock:
            if not self.stopped and self.input_expired(self.clock()):
                self.stop_reason = self.timeout_reason()
                self.stopped = True
            return self.stopped

    def timeout_reason(self):
        if self.last_input is None:
            return "No right controller tracking"
        if not self.arm_ready.is_set():
            return "Controller input timed out during arm startup"
        return "Controller input timed out"

    def sample(self):
        with self.lock:
            return self.latest


def decode_pose_sample(value):
    from openarm_simulation.pico import decode_pose

    if not isinstance(value, dict) or value.keys() != {"pose", "grip", "trigger", "joystick_y"}:
        raise ValueError("Expected pose and grip")
    pose = decode_pose(value["pose"])
    if pose is None or len(pose) != 7 or type(value["grip"]) is not bool:
        raise ValueError("Expected a tracked 6DoF controller")
    trigger, joystick = value["trigger"], value["joystick_y"]
    if type(trigger) is not bool or type(joystick) not in (int, float) or not -1. <= joystick <= 1.:
        raise ValueError("Invalid gripper input")
    return pose, value["grip"], trigger, joystick


def decode_samples(message, sides):
    if len(message) > 1000:
        raise ValueError("Oversized PICO sample")
    value = json.loads(message)
    if not isinstance(value, dict) or value.keys() != set(sides):
        raise ValueError("Expected a sample for each configured arm")
    return {side: decode_pose_sample(sample) for side, sample in value.items() if sample is not None}


def _load_chain(path, options):
    from .cartesian import KinematicChain

    options["urdf"] = path.parent / options["urdf"]
    chain = KinematicChain(**options)
    if len(chain.indices) != 7:
        raise ValueError("An arm model must map J1 through J7")
    return chain


def load_chain(path):
    return _load_chain(path, json.loads(path.read_text()))


def load_arms(path, *, allow_unreadable_mode=False):
    data = json.loads(path.read_text())
    if "urdf" in data:
        data = {"right": data}
    if not data or set(data) - set(SIDES):
        raise ValueError("PICO IK profile must describe one or both arms")
    chains, runners = {}, {}
    for side, options in data.items():
        velocity = options.pop("velocity_rad_s", .25)
        if not .01 <= velocity <= .5:
            raise ValueError("Physical PICO joint velocity must be in [.01, .5] rad/s")
        chains[side] = _load_chain(path, options)
        open_arm = partial(classic_arm, side=side, allow_unreadable_mode=allow_unreadable_mode)
        runners[side] = partial(follow, side=side, velocity=velocity, open_arm=open_arm)
    return chains, runners


def record(event):
    if event["event"] not in {"gravity_sample", "hold_sample"}:
        LOG.info("%s", event)


@contextmanager
def classic_arm(profile, cancelled, chain, *, side, allow_unreadable_mode=False, observe=None):
    from .arm import ArmHold
    from .control import prepare_arm

    def record_side(event):
        record({**event, "side": side})

    with prepare_arm(profile, side, cancelled=cancelled, record=record_side,
                     allow_unreadable_mode=allow_unreadable_mode) as (bus, gravity):
        if gravity is None or gravity.mode != "active":
            raise ValueError("The PICO Classic session requires an active gravity profile")
        positions = [bus.state(i).position for i in range(1, 9)]
        chain.configuration(positions[:7])
        for position, (lo, hi) in zip(positions, JOINT_LIMITS[side], strict=True):
            if not lo - .5 <= math.degrees(position) <= hi + .5:
                raise ValueError(f"{side}: initial position outside physical joint limits")
        with ArmHold(bus, cancelled, record_side, lambda states: None,
                     tracking=True, gravity=gravity, observe=observe) as arm:
            yield arm


classic_right = partial(classic_arm, side="right")


def tracking_target(previous, goal, measured, bounds, step):
    lo, hi = bounds
    lower = max(lo, measured - TRACKING_LEAD)
    upper = min(hi, measured + TRACKING_LEAD)
    bounded = min(upper, max(lower, goal))
    return min(hi, max(lo, previous + min(step, max(-step, bounded - previous))))


def clear_reversed_lead(lead, movement, threshold):
    """Drop the opposing backlog when the operator intentionally reverses."""
    distance = math.hypot(*movement)
    if distance > threshold:
        direction = movement / distance
        projection = lead @ direction
        if projection < -.5 * math.hypot(*lead):
            return lead - direction * projection
    return lead


def advance_tcp_target(target, reference, translation, rotation):
    """Integrate hand motion while keeping only a bounded lead over the arm reference."""
    from scipy.spatial.transform import Rotation

    offset = clear_reversed_lead(target[:3, 3] - reference[:3, 3], translation, .001)
    offset += translation
    target[:3, 3] = reference[:3, 3] + offset / max(1., math.hypot(*offset) / TCP_POSITION_LEAD_M)

    current = Rotation.from_matrix(reference[:3, :3])
    previous = Rotation.from_matrix(target[:3, :3])
    offset = clear_reversed_lead((previous * current.inv()).as_rotvec(), rotation, math.radians(.5))
    offset = (Rotation.from_rotvec(rotation) * Rotation.from_rotvec(offset)).as_rotvec()
    offset /= max(1., math.hypot(*offset) / TCP_ROTATION_LEAD_RAD)
    target[:3, :3] = (Rotation.from_rotvec(offset) * current).as_matrix()


def preserves_motion(primary, trial, requested, tolerance):
    """Keep the secondary step close to the primary and check signed progress."""
    import numpy as np

    if np.linalg.norm(trial - primary) > tolerance:
        return False
    distance = np.linalg.norm(requested)
    if distance <= 1e-9:
        return True
    direction = requested / distance
    return trial @ direction >= min(0., primary @ direction) - 1e-7


def refine_posture(chain, reference, primary, target, preferred, lower, upper, period, weight):
    """Use the redundant joint direction without changing the primary TCP task."""
    import numpy as np
    import pinocchio as pin
    from scipy.spatial.transform import Rotation

    jacobian = pin.computeFrameJacobian(chain.model, chain.data, chain.configuration(primary),
                                       chain.model.getFrameId(chain.frame), pin.LOCAL)
    _, _, basis = np.linalg.svd(jacobian[:, chain.indices] * chain.signs)
    axis = basis[-1]
    speed = np.clip(3. * (axis @ (preferred - primary)), -.25, .25)
    change = axis * speed * period * weight
    # Limit the step along the null-space ray. Clipping joints individually
    # would rotate that ray back into a direction that moves the TCP.
    active = np.abs(change) > 1e-12
    if not active.any():
        return primary
    room = np.where(change > 0, upper - primary, lower - primary)
    scale = np.clip(np.min(room[active] / change[active]), 0., 1.)
    if scale == 0:
        return primary

    initial_pose = chain.forward(reference)
    primary_pose = chain.forward(primary)
    trial = primary + scale * change
    trial_pose = chain.forward(trial)
    primary_delta = primary_pose[:3, 3] - initial_pose[:3, 3]
    trial_delta = trial_pose[:3, 3] - initial_pose[:3, 3]
    requested = target[:3, 3] - initial_pose[:3, 3]
    if not preserves_motion(primary_delta, trial_delta, requested, .0001):
        return primary

    def rotation_delta(pose):
        return Rotation.from_matrix(pose[:3, :3] @ initial_pose[:3, :3].T).as_rotvec()

    if not preserves_motion(rotation_delta(primary_pose), rotation_delta(trial_pose),
                            rotation_delta(target), .0008):
        return primary
    return trial


def bind_waiting_route(route, period, bounds):
    from openarm_policy.contracts import ActionSpec, Context
    from openarm_policy.robots import joint_spec, state_specs

    side = route.side
    spec = ActionSpec(joint_spec((side,)).names, tuple(bounds[:, 0]), tuple(bounds[:, 1]))
    route.bind(SimpleNamespace(spec=spec), Context(spec, state_specs((side,)), 1 / period))


def prepare_held_arm(session, arm, route, period, *, cancel=None):
    from openarm_policy.contracts import Observation, SensorSample

    side = route.side
    def observe(sequence):
        states = [arm.states[mid] for mid in range(1, 9)]
        sample = SensorSample(sequence, min(state.received_at for state in states),
                              tuple((s.position, s.velocity, s.torque) for s in states))
        return Observation(sequence, time.monotonic(), {f"robot/{side}": (sample,)})

    reference = tuple(arm.targets[mid] for mid in range(1, 9))
    if session.cancelled():
        return None
    route.begin(observe(0), commanded_joints=reference, require_ready=cancel is not None and route.ready_correction_rad is not None)
    sequence = 0
    while not session.cancelled():
        if cancel is not None and cancel.is_set():
            return tuple(arm.targets[mid] for mid in range(1, 9))
        started = time.monotonic()
        sequence += 1
        step = route.step(observe(sequence))
        if session.cancelled():
            break
        arm.track(dict(enumerate(step.values, 1)))
        session.preparation_sampling.set()
        if step.completed:
            return step.values
        delay = period - (time.monotonic() - started)
        if delay > 0:
            time.sleep(delay)
    return None


def planned_return_stage(request, session, arm, chain, bounds, period):
    from openarm_policy.preparation import FixedJointPreparation

    class TableReturnStage(FixedJointPreparation):
        max_arm_velocity_rad_s = MAX_RETURN_VELOCITY

    reference = tuple(arm.targets[mid] for mid in range(1, 9))
    deadline = time.monotonic() + 2

    def cancelled():
        return session.cancel_correction.is_set() or session.cancelled() or time.monotonic() >= deadline

    def stage_for(path, smooth):
        points = [dict(name=f"table_return_{index + 1}", joints_rad=joints)
                  for index, joints in enumerate(path)]
        if request.gripper is not None:
            points.append(dict(name="waiting_gripper", joints_rad=request.goal, gripper_rad=request.gripper))
        speed = request.table.get("velocity_rad_s", DEFAULT_RETURN_VELOCITY)
        return TableReturnStage(request.side, points, velocity_rad_s=speed,
                                settle_tolerance_rad=math.radians(3),
                                continuous_prefix=len(path) if smooth else 0)

    def blend(path):
        stage = stage_for(path, smooth=True)
        bind_waiting_route(stage, period, bounds)
        curve, times, ticks = stage.continuous_trajectory(reference)
        return curve, times, ticks * period, max(stage.speed[:7])

    with ThreadPoolExecutor(max_workers=1) as executor:
        result = executor.submit(plan_table_return, request, chain, reference[:7], bounds[:7], cancelled,
                                 blend=blend)
        while not result.done() and not session.cancel_correction.is_set() and not session.cancelled():
            started = time.monotonic()
            arm.track(dict(enumerate(reference, 1)))
            time.sleep(max(0, period - (time.monotonic() - started)))
        if session.cancel_correction.is_set() or session.cancelled():
            raise NoTableRoute("已取消规划")
        path, smooth = result.result()
    if any(abs(arm.states[mid].position - reference[mid - 1]) > .035 for mid in range(1, 8)):
        raise NoTableRoute("机械臂尚未停稳，请松开握键后重试")
    return stage_for(path, smooth)


def follow(session, profile, chain, *, open_arm=classic_right, side="right", velocity=.25):
    """Hold between clutches and rate-limit progress toward the latest pose."""
    import numpy as np
    from scipy.spatial.transform import Rotation
    from openarm_simulation.pico import xr_to_robot
    from .cartesian import DifferentialIK

    session.ready.wait(FIRST_INPUT_TIMEOUT)
    if session.cancelled() or session.sample() is None:
        return
    bounds = np.deg2rad(JOINT_LIMITS[side])
    model = chain.model
    positions = np.stack((model.lowerPositionLimit[chain.indices],
                          model.upperPositionLimit[chain.indices]), axis=1)
    mapped = np.sort((positions - chain.offsets[:, None]) * chain.signs[:, None], axis=1)
    bounds[:7, 0] = np.maximum(bounds[:7, 0], mapped[:, 0])
    bounds[:7, 1] = np.minimum(bounds[:7, 1], mapped[:, 1])
    if np.any(bounds[:, 0] >= bounds[:, 1]):
        raise ValueError(f"{side}: joint bounds do not intersect")
    period = 1 / profile.rate_hz
    if period > .05:
        raise ValueError("PICO Cartesian control requires at least 20 Hz")
    preferred = np.clip(np.deg2rad(PREFERRED_POSTURE_DEG[side]), bounds[:7, 0], bounds[:7, 1])
    steps = [velocity * period] * 7 + [.5 * period]

    arm_options = {"observe": session.observe} if session.observe is not None else {}
    if session.preparation is not None:
        bind_waiting_route(session.preparation, period, bounds)
    with open_arm(profile, session.cancelled, chain, **arm_options) as arm:
        await_release = session.preparation is not None
        initial = [arm.base[i] for i in range(1, 9)]
        if session.preparation is not None:
            initial = prepare_held_arm(session, arm, session.preparation, period)
            if initial is None:
                return
        session.arm_ready.set()
        reference = np.array(initial)
        aperture = reference[7]
        grip_min, grip_max = bounds[7]
        direction = 1 if side == "right" else -1
        closed = grip_max if side == "right" else grip_min
        origin = None
        while not session.cancelled():
            started = time.monotonic()
            with session.lock:
                correction = session.correction
                session.correction = None
            if correction is not None:
                from openarm_policy.preparation import PreparationStartError

                try:
                    stage = (planned_return_stage(correction, session, arm, chain, bounds, period)
                             if isinstance(correction, TableReturn) else correction)
                    bind_waiting_route(stage, period, bounds)
                    target = prepare_held_arm(session, arm, stage, period, cancel=session.cancel_correction)
                except PreparationStartError:
                    outcome = "离等待位较远，请先回零。"
                except NoTableRoute as exc:
                    outcome = str(exc)
                else:
                    if target is None:
                        return
                    reference = np.asarray(target)
                    aperture = reference[7]
                    outcome = ("已停止回位" if session.cancel_correction.is_set() else
                               "已回零" if isinstance(correction, TableReturn) and correction.home else
                               "已到等待位")
                origin = None
                await_release = True
                with session.lock:
                    session.correction_status = outcome
                continue
            pose, grip, trigger, joystick = session.sample()
            if await_release:
                await_release = grip or trigger
                grip = False
            measured = np.array([arm.states[i].position for i in range(1, 9)])
            if (np.any(measured < bounds[:, 0] - math.radians(.5))
                    or np.any(measured > bounds[:, 1] + math.radians(.5))):
                raise ValueError(f"{side}: measured joint outside physical limits")
            goal = reference.copy()
            posture_weight = 0.
            if not grip:
                origin = None
            elif origin is None:
                origin = previous_pose = pose
                seed = np.clip(measured[:7], bounds[:7, 0], bounds[:7, 1])
                target = chain.forward(seed)
                solver = DifferentialIK(chain, lower=bounds[:7, 0], upper=bounds[:7, 1],
                                        velocity=[velocity] * 7, posture=seed)
            else:
                current = Rotation.from_quat(pose[3:])
                previous = Rotation.from_quat(previous_pose[3:])
                delta = np.asarray(xr_to_robot(np.subtract(pose[:3], previous_pose[:3])))
                rotation = np.asarray(xr_to_robot((current * previous.inv()).as_rotvec()))
                previous_pose = pose
                travel = math.dist(pose[:3], origin[:3])
                turn = (current * Rotation.from_quat(origin[3:]).inv()).magnitude()
                posture_weight = min(1., max(0., (travel - .002) / .028,
                                             (turn - math.radians(1)) / math.radians(14)))
                seed = np.clip(reference[:7], bounds[:7, 0], bounds[:7, 1])
                advance_tcp_target(target, chain.forward(seed), delta, rotation)
                goal[:7] = solver.step(seed, target, period)["joints"]
            if grip:
                if abs(joystick) > .3:
                    aperture = min(grip_max, max(grip_min, aperture + direction * joystick * .5 * period))
                goal[7] = closed if trigger else aperture
            command = np.array([tracking_target(*joint) for joint in zip(
                reference, goal, measured, bounds, steps, strict=True)])
            if posture_weight:
                lower, upper = (np.array([tracking_target(q, extreme, actual, interval, step)
                                          for q, actual, interval, step in zip(
                                              reference[:7], measured[:7], bounds[:7], steps[:7], strict=True)])
                                for extreme in (-math.inf, math.inf))
                command[:7] = refine_posture(chain, seed, command[:7], target, preferred,
                                             lower, upper, period, posture_weight)
            reference = command
            if session.cancelled():
                break
            arm.track(dict(enumerate(reference.tolist(), 1)))
            delay = period - (time.monotonic() - started)
            if delay > 0:
                time.sleep(delay)


def calibrated_home_session(profile, *, allow_unreadable_mode):
    from openarm_policy.calibrated_home import CalibratedZeroReturn
    from openarm_policy.robots import ClassicRobot
    from openarm_policy.session import PolicySession, SessionConfig

    sides = SIDES
    stage = CalibratedZeroReturn({side: dict.fromkeys(range(1, 9), 0.) for side in sides})
    for side in sides:
        profile.make_gravity(side, required=True)
    config = SessionConfig(control_hz=profile.rate_hz)
    robot = ClassicRobot(profile, sides, watchdog_s=config.command_timeout_s,
                         record=record, allow_unreadable_mode=allow_unreadable_mode,
                         cancelled=lambda: session.cancel.is_set())
    session = PolicySession(robot, None, config=config, return_home=stage)
    return session


async def return_home(socket, session):
    await socket.send_json({"home": "running"})
    worker = asyncio.create_task(asyncio.to_thread(session.run, home_only=True))
    incoming = asyncio.create_task(socket.receive())
    try:
        await asyncio.wait({worker, incoming}, return_when=asyncio.FIRST_COMPLETED)
    finally:
        if not worker.done():
            session.stop()
        incoming.cancel()
        with suppress(asyncio.CancelledError):
            await incoming
        try:
            await asyncio.shield(worker)
        except InterruptedError:
            if not session.cancel.is_set():
                raise
    if not socket.closed:
        await socket.send_json({"home": "stopped" if session.cancel.is_set() else "complete"})


def application(profile=None, chain=None, *, token=None, camera=None, cameras=None,
                runner=follow, passwordless=False, allow_unreadable_mode=False, collection=None,
                recording_presets=None, select_task=False):
    from aiohttp import web

    # A hardware session is an exclusive websocket lifetime, including cleanup.
    owner = asyncio.Lock()
    token = None if passwordless else (token or secrets.token_urlsafe(24))
    cameras = cameras if cameras is not None else ({"head": camera} if camera is not None else {})
    chains = chain if isinstance(chain, dict) else {"right": chain}
    sides = tuple(side for side in SIDES if side in chains)
    home_available = profile is not None and sides == SIDES
    runners = runner if isinstance(runner, dict) else dict.fromkeys(sides, runner)
    recorder = None
    if collection is not None:
        from .pico_collection import PicoCollection
        recorder = PicoCollection(collection, sides, recording_presets, select_task=select_task)
        cameras = recorder.cameras
    active_sessions = {}
    active_socket = None
    static = files("openarm_runtime").joinpath("static")
    page = static.joinpath("pico-classic.html").read_text(encoding="utf-8")
    camera_script = static.joinpath("pico-windows.js").read_text(encoding="utf-8")
    if passwordless:
        page = page.replace("<body>", "<body data-passwordless>", 1)
    if home_available:
        page = page.replace('<button id="home" hidden>', '<button id="home">', 1)
    if recorder is not None:
        page = page.replace('<!-- recording -->', '''
    <details id="recording-panel" open>
      <summary><span>示范录制 <small>按任务预设采集</small></span></summary>
      <div class="recording-body">
        <iframe title="示范录制" data-src="/record/panel"></iframe>
      </div>
    </details>''', 1)
        if recorder.default_preset is not None:
            page = page.replace('data-src="/record/panel"', 'data-src="/record/panel" data-auto-task', 1)
    revision = sha256((page + "\0" + camera_script).encode()).hexdigest()[:16]
    page = page.replace("__PICO_REVISION__", revision, 1)
    no_cache = {"Cache-Control": "no-store"}

    def access_response():
        response = web.json_response({"camera": "head" in cameras, "cameras": list(cameras),
                                      "sides": sides, "revision": revision}, headers=no_cache)
        if token is not None:
            response.set_cookie("pico_video", token, secure=True, httponly=True, samesite="Strict")
        return response

    async def index(request):
        if request.query_string:
            raise web.HTTPFound("/", headers=no_cache)
        return web.Response(text=page, content_type="text/html", headers=no_cache)

    async def windows(_request):
        return web.Response(text=camera_script, content_type="text/javascript", headers=no_cache)

    async def video(request):
        name = request.match_info.get("name", "head")
        if recorder is not None:
            return await recorder.video(request, name, token)
        device_path = cameras.get(name)
        if device_path is None or (token is not None and request.cookies.get("pico_video") != token):
            raise web.HTTPNotFound()
        import cv2

        def next_frame(device):
            ok, image = device.read()
            if not ok:
                return None
            height, width = image.shape[:2]
            max_width = 640 if name == "head" else 480
            if width > max_width:
                image = cv2.resize(image, (max_width, round(height * max_width / width)), interpolation=cv2.INTER_AREA)
            ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 75])
            return encoded.tobytes() if ok else None

        device = await asyncio.to_thread(cv2.VideoCapture, device_path, cv2.CAP_V4L2)
        response = web.StreamResponse(headers={"Content-Type": "multipart/x-mixed-replace; boundary=frame",
                                               "Cache-Control": "no-store"})
        try:
            await response.prepare(request)
            device.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            while True:
                started = time.monotonic()
                frame = await asyncio.to_thread(next_frame, device)
                if frame is None:
                    break
                await response.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + frame + b"\r\n")
                period = CAMERA_PERIOD if name == "head" else 1 / 8
                await asyncio.sleep(max(0., period - (time.monotonic() - started)))
        except ConnectionError:
            pass
        finally:
            device.release()
        return response

    async def access(request):
        if passwordless:
            if request.headers.get("Origin") != f"https://{request.host}":
                raise web.HTTPForbidden()
            return access_response()
        data = await request.json()
        if not isinstance(data, dict) or not isinstance(data.get("token"), str):
            raise web.HTTPForbidden()
        if (not data["token"] and request.headers.get("Origin") == f"https://{request.host}"
                and request.cookies.get("pico_video") == token):
            return access_response()
        if not compare_digest(data["token"].encode(), token.encode()):
            raise web.HTTPForbidden()
        return access_response()

    async def control(request):
        nonlocal active_sessions, active_socket
        if (request.headers.get("Origin") != f"https://{request.host}"
                or (token is not None and request.cookies.get("pico_video") != token)):
            raise web.HTTPForbidden()
        if owner.locked():
            raise web.HTTPConflict(text="An operator session is active")
        async with owner:
            socket = web.WebSocketResponse(max_msg_size=1024, heartbeat=2.)
            await socket.prepare(request)
            sessions, tasks = {}, {}
            reconnectable_arms = set()
            reason = ""
            received = False
            try:
                first = await socket.receive(timeout=2.)
                if first.type != web.WSMsgType.TEXT:
                    return socket
                if first.data != CONTROL_START and first.data.split("/", 1)[0] == "start":
                    await socket.send_json({"error": "此页面已更新，请刷新后继续。"})
                    return socket
                waiting = first.data.startswith("wait/")
                if first.data not in (CONTROL_START, "home") and not waiting:
                    return socket
                route = None
                if waiting:
                    preset = recorder.presets.get(first.data.removeprefix("wait/"), {}) if recorder and profile is not None else {}
                    if not preset.get("waiting_route") or recorder.collection.status_snapshot()["episode_id"]:
                        await socket.send_json({"error": "没有固定等待路线，或上一条录像尚未结束和验收"})
                        return socket
                    from .pico_collection import waiting_stage

                    route = waiting_stage(preset)
                if first.data == "home":
                    if not home_available:
                        await socket.send_json({"error": "Calibrated zero requires both arms"})
                        return socket
                    if recorder is not None and recorder.collection.status_snapshot()["episode_id"]:
                        await socket.send_json({"error": "请先结束录制并完成验收"})
                        return socket
                    active_socket = socket
                    try:
                        session = calibrated_home_session(profile, allow_unreadable_mode=allow_unreadable_mode)
                        await return_home(socket, session)
                    except Exception as exc:
                        LOG.exception("PICO calibrated return failed")
                        if not socket.closed:
                            await socket.send_json({"error": str(exc)})
                    return socket
                if profile is None:
                    await socket.send_json({"error": "Offline smoke mode"})
                    return socket
                sessions = active_sessions = {side: InputSession() for side in sides}
                if route is not None:
                    sessions[route.side].preparation = route
                active_socket = socket
                def start_arm(side, session):
                    if recorder is not None:
                        session.observe = partial(recorder.observe, side)
                    task = asyncio.create_task(asyncio.to_thread(runners[side], session, profile, chains[side]))
                    tasks[task] = side

                for side, session in sessions.items():
                    start_arm(side, session)
                while tasks:
                    timeout = INPUT_TIMEOUT if received else FIRST_INPUT_TIMEOUT
                    incoming = asyncio.create_task(socket.receive(timeout=timeout))
                    try:
                        done, _ = await asyncio.wait(set(tasks) | {incoming}, return_when=asyncio.FIRST_COMPLETED)
                        for task in done.intersection(tasks):
                            side = tasks.pop(task)
                            session = sessions[side]
                            # Set the timeout reason even if the worker's first
                            # ready wait elapsed before it checked cancellation.
                            session.cancelled()
                            try:
                                await task
                            except InterruptedError:
                                if not session.stopped:
                                    raise
                            except ConnectionError as exc:
                                raise RuntimeError(f"{side}: {exc}") from exc
                            reason = session.stop_reason or "Control session ended"
                            session.stop(reason)
                            if recorder is not None:
                                recorder.set_tracking(name for name, current in sessions.items()
                                                       if (current.arm_ready.is_set() or current.preparation_sampling.is_set())
                                                       and not current.stopped)
                            if reason in INPUT_LOSS_REASONS and (session.preparation is None or session.arm_ready.is_set()):
                                reconnectable_arms.add(side)
                            elif session.preparation is not None and not session.arm_ready.is_set():
                                raise RuntimeError(reason)
                        if not tasks:
                            break
                        if incoming not in done:
                            continue
                        try:
                            message = incoming.result()
                        except TimeoutError:
                            reason = next((session.timeout_reason() for session in sessions.values()
                                           if not session.stopped and session.ready.is_set()),
                                          "No controller tracking")
                            break
                    finally:
                        incoming.cancel()
                        with suppress(asyncio.CancelledError, TimeoutError):
                            await incoming
                    if message.type != web.WSMsgType.TEXT or message.data == "stop":
                        reason = ""
                        break
                    if message.data.startswith(("correct/", "plan/")):
                        from .pico_collection import waiting_stage

                        parts = message.data.split("/", 2)
                        planned = parts[0] == "plan"
                        destination = parts[1] if planned and len(parts) == 3 else "wait"
                        preset = recorder.presets.get(parts[-1], {}) if recorder else {}
                        status = "无法微调等待位"
                        requests = {}
                        if preset and not recorder.collection.status_snapshot()["episode_id"]:
                            try:
                                if planned and preset.get("return_table") and destination in ("home", "wait"):
                                    ready = preset.get("waiting_pose_rad", {})
                                    for side in sessions if destination == "home" else ready:
                                        target = ready.get(side)
                                        route = preset.get("waiting_route", {}) if target else {}
                                        landmarks = tuple(tuple(waypoint["joints_rad"]) for waypoint in route.get("waypoints", []))
                                        if target:
                                            landmarks += (tuple(target[:7]), (0.,) * 7)
                                        requests[side] = TableReturn(
                                            preset["return_table"], side,
                                            (0.,) * 7 if destination == "home" else tuple(target[:7]),
                                            0. if destination == "home" else target[7], landmarks,
                                            home=destination == "home")
                                elif not planned and preset.get("waiting_route"):
                                    correction = waiting_stage(preset, correction=True)
                                    requests = {correction.side: correction}
                            except (ValueError, KeyError):
                                requests = {}
                        if planned:
                            status = "返回请求暂不可用，请检查机械臂与录制状态"
                        with ExitStack() as stack:
                            targets = {side: sessions[side] for side in requests if side in sessions}
                            for target_session in targets.values():
                                stack.enter_context(target_session.lock)
                            if (targets and len(targets) == len(requests) and
                                    not any(current.correction_status for current in sessions.values()) and
                                    all(current.arm_ready.is_set() and not current.stopped for current in targets.values())):
                                for side, target_session in targets.items():
                                    target_session.cancel_correction.clear()
                                    target_session.correction_status = "running"
                                    target_session.correction = requests[side]
                                status = "running"
                        await socket.send_json({"correction": status})
                        continue
                    if message.data == "cancel-correction":
                        for session in sessions.values():
                            session.cancel_correction.set()
                        continue
                    samples = decode_samples(message.data, sides)
                    received = True
                    for side, sample in samples.items():
                        if side in reconnectable_arms and not sample[1] and not sample[2]:
                            sessions[side] = InputSession()
                            reconnectable_arms.remove(side)
                            start_arm(side, sessions[side])
                        sessions[side].submit(*sample)
                    if recorder is not None:
                        recorder.set_tracking(side for side, session in sessions.items()
                                               if (session.arm_ready.is_set() or session.preparation_sampling.is_set())
                                               and not session.stopped)
                    reply = {"arms": {
                        side: session.stop_reason or "stopped" if session.stopped else
                        "ready" if session.arm_ready.is_set() else
                        "starting" if session.ready.is_set() else "waiting"
                        for side, session in sessions.items()
                    }}
                    with ExitStack() as stack:
                        for session in sessions.values():
                            stack.enter_context(session.lock)
                        results = [session.correction_status for session in sessions.values() if session.correction_status]
                        if results and "running" not in results:
                            reply["correction"] = next((result for result in results
                                                        if result not in ("已回零", "已到等待位")), results[0])
                            for session in sessions.values():
                                session.correction_status = None
                    await socket.send_json(reply)
            except ConnectionError:
                pass
            except Exception as exc:
                reason = "Control error"
                LOG.warning("PICO session stopped: %s", exc)
                if not socket.closed:
                    await socket.send_json({"error": str(exc)})
            finally:
                if recorder is not None and sessions:
                    recorder.set_tracking(())
                for session in sessions.values():
                    session.stop(reason)
                for task in tasks:
                    try:
                        await task
                    except InterruptedError:
                        pass
                    except Exception:
                        LOG.exception("Classic session cleanup or tracking failed")
                        reason = "Control error"
                if reason:
                    LOG.info("PICO session ended: %s", reason)
                active_sessions, active_socket = {}, None
                code = RECONNECT_CODE if reason in INPUT_LOSS_REASONS else 1011 if reason == "Control error" else 1000
                await socket.close(code=code, message=reason.encode())
            return socket

    async def shutdown(_app):
        if recorder is not None:
            recorder.set_tracking(())
        for session in active_sessions.values():
            session.stop()
        if active_socket is not None:
            await active_socket.close(code=1001)

    app = web.Application(client_max_size=4096)
    app.on_shutdown.append(shutdown)
    app.add_routes([web.get("/", index), web.get("/pico-windows.js", windows), web.post("/access", access),
                    web.get("/input", control), web.get("/video", video),
                    web.get("/video/{name}", video)])
    if recorder is not None:
        recorder.add_routes(app, token, passwordless)
    return app


def configure(parser):
    parser.add_argument("--profile", type=Path, help="PICO startup JSON profile")
    parser.add_argument("--ik-profile", type=Path)
    parser.add_argument("--cert", type=Path)
    parser.add_argument("--key", type=Path)
    access = parser.add_mutually_exclusive_group()
    access.add_argument("--token-file", type=Path)
    access.add_argument("--passwordless", action="store_true",
                        help="Run without a connection password on an isolated lab network")
    parser.add_argument("--allow-unreadable-mode", action="store_true",
                        help="Explicit MIT trial when RID10 readback times out")
    parser.add_argument("--camera", help="Linux V4L2 device for the head camera")
    parser.add_argument("--left-wrist-camera", help="Linux V4L2 device for the left wrist camera")
    parser.add_argument("--right-wrist-camera", help="Linux V4L2 device for the right wrist camera")
    parser.add_argument("--collection-profile", type=Path,
                          help="Own acquisition devices and enable recording on the PICO page")
    parser.add_argument("--recording-presets", type=Path,
                        help="JSON file defining named tasks and the streams to save")
    parser.add_argument("--task", type=Path, help="Select a task JSON for this run")
    parser.add_argument("--host")
    parser.add_argument("--port", type=int)
    parser.add_argument("--smoke", action="store_true", help="Check installation without opening devices")


def startup_options(args, data=None):
    paths = ("config", "ik_profile", "cert", "key", "token_file", "collection_profile", "recording_presets")
    switches = ("passwordless", "allow_unreadable_mode")
    strings = ("host", "camera", "left_wrist_camera", "right_wrist_camera")
    options = (*paths, *switches, *strings, "port")
    values = vars(args).copy()
    if args.profile is not None:
        if any(values.get(name) is not None for name in (*paths, *strings, "port")) or any(
                values.get(name) for name in switches):
            raise ValueError("--profile cannot be combined with individual startup options")
        path = args.profile.expanduser().resolve()
        if data is None:
            data = json.loads(path.read_text(encoding="utf-8"))
        if not isinstance(data, dict):
            raise ValueError("PICO startup profile must be a JSON object")
        if unknown := data.keys() - set(options):
            raise ValueError(f"Unknown PICO startup options: {', '.join(sorted(unknown))}")
        for name, value in data.items():
            if name in paths or name in strings:
                if not isinstance(value, str) or not value.strip():
                    raise ValueError(f"{name} must be a non-empty string")
                if name in paths:
                    value = (path.parent / Path(value).expanduser()).resolve()
            elif name in switches and type(value) is not bool:
                raise ValueError(f"{name} must be a JSON boolean")
            values[name] = value
    task = values.get("task")
    if task is not None:
        if args.recording_presets is not None:
            raise ValueError("Choose --task or --recording-presets, not both")
        if values["collection_profile"] is None:
            raise ValueError("--task requires a collection profile")
        values["recording_presets"] = task.expanduser().resolve()
    if values["host"] is None:
        values["host"] = "127.0.0.1"
    if values["port"] is None:
        values["port"] = 8443
    if type(values["port"]) is not int or not 1 <= values["port"] <= 65535:
        raise ValueError("port must be an integer between 1 and 65535")
    if values["token_file"] and values["passwordless"]:
        raise ValueError("Choose token_file or passwordless, not both")
    return Namespace(**values)


def launch(args):
    if args.profile is not None:
        source = args.profile.expanduser().resolve()
        data = json.loads(source.read_text(encoding="utf-8"))
        if isinstance(data, dict) and data.get("schema") in ("openarm.deployment/1", "openarm.pico-deployment/1"):
            from .pico_deployment import deployment_options

            with deployment_options(data, source) as path:
                return serve_classic(startup_options(Namespace(**{**vars(args), "profile": path})))
        return serve_classic(startup_options(args, data))
    return serve_classic(startup_options(args))


def serve_classic(args):
    import ssl
    from aiohttp import web

    recording_presets = None
    if args.recording_presets is not None:
        from .pico_collection import load_presets

        recording_presets = load_presets(args.recording_presets)
        if args.task is not None and (not isinstance(recording_presets, dict) or len(recording_presets) != 1):
            raise ValueError("--task must describe exactly one task")
    if args.collection_profile is not None:
        from openarm_collection.video_archive import check_video_tools

        check_video_tools()
    if args.smoke:
        app = application()
        assert any(route.resource.canonical == "/input" for route in app.router.routes())
        assert files("openarm_runtime").joinpath("static/pico-classic.html").is_file()
        if sys.platform == "linux":
            import cv2, daqp, pink, pinocchio  # noqa: F401
            from scipy.spatial.transform import Rotation  # noqa: F401
        if args.ik_profile is not None:
            load_arms(args.ik_profile)
        print("PICO Classic integration import and routes OK; no devices opened")
        return
    if not all((args.config, args.ik_profile, args.cert, args.key)):
        raise ValueError("Set --config, --ik-profile, --cert, and --key")
    if not (args.token_file or args.passwordless):
        raise ValueError("Choose --token-file or --passwordless")
    if sys.platform != "linux":
        raise ValueError("Classic CAN teleoperation requires Linux; use --smoke for offline validation")
    profile = Profile.load(args.config)
    if not profile.mapping_verified:
        raise ValueError("Verify the Classic motor-to-joint mapping first")
    arms, runners = load_arms(args.ik_profile, allow_unreadable_mode=args.allow_unreadable_mode)
    for side in arms:
        profile.make_gravity(side, required=True)
    token = None
    if args.token_file:
        token = args.token_file.read_text().strip()
        if len(token) < 24 or not token.isascii() or not all(c.isalnum() or c in "-_" for c in token):
            raise ValueError("Use a random URL-safe token of at least 24 characters")
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    context.load_cert_chain(args.cert, args.key)
    logging.basicConfig(level=logging.INFO)
    cameras = {name: path for name, path in (
        ("head", args.camera), ("left", args.left_wrist_camera), ("right", args.right_wrist_camera)
    ) if path}
    def serve(collection=None):
        web.run_app(application(profile, arms, token=token, cameras=cameras, runner=runners,
                                passwordless=args.passwordless, collection=collection,
                                recording_presets=recording_presets, select_task=args.task is not None,
                                allow_unreadable_mode=args.allow_unreadable_mode),
                    host=args.host, port=args.port, ssl_context=context)

    if args.collection_profile is None:
        if args.recording_presets is not None:
            raise ValueError("--recording-presets requires --collection-profile")
        serve()
        return
    if cameras:
        raise ValueError("In collection mode, configure cameras only in the collection video profile")
    from openarm_collection.sources import configured
    from dataclasses import asdict

    with configured(args.collection_profile, compress_rgb=True) as collection:
        collection.context.update(follower_profile=asdict(profile),
                                  ik_profile=json.loads(args.ik_profile.read_text()))
        serve(collection)

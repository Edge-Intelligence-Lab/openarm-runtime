"""Recording panel for the existing PICO control and capture owners."""

import asyncio
from hmac import compare_digest
from importlib.resources import files
import json
import math
from pathlib import Path

from .joints import JOINT_LIMITS


class PicoCollection:
    def __init__(self, collection, sides, presets=None, *, select_task=False):
        self.collection = collection
        self.tracking = set()
        self.generations = dict.fromkeys(sides, 0)
        self.cameras = {}
        for view, names in (("head", ("head",)), ("left", ("left", "left_wrist")),
                            ("right", ("right", "right_wrist"))):
            for name in names:
                stream = f"camera/{name}"
                if collection.streams.get(stream, {}).get("encoding") == "bgr8":
                    self.cameras[view] = stream
                    break
        from . import __version__

        collection.context.update(input_source="pico", runtime_version=__version__, sides=list(sides),
                                  joint_order=[f"{side}/j{i}" for side in sides for i in range(1, 9)])
        for side in sides:
            collection.register(f"robot/{side}", encoding="mit_exchange",
                                timestamp_semantics="dispatch_started")
        self.presets = validate_presets(presets, collection.streams)
        if select_task and len(self.presets) != 1:
            raise ValueError("--task must describe exactly one task")
        self.default_preset = next(iter(self.presets)) if select_task else None

    def observe(self, side, event):
        self.collection.emit(f"robot/{side}", event["dispatch_started_at"], event)

    def set_tracking(self, sides):
        collection = self.collection
        sides = set(sides)
        with collection.lock:
            lost = self.tracking.difference(sides)
            for side in lost:
                self.generations[side] += 1
            episode = collection.episode
            if episode is not None and not episode.stop.is_set() and any(
                    f"robot/{side}" in episode.manifest["streams"] for side in lost):
                episode.fail("参与录制的机械臂控制中断")
            self.tracking = sides
            collection.ready = bool(sides)

    def start(self, key):
        if key not in self.presets:
            raise ValueError("请先选择录制预设")
        preset = self.presets[key]
        sides = [name.split("/")[1] for name in preset["streams"] if name.startswith("robot/")]
        with self.collection.lock:
            if not self.tracking.issuperset(sides):
                raise RuntimeError("等待预设中的机械臂就绪")
            generations = [self.generations[side] for side in sides]
        self.collection.start(preset["task"], streams=preset["streams"], context={
            "preset": key, "sides": sides,
            "joint_order": [f"{side}/j{i}" for side in sides for i in range(1, 9)],
            **({"waiting_pose_rad": preset["waiting_pose_rad"]} if "waiting_pose_rad" in preset else {}),
        })
        with self.collection.lock:
            if generations != [self.generations[side] for side in sides] and self.collection.episode is not None:
                self.collection.episode.fail("参与录制的机械臂控制中断")

    async def video(self, request, name, token):
        from aiohttp import web

        if name not in self.cameras or not authenticated(request, token):
            raise web.HTTPNotFound()
        import cv2

        stream = self.cameras[name]

        def encode(frame):
            image = frame.image
            height, width = image.shape[:2]
            limit = 640 if name == "head" else 480
            if width > limit:
                image = cv2.resize(image, (limit, round(height * limit / width)), interpolation=cv2.INTER_AREA)
            ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 75])
            return encoded.tobytes() if ok else None

        response = web.StreamResponse(headers={"Content-Type": "multipart/x-mixed-replace; boundary=frame",
                                               "Cache-Control": "no-store"})
        await response.prepare(request)
        previous = None
        try:
            while request.transport is not None and not request.transport.is_closing():
                latest = self.collection.previews.get(stream)
                if latest is not None and latest[1] != previous:
                    frame, previous = latest
                    encoded = await asyncio.to_thread(encode, frame)
                    if encoded is not None:
                        await response.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + encoded + b"\r\n")
                await asyncio.sleep(1 / (12 if name == "head" else 8))
        except ConnectionError:
            pass
        return response

    def add_routes(self, app, token, passwordless):
        from aiohttp import web

        page = files("openarm_runtime").joinpath("static/pico-record.html").read_text(encoding="utf-8")
        if passwordless:
            page = page.replace("<body>", "<body data-passwordless>", 1)
        headers = {"Cache-Control": "no-store"}
        commands = asyncio.Lock()

        async def panel(_request):
            return web.Response(text=page, content_type="text/html", headers=headers)

        async def status(request):
            if not authenticated(request, token):
                raise web.HTTPForbidden()
            with self.collection.lock:
                snapshot = self.collection.status_snapshot()
                tracking = sorted(self.tracking)
                episode = self.collection.episode
                counts = {}
                if episode is not None:
                    with episode.lock:
                        counts = {name: episode.stats.get(name, {}).get("count", 0)
                                  for name in episode.manifest["streams"]}
            return web.json_response({**snapshot, "tracking": tracking,
                                      "presets": self.presets, "default_preset": self.default_preset,
                                      "sample_counts": counts}, headers=headers)

        async def command(request):
            if (not authenticated(request, token)
                    or request.headers.get("Origin") != f"https://{request.host}"):
                raise web.HTTPForbidden()
            try:
                data = await request.json()
                if not isinstance(data, dict):
                    raise ValueError("无效的录制请求")
                action = request.match_info["action"]
                async with commands:
                    if action == "start":
                        await asyncio.to_thread(self.start, text(data, "preset", 100))
                    else:
                        current = self.collection.status_snapshot()
                        if not current["episode_id"] or data.get("episode_id") != current["episode_id"]:
                            raise RuntimeError("片段已变更，请查看最新状态")
                        if action == "finish":
                            await asyncio.to_thread(self.collection.finish)
                        elif action == "review":
                            accepted = data.get("accepted")
                            if type(accepted) is not bool:
                                raise ValueError("请选择保存或弃用")
                            await asyncio.to_thread(self.collection.review, text(data, "outcome", 20),
                                                    accepted, text(data, "note", 500))
                        else:
                            raise web.HTTPNotFound()
            except (ValueError, RuntimeError) as exc:
                return web.json_response({"error": str(exc)}, status=409, headers=headers)
            return await status(request)

        async def history(request):
            if not authenticated(request, token):
                raise web.HTTPForbidden()
            key = request.query.get("preset", "")
            if key and key not in self.presets:
                raise web.HTTPBadRequest()
            data = await asyncio.to_thread(episode_history, self.collection.root, key, self.presets.get(key))
            return web.json_response(data, headers=headers)

        async def sensor_preview(request):
            if not authenticated(request, token):
                raise web.HTTPForbidden()
            preset = self.presets.get(request.query.get("preset"), {})
            names = [name for group in preset.get("preview", {}).values() for name in group.get("tactile", [])]
            if not names:
                return web.json_response({}, headers=headers)
            from time import monotonic
            from paxini_sdk.sensor_registry import load_points
            from openarm_tactile.source import SENSOR

            now = monotonic()
            values = {}
            for name in names:
                sample = self.collection.tactile_preview.get(name)
                if sample is not None and 0 <= now - sample[0] <= self.collection.streams[name]["max_age_s"]:
                    values[name] = sample[1]
            return web.json_response(dict(points=[list(point) for point in load_points(SENSOR)], values=values),
                                     headers=headers)

        app.add_routes([web.get("/record/panel", panel), web.get("/record/status", status),
                        web.get("/record/history", history),
                        web.get("/record/sensor-preview", sensor_preview),
                        web.post("/record/{action}", command)])


def authenticated(request, token):
    return token is None or compare_digest(request.cookies.get("pico_video", "").encode(), token.encode())


def episode_history(root, key, preset):
    """List finalized episodes from metadata only; never read their payloads."""
    totals = dict(success=0, failure=0, interrupted=0, pending=0, discarded=0, incomplete=0)
    episodes = []
    for path in Path(root).iterdir():
        if not path.is_dir() or path.is_symlink():
            continue
        try:
            manifest = json.loads((path / "manifest.json").read_text())
            state = manifest["state"]
            if manifest.get("schema") != "openarm.collection/1" or state not in ("review", "incomplete"):
                continue
            meta = manifest["metadata"]
            task = meta.get("task", "")
            if preset and (meta.get("preset") != key if meta.get("preset") else task != preset["task"]):
                continue
            try:
                review = json.loads((path / "review.json").read_text())
            except FileNotFoundError:
                review = None
            if state == "incomplete":
                outcome = "incomplete"
            elif review is None:
                outcome = "pending"
            elif review.get("accepted") is True and review.get("outcome") in ("success", "failure", "interrupted"):
                outcome = review["outcome"]
            else:
                outcome = "discarded"
            timestamp = manifest["wall_time_ns"] // 1_000_000
            duration = manifest["ended_at"] - manifest["started_at"]
            if not math.isfinite(duration):
                continue
        except (OSError, ValueError, KeyError, TypeError, AttributeError):
            continue
        totals[outcome] += 1
        episodes.append(dict(id=path.name, task=task, outcome=outcome,
                             timestamp_ms=timestamp, duration_s=duration))
    episodes.sort(key=lambda entry: (entry["timestamp_ms"], entry["id"]), reverse=True)
    return dict(total=sum(totals.values()), counts=totals, episodes=episodes[:10])


def load_presets(path):
    data = json.loads(path.read_text(encoding="utf-8"))
    if isinstance(data, dict) and isinstance(data.get("task"), str):
        return {path.stem: data}
    return data


def validate_presets(presets, available):
    if presets is None:
        return {}
    if not isinstance(presets, dict):
        raise ValueError("Recording presets must be a JSON object")
    result = {}
    for key, preset in presets.items():
        required = {"task", "streams"}
        if (not key.strip() or len(key) > 100 or not isinstance(preset, dict)
                or not required <= preset.keys()
                or preset.keys() - required - {"waiting_pose_rad", "waiting_route", "preview", "return_table"}):
            raise ValueError(f"Invalid recording preset: {key}")
        task = text(preset, "task", 200)
        streams = preset["streams"]
        if (not task or not isinstance(streams, list)
                or any(not isinstance(name, str) or name not in available for name in streams)
                or len(set(streams)) != len(streams)
                or not any(name.startswith("robot/") for name in streams)):
            raise ValueError(f"Preset {key} requires configured, unique streams and at least one arm: {streams}")
        result[key] = {"task": task, "streams": streams}
        if "preview" in preset:
            result[key]["preview"] = validate_preview(key, preset["preview"], streams, available)
        if "waiting_pose_rad" in preset:
            pose = preset["waiting_pose_rad"]
            arms = {name.split("/")[1] for name in streams if name.startswith("robot/")}
            if not isinstance(pose, dict) or pose.keys() != arms:
                raise ValueError(f"Preset {key}: waiting pose must cover the recorded arms")
            for side, joints in pose.items():
                if (not isinstance(joints, list) or len(joints) != 8
                        or any(type(q) not in (int, float) or not math.radians(lo) <= q <= math.radians(hi)
                               for q, (lo, hi) in zip(joints, JOINT_LIMITS[side]))):
                    raise ValueError(f"Preset {key}: {side} waiting pose must contain eight bounded motor angles in radians")
            result[key]["waiting_pose_rad"] = pose
        if "waiting_route" in preset:
            waiting_stage(preset)
            result[key]["waiting_route"] = preset["waiting_route"]
        if "return_table" in preset:
            from .table_return import validate_table

            result[key]["return_table"] = validate_table(preset["return_table"])
    return result


def validate_preview(key, preview, streams, available):
    """Validate preview groups independently of recording stream order."""
    if not isinstance(preview, dict) or not preview or preview.keys() - {"left", "center", "right"}:
        raise ValueError(f"Preset {key}: preview must define left, center or right groups")
    used = set()
    for position, group in preview.items():
        if not isinstance(group, dict) or not group or group.keys() - {"camera", "tactile"}:
            raise ValueError(f"Preset {key}: invalid preview group {position}")
        tactile = group.get("tactile", [])
        if not isinstance(tactile, list) or ("tactile" in group and not tactile):
            raise ValueError(f"Preset {key}: preview tactile must list streams in display order")
        entries = [("tactile/", "xyz_counts", name) for name in tactile]
        if "camera" in group:
            entries.append(("camera/", "bgr8", group["camera"]))
        for prefix, encoding, name in entries:
            if (not isinstance(name, str) or not name.startswith(prefix) or name not in streams
                    or available[name].get("encoding") != encoding or name in used):
                raise ValueError(f"Preset {key}: invalid or duplicate preview stream {name!r}")
            used.add(name)
    return preview


def waiting_stage(preset, *, correction=False):
    from openarm_policy.preparation import FixedJointPreparation

    pose = preset.get("waiting_pose_rad", {})
    route = preset.get("waiting_route")
    required = {"start_reference_rad", "start_tolerance_rad", "waypoints"}
    tuning = {"velocity_rad_s", "gripper_velocity_rad_s", "settle_tolerance_rad", "ready_correction_rad"}
    if (len(pose) != 1 or not isinstance(route, dict)
            or not required <= route.keys() or route.keys() - required - tuning - {"continuous"}
            or route["start_reference_rad"] is None
            or not isinstance(route["waypoints"], list) or not route["waypoints"]):
        raise ValueError("Waiting position requires a fixed single-arm route and a start region")
    side, joints = next(iter(pose.items()))
    correction_limit = route.get("ready_correction_rad")
    if correction and correction_limit is None:
        raise ValueError("此任务未配置等待位微调")
    intermediates = [] if correction else route["waypoints"]
    continuous = route.get("continuous", False)
    if type(continuous) is not bool:
        raise ValueError("Waiting route continuous must be a boolean")
    stage = FixedJointPreparation(
        side, [*intermediates, {"name": "task_ready", "joints_rad": joints[:7]},
               {"name": "ready_gripper", "joints_rad": joints[:7], "gripper_rad": joints[7]}],
        start_reference_rad=joints[:7] if correction else route["start_reference_rad"],
        start_tolerance_rad=correction_limit if correction else route["start_tolerance_rad"],
        continuous_prefix=len(intermediates) + 1 if continuous and not correction else 0,
        **({"velocity_rad_s": .30, "gripper_velocity_rad_s": .30, "settle_tolerance_rad": math.radians(3)}
           | {key: route[key] for key in tuning if key in route}),
    )
    return stage


def text(data, key, limit):
    value = data.get(key, "")
    if not isinstance(value, str) or len(value) > limit:
        raise ValueError(f"无效的字段：{key}")
    return value.strip()

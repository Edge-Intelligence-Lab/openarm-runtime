"""Plan bounded joint-space returns around the task's nominal tabletop."""
from collections import deque
from dataclasses import dataclass
import math

from .cartesian import vector

DEFAULT_RETURN_VELOCITY = math.radians(10)
MAX_RETURN_VELOCITY = math.radians(30)


class NoTableRoute(ValueError):
    pass


@dataclass(frozen=True)
class TableReturn:
    table: dict
    side: str
    goal: tuple
    gripper: float | None
    landmarks: tuple
    home: bool = False


def validate_table(table):
    required = {"center_m", "half_size_m", "tool_length_m"}
    if not isinstance(table, dict) or not required <= table.keys() or table.keys() - required - {"velocity_rad_s"}:
        raise ValueError("Table return requires center_m, half_size_m and tool_length_m")
    vector(table["center_m"], 3, "table center")
    vector(table["half_size_m"], 3, "table half size", positive=True)
    length = vector([table["tool_length_m"]], 1, "tool length", positive=True)[0]
    if length > .3:
        raise ValueError("Table return tool length exceeds 0.3 m")
    speed = vector([table.get("velocity_rad_s", DEFAULT_RETURN_VELOCITY)], 1,
                   "table return velocity", positive=True)[0]
    if speed > MAX_RETURN_VELOCITY:
        raise ValueError("Table return velocity exceeds 30 deg/s")
    return table


def plan_table_return(request, chain, start, limits, cancelled=lambda: False, *, blend=None):
    import numpy as np
    import pinocchio as pin

    model, data = chain.model, chain.model.createData()
    joint_ids = [model.getJointId(name) for name in chain.metadata["joints"]]
    frame_id = model.getFrameId(chain.frame)
    center = np.asarray(request.table["center_m"])
    # Conservative bounding box expansion around the approximate link centerlines.
    half = np.asarray(request.table["half_size_m"]) + .038
    lower, upper = center - half, center + half
    sign = 1 if request.side == "left" else -1

    def clear(angles):
        pin.framesForwardKinematics(model, data, chain.configuration(angles))
        end = data.oMf[frame_id] * chain.tcp
        tip = end.translation - end.rotation[:, 2] * request.table["tool_length_m"]
        points = np.array([data.oMi[i].translation for i in joint_ids] + [end.translation, tip])
        # Independent returns stay in their own arm's half of the workspace.
        if (points[2:, 1] * sign < .045).any():
            return False
        a, delta = points[:-1], np.diff(points, axis=0)
        stationary = np.abs(delta) < 1e-9
        outside = (a < lower) | (a > upper)
        safe_delta = np.where(stationary, 1., delta)
        lo, hi = (lower - a) / safe_delta, (upper - a) / safe_delta
        enter = np.where(stationary, -np.inf, np.minimum(lo, hi)).max(axis=1)
        leave = np.where(stationary, np.inf, np.maximum(lo, hi)).min(axis=1)
        hit = ~np.any(stationary & outside, axis=1) & (np.maximum(enter, 0.) <= np.minimum(leave, 1.))
        return not hit.any()

    def connects(a, b):
        count = max(1, math.ceil(float(np.max(np.abs(b - a))) / .04))
        return not cancelled() and all(not cancelled() and clear(a + i / count * (b - a))
                                       for i in range(1, count))

    def allowed(q):
        return np.all(limits[:, 0] <= q) and np.all(q <= limits[:, 1]) and clear(q)

    ends = [np.asarray(start), np.asarray(request.goal)]
    if not all(allowed(q) for q in ends):
        raise NoTableRoute("当前位置或目标没有足够的桌面／双臂净空")
    if connects(*ends) and not cancelled():
        return [tuple(float(q) for q in ends[1])], False

    # Frozen preparation waypoints provide a reproducible corridor around the table.
    # Add bounded detour samples near the current pose and along the corridor.
    anchors = [np.asarray(q) for q in request.landmarks]
    rng = np.random.default_rng(42)
    samples = [q + rng.normal(0, .32, size=7) for q in (ends + anchors) for _ in range(5)]
    nodes = ends + [q for q in anchors + samples if allowed(q)]
    queue = deque([0])
    parent = {0: None}
    fallback = None
    while queue and not cancelled():
        index = queue.popleft()
        candidates = sorted((k for k in range(len(nodes)) if k not in parent),
                            key=lambda k: (k != 1, np.linalg.norm(nodes[k] - nodes[index])))
        for k in candidates[:16]:
            if not connects(nodes[index], nodes[k]):
                continue
            if k == 1:
                path = [tuple(float(q) for q in nodes[1])]
                previous = index
                while previous:
                    path.append(tuple(float(q) for q in nodes[previous]))
                    previous = parent[previous]
                if len(path) > 31:
                    continue
                path.reverse()
                if blend is None:
                    return path, False
                # Check the actual smoothed geometry, not just its waypoint chords.
                # A curve may cut inside an otherwise collision-free corner.
                curve, times, duration_s, speed = blend(path)
                count = max(1, math.ceil(duration_s * speed / .02))
                knots = np.unique(np.r_[times, np.linspace(0., times[-1], count + 1)])
                moving_at_corners = np.all(np.max(np.abs(curve(times[1:-1], 1)[:, :7]), axis=1) > 1e-6)
                smooth = moving_at_corners and all(not cancelled() and allowed(q[:7]) for q in curve(knots))
                if smooth:
                    return path, True
                if fallback is None:
                    fallback = path
                continue
            parent[k] = index
            queue.append(k)
    if fallback is not None:
        return fallback, False
    raise NoTableRoute("未找到可绕开桌面的返回路径，保持当前位置")

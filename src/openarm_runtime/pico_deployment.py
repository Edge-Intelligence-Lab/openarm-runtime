"""Adapt a single private deployment file to the existing runtime loaders."""

from contextlib import contextmanager
import json
from pathlib import Path
from tempfile import TemporaryDirectory


def write_json(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


@contextmanager
def deployment_options(data, source):
    if source.stat().st_mode & 0o077:
        raise ValueError("PICO deployment contains credentials; set file permissions to 600")
    if data.get("schema") == "openarm.deployment/1":
        data = dict(data)
        pico = data.pop("pico", None)
        if not isinstance(pico, dict) or pico.keys() - {"tls", "host", "port", "passwordless"}:
            raise ValueError("Invalid pico section in OpenArm deployment")
        if data.keys() & {"tls", "host", "port", "passwordless"}:
            raise ValueError("Put PICO listener and TLS options inside the pico section")
        data.update(pico)
        if isinstance(pico.get("tls"), dict):
            data.setdefault("passwordless", "token" not in pico["tls"])
    required = {"config", "ik_profile", "gravity_profiles", "tls"}
    optional = {"runtime_python", "can_service", "host", "port", "allow_unreadable_mode", "passwordless",
                "collection_profile", "recording_presets", "task_profile"}
    if not required <= data.keys() or data.keys() - required - optional - {"schema"}:
        raise ValueError("Invalid PICO deployment fields")
    options = {key: data[key] for key in ("host", "port", "allow_unreadable_mode", "passwordless") if key in data}

    def resolved(value):
        path = Path(value).expanduser()
        return str(path if path.is_absolute() else source.parent / path)

    with TemporaryDirectory(prefix="openarm-pico-") as directory:
        root = Path(directory)

        def stage(name, value):
            path = root / f"{name}.json"
            write_json(path, value)
            return str(path)

        config = dict(data["config"])
        gravity = {}
        for side, profile in data["gravity_profiles"].items():
            if side not in ("left", "right"):
                raise ValueError("Gravity profile side must be left or right")
            gravity[side] = stage(f"gravity-{side}", {**profile, "urdf": resolved(profile["urdf"])})
        config["gravity"] = gravity
        options["config"] = stage("classic", config)
        ik = data["ik_profile"]
        options["ik_profile"] = stage("ik", {
            side: {**arm, "urdf": resolved(arm["urdf"])} for side, arm in ik.items()
        })
        tls = data["tls"]
        if not isinstance(tls, dict) or not {"cert", "key"} <= tls.keys() or tls.keys() - {"cert", "key", "token"}:
            raise ValueError("TLS must contain cert and key, with an optional connection token")
        for name, content in tls.items():
            if not isinstance(content, str) or not content.strip():
                raise ValueError(f"Invalid TLS field: {name}")
            path = root / name
            with path.open("x", encoding="utf-8") as file:
                file.write(content)
            path.chmod(0o600)
            options["token_file" if name == "token" else name] = str(path)

        if "collection_profile" in data:
            collection = dict(data["collection_profile"])
            collection["root"] = resolved(collection["root"])
            if "video_profile" in collection:
                raise ValueError("Embed cameras directly in collection_profile")
            if "cameras" in collection:
                cameras = collection.pop("cameras")
                for camera in cameras:
                    for key in ("device", "depth_helper"):
                        if camera.get(key):
                            camera[key] = resolved(camera[key])
                collection["video_profile"] = stage("video", {"cameras": cameras})
            for sensor in collection.get("tactile", {}).values():
                if sensor.get("device"):
                    sensor["device"] = resolved(sensor["device"])
            options["collection_profile"] = stage("collection", collection)
        if "task_profile" in data:
            if "recording_presets" in data:
                raise ValueError("Choose task_profile or recording_presets, not both")
            task = data["task_profile"]
            if not isinstance(task, str) or not task.strip():
                raise ValueError("task_profile must be a path")
            options["recording_presets"] = resolved(task)
        elif "recording_presets" in data:
            presets = data["recording_presets"]
            if isinstance(presets, str) and presets.strip():
                options["recording_presets"] = resolved(presets)
            elif isinstance(presets, dict):
                options["recording_presets"] = stage("presets", presets)
            else:
                raise ValueError("recording_presets must be a path or an inline task map")
        yield Path(stage("startup", options))

"""Launch a PICO deployment with its selected Python environment."""

import argparse
import json
import os
from pathlib import Path
import re
import subprocess
import sys


def ensure_can(deployment):
    service = deployment.get("can_service")
    if service is None:
        return
    if not isinstance(service, str) or not re.fullmatch(r"[A-Za-z0-9_.@-]+\.service", service):
        raise ValueError("can_service must be a systemd service name")
    interfaces = [deployment["config"][side] for side in ("left", "right")]

    def down_interfaces():
        down = []
        for interface in interfaces:
            status = subprocess.check_output(["ip", "-json", "link", "show", "dev", interface])
            if "UP" not in json.loads(status)[0]["flags"]:
                down.append(interface)
        return down

    down = down_interfaces()
    if down:
        print(f"Starting {service} for {', '.join(down)}", flush=True)
        subprocess.run(["sudo", "systemctl", "start", "--", service], check=True)
        if still_down := down_interfaces():
            raise RuntimeError(f"CAN still down after starting {service}: {', '.join(still_down)}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("deployment", type=Path)
    parser.add_argument("--task", type=Path, help="Task JSON to load for this run")
    parser.add_argument("--smoke", action="store_true")
    args = parser.parse_args()
    profile = args.deployment.expanduser().resolve()
    if profile.stat().st_mode & 0o077:
        parser.error("Set deployment file permissions to 600")
    deployment = json.loads(profile.read_text(encoding="utf-8"))
    if not isinstance(deployment, dict) or deployment.get("schema") not in (
            "openarm.deployment/1", "openarm.pico-deployment/1"):
        parser.error("Expected an openarm.deployment/1 file")
    if args.task is not None:
        args.task = args.task.expanduser().resolve()
        if not args.task.is_file():
            parser.error(f"Task file not found: {args.task}")
    if not args.smoke:
        try:
            ensure_can(deployment)
        except (OSError, ValueError, RuntimeError, subprocess.CalledProcessError) as exc:
            parser.error(f"CAN setup failed: {exc}")
    python = profile.parent / Path(deployment.get("runtime_python", sys.executable)).expanduser()
    source = Path(__file__).resolve().parents[2] / "src"
    env = {**os.environ, "PYTHONPATH": str(source)}
    command = [str(python), "-m", "openarm_runtime", "pico-classic", "--profile", str(profile)]
    if args.task is not None:
        command.extend(["--task", str(args.task)])
    if args.smoke:
        command.append("--smoke")
    os.execve(python, command, env)


if __name__ == "__main__":
    main()

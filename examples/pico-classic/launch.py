"""Launch a PICO deployment with its selected Python environment."""

import argparse
import json
import os
from pathlib import Path
import sys


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("deployment", type=Path)
    parser.add_argument("--smoke", action="store_true")
    args = parser.parse_args()
    profile = args.deployment.expanduser().resolve()
    if profile.stat().st_mode & 0o077:
        parser.error("Set deployment file permissions to 600")
    deployment = json.loads(profile.read_text(encoding="utf-8"))
    if not isinstance(deployment, dict) or deployment.get("schema") not in (
            "openarm.deployment/1", "openarm.pico-deployment/1"):
        parser.error("Expected an openarm.deployment/1 file")
    python = profile.parent / Path(deployment.get("runtime_python", sys.executable)).expanduser()
    source = Path(__file__).resolve().parents[2] / "src"
    env = {**os.environ, "PYTHONPATH": str(source)}
    command = [str(python), "-m", "openarm_runtime", "pico-classic", "--profile", str(profile)]
    if args.smoke:
        command.append("--smoke")
    os.execve(python, command, env)


if __name__ == "__main__":
    main()

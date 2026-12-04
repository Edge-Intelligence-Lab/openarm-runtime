"""Copy a finalized legacy episode to the video-backed archive format."""
from io import BytesIO
import hashlib
import json
import os
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory

from .recording import atomic_json, file_hash, inspect_episode
from .video_archive import VideoArchive, check_video_tools, video_specs


def compress_episode(source, output):
    import numpy as np

    source, output = Path(source).resolve(), Path(output).absolute()
    manifest = inspect_episode(source)
    if (manifest.get("schema") != "openarm.collection/1" or manifest["state"] != "review"
            or manifest.get("videos")):
        raise ValueError("Compression requires a finalized legacy episode")
    specs = video_specs(manifest["streams"])
    if not specs or output.exists() or output.resolve().is_relative_to(source):
        raise ValueError("Provide an episode with RGB streams and a new output directory outside it")
    check_video_tools()
    journal = source / "samples.jsonl"
    if file_hash(journal) != manifest["journal_sha256"]:
        raise ValueError("Journal checksum mismatch")
    output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix=".compress-", dir=output.parent) as stage:
        destination = Path(stage) / "episode"
        destination.mkdir()
        out_journal = destination / "samples.jsonl"
        with (VideoArchive(destination, specs) as video, journal.open() as rows,
              out_journal.open("x") as converted):
            for line in rows:
                record = json.loads(line)
                data, stream = record["data"], record["stream"]
                if isinstance(data, dict) and "array" in data:
                    array = (source / data["array"]).resolve()
                    if not array.is_relative_to(source):
                        raise ValueError("Array path outside episode")
                    payload = array.read_bytes()
                    if hashlib.sha256(payload).hexdigest() != data["sha256"]:
                        raise ValueError(f"Array checksum mismatch: {array.name}")
                    if stream in specs:
                        frame = np.load(BytesIO(payload), allow_pickle=False)
                        if list(frame.shape) != manifest["streams"][stream]["shape"] or frame.dtype != np.uint8:
                            raise ValueError(f"Invalid RGB frame: {stream}")
                        record["data"] = video.append(stream, frame)
                    else:
                        target = destination / array.relative_to(source)
                        target.parent.mkdir(parents=True, exist_ok=True)
                        target.write_bytes(payload)
                elif stream in specs:
                    raise ValueError(f"Missing RGB array: {stream}")
                converted.write(json.dumps(record, allow_nan=False, separators=(",", ":")) + "\n")
            converted.flush()
            os.fsync(converted.fileno())
            manifest["videos"] = video.finish()
        expected = {name: stat["count"] for name, stat in manifest["quality"]["streams"].items() if name in specs}
        if expected != {name: info["frames"] for name, info in manifest["videos"].items()}:
            raise ValueError("Source and encoded video frame counts differ")
        manifest["source_journal_sha256"] = manifest["journal_sha256"]
        manifest["journal_sha256"] = file_hash(out_journal)
        atomic_json(destination / "manifest.json", manifest)
        if (source / "review.json").exists():
            shutil.copyfile(source / "review.json", destination / "review.json")
        if output.exists():
            raise FileExistsError(output)
        destination.rename(output)
    return output

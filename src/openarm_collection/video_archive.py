"""One H.264 MP4 per RGB stream; the journal remains the acquisition clock."""
import json
import os
from pathlib import Path
import re
import shutil
import subprocess


def check_video_tools():
    if not all(shutil.which(tool) for tool in ("ffmpeg", "ffprobe")):
        raise RuntimeError("Compressed recording requires ffmpeg and ffprobe")
    encoders = subprocess.check_output(["ffmpeg", "-hide_banner", "-encoders"], text=True, timeout=5)
    if not re.search(r"(?m)^\s*V\S*\s+libx264\s", encoders):
        raise RuntimeError("Compressed recording requires FFmpeg with libx264")


def video_specs(streams):
    specs = {}
    for stream, spec in streams.items():
        if not stream.startswith("camera/") or spec.get("encoding") != "bgr8":
            continue
        name = stream.split("/", 1)[1]
        height, width, channels = spec["shape"]
        fps = spec.get("device", {}).get("fps")
        if (not re.fullmatch(r"[a-zA-Z0-9_-]+", name) or channels != 3 or
                any(type(n) is not int or n < 2 or n % 2 for n in (width, height)) or
                type(fps) not in (int, float) or not 1 <= fps <= 240):
            raise ValueError(f"Invalid H.264 stream name, dimensions or nominal fps: {stream}")
        specs[stream] = dict(path=f"videos/{name}.mp4", codec="h264", pixel_format="yuv420p",
                             crf=18, nominal_fps=fps)
    return specs


class VideoArchive:
    def __init__(self, root, specs):
        self.root = Path(root)
        self.specs = specs
        self.processes = {}
        self.counts = dict.fromkeys(specs, 0)

    def __enter__(self):
        return self

    def __exit__(self, *_):
        for process in self.processes.values():
            if process.poll() is None:
                process.kill()
            process.wait()
            process.stdin.close()

    def _temporary(self, stream):
        return (self.root / self.specs[stream]["path"]).with_suffix(".partial.mp4")

    def append(self, stream, frame):
        if stream not in self.processes:
            height, width, _ = frame.shape
            fps = self.specs[stream]["nominal_fps"]
            target = self._temporary(stream)
            target.parent.mkdir(exist_ok=True)
            self.processes[stream] = subprocess.Popen([
                "ffmpeg", "-nostdin", "-loglevel", "error", "-n", "-filter_threads", "1",
                "-f", "rawvideo", "-pixel_format", "bgr24", "-video_size", f"{width}x{height}",
                "-framerate", str(fps), "-i", "pipe:0", "-an", "-c:v", "libx264",
                "-threads", "2", "-preset", "veryfast", "-crf", "18", "-pix_fmt", "yuv420p",
                "-g", str(round(fps)), "-fps_mode", "passthrough", "-movflags", "+faststart", str(target),
            ], stdin=subprocess.PIPE, bufsize=0)
        import numpy as np

        process = self.processes[stream]
        payload = memoryview(np.ascontiguousarray(frame)).cast("B")
        while payload:
            written = process.stdin.write(payload)
            if not written:
                raise OSError(f"Cannot feed video encoder: {stream}")
            payload = payload[written:]
        index = self.counts[stream]
        self.counts[stream] += 1
        return dict(video_frame=index)

    def finish(self):
        from .recording import file_hash

        for process in self.processes.values():
            process.stdin.close()
        result = {}
        for stream, process in self.processes.items():
            temporary = self._temporary(stream)
            if process.wait(timeout=20):
                raise RuntimeError(f"Video encoding failed: {stream}")
            probe = subprocess.check_output([
                "ffprobe", "-v", "error", "-select_streams", "v:0",
                "-show_entries", "stream=codec_name,nb_frames", "-of", "json", str(temporary),
            ], text=True, timeout=10)
            info = json.loads(probe)["streams"][0]
            count = self.counts[stream]
            if info["codec_name"] != "h264" or int(info["nb_frames"]) != count:
                raise RuntimeError(f"Video frame count or codec mismatch: {stream}")
            with temporary.open("rb") as file:
                os.fsync(file.fileno())
            spec = self.specs[stream]
            os.replace(temporary, self.root / spec["path"])
            result[stream] = dict(spec, frames=count, sha256=file_hash(self.root / spec["path"]))
        return result


class VideoFrames:
    """Decode each stream sequentially while alignment skips or repeats source frames."""
    def __init__(self, root, manifest):
        self.root = Path(root).resolve()
        self.manifest = manifest
        self.readers = {}
        self.last = {}

    def __enter__(self):
        return self

    def __exit__(self, *_):
        for reader in self.readers.values():
            reader.release()

    def read(self, stream, index):
        if stream not in self.readers:
            import cv2

            source = (self.root / self.manifest["videos"][stream]["path"]).resolve()
            if not source.is_relative_to(self.root):
                raise ValueError("Video path outside episode")
            reader = cv2.VideoCapture(str(source))
            if not reader.isOpened():
                reader.release()
                raise ValueError(f"Cannot open video: {stream}")
            self.readers[stream] = reader
        reader = self.readers[stream]
        previous, frame = self.last.get(stream, (-1, None))
        if index < previous:
            raise ValueError(f"Video decode order regressed: {stream}")
        if index > previous:
            for _ in range(index - previous):
                if not reader.grab():
                    raise ValueError(f"Missing video frame: {stream} #{index}")
            ok, frame = reader.retrieve()
            if not ok or list(frame.shape) != self.manifest["streams"][stream]["shape"] or str(frame.dtype) != "uint8":
                raise ValueError(f"Invalid video frame: {stream} #{index}")
            self.last[stream] = index, frame
        return frame

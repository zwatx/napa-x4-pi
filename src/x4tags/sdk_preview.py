"""Decode X4 SDK preview packets and measure dual-fisheye AprilTag detection."""

import argparse
import csv
import hashlib
import json
import os
import re
import select
import struct
import subprocess
from contextlib import contextmanager, nullcontext
from pathlib import Path
from tempfile import TemporaryDirectory
from time import monotonic, monotonic_ns

import numpy as np
from napa_vision import NapaDetector

HERE = Path(__file__).resolve().parent
FRAME_HEADER = struct.Struct("<qqq")
START = re.compile(rb"\x00\x00(?:\x00)?\x01")


def slice_is_ip(nal):
    """Check both unsigned Exp-Golomb fields at the start of a slice header."""
    head = nal[1:32].replace(b"\x00\x00\x03", b"\x00\x00")
    bits = "".join(f"{value:08b}" for value in head)
    position = 0
    values = []
    for _ in range(2):
        first = bits.find("1", position)
        zeros = first - position
        end = first + 1 + zeros
        if first < 0 or zeros > 31 or end > len(bits):
            return False
        values.append(int(bits[first:end], 2) - 1)
        position = end
    return values[1] in (0, 2, 5, 7)


class HeaderGuard:
    def __init__(self):
        known = json.loads((HERE / "sdk_h264_headers.json").read_text())
        self.sps = {bytes.fromhex(key): bytes.fromhex(val) for key, val in known["sps"].items()}
        self.pps = {bytes.fromhex(value) for value in known["pps"]}
        self.seen_sps = False
        self.seen_pps = False

    def patch(self, data):
        matches = list(START.finditer(data))
        if not matches or matches[0].start():
            raise ValueError("expected an Annex B H.264 access unit")
        output = []
        for index, start in enumerate(matches):
            end = matches[index + 1].start() if index + 1 < len(matches) else len(data)
            nal = data[start.end() : end]
            if not nal:
                raise ValueError("empty H.264 NAL")
            kind = nal[0] & 31
            if kind == 7:
                if nal not in self.sps:
                    raise ValueError("unverified SPS; rerun with stock decoder")
                nal = self.sps[nal]
                self.seen_sps = True
            elif kind == 8:
                if nal not in self.pps:
                    raise ValueError("unverified PPS; rerun with stock decoder")
                self.seen_pps = True
            elif kind in (1, 5):
                if not (self.seen_sps and self.seen_pps and slice_is_ip(nal)):
                    raise ValueError("unverified H.264 slice; rerun with stock decoder")
            elif kind not in (6, 9, 10, 11, 12):
                raise ValueError(f"unverified H.264 NAL type {kind}; rerun with stock decoder")
            output.extend((start[0], nal))
        return b"".join(output)


def analyze(av, packets, corrected, live):
    decoder = av.CodecContext.create("h264", "r")
    decoder.thread_count = 1
    decoder.thread_type = "SLICE"
    detector = NapaDetector(min_tag_px=16)
    guard = HeaderGuard() if corrected else None
    arrived_by_index = {}
    buffered, callback_to_result = [], []
    last_picture = -1
    received = 0
    drained = 0
    tag_frames = 0
    digest = hashlib.sha256() if not live else None

    def consume(frames, newest, flushing=False):
        nonlocal last_picture, drained, tag_frames
        for frame in frames:
            if frame.pts != last_picture + 1 or frame.pts not in arrived_by_index:
                raise ValueError("decoder did not produce one ordered frame per SDK packet")
            last_picture = frame.pts
            arrived_ns = arrived_by_index.pop(frame.pts)
            if frame.format.name not in ("yuv420p", "yuvj420p") or frame.width != 2 * frame.height:
                raise ValueError("expected an 8-bit 4:2:0 preview with two square fisheye tiles")
            plane = frame.planes[0]
            luma = np.ndarray((frame.height, frame.width), np.uint8, plane, strides=(plane.line_size, 1))
            detections = [detector.detect(lens) for lens in np.split(luma, 2, axis=1)]
            finished_ns = monotonic_ns() if live and not flushing else None
            tag_frames += any(detections)
            if digest is not None:
                digest.update(luma.tobytes())
            if flushing:
                drained += 1
            else:
                buffered.append(newest - frame.pts)
                if finished_ns is not None:
                    callback_to_result.append((finished_ns - arrived_ns) / 1e6)

    for index, (data, _, arrived_ns) in enumerate(packets):
        received += 1
        arrived_by_index[index] = arrived_ns
        packet = av.Packet(guard.patch(data) if guard else data)
        packet.pts = packet.dts = index
        frames = decoder.decode(packet)
        consume(frames, index)
    if not received:
        raise ValueError("no video packets received")
    consume(decoder.decode(None), received - 1, flushing=True)
    if arrived_by_index:
        raise ValueError("some packets did not produce decoded frames")
    return dict(
        frames=received,
        frames_with_tags=tag_frames,
        frames_at_flush=drained,
        decoder_buffer_frames_p95=float(np.percentile(buffered, 95)) if buffered else None,
        callback_to_napa_ms_p50_p95=np.percentile(callback_to_result, [50, 95]).round(3).tolist()
        if callback_to_result
        else None,
        decoded_luma_sha256=digest.hexdigest() if digest else None,
    )


MAX_PACKET = 8 * 1024 * 1024
HELPER_GRACE_SECONDS = 10


def checked_size(size):
    if not 0 < size <= MAX_PACKET:
        raise ValueError(f"unexpected camera packet size {size}")
    return size


def framed_packets(read):
    """Read from a callable that returns the requested bytes or a short read at EOF."""
    while header := read(FRAME_HEADER.size):
        if len(header) != FRAME_HEADER.size:
            raise ValueError("truncated camera packet header")
        size, stamp, arrival = FRAME_HEADER.unpack(header)
        data = read(checked_size(size))
        if len(data) != size:
            raise ValueError("truncated camera packet")
        yield data, stamp, arrival


def replay(path):
    if not path.is_dir():
        with path.open("rb") as recording:
            yield from framed_packets(recording.read)
        return

    with (path / "video-timestamps.csv").open(newline="") as ticks, (path / "stream-0.bin").open("rb") as stream:
        for line, row in enumerate(csv.reader(ticks), 1):
            try:
                channel, stamp, size, arrival = map(int, row)
            except ValueError as error:
                raise ValueError(f"invalid timestamp row {line}, expected four integers") from error
            if channel == 0:
                data = stream.read(checked_size(size))
                if len(data) != size:
                    raise ValueError(f"stream ends during timestamp row {line}")
                yield data, stamp, arrival * 1000
        if stream.read(1):
            raise ValueError("stream has bytes after the last timestamp row")


def live_packets(helper, deadline, recording):
    fd = helper.stdout.fileno()

    def read(size):
        data = bytearray()
        while len(data) < size:
            remaining = deadline - monotonic()
            if remaining <= 0 or not select.select([fd], [], [], remaining)[0]:
                raise TimeoutError("camera helper timed out while reading packets")
            chunk = os.read(fd, size - len(data))
            if not chunk:
                break
            data.extend(chunk)
        return bytes(data)

    for data, stamp, arrival in framed_packets(read):
        if recording:
            recording.write(FRAME_HEADER.pack(len(data), stamp, arrival))
            recording.write(data)
        yield data, stamp, arrival
    if helper.wait(timeout=max(0, deadline - monotonic())):
        raise ValueError(f"camera helper exited with status {helper.returncode}")


@contextmanager
def running_helper(path, seconds):
    # The SDK may create camera configuration files in its working directory.
    with (
        TemporaryDirectory() as directory,
        subprocess.Popen([path.resolve(), str(seconds)], cwd=directory, stdout=subprocess.PIPE) as helper,
    ):
        try:
            yield helper
        finally:
            helper.stdout.close()
            if helper.poll() is None:
                helper.terminate()
                try:
                    helper.wait(timeout=1)
                except subprocess.TimeoutExpired:
                    helper.kill()
                    helper.wait()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--replay", type=Path, help="framed recording or legacy SDK capture directory")
    source.add_argument("--live-helper", type=Path, help="locally built x4-live-packets executable")
    parser.add_argument("--seconds", type=int, help="live capture duration, 1 to 120 seconds (default 15)")
    parser.add_argument("--record", type=Path, help="save original live packets to a new file")
    parser.add_argument("--correct-reorder", action="store_true", help="use the verified X4 SPS replacement")
    args = parser.parse_args(argv)
    if args.replay and (args.seconds is not None or args.record):
        parser.error("--seconds and --record require --live-helper")
    seconds = 15 if args.seconds is None else args.seconds
    if not 1 <= seconds <= 120:
        parser.error("--seconds must be 1 to 120")
    try:
        import av
    except ImportError as error:
        parser.exit(1, f"PyAV is required. Install napa-x4-pi[sdk]. ({error})\n")
    try:
        if args.replay:
            result = analyze(av, replay(args.replay), args.correct_reorder, live=False)
        else:
            with (
                args.record.open("xb") if args.record else nullcontext() as recording,
                running_helper(args.live_helper, seconds) as helper,
            ):
                packets = live_packets(helper, monotonic() + seconds + HELPER_GRACE_SECONDS, recording)
                result = analyze(av, packets, args.correct_reorder, live=True)
    except (ValueError, OSError, av.FFmpegError, subprocess.TimeoutExpired) as error:
        parser.exit(1, f"{parser.prog}: {error}\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()

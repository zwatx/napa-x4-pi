import io
import os
from time import monotonic

import pytest

from x4tags import sdk_preview as sdk


def test_roundtrip(tmp_path):
    path = tmp_path / "recording"
    wire = sdk.FRAME_HEADER.pack(3, 42, 90) + b"abc"
    helper = tmp_path / "helper"
    helper.write_text("#!/bin/sh\ncat '" + str(tmp_path / "input") + "'\n")
    helper.chmod(0o700)
    (tmp_path / "input").write_bytes(wire)
    with sdk.running_helper(helper, 1) as proc, path.open("wb") as out:
        assert list(sdk.live_packets(proc, monotonic() + 5, out)) == [(b"abc", 42, 90)]
    assert path.read_bytes() == wire
    assert list(sdk.replay(path)) == [(b"abc", 42, 90)]


@pytest.mark.parametrize("wire", [b"x", sdk.FRAME_HEADER.pack(0, 1, 2), sdk.FRAME_HEADER.pack(3, 1, 2) + b"x"])
def test_invalid_framing(wire):
    with pytest.raises(ValueError):
        list(sdk.framed_packets(io.BytesIO(wire).read))


def test_legacy_sizes(tmp_path):
    (tmp_path / "video-timestamps.csv").write_text("1,0,3,0\n0,10,2,20\n")
    stream = tmp_path / "stream-0.bin"
    stream.write_bytes(b"ab")
    assert list(sdk.replay(tmp_path)) == [(b"ab", 10, 20000)]
    stream.write_bytes(b"abc")
    with pytest.raises(ValueError, match="after the last"):
        list(sdk.replay(tmp_path))


def test_guard():
    guard = sdk.HeaderGuard()
    start = b"\x00\x00\x01"
    sps, replacement = next(iter(guard.sps.items()))
    pps = next(iter(guard.pps))
    assert guard.patch(start + sps + start + pps) == start + replacement + start + pps
    assert guard.patch(start + b"\x41\xc0") == start + b"\x41\xc0"
    for nal in [sps[:-1], pps[:-1], b"\x41\xa0", b"\x41", b"\x14"]:
        with pytest.raises(ValueError, match="unverified"):
            guard.patch(start + nal)


@pytest.mark.skipif(os.name != "posix", reason="Linux helper uses a POSIX pipe")
def test_silent_helper_reaped(tmp_path):
    helper = tmp_path / "silent"
    helper.write_text("#!/bin/sh\ntrap '' TERM\nexec sleep 60\n")
    helper.chmod(0o700)
    with pytest.raises(TimeoutError, match="timed out"), sdk.running_helper(helper, 1) as proc:
        list(sdk.live_packets(proc, monotonic() + 0.1, None))
    assert proc.poll() is not None

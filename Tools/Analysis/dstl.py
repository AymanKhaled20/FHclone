"""Read and write DriveSim telemetry (.dstl) files; convert to and from CSV.

Format (little-endian, see Docs/Physics/02-telemetry.md):
    "DSTL"  u32 version  u32 header_bytes  u32 channels  f32 rate_hz
    str tag, then per channel: str name, str unit        (str = u16 length + UTF-8 bytes)
    frames: channels x f32, one frame per physics step, until end of file

A run is a `Run`: `.data` is a pandas DataFrame (one column per channel), plus tag, rate and units.

Usage:
    py -3 Tools/Analysis/dstl.py info  <file.dstl>
    py -3 Tools/Analysis/dstl.py csv   <file.dstl> [out.csv]
"""
from __future__ import annotations

import argparse
import dataclasses
import pathlib
import re
import struct
import sys

import numpy as np
import pandas as pd

MAGIC = b"DSTL"
VERSION = 2  # TelemetryFileVersion in DSTelemetry.h; versions only add channels, so older files read too


@dataclasses.dataclass
class Run:
    data: pd.DataFrame
    units: dict[str, str]
    rate_hz: float
    tag: str = ""
    path: pathlib.Path | None = None

    @property
    def channels(self) -> list[str]:
        return list(self.data.columns)

    @property
    def duration(self) -> float:
        return len(self.data) / self.rate_hz if self.rate_hz else 0.0

    def wheel(self, name: str) -> pd.DataFrame:
        """The four corners of a per-wheel channel, columns FL FR RL RR."""
        return pd.DataFrame({w: self.data[f"{name}_{w}"] for w in ("FL", "FR", "RL", "RR")})


def _read_str(buf: memoryview, at: int) -> tuple[str, int]:
    (n,) = struct.unpack_from("<H", buf, at)
    return bytes(buf[at + 2:at + 2 + n]).decode("utf-8"), at + 2 + n


def _write_str(s: str) -> bytes:
    b = s.encode("utf-8")[:0xFFFF]
    return struct.pack("<H", len(b)) + b


def read(path) -> Run:
    path = pathlib.Path(path)
    raw = path.read_bytes()
    buf = memoryview(raw)
    if raw[:4] != MAGIC:
        raise ValueError(f"{path}: not a .dstl file")
    version, header_bytes, nch, rate = struct.unpack_from("<IIIf", buf, 4)
    if not 1 <= version <= VERSION:
        raise ValueError(f"{path}: unsupported version {version}")
    tag, at = _read_str(buf, 20)
    names, units = [], {}
    for _ in range(nch):
        name, at = _read_str(buf, at)
        unit, at = _read_str(buf, at)
        names.append(name)
        units[name] = unit
    if at != header_bytes:
        raise ValueError(f"{path}: header size mismatch ({at} vs {header_bytes})")
    body = len(raw) - header_bytes
    nframes = body // (4 * nch)  # a trailing partial frame (crash mid-write) is ignored
    frames = np.frombuffer(raw, dtype="<f4", count=nframes * nch, offset=header_bytes).reshape(nframes, nch)
    return Run(pd.DataFrame(frames, columns=names), units, float(rate), tag, path)


def write(run: Run, path) -> None:
    path = pathlib.Path(path)
    names = run.channels
    head = bytearray(MAGIC + struct.pack("<II", VERSION, 0) + struct.pack("<If", len(names), run.rate_hz))
    head += _write_str(run.tag)
    for n in names:
        head += _write_str(n) + _write_str(run.units.get(n, ""))
    struct.pack_into("<I", head, 8, len(head))
    path.write_bytes(bytes(head) + run.data.to_numpy(dtype="<f4").tobytes())


def to_csv(run: Run, path) -> None:
    """CSV with a two-line header: names, then units. Metadata in a leading '#' comment."""
    path = pathlib.Path(path)
    with path.open("w", newline="", encoding="utf-8") as f:
        f.write(f"# dstl v{VERSION} rate_hz={run.rate_hz:g} tag={run.tag}\n")  # tag last: may contain spaces
        f.write(",".join(run.channels) + "\n")
        f.write(",".join(run.units.get(c, "") for c in run.channels) + "\n")
        # 9 significant digits round-trips float32 exactly.
        run.data.to_csv(f, header=False, index=False, float_format="%.9g", lineterminator="\n")


def from_csv(path) -> Run:
    path = pathlib.Path(path)
    with path.open(encoding="utf-8") as f:
        m = re.match(r"#\s*dstl v\d+ rate_hz=(\S+) tag=(.*)$", f.readline().rstrip("\n"))
        if not m:
            raise ValueError(f"{path}: not a dstl CSV")
        meta = {"rate_hz": m.group(1), "tag": m.group(2)}
        names = f.readline().rstrip("\n").split(",")
        unit_row = f.readline().rstrip("\n").split(",")
        data = pd.read_csv(f, header=None, names=names, dtype=np.float32)
    return Run(data, dict(zip(names, unit_row)), float(meta.get("rate_hz", 0)), meta.get("tag", ""), path)


def latest(directory="Saved/Telemetry") -> pathlib.Path:
    files = sorted(pathlib.Path(directory).glob("*.dstl"), key=lambda p: p.stat().st_mtime)
    if not files:
        raise FileNotFoundError(f"no .dstl files in {directory}")
    return files[-1]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("command", choices=["info", "csv"])
    ap.add_argument("file", help=".dstl file, or 'latest' for the newest in Saved/Telemetry")
    ap.add_argument("out", nargs="?")
    a = ap.parse_args(argv)
    path = latest() if a.file == "latest" else pathlib.Path(a.file)
    run = read(path)
    if a.command == "info":
        print(f"{path}\n  tag {run.tag!r}, {len(run.data)} frames, {run.rate_hz:g} Hz, {run.duration:.3f} s, "
              f"{len(run.channels)} channels")
        nonzero = [c for c in run.channels if run.data[c].abs().max() > 0]
        print(f"  {len(nonzero)} channels carry data: {', '.join(nonzero)}")
    else:
        out = pathlib.Path(a.out) if a.out else path.with_suffix(".csv")
        to_csv(run, out)
        print(f"wrote {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""Read-only serial capture and SimpleFOC startup diagnostics."""

from __future__ import annotations

import argparse
import json
import re
import sys
from collections import Counter
from dataclasses import asdict, dataclass
from datetime import datetime
from pathlib import Path
from typing import Iterable, TextIO


EVENT_PATTERNS = (
    ("align_start", re.compile(r"^MOT:\s*Align sensor\.\s*$")),
    ("direction_cw", re.compile(r"^MOT:\s*sensor_direction==CW\s*$")),
    ("direction_ccw", re.compile(r"^MOT:\s*sensor_direction==CCW\s*$")),
    ("pole_pairs_ok", re.compile(r"^MOT:\s*PP check:\s*OK!\s*$")),
    ("pole_pairs_fail", re.compile(r"^MOT:\s*PP check:\s*fail\s*-\s*estimated pp:\s*([0-9.]+)\s*$")),
    ("zero_angle", re.compile(r"^MOT:\s*Zero elec\. angle:\s*([-0-9.]+)\s*$")),
    ("sensor_no_motion", re.compile(r"^MOT:\s*Failed to notice movement\s*$")),
    ("foc_failed", re.compile(r"^MOT:\s*Init FOC failed\.\s*$")),
    ("motor_ready", re.compile(r"^MOT:\s*Ready\.\s*$")),
)


@dataclass(frozen=True)
class Event:
    line: int
    event: str
    value: str | None = None


def classify_line(line: str, line_number: int) -> Event | None:
    clean = line.rstrip("\r\n")
    for name, pattern in EVENT_PATTERNS:
        match = pattern.match(clean)
        if match:
            value = match.group(1) if match.lastindex else None
            return Event(line_number, name, value)
    return None


def analyze_lines(lines: Iterable[str]) -> tuple[list[Event], dict[str, object]]:
    events: list[Event] = []
    line_count = 0
    for line_count, line in enumerate(lines, start=1):
        event = classify_line(line, line_count)
        if event:
            events.append(event)

    counts = Counter(event.event for event in events)
    failures = counts["sensor_no_motion"] + counts["pole_pairs_fail"] + counts["foc_failed"]
    if failures:
        verdict = "attention-required"
    elif counts["motor_ready"] and counts["pole_pairs_ok"]:
        verdict = "self-test-markers-passed"
    elif events:
        verdict = "incomplete-sequence"
    else:
        verdict = "no-recognized-foc-events"

    summary: dict[str, object] = {
        "lines": line_count,
        "verdict": verdict,
        "counts": dict(sorted(counts.items())),
        "events": [asdict(event) for event in events],
    }
    return events, summary


def print_summary(summary: dict[str, object], verbose: bool) -> None:
    counts = summary["counts"]
    print(f"Lines: {summary['lines']}")
    print(f"Verdict: {summary['verdict']}")
    if counts:
        print("Events:")
        for name, count in counts.items():
            print(f"  {name}: {count}")
    if verbose:
        print("Timeline:")
        for item in summary["events"]:
            value = f" value={item['value']}" if item["value"] is not None else ""
            print(f"  line {item['line']}: {item['event']}{value}")


def command_ports() -> int:
    try:
        from serial.tools import list_ports
    except ImportError:
        print("pyserial is required. Run: python -m pip install -r requirements.txt", file=sys.stderr)
        return 2

    ports = list(list_ports.comports())
    if not ports:
        print("No serial ports found.")
        return 0
    for port in ports:
        vid_pid = f"{port.vid:04X}:{port.pid:04X}" if port.vid is not None and port.pid is not None else "-"
        print(f"{port.device}\t{vid_pid}\t{port.description}")
    return 0


def command_analyze(path: Path, json_summary: Path | None, verbose: bool) -> int:
    try:
        with path.open("r", encoding="utf-8", errors="replace") as handle:
            _, summary = analyze_lines(handle)
    except OSError as exc:
        print(f"Cannot read {path}: {exc}", file=sys.stderr)
        return 1

    print_summary(summary, verbose)
    if json_summary:
        json_summary.parent.mkdir(parents=True, exist_ok=True)
        json_summary.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        print(f"JSON summary: {json_summary}")
    return 0


def configure_serial(port: str, baud: int):
    try:
        import serial
    except ImportError:
        raise RuntimeError("pyserial is required. Run: python -m pip install -r requirements.txt") from None
    return serial.Serial(port=port, baudrate=baud, timeout=1, write_timeout=1)


def command_capture(port: str, baud: int, output: Path, timestamp: bool) -> int:
    try:
        connection = configure_serial(port, baud)
    except (RuntimeError, OSError) as exc:
        print(f"Cannot open {port}: {exc}", file=sys.stderr)
        return 1

    output.parent.mkdir(parents=True, exist_ok=True)
    events: list[Event] = []
    counts: Counter[str] = Counter()
    print(f"Capturing {port} at {baud} baud -> {output}")

    try:
        with output.open("w", encoding="utf-8", newline="") as handle:
            line_number = _capture_loop(connection, handle, events, counts, timestamp)
    except KeyboardInterrupt:
        print("\nCapture stopped.")
    finally:
        connection.close()

    failures = counts["sensor_no_motion"] + counts["pole_pairs_fail"] + counts["foc_failed"]
    verdict = "attention-required" if failures else ("incomplete-sequence" if events else "no-recognized-foc-events")
    summary = {
        "lines": line_number,
        "verdict": verdict,
        "counts": dict(sorted(counts.items())),
        "events": [asdict(event) for event in events],
    }
    summary_path = output.with_suffix(output.suffix + ".summary.json")
    summary_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print_summary(summary, verbose=False)
    print(f"JSON summary: {summary_path}")
    return 0


def _capture_loop(
    connection,
    handle: TextIO,
    events: list[Event],
    counts: Counter[str],
    timestamp: bool,
) -> int:
    buffer = bytearray()
    line_number = 0
    while True:
        chunk = connection.read(connection.in_waiting or 1)
        if not chunk:
            continue
        buffer.extend(chunk)
        while b"\n" in buffer:
            raw, _, remainder = buffer.partition(b"\n")
            buffer = bytearray(remainder)
            text = raw.decode("utf-8", errors="replace").rstrip("\r")
            output = f"{datetime.now().astimezone().isoformat(timespec='milliseconds')} {text}" if timestamp else text
            handle.write(output + "\n")
            handle.flush()
            line_number += 1
            event = classify_line(text, line_number)
            if event:
                events.append(event)
                counts[event.event] += 1
                print(f"[{event.line}] {event.event}" + (f": {event.value}" if event.value else ""))


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest="command", required=True)

    subparsers.add_parser("ports", help="list available serial ports")

    capture = subparsers.add_parser("capture", help="capture serial output without sending commands")
    capture.add_argument("--port", required=True, help="serial port, for example COM24 or /dev/ttyUSB0")
    capture.add_argument("--baud", type=int, default=115200)
    capture.add_argument("--output", type=Path, required=True)
    capture.add_argument("--timestamp", action="store_true", help="prefix each saved line with local time")

    analyze = subparsers.add_parser("analyze", help="analyze an existing text log")
    analyze.add_argument("log", type=Path)
    analyze.add_argument("--json-summary", type=Path)
    analyze.add_argument("--verbose", action="store_true", help="print the recognized event timeline")
    return parser


def main() -> int:
    args = build_parser().parse_args()
    if args.command == "ports":
        return command_ports()
    if args.command == "analyze":
        return command_analyze(args.log, args.json_summary, args.verbose)
    if args.command == "capture":
        return command_capture(args.port, args.baud, args.output, args.timestamp)
    raise AssertionError(args.command)


if __name__ == "__main__":
    raise SystemExit(main())


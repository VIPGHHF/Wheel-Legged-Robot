# SF Bipedal Wheel — active ESP32-S3 firmware

This directory contains the actively developed wheel-legged robot firmware.
It is separate from the preserved StackForce course examples under
`firmware/stackforce-course/`.

## Current checkpoint

The last hardware-verified board firmware is **T32**:

- SHA256: `20643FAB7C53DF299E4116776D9527A173442EC6541B52F84595B799BC9BCAC5`
- binary size: `745,856 B`
- default: PID (`scale=0`, `trim=0`)
- telemetry: 155 bytes

The source in this directory also contains the **T33 candidate**:

- SHA256: `E9EB929C44EA06C7A3390FA0B0FEE4A7A19F3C8DFB1BCB606FAB834F09EBD5BE`
- binary size: `746,112 B`
- telemetry: 157 bytes
- status: compiled and protocol-tested, **not yet hardware-verified**
- binary snapshot: `releases/T33-candidate-2026-11-27.bin`

T33 adds a reference-channel adaptive integral:

```c
g_trimInt += KI_TRIM * v_ms * dt;
```

The control law is not pure LQR:

- PID brings the robot into a small-angle operating region;
- LQR/LQI takes over after `|theta| < 8 deg` for 300 ms;
- a slower integral on the angle reference learns the ground-dependent
  operating-point offset.

## Build

```powershell
pio run
pio run --target upload
pio device monitor --baud 115200
```

The project targets:

- ESP32-S3 DevKitC-1;
- PlatformIO `espressif32@6.6.0`;
- Arduino framework;
- `SF_Motor` static library under `lib/SF_Motor`.

## Telemetry

The firmware sends UDP telemetry on port `8888`.

Latest T33 frame: **157 bytes / 52 fields**

```python
FMT = "<2sH16fIBBBfI4B4B4BI4f4f4IIBBhh"
```

Appended fields:

```text
lqr_state     uint8
x_pos_mm      int16 little-endian, 0.1 mm/LSB
trim_int      int16 little-endian, 0.01 deg/LSB
```

Tools:

- `tools/wheel_telemetry/udp_monitor.py` — capture, parse, health checks, CSV;
- `tools/wheel_telemetry/wc_cmd.py` — UDP command client;
- `tools/wheel_telemetry/lqr_recheck.py` — offline LQR model check;
- `tools/wheel_telemetry/spectrum.py` — time/frequency analysis;
- `tools/wheel_telemetry/lqr_design.py` — model and gain exploration.

See `docs/无线遥测使用说明.md` for the full telemetry workflow.

## Safety

- Place the robot on a stable surface before power-up.
- Keep the battery enabled when CAN telemetry is expected.
- Do not enable wheel control while the wheels are hanging in the air.
- Use a guarded area for first LQR tests.
- Treat an unflashed candidate as untested code, not as a release.

## Checkpoint tags

Stage-verified firmware will be tagged with:

```text
tXX-hardware-verified
```

Candidates that only build or pass dry-run tests will be tagged as candidates.

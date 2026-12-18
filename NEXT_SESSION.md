# Next session: start here

Last updated 2026-12-17. Read this first, then `HANDOFF.md`. `HANDOFF.md`
covers the old flashed firmware; its rules still apply.

## Hard rules

- Tooling changes go only to **ORDLAV**. Firmware changes go only to the
  firmware repo, now **RaaS_MediumRange**. Never commit a file from one into
  the other. Check before every push.
- Commit or push only when asked.
- Never call firmware "flashable", "ready" or "done" unless it has been
  compiled in Code Composer Studio (CCS) **and** validated on the bench.
- Verify rather than assume. Trust captured data first, then the firmware
  source. Report numbers. If something can't be verified from this PC, say so.
- **Compare every radar test against the webcam.** Draw the radar points on
  the camera frame, with range, angle, velocity and SNR. Use
  `tools/orion_bench_cap.py`.

## Repositories on this PC (`C:\Users\User\Desktop\Radar`)

| Folder | Branch | State |
|---|---|---|
| `ORDLAV` | `new-Changes` | Visualizer, bridge and bench tools. All pushed. |
| `RaaS_MediumRange` | `orion-fw` | Orion firmware rewrite (`orion_fw/`), v0.5 runs on the radar. Pushed. |
| `RaaS_MediumRange` | `near-range-peakval-gate` | Near-range patch for the old firmware (6785751). Pushed, **not built or tested**. |
| `Radar_Integrated_FCWS` | `near-range-peakval-gate` | Old repo. It holds an uncommitted local copy of the same near-range patch. Leave it alone; RaaS_MediumRange is the real one. |

The top-level `Radar` folder is its own git repo with no commits. Don't commit
there.

## Running the visualizer on Windows (Orion firmware)

The pipeline is **radar → Kvaser → `tools/orion_bridge.py` → TCP
127.0.0.1:5001 → `orion_radar_visualizer.py`**.

The bridge replaces `CAN_Frame_Processor_v1.4.py`. That processor only decodes
the old firmware's CAN IDs and shows nothing for Orion. Both of them listen on
port 5001, so only one can run at a time.

### 1. Use the venv Python, never the bare `python`

```powershell
cd C:\Users\User\Desktop\Radar\ORDLAV
.\.venv\Scripts\python.exe -c "import can, PyQt5, cv2; print(can.__version__)"
```

The bare `python` is the Microsoft Store stub (Python 3.14 under
`WindowsApps`) and doesn't have the packages. Don't use `Activate.ps1`: the
execution policy often blocks it. Call `.venv\Scripts\python.exe` directly.

### 2. Start the bridge as a separate process

```powershell
Start-Process -FilePath .\.venv\Scripts\python.exe -ArgumentList "tools\orion_bridge.py" -WorkingDirectory (Get-Location) -WindowStyle Minimized
```

Use `Start-Process` so the bridge gets its own process. When it was launched
as a background job from the agent's Bash tool, it kept a stale Kvaser handle
after a USB replug and served **0 frames**, while BUSMASTER on the same bus
showed data. If BUSMASTER shows data and the visualizer doesn't, kill the
bridge and start it again this way.

Bridge options:
- `--channel 0`
- `--bitrate 500000`
- `--all-points`: also sends points the firmware rejected, so you can debug
  what is being dropped

The bridge sends a keepalive every second. It reopens the Kvaser after a
`CanError` and after 3 s with no traffic.

### 3. Start the visualizer

```powershell
Start-Process -FilePath .\.venv\Scripts\python.exe -ArgumentList "orion_radar_visualizer.py" -WorkingDirectory (Get-Location)
```

- Replay instead of live: `orion_radar_visualizer.py --play recordings\session_XXXX.jsonl`
- Other options:
  - `--theme light|dark`
  - `--record-dir DIR` (default `.\recordings`)
  - `--can-source kvaser --can-channel 0`: the CAN port the visualizer uses
    to **send** ego speed. It opens the Kvaser too. A second handle on the
    same channel works alongside the bridge.

### 4. Kvaser problems

| Symptom | Meaning / fix |
|---|---|
| Error −30 | Internal driver error. The bridge retries on its own. |
| Error −15 | Hardware error, usually the USB was unplugged. Replug it; the bridge reopens the Kvaser within about 2 s. |
| Red light on the Kvaser | Bus error (no radar power, or bitrate or wiring). Check the radar's power first. |
| 0 frames but BUSMASTER sees data | Stale handle. Restart the bridge with `Start-Process`. |
| No frames at all, BUSMASTER also silent | The radar isn't transmitting: power-cycle it. As of 2026-12-17 it had stopped sending. |

Check the bus quickly without the UI:

```powershell
.\.venv\Scripts\python.exe tools\orion_monitor.py --duration 5
.\.venv\Scripts\python.exe tools\orion_monitor.py --list-params
```

### 5. Other gotchas

- **Settings persist** in the registry under
  `HKCU\Software\Starkenn\OrionRadarVisualizer` (QSettings key
  `scene_config`). A headless or offscreen test run **overwrites** the user's
  saved mode and filters. Restore them afterwards, or test against a copy of
  the scene config.
- **Modes are mutually exclusive:** NORMAL (default), FCWS or MOIS. Objects
  outside the active mode's limit are drawn **grey** and don't count:
  - NORMAL: `normal_max_range_m` 150 and `normal_half_width_m` 50, both in
    Settings
  - FCWS: the corridor
  - MOIS: the zone
- **Frame stitching** (`stitcher.py`, STITCH chip, default on; tune it under
  Settings > Frame stitching). It keeps one object per target across frames:
  - merges same-frame tracks within 0.8 m that move alike
  - when the radar re-reports a target under a new ID within 1.0 m, the
    object keeps its ID
  - coasts a missed object for up to 10 frames, drawn faded and labelled
    "coasting"
  - labels show the radar's IDs as "(radar 4,9)"

  It has not been tested live yet: the radar was silent on 2026-12-17.
- **RESET MAP** calls `scene.reset()`. It clears points, tracks, objects,
  coverage, track ages, tables and the object card.
- **Axis signs:** Orion's azimuth is positive to the **left**. The visualizer
  is positive to the right. The bridge negates the lateral values:
  - points: `D_X = -r·sin(az)`, `D_Y = r·cos(az)`
  - tracks: `T_X = -y`, `T_Y = x`
- If the user's Terminal is in front, computer-use clicks on the visualizer
  fail (the terminal gets "click" tier). Test logic offscreen with
  `QT_QPA_PLATFORM=offscreen` instead.
- Run the tests before every push:
  `.\.venv\Scripts\python.exe -m pytest tests -q` (67 pass as of 197004c).
- The Windows exe is built with `pyinstaller packaging/ORDLAV.spec`.
  - It runs the **Orion bridge** and the visualizer by default. Use
    `--firmware legacy` for the old processor.
  - It always opens its window. The CAN state is shown in the title bar
    ("Kvaser not found - retrying", "no radar frames", "receiving").
  - It logs to `ORDLAV.log` beside the exe.
  - The GitHub workflow checks the exe still runs 20 s after launch with no
    Kvaser driver. Before that, a failed CAN start made the exe exit silently.
  - Close `orion_bridge.py` before starting the exe: both want port 5001. If
    the port is taken, the exe shows the data already being served.

## Camera in the visualizer / exe (CAMERA button)

- **CAMERA** finds the USB cameras (OpenCV, DirectShow; index 0 is usually
  the laptop's built-in camera). It shows a preview with 10° bearing lines,
  and the OK button stays disabled until you choose the camera position:
  - above the radar
  - below the radar
  - beside the radar
  - radar on the bonnet or bumper, camera in the cabin
  - on a tripod behind the radar
  - custom

  Then enter the measured offsets (forward / lateral / height, yaw, pitch,
  HFOV, target height). They are saved in the QSettings key `camera`.
- The live **camera window** shows the stitched objects, with ID, range,
  angle and speed, plus points and a top-down inset.
- The first time you press **RECORD** with a camera plugged in, the app asks
  whether to record it too. Camera frames (10 fps JPEGs plus `frames.csv`)
  go to `session_*_cam/`, on the same clock as the radar frames in
  `session_*.jsonl`. The header stores the mount.
- The exe saves recordings to `Documents\ORDLAV\recordings`.
- To analyse later:
  - `ORDLAV.exe --play SESSION.jsonl` replays the radar and the camera
    together
  - `ORDLAV.exe --review SESSION.jsonl --video --truth "wall:3.7"` (or
    `tools/session_review.py`) writes `SESSION_review/`, containing overlay
    JPEGs, `review.mp4` and `objects.csv` (ID, radar IDs, range, angle,
    speed, coasting), and prints a summary per ID
  - `--yaw`, `--hfov` and the other mount options correct the mount
- Every 10 s, `ORDLAV.log` gets a line: `scene: frames N, objects M,
  stitching on (re-links R, merged X), camera ...`.
- As of 2026-12-18 there's **no physical camera on this PC**. Capture and
  recording were tested with a stand-in camera and real old bench photos.
  Not tested yet with a real USB camera.

## Bench capture with the camera (mandatory for every test)

```powershell
.\.venv\Scripts\python.exe tools\orion_bench_cap.py NAME 20 --camera 0 --truth "bottle:1.5,wall:3.7"
```

Outputs:
- `NAME_raw.csv`
- `NAME_cam\snap_NNN.jpg`: radar points overlaid on the camera image, with
  range, angle, velocity and SNR labels, 10° angle guides and a top-down panel
  with a 1 m grid and the tape reference lines
- `pairs.csv`

Defaults:
- `--hfov 70`
- `--cam-height 0.15`
- `--snap 1.5` s
- `--bev-range 10`
- `--az-offset 0`

Only one program can open the webcam at a time.

## Orion CAN protocol (500 kbit/s)

| ID | Content |
|---|---|
| 0x700 | Frame header; starts each frame |
| 0x701 | Status |
| 0x702 | Diagnostics |
| 0x704–0x709 | Debug |
| 0x710 | Track |
| 0x720 | Point |
| 0x730 | Range profile |
| 0x77F | Command (runtime parameters) |

Point decoding:
- range = bits 0–16 × 0.01 m
- velocity = s16 × 0.01 m/s
- azimuth = s8 × 0.5°, positive to the left
- SNR = u8 × 0.25 dB

Range bin size is 0.681 m (MRR120 chirp), verified against the tape.

Runtime parameters as read back:
- SNR threshold: near 12 dB, mid 11 dB, far 10 dB
- `debug_mask` = 1

## Where things stand (numbers from the bench)

- v0.5: 12.5 frames/s; DSS back-end takes 26.3 ms per frame.
- **Wall:** the tape says 3.70 m.
  - Radar: 3.74 m at +10.5°, SNR 16 dB; the track sits at 3.68 m. Range is
    correct.
  - The **+10.5° azimuth offset is unexplained**. It could be how the radar is
    mounted or the antenna calibration.
- **Bottle at 1.5 m: not detected.** There were no points between 1.0 and
  2.0 m. Near-range clutter or the SNR threshold hides it. Some wall returns
  at 10–11.5 dB were rejected by the 12 dB near threshold.
- Points at 7.1 m and 10.6 m are probably multipath from the glass room and
  thin ply walls. Not verified.

## Open items (do only when asked)

1. Live test of the new NORMAL/FCWS/MOIS visualizer modes on real radar data.
   So far they have only been tested offscreen and on replay.
2. Near-range detection: capture the 0x730 range profile with the bottle at
   1.5 m, then tune the CFAR and SNR thresholds.
3. Explain or calibrate the +10.5° azimuth offset (`--az-offset` for the
   overlay).
4. Add a frame-overrun counter to the firmware diagnostics.
5. Flashing from this PC fails: the CH340 on COM3 never returns `00 CC` from
   the boot ROM. The user flashes from another PC with UniFlash (device
   AWR1843, load image, choose the COM port).
   - Toolchain installed on this PC: CCS 12.8.1, mmWave SDK 3.6.2, UniFlash.
   - Built images are in `C:\Users\User\Desktop\Radar\builds\images\`.

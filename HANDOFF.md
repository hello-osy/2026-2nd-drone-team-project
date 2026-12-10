# Handoff: context for continuing development (written 2026-12-06)

The project was developed on a Linux PC (Ubuntu, RTX 5070 Ti) with Claude Code. Development now moves to a MacBook.
This file holds everything a new session needs that is **not obvious from the code or git history**.
What the project is and how it is laid out: [README.md](README.md). Read that first, then this file.

## 1. Where things stand

- Branch **`dafny-safety-core`**, open PR: hello-osy/2026-2nd-drone-team-project#1 (into `main`).
- Latest commits: `21d2085` tracker switched to YOLO real_v2. `21710da` one down camera owned by the tracker, real-footage YOLO, soft vertical acceleration.
- Build and tests were green when this was written: Dafny 174 verified (2026-12-09, after the functional-specification pass), unit 61, integration 2, fault_injection 17, timing 1.
- **Current goal (the user's words):** "이제는 그냥 실내에서 나는지 안 나는지만 보면 될 듯" — focus on whether the drone flies indoors (stage 3 hover). Ball tracking polish comes later.

## 2. Build, test, deploy

```bash
PATH=$HOME/.local/dafny-4.11.0/dafny:$PATH ./build.sh     # Dafny verify -> Python -> generated/ (read-only) + manifest
PD_PYTHON=not_safety_critical/concept_design/.venv/bin/python bash tests/run.sh
```

- `generated/` is build output, read-only, and **must never be edited by hand** (`.claude/settings.json` denies it). Edit the three source folders and rebuild. CI (`.github/workflows/generated.yml`) checks that `generated/` matches the sources.
- On the Mac you need: Dafny **4.11.0** (the PC had it unpacked at `~/.local/dafny-4.11.0/dafny`, which needs .NET), `python3`, `rsync`, and a venv at `not_safety_critical/concept_design/.venv` (see `not_safety_critical/concept_design/setup.sh`). `build.sh` and `tests/run.sh` were only ever run on Linux. If a macOS/BSD tool difference breaks them, fix it portably (do not make it Mac-only).
- **Sync to the Jetson** (run from the folder that contains the repo):

  ```bash
  rsync -a --delete --exclude logs/ --exclude .venv/ --exclude '.venv-*/' --exclude __pycache__/ --exclude '.generated.tmp.*' --exclude concept_design/ --filter='P not_safety_critical/concept_design/' 2026-2nd-drone-team-project/ orin:OSY_STUDY/261122/2026-2nd-drone-team-project/
  ```

  `concept_design/` (models, about tens of MB) is excluded on purpose. When models change, sync `generated/concept_design/` and `not_safety_critical/concept_design/models/` separately. Those files are read-only on the Jetson, so run `chmod -R u+w` on the targets first. Then on the Jetson run `bash generated/common/scripts/verify_generated.sh` to confirm it matches.
- **SSH to the Jetson** (`orin`): user `osy-orinnano`, key `~/.ssh/jetson_orin` on the PC. The PC reached it over a USB-Ethernet cable by IPv6 link-local (`fe80::e9f:6bd2:d5fb:f447%<interface>`). On the Mac the interface name differs (`en<N>`, see `ifconfig`), and the key must be copied over or a new key added to the Jetson's `authorized_keys`. Project path on the Jetson: `~/OSY_STUDY/261122/2026-2nd-drone-team-project/`.
- **Not done yet:** commit `21d2085` (real_v2) has **not** been synced to the Jetson, because the Jetson was off. Next time it is on: sync code and models, start `generated/flight_indoor/scripts/tracker.sh`, and check that `/health` and the log show `soccer_yolo_real_v2.pt` loaded.

## 3. Hardware and current state

- **FC:** Pixhawk 6C mini, PX4 v1.16. **Companion:** Jetson Orin Nano devkit (JetPack, CUDA). Self-built quadcopter, PDB-HEX.
- **Link:** Jetson ↔ Pixhawk over TELEM2 (MAVLink 921600). QGC ↔ Pixhawk over a 433 MHz telemetry radio (TELEM1).
- **Down camera (the only camera):** Innomaker U20CAM-1080p, used at 640x480. Device path `/dev/v4l/by-id/usb-Innomaker_Innomaker-U20CAM-1080p-S1_SN0001-video-index0`. It is mounted rotated, so the tracker rotates every frame **90° left (`rotation_deg = 270`)**.
  - Manual-focus lens.
  - `hfov_rad = 0.85` (48.9°), measured 2026-12-09 across the rotated frame (480 px wide): an A4 sheet at 43 cm.
- **Tracker owns the camera.** V4L2 allows one streaming process, so `pd_tracker` opens it and hands frames out itself:
  - **Live video goes to QGC** (2026-12-06): annotated down camera, H.264 or H.265 (`stream_codec`) over RTP/UDP to `stream_host:5600`, encoded by a separate `gst-launch-1.0` process (x264/x265 on the CPU; the Orin Nano has no hardware encoder). Start with `tracker.sh --stream-host <laptop IPv4>`. In QGC: Application Settings → Video → UDP h.264 (or h.265), port 5600. The MJPEG endpoints are gone.
  - The laptop needs an IPv4 address the Jetson can reach. On campus Wi-Fi (172.17.x) the Jetson's `docker0` route (172.17.0.0/16) swallows those packets: fix Docker's subnet before using Wi-Fi. On the cable, give the Mac `192.168.100.x` (the Jetson has 192.168.100.10).
  - HTTP :8080 keeps `/snapshot.jpg` and the page
  - `/health`, which includes `camera_error`. If another process holds the camera, the error names its pid.
  - `CaptureSource` retries every 1 s and reopens after 20 failed reads. A second tracker refuses cleanly because the port is taken.
- **FC parameters right now:** the **outdoor** param set, plus `MPC_ACC_UP_MAX = MPC_ACC_DOWN_MAX = 2.0` (written 2026-12-06), and `BAT1_V_DIV = 18.50` (calibrated 2026-12-05).
  - Backup before the last write: `logs/flight_outdoor/params-backup-20261206-014621.csv`. It is on the Jetson and not in git.
  - The indoor set has **not** been written yet: `bash generated/flight_indoor/scripts/params.sh --write --reboot`.
  - The params files contain no `CAL_*` values and `params.sh` never resets, so sensor calibration survives a params write.
- **Indoor stage is manual-only:** Altitude mode, no GPS, no optical flow. The supervisor must never consent to OFFBOARD indoors, by design. The tracker runs in shadow mode, showing direction only.
- **Power warning:** the bench supply UNI-T UTP3315TFL-II limits at 5 A. A hard throttle step in QGC Motor Test pushed it into CC mode, the voltage sagged, and the Jetson browned out (twice on 2026-12-06).
  - Motor Test bypasses `MPC_ACC_*`, and Stabilized throttle is direct.
  - On the supply, keep Motor Test **≤ 15 %**. Use the LiPo for anything harder.
  - The user does **not** want to separate the supply channels.

## 4. What is left before the first indoor hover

Full list: [flight_indoor/docs/checklist.md](not_safety_critical/flight_indoor/docs/checklist.md) and [hardware.md](not_safety_critical/flight_indoor/docs/hardware.md). As of the handoff:

1. **Sensor calibration in QGC:** compass (mandatory, now that the Jetson and wiring are on board), gyro, accelerometer, level horizon. The user was about to start this on the LiPo.
2. **Motor Test:** order and spin direction, with props off.
3. **RC:**
   - receiver SBUS to the Pixhawk, bind, QGC radio calibration
   - mode switch (Stabilized / Altitude / Position)
   - kill switch `RC_MAP_KILL_SW`
   - receiver failsafe set to "no pulses"
   - test: transmitter off gives the RC-loss warning in QGC
4. **Kill-switch test without props.**
5. **Write the indoor params** (see section 3).
6. **Altitude-mode hover at 1 m for 1 min**, inside a net or on a tether.
7. **After flight:** check vibration in the ULog. Set `COM_FLT_TIME_MAX` to about 60 % of the measured hover time (now a placeholder of 300 s). Calibrate `BAT1_A_PER_V` from the mAh the charger puts back.

Also open:

- The BEC bench test (V_fail) in hardware.md §2, unless it is already done. Ask the user.
- Test YOLO on a **real** ball under the camera.

## 5. YOLO ball detector

- **In use (since 2026-12-10):** `not_safety_critical/concept_design/models/soccer_yolo_261210_ft_r2.pt`, YOLO11n fine-tuned, supplied by the user (640x640 input, class `soccer_ball`). Before that: `soccer_yolo_real_v2.pt`, still in the folder. Provenance, sha256 and metrics are in the matching `.json`.
  - Unit tests check that the weights sha and `imgsz` in `stage.toml` match the json.
  - `imgsz = 640`: at 320, small balls vanish.
- Runs about **35 ms/frame** on the Jetson GPU at 640.
  - torch on the Jetson warns that the GPU is unsupported; ignore it, it works.
  - Once after a boot the GPU firmware failed (`ACR bootstrap failed`, error -40) and only a reboot fixed it.
- **Training data:** the down camera filming football videos playing on a phone screen. Auto-labelled with COCO `yolo11x` (sports ball, imgsz 1280, conf 0.1), then every box reviewed by eye. Val is the last 20 % of each capture (time split).
  - Common false positives removed during review: the phone-edge slit (auto-rejected when h > 1.8w), the black camera-hole circle, nets, ad boards, gloves, white dots on dark backgrounds.
- **Results on set4 val** (332 images, 268 balls), mAP50:

  | Model | mAP50 | Precision | Recall |
  |---|---|---|---|
  | real_v1 | 0.585 | 0.656 | 0.541 |
  | set4 without augmentation | 0.584 | 0.666 | 0.549 |
  | **real_v2** (set4 + 3× Roboflow-style offline augmentation) | **0.640** | 0.738 | 0.563 |
- **Neither model has seen a real ball from above.** That is the biggest unknown. If detection is poor, record real-ball footage with the down camera and retrain on it.
- **PC-only, git-ignored, not on the Mac:**
  - `not_safety_critical/concept_design/.cache/real_ball/` (about 2 GB), containing:
    - `tools/`: grab.py, autolabel.py, review.py, make_ds.py, augment.py, train1.py
    - `ds/`: raw captures, auto labels, set1–set4, `*_aug`
    - `weights/`: including `yolo11x.pt`, 114 MB
  - The GPU venv `.venv-gpu` (torch 2.11 + cu128, ultralytics 8.3.228).
  - Retraining on the Mac means copying these over (or using MPS/CPU, which is much slower) or training back on the PC.
- `build.sh` and `manifest.py` skip `.venv-*` folders. Keep it that way, or `generated/` balloons to gigabytes.

## 6. How the user wants to work

- Reply in **Korean**, plain and short. The user writes casually ("ㄱㄱ" = go ahead).
- **Commit or push only when asked.** Branch is `dafny-safety-core`.
- **Do not change flight-controller parameters beyond what was asked.** For a param write: dry-run first, show the diff, then `--write`.
- **Props stay off** for any bench test. Never arm with props on unless the user is doing a flight step themselves.
- **Ask before:**
  - downloads (name, source, size)
  - system or security changes
  - `SYS_HITL=1`, which needs explicit approval
- Never type passwords for the user (sudo, Wi-Fi, accounts). Ask them to run it.
- Indoor flight safety order: throttle down to land → kill switch if still wrong. Net or tether, people ≥ 1.5 m away, about 1 m altitude.

## 7. Pitfalls already hit

- `pgrep -f` / `pkill -f` patterns match the shell running them. This killed our own shell (exit 144) and made a wait loop on the Jetson never end. Match by pid file or `pgrep -x`.
- `cv2.imwrite` fails silently if the folder does not exist.
- The tracker's pid file lives in `logs/<stage>/`. A tracker started for `flight_indoor` is not found by stopping `flight_outdoor`.
- The Jetson clock is unreliable without network; do not trust file timestamps from it.
- QGC Actuators/Motor Test drives the outputs directly; no PX4 slew or accel limit applies. `CA_R*_SLEW` is not recommended (it hurts attitude control).

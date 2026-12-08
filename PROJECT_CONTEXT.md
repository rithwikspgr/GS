# GS Project Context

**New chat: read this file first.** It says what the project is, the rules, what exists and what comes next. Update it at the end of every session that changes something.

Last updated: 2026-12-08

## Who and Why

Rithwik Goel, aerospace engineering student (University of Sydney). He is building skill with advanced systems, and this project covers **computer vision applied to aerospace**: target tracking, state estimation, camera geometry, guidance.

## Working Rules

1. **Location.** Work lives in the Obsidian vault at `RBrain/projects/GS` (full path `/Users/rithwik/Desktop/ClaudeStuff/RBrain/projects/GS`). Notes are Obsidian markdown with LaTeX and `[[wikilinks]]`. Code goes under `code/<module>/`.
2. **GitHub.** Rithwik wants the work on GitHub to show what he's building. **Ask before every commit and every push.** Commit only what he names. Status: see Open Items.
3. **Writing style in notes.** First person, plain, active voice, no em dashes. Apply the stop-slop skill to prose, never to variable names or technical terms. Say "non-diagonal", not "off-diagonal".
4. **Verify.** Run code and tests before reporting them as working.

## Conventions (keep these consistent across modules)

| Thing | Convention |
|---|---|
| World frame | NED: x North, y East, z Down |
| Body frame | x forward, y right, z down; yaw-pitch-roll in aerospace 3-2-1 order |
| Camera frame | OpenCV: x right, y down, z forward (optical axis) |
| Azimuth / elevation | az from North, positive East; el positive above the horizon |
| Units | radians, seconds, metres inside code; pixels for image quantities |
| Names | $R_c$, $C$ = camera pose (camera-to-world). $R = R_c^T$, $t = -RC$ = extrinsics (world-to-camera) |

## What Exists

| File | What it is |
|---|---|
| `Camera Calibration.md` | Notes: pinhole model, intrinsics $K$, distortion, extrinsics $[R \mid t]$, pixel + depth to world, pixel error to gimbal angles |
| `LOS Kalman Predictor.md` | Notes: the maths and usage of the predictor below, test results, limits |
| `code/los_kalman/los_kalman.py` | Python (numpy only). `Camera` (pinhole + Brown-Conrady), pixel to az/el with camera yaw/pitch/roll, 6-state constant-acceleration Kalman filter on az/el, `predict(s)` lookahead, `predict_once()` |
| `code/los_kalman/test_los_kalman.py` | 12 tests + a simulated panning-camera run. All pass. Run `python3 test_los_kalman.py` |
| `GS.code-workspace` | VS Code workspace for the folder |
| `images/` | Figures for the calibration note |

Notes elsewhere in the vault that these link to: `YOLOnotes`, `Kalman Filters`, `OpenCV`, `Zhang's Method`.

## Log

### 2026-12-08: LOS Kalman predictor (v1, basic)

Goal: given a centroid (x, y) px, pixel velocity v and acceleration a, predict the target's position, velocity and acceleration s seconds ahead, using the pinhole model, azimuth/elevation, intrinsics, extrinsics and the camera's own yaw and pitch.

Decisions:
- The state is angular (az, el and their first two derivatives) because one camera gives no depth. An optional range turns the LOS into a NED position.
- v and a are 2-vectors in px/s and px/s². The code converts them to angular rate and acceleration by finite-differencing the full pixel-to-angle map, which also removes the camera's own rotation when given its rates.
- Camera yaw/pitch/roll go in per detection. Fixed mount misalignment and camera position sit on the `Camera` object.
- The filter is linear: measurements become angles before the update.

Result: 0.14° RMS error at 0.5 s lookahead in simulation, against 8.3° with no prediction.

Confirmed by Rithwik: camera yaw and pitch are variable inputs per frame, from the onboard IMU or gyroscope. Assume the sensors supply everything (angles and rates); no sensor modelling for now. Intrinsics fx, fy, cx, cy are variable inputs too: `predict_once()` takes them as plain numbers and `update()` accepts them per frame.

Assumptions he hasn't confirmed yet: NED world frame; v and a in pixel units.

## Open Items

- GitHub: `GS/` is its own git repo (branch `main`, initialised 2026-12-08, no commits yet). RBrain's `.gitignore` excludes `projects/GS/`. The GitHub repo is to be named `GS` under the account `rithwikspgr`; Claude can't create it from a session, so Rithwik creates the empty repo, then Claude commits (after asking) and pushes.
- Editor: Rithwik uses VS Code for this project. `.py` and `.code-workspace` files default to VS Code on his Mac.
- Real camera intrinsics (calibration output or sensor resolution + FOV).
- Source and units of v and a in the real pipeline (tracker? optical flow?).
- Whether a range or depth source exists.

## Next Steps (candidates)

- Feed it real detections from the YOLO pipeline in `YOLOnotes`.
- EKF version with pixels as the measurement.
- 3D state with range, which handles straight-line fly-bys properly.
- Plots of the simulation (truth vs prediction, covariance).

<div align="center">

# Stereo Motion Measurement

**From stereo camera images to inspectable 3D motion.**

A Windows desktop application for tracking a black circular marker, visualizing its trajectory, and reviewing recorded measurements.

![Version](https://img.shields.io/badge/version-0.2.0-blue)
![Platform](https://img.shields.io/badge/platform-Windows%2011-0078D6)
![Python](https://img.shields.io/badge/Python-3.11-3776AB)
![Interface](https://img.shields.io/badge/UI-PySide6-41CD52)
![Status](https://img.shields.io/badge/status-experimental-orange)
![Languages](https://img.shields.io/badge/languages-English%20%2F%20Simplified%20Chinese-64748B)

[Get started](#quick-start) · [Features](#features) · [Algorithms](#how-it-works) · [Data](#data-and-session-format) · [Roadmap](#roadmap)

**A software made by Siri.y**

</div>

<p align="center">
  <img src="docs/images/tracking.gif" alt="Stereo preview, live XYZ, and 3D trajectory" width="1000">
</p>

## Overview

Stereo Motion Measurement brings stereo acquisition, marker detection, triangulation, visualization, and session management into one desktop interface. It is intended for small-scale motion experiments, educational stereo-vision work, and investigation of practical tracking problems.

The project started from an interest in VR-style handheld tracking: seeing a real object's movement appear as a three-dimensional trajectory on screen. The current release focuses on a simpler, inspectable target: **one solid black circle on a light background**.

**Configure camera → create or import calibration → activate and save → select the marker in both views → track → save → replay.**

Raw measurements remain available alongside derived coordinates and filtered estimates. Tracking failures are recorded explicitly instead of being silently replaced with a predicted path.

> **Current scope:** single-marker position tracking. Colored-ball tracking, geometric sphere-center estimation, multiple objects, and IMU integration are future work. This release does not provide complete 6-DoF VR tracking or general-purpose scene reconstruction.

## What is new in v0.2.0

- **Camera setup in the sidebar:** device scanning, configurable capture backend, packed stereo layout, requested resolution/FPS, pixel format, eye order, and actual-stream preview.
- **Guided stereo calibration:** at least 30 accepted pairs, pose suggestions, measured cell width/height, coverage and tilt checks, held-out geometric checks, and explicit activation.
- **Calibration import and binding:** supported NPZ/OpenCV exports are checked against geometry, actual image size, capture settings, and file digest before use.
- **More flexible environment references:** checkerboard auto-detection or optional square counts, optional cell dimensions, all-corner robust fitting, better candidate continuity, and geometry scaled to analysis resolution.
- **Lighting diagnostics and a bounded enhancement fallback** for checkerboard assistance, plus time-plot, taskbar-icon, bilingual-layout, and failure-message fixes.

IMU development is separate from this desktop release. USB/BLE six-axis communication has been exercised on a development ESP32-C3/MPU6050 assembly, but the application does **not** yet receive IMU data, estimate fused pose, or track colored balls.

## Contents

- [Quick start](#quick-start)
- [Hardware and calibration](#hardware-and-calibration)
- [Camera setup and calibration workflow](#camera-setup-and-calibration-workflow)
- [Features](#features)
- [Using the application](#using-the-application)
- [Coordinates and reference frames](#coordinates-and-reference-frames)
- [How it works](#how-it-works)
- [Data and session format](#data-and-session-format)
- [Run and build from source](#run-and-build-from-source)
- [Validation and performance](#validation-and-performance)
- [Troubleshooting](#troubleshooting)
- [Roadmap](#roadmap)
- [Contributing](#contributing)
- [Acknowledgments and licensing](#acknowledgments-and-licensing)

## Quick start

### Portable Windows application

1. Download the v0.2.0 Windows x64 RAR from [Releases](https://github.com/sirikiki/Stereo-Motion-Measurement/releases).
2. Extract the entire archive to a writable folder and open `Stereo Motion Measurement.exe`.
3. Connect your stereo camera and open **Camera setup**. Check both views, then [create or import a calibration](#camera-setup-and-calibration-workflow). Click **Confirm and activate**, then **Save camera setup**.

### First tracking session

1. In **Monitor**, click **Open camera**. Put a solid black circle on a light card where both cameras can see it.
2. Click the center of the circle in each view and select **Start tracking**. Once XYZ appears, move the marker and watch the 3D trajectory.
3. Click **Stop tracking** to save the session. In **Sessions**, select the recording and click **Play session**.

## Hardware and calibration

| Item | Requirements |
| --- | --- |
| Computer | Windows x64 with an OpenGL-capable graphics driver. Tested on Windows 11. |
| Stereo camera | One UVC device with two equal-sized views in a single frame, packed side by side or top to bottom. |
| Optics | Rigid stereo mount, pinhole lenses and horizontal disparity after rectification. |
| Target | One solid black circle with a matte, light-colored border. |
| Calibration board | A flat checkerboard on a rigid backing and a ruler for measuring the cells. |

The test rig used a DECXIN-3412V1 camera with MJPG at 2560 × 960 and a requested 60 FPS. Choose the resolution and frame rate your camera supports.

Each rig needs its own stereo calibration for XYZ measurements. Set the focus before calibrating and recheck the calibration if you change the focus, resolution, crop, eye order or lens spacing.

## Camera setup and calibration workflow

### 1. Connect and verify the stream

1. In **Camera setup → Connection**, scan for your device or enter its index.
2. Select **Side by side** or **Top / bottom** and enter the **full frame size**. For example, a 2560 × 960 side-by-side frame gives each eye 1280 × 960 pixels.
3. Start preview and check the actual size, frame rate and eye order. Use the swap option if the views are reversed. If preview fails, try DirectShow or Media Foundation and switch between MJPG and YUY2.

### 2A. Create a calibration

1. Print the checkerboard at actual size and mount it flat. In **Capture calibration**, enter the number of **square columns × rows**. A board with 10 × 7 squares has 9 × 6 inner corners.
2. Measure and enter the **cell width and height in millimeters**. These measurements set the scale of the reconstructed positions.
3. Keep the camera fixed. Move the board through the suggested positions, distances and tilts, keeping its full border visible in both views. Hold it still and click **Capture pair**.
4. Collect **at least 30 accepted pairs**. Include views near the edges of the frame and tilt the board in different directions.
5. Click **Compute and check**. Review the fitting errors and the geometry and length checks on held-out pairs. If a check fails, capture more pairs in the suggested positions.

### 2B. Import an existing calibration

In **Results and import**, click **Import calibration** and select the file for your rig, resolution and eye order. For OpenCV YAML or XML files, select the unit of the translation vector (**m** or **mm**).

<details>
<summary><strong>Supported calibration files</strong></summary>

- **NPZ** — `K_left`, `D_left`, `K_right`, `D_right`, `R`, `T`, per-eye `image_size` and `units="m"`.
- **OpenCV** (`.yml`, `.yaml`, `.xml`) — the same physical parameters, with aliases `M1`/`K1`, `M2`/`K2`, `D1` and `D2`. Image dimensions can also use `image_width` and `image_height`.

The app computes rectification from the camera parameters and checks the resulting geometry.

</details>

### 3. Activate and save

For either workflow, click **Confirm and activate** in **Results and import**, then **Save camera setup**. Return to **Monitor** and use the [A1 → B → A2 test](#accuracy-validation-a1--b--a2) to check a known displacement.

## Features

| Area | Available now |
| --- | --- |
| **Monitor** | Stereo preview, marker overlays, live XYZ, full-session 3D trajectories, independent preview and recording |
| **3D interaction** | Rotate, pan, zoom, Monitor expand/restore, front/top/side views, fit trajectory, follow latest point, camera-origin visibility |
| **Position modes** | Absolute camera-origin coordinates and displacement from the session's first valid point, switchable live and in playback |
| **Filtering** | Optional One Euro filtering; raw measurements remain available |
| **Environment reference** | Independent horizontal/vertical references, automatic candidates, manual region guidance, checkerboard assistance |
| **Time plots** | Separate X/Y/Z curves from current or loaded sessions |
| **Accuracy validation** | General A1 → B → A2 displacement, stationary variation, and return-deviation checks |
| **Sessions** | Automatic saving, metadata, notes, folder access, single/batch deletion, undo for the most recent deletion batch |
| **Playback** | CSV loading, play/pause, seeking, 0.25× / 0.5× / 1× / 2× speeds, direct access to curves and return |
| **Camera setup** | Device/stream configuration, actual preview, guided capture, stereo calibration, supported file import, activation and binding |
| **Settings** | English/Simplified Chinese, depth limits, video, diagnostic images, reference protection |

Collapse the sidebar or hide individual views while tracking.

## Using the application

### Monitor and 3D controls

| Control | Action |
| --- | --- |
| **Open camera / Close camera** | Toggle preview. Closing the camera saves an active session. |
| **Start tracking / Stop tracking** | Create and finish an automatically saved session |
| Left-click a camera image | Select/reselect the marker in that view |
| Left-drag the 3D view | Rotate |
| Middle-drag | Pan |
| Mouse wheel | Zoom |
| Double-click the 3D view | Reset and fit |
| Expand icon on Monitor | Expand into the work area; click again or press **Esc** to restore |
| **Center trajectory** | Fit the currently available trajectory |
| **Follow target** | Center the latest valid point |
| **Camera origin** | Show/hide the optical-origin marker, label, and guide |
| **Front XZ / Top XY / Side YZ** | Select a standard view |
| **Absolute / Relative** | Change position reference without rewriting raw XYZ |
| **Filter off / Filter on** | Switch raw/filtered display |

The 3D view shows the full trajectory of the current session.

![Stereo camera views and live 3D trajectory](docs/images/monitor.png)

### Time plots

Open **Time plots** to compare X, Y and Z over time. Choose the current session, load a CSV or open the plots from **Playback**. Gaps mark rejected observations.

![X, Y and Z over time](docs/images/time-plots.png)

### Optional environment reference

Use a level surface or a vertical wall to orient the display when the camera is tilted. Set the reference before tracking.

1. Open the camera and select **Environment reference**. Choose **Horizontal plane**, **Vertical plane** or set both.
2. In **Auto**, hover over a detected surface to preview its grid, then click to confirm.
3. In **Manual**, right-click at least three points around the surface in either image. Click the first point to close the outline and start the search.
4. Check the green grid against the surface. Use **Clear** to reset the reference after moving the camera.

A horizontal plane sets the up direction. A vertical plane sets the horizontal heading.

For a plain desk or wall, enable **Checkerboard assistance** and place a flat board against the surface. Keep the board visible in both views. Leave square counts blank for automatic detection or enter columns × rows. Cell dimensions are optional here because stereo calibration already supplies the scale.

With **Reference protection** enabled, the app clears the reference, stops tracking and saves the session when it detects camera movement. Playback uses the reference saved with each recording.

![Environment reference with an accepted plane](docs/images/environment-reference.png)

### Accuracy validation: A1 → B → A2

1. Mark two positions, A and B, on a guide. Measure their separation and enter it under **Reference displacement** in millimeters.
2. Start tracking and hold the marker still at A. Click **Record A1 · 5 s**.
3. Move to B and click **Record B · 5 s**. Return to A and click **Return to A · 5 s**.
4. Compare the measured displacement with the reference. Check the standard deviation at each position and the distance between the two readings at A.

Each stage requires at least 20 valid points, 80% valid frames and 4.5 seconds of coverage.

### Sessions and playback

**Sessions** shows the percentage of valid frames, status and notes for each run. Use **Open folder** to access the files. **Undo delete** restores the most recent deletion batch during the current app run.

Select **Play session** or use **Playback → Open CSV / session**. Scrub the timeline, change speed or switch between absolute, relative, raw and filtered coordinates. Playback animates the recorded coordinates and trajectory.

![Session playback and timeline](docs/images/playback.png)

### Settings

- **Language / 语言** — Close the camera to switch between English and 简体中文.
- **Depth limits** — Set the minimum and maximum depth in meters. The defaults are 0.2 and 3.0 m.
- **Video recording** and **Diagnostic images** — Save raw stereo video or periodic snapshots.
- **Reference protection** — Stop and save tracking when the camera moves.

Click **Save settings** to apply changes.

![Application settings in English](docs/images/settings.png)

## Coordinates and reference frames

By default, directions are defined for a person facing the camera:

| Axis | Positive direction |
| --- | --- |
| **X** | The person's right |
| **Y** | Toward the camera |
| **Z** | Up in the camera-based convention |

**Absolute** positions use the optical center of the rectified first camera. **Relative** positions measure displacement from the first valid point of the session. The interface shows millimeters, and CSV coordinates use meters.

For a raw point `p`, first valid point `p0` and display rotation `R`:

```text
absolute display position = R · p
relative display position = R · (p − p0)
```

An environment reference changes `R`. Rotating the 3D view only changes the viewpoint.

## How it works

```mermaid
flowchart LR
    A[Stereo UVC stream] --> B[Split and rectify]
    B --> C[Seeded marker detection]
    C --> D[Geometry checks and triangulation]
    D --> E[Raw XYZ and validity]
    E --> F[Timestamped session files]
    E --> G[Display rotation and optional filtering]
    G --> H[3D view and time plots]
    B --> I[Optional plane references]
    I --> G
```

The app rectifies the stereo pair and searches near the selected marker in each view. It uses Otsu thresholding, contours and image moments to locate each center. It triangulates the two centers and checks epipolar alignment, depth and reprojection error.

The optional **One Euro** filter adjusts smoothing to the marker's 3D speed. Raw coordinates stay available for analysis.

| Task | Method | Source |
| --- | --- | --- |
| Stereo calibration | Corner refinement, fixed-intrinsics stereo calibration and held-out checks | `camera_setup.py`, `camera_dialog.py` |
| Marker detection | Local thresholding, shape and contrast checks | `marker_tracking.py` |
| 3D reconstruction | Rectification and triangulation | `stereo_reconstruction.py` |
| Plane references | StereoSGBM depth and robust plane fitting | `environment.py`, `plane_selection.py`, `plane_patches.py` |
| Checkerboard assistance | Stereo corner matching and all-corner plane fitting | `board_reference.py` |
| Camera movement | ORB feature matching and PnP with RANSAC | `environment.py` |
| Filtering | One Euro filter with 3D speed adaptation | `filtering.py` |
| Recording and playback | Queued CSV writes and timestamped replay | `storage.py`, `capture.py` |

Source files are in [`source/`](source/).

## Data and session format

Each recording has its own folder under `data/sessions/`. Keep these files together for playback.

| File | Contents |
| --- | --- |
| `measurements.csv` | Timestamps, marker centers, raw XYZ, display coordinates, filtered estimates and validity flags |
| `report.json` | Camera settings, reference frame, filtering and validation results |
| `calibration.npz` | Stereo calibration used for the session |
| `user_annotations.json` | Saved notes |
| `raw.avi`, `diagnostic_images/` | Optional video and snapshots |

For analysis, use `host_read_complete_ns` for the host frame-read time in nanoseconds and `x_m`, `y_m`, `z_m` for raw coordinates in meters. When `valid` is false, check `reason` for the rejection cause. Missing coordinates appear as gaps in playback.

## Run and build from source

Install **64-bit Python 3.11** on Windows. From PowerShell, clone the repository and install the dependencies listed in [`requirements.txt`](requirements.txt).

```powershell
git clone https://github.com/sirikiki/Stereo-Motion-Measurement.git
cd Stereo-Motion-Measurement
py -3.11 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
Copy-Item config/defaults.json config/settings.json
.\.venv\Scripts\python.exe source/app.py
```

### Build a portable folder

```powershell
.\.venv\Scripts\python.exe build.py
```

The build creates `dist/Stereo Motion Measurement/`. The script copies `calibration/` into the package. Use a clean checkout for distribution.

## Validation and performance

On the development rig, checkerboard reference detection took about **0.5–1 second** in the recorded examples. Tests included normal lighting, window light and shadows, horizontal and vertical references, and recovery after one camera lost sight of the board.

Offline checks cover stereo geometry, calibration import, degraded images and playback. To test your own setup, run the [A1 → B → A2 test](#accuracy-validation-a1--b--a2) and compare the measured displacement and return distance.

## Troubleshooting

| Symptom | What to check |
| --- | --- |
| No preview | Check the USB connection, device index and Windows camera access. Close other apps using the camera. |
| Views are cropped or reversed | Check the packed size, layout and eye order in **Camera setup**. |
| Preview works but tracking is disabled | Match the calibration to the stream, then activate it and save camera setup. |
| Marker lost after occlusion | Check lighting and the light border around the circle. Reselect the center in both views. |
| Green circles but no XYZ | Check the depth limits, eye order and calibration. The two detections must pass stereo geometry checks. |
| Level motion changes Z | Check the camera tilt and set a horizontal reference. |
| Desk or wall detection fails | Try a larger textured area or use **Checkerboard assistance**. |
| Gaps in a trajectory | Check `valid` and `reason` in `measurements.csv`. |
| Language switch unavailable | Close the camera first. |

## Roadmap

- [x] Stereo tracking, triangulation and interactive 3D trajectories
- [x] Session recording, time plots and CSV playback
- [x] Guided stereo calibration, import and activation
- [x] Plane references, checkerboard assistance and lighting feedback
- [x] English and Simplified Chinese interfaces
- [ ] Improve tracking through occlusion and around similar targets
- [ ] Add colored-ball tracking and estimate sphere centers
- [ ] Test more cameras and lighting conditions
- [ ] Synchronize IMU and camera data for sensor fusion experiments
- [ ] Explore multiple-object tracking
- [ ] Publish example sessions and repeatable validation procedures

## Contributing

For a bug report, include the app version, camera model, actual frame size and the steps that reproduce the issue. A short CSV with its `report.json` or a stereo image pair can help diagnose tracking problems.

For a pull request, describe the change and how you tested it.

## Support & get involved

- ⭐ **Star** the repository to show your support.
- 🍴 **Fork** it to experiment, customize, or contribute improvements.
- 🐛 **Open an issue** with reproducible bugs or concrete feature requests.
- 👀 **Watch** the repository for updates.
- 💬 **Join Discussions** to ask questions, share your camera setup, and suggest ideas.

Feedback from different cameras and real experiments is especially valuable to me!

## Acknowledgments and licensing

- [OpenCV calibration and 3D geometry](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html): rectification, StereoSGBM, and triangulation.
- [NumPy](https://numpy.org/) and [SciPy](https://scipy.org/): numerical operations and optimization.
- [Qt for Python / PySide6](https://doc.qt.io/qtforpython-6/), [pyqtgraph](https://github.com/pyqtgraph/pyqtgraph), and [PyOpenGL](https://pyopengl.sourceforge.net/): interface and visualization.
- [One Euro Filter](https://github.com/casiez/OneEuroFilter), Casiez, Roussel, and Vogel, CHI 2012: adapted here using a 3D speed norm.
- [PyInstaller](https://pyinstaller.org/): portable Windows packaging.

Developed with AI-assisted coding and debugging, hands-on experiments and user feedback. Third-party components retain their own licenses. The project license is pending.

---

<div align="center">

**A software developed by Siri.y — and no, not *that* Siri on your iPhone :D**

Built for experiments that can be inspected, replayed, and questioned.

</div>

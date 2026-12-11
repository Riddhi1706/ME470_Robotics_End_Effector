# ME470 — Camera-Guided Piezoelectric Robotic End Effector

**University of Illinois Urbana–Champaign · ME470 Senior Design · Fall 2026**

This project develops a compact, compliant piezoelectric microgripper for a Mecademic MECA500 robot. The system combines a piezoelectric actuator, strain-gauge sensing, an ESP32-based gripper controller, an eye-in-hand ESP32-S3 camera, and Python orchestration to support pick-and-place experiments involving a thin chip and a narrow receiving slot.

> **Project status:** Prototyped and integrated in software; individual hardware tests have been performed. Camera-assisted alignment is primarily an **operator-supervised measurement**, not a validated autonomous visual-servoing system. Confirm the exact code and files present in this repository before using the commands below.

## System overview

| Subsystem | Purpose | Implementation |
|---|---|---|
| Robotic manipulator | Position the end effector for pick-and-place | Mecademic MECA500; Python `robots_os` interface |
| Compliant microgripper | Grasp and release thin workpieces | Piezoelectric actuation through compliant mechanism |
| Gripper control | Issue open/close commands | ESP32 TCP server, DAC, high-voltage piezo driver |
| Vision | Observe chip and receiving slot | XIAO ESP32-S3 Sense camera; HTTP JPEG/MJPEG; Python/OpenCV |
| Strain measurement | Monitor gripper deformation | Bonded strain gauge, Wheatstone bridge, NAU7802 ADC |

### Conceptual data flow

```text
Camera (ESP32-S3) -> HTTP image -> OpenCV: slot/chip references -> pixel offset
                                                                 |
                                                                 v
                                                        Operator review
                                                                 |
MECA500 <---------------------------- Python robot sequencer ----+
                                                                 |
Piezo driver <- DAC <- ESP32 TCP controller <- OPEN/CLOSE commands

Strain gauge -> Wheatstone bridge -> NAU7802 -> ESP32 -> strain estimate
```

**Important distinction:** A slot-width measurement can provide a local approximate image scale in mm/pixel. It does **not** by itself determine a robot-coordinate correction. Automatic XY visual servoing would require a validated camera-to-robot transformation or an image Jacobian, including checks for camera depth, orientation and measurement uncertainty.

## Repository structure (confirmed from repository screenshots)

The following files and folders are visible on the `main` branch in the supplied screenshots. Contents of subfolders were **not** individually inspected.

```text
ME470_Robotics_End_Effector/
├── camera_functioning/
│   ├── CameraWebServer/       # Camera firmware folder; internal files not audited
│   ├── camera_images/         # Image assets; contents not audited
│   └── scripts/               # Camera Python scripts; contents not audited
├── 10-second-hold-test.ino    # Development hold test
├── ME470_Gripper_TCP_Server_fin.ino
├── README (1).md             # Currently uploaded README filename
└── me470_full_pick_place_tcp.py
```

**Suggested cleanup:** rename `README (1).md` to `README.md` so GitHub consistently identifies it as the repository's primary documentation. Retain the original file until this replacement has been reviewed. Confirm that the camera firmware folder includes the complete sketch and dependent headers/source files (for example `board_config.h` when required by that firmware).

### Script roles and status

| Visible path | Purpose inferred from filename/project history | Verification |
|---|---|---|
| `ME470_Gripper_TCP_Server_fin.ino` | ESP32 piezo TCP server | Presence verified; contents not reviewed |
| `10-second-hold-test.ino` | Actuator hold-time experiment | Presence verified; contents not reviewed |
| `me470_full_pick_place_tcp.py` | MECA500 pick/place and TCP gripper control | Presence verified; contents not reviewed |
| `camera_functioning/CameraWebServer/` | ESP32-S3 camera firmware | Folder visible; build completeness not verified |
| `camera_functioning/scripts/` | Camera alignment/calibration implementations | Folder visible; actual filenames not verified |
| `camera_functioning/camera_images/` | Camera images | Folder visible; actual images not verified |

**Not established by the screenshots:** a committed, tested combined camera+robot runner; NAU7802 strain-gauge firmware; mechanical CAD; wiring schematic; final BOM; validation datasets; `requirements.txt`; a license. These may exist elsewhere, but their presence cannot be inferred from the screenshots.

Keep superseded experimental scripts in an explicitly labeled development or archive directory, and designate one tested entry point for each operating mode. Generated calibration files and camera IP settings should be handled as local setup data rather than assumed universally valid.

## Hardware architecture

### Piezoelectric gripper

The microgripper uses a high-voltage piezoelectric actuator and a compliant mechanism. The ESP32 receives TCP commands and controls a DAC feeding a piezo driver. In the tested command convention:

- `OPEN` drives the actuator toward the energized/open configuration.
- `CLOSE` reduces the actuator command toward the unenergized/closed configuration.
- A firmware watchdog or timed auto-close may be enabled; check the flashed firmware and the mechanical state before operation.

**Electrical safety:** The piezo stage operates at voltages well above ESP32 logic levels. Verify the actuator's voltage rating, driver gain, DAC reference and ground arrangement before energizing it. A network acknowledgement indicates the controller processed a command; it does not independently verify jaw position or grasp force.

### Strain measurement

A bonded strain gauge is read through a Wheatstone-bridge circuit and NAU7802 ADC. Digital filtering reduces high-frequency fluctuations. A first-order exponential moving average can be written as:

\[
\varepsilon_f[k]=\alpha\varepsilon_m[k]+(1-\alpha)\varepsilon_f[k-1].
\]

The project evaluated smoothing with \(\alpha=0.30\), observing increased lag, and subsequently investigated \(\alpha=0.65\). A strain-to-jaw-displacement calibration requires independently measured displacement data and must not be assumed transferable across hardware adjustments.

### Camera-based alignment

The eye-in-hand camera observes the gripped chip and receiving slot near the approach pose (P3). A reference image is used to choose a region of interest (ROI), slot center, and chip insertion center. Depending on the fixture version and image quality, tracking may use grayscale edges or color-contrast features followed by template matching.

The image error is:

\[
\mathbf e_{px}=\begin{bmatrix}u_{slot}-u_{chip}\\v_{slot}-v_{chip}\end{bmatrix}.
\]

If a physically measured slot width \(w_{mm}\) spans \(w_{px}\) pixels, the approximate local scale is \(s=w_{mm}/w_{px}\) mm/pixel. This represents an image-plane estimate at the slot's depth, not a calibrated world-frame XY movement.

## Software prerequisites

- **Python 3** with `opencv-python`, `numpy`, and `requests`.
- A locally configured version of **`robots_os`** for MECA500 control (obtain from the lab's approved source; do not assume it is publicly pip-installable).
- Arduino IDE with the appropriate ESP32 board support for **XIAO ESP32-S3 Sense** and the gripper-controller board.
- A complete compatible ESP32 CameraWebServer sketch, including its camera pin configuration and any required HTTP server sources.

For image analysis dependencies:

```bash
python -m pip install opencv-python numpy requests
```

Do not install or execute unknown robot-control packages without confirming their origin and API version.

## Getting started

### 1. Install prerequisites

Install Python and image-analysis dependencies:

```bash
python -m pip install opencv-python numpy requests
```

Robot control requires the lab's approved version of `robots_os`, correctly configured for the MECA500; it is **not** supplied or verified by this README. Install Arduino IDE and the compatible ESP32 board support to flash the camera and gripper firmware.

### 2. Verify each controller independently

Flash and test the complete camera sketch within `camera_functioning/CameraWebServer/`. Check the serial monitor for the current camera IP and confirm that its `/capture` endpoint returns a valid image. Separately test the piezo firmware in `ME470_Gripper_TCP_Server_fin.ino` using the lab's bench procedure, with the high-voltage stage isolated as appropriate.

IPs previously used in the lab—camera `172.16.106.250`, piezo controller `172.16.101.94`, robot `192.168.0.100`—are **historical**, and must be verified before every test. A successful Wi-Fi connection does not guarantee the camera is reachable from the laptop on a managed network.

### 3. Camera alignment and calibration

Locate the current camera script in `camera_functioning/scripts/`. Since the screenshots do not show its filenames, this README intentionally does not assert a particular Python command for it. For scripts supporting `--calibrate` and `--monitor`, the intended workflow is:

1. Position the gripped chip and fixture so their features are visible, without commanding robot motion from the camera code.
2. Calibrate: select the green-slot fixture region, actual slot center, chip reference and slot-width endpoints if physical scale is used.
3. Enter the independently measured slot width and save calibration.
4. Monitor: confirm that the slot cross, chip cross, and image-alignment status remain stable over repeated frames.
5. On a lost connection, uncertain template match, or changed camera geometry, mark the alignment **unconfirmed** and recalibrate as needed.

The image error is `slot center − chip reference`, in pixels. A local mm/pixel scale measured from slot width does **not** establish the sign or magnitude of a safe world-frame robot correction.

### 4. Robot and gripper sequence

The visible root script is `me470_full_pick_place_tcp.py`. Review its source, options, dependencies and actual coordinate frames **before** executing. The conceptual project trajectory is:

```text
HOME -> P1 -> OPEN -> P2 -> CLOSE -> P1 -> P3
     -> camera alignment assessment (if integrated)
     -> operator-confirmed P4 -> OPEN -> P3 -> CLOSE -> HOME
```

Do not assume the visible root script has an integrated camera assessment: its implementation has not been inspected. The version of the project discussed during development used P3 at `(-129, 28, 155, -90, 90, 0)` and P4 at `(-129, 28, 148, -90, 90, 0)` in a project-defined world frame, but those values are not a substitute for current robot and tool calibration.

**Safety:** A screen reading of `IMAGE ALIGNED` does not verify chip rotation, insertion clearance, Z-height or jaw position. No automatic camera-to-robot XY motion should be enabled until the image Jacobian, pose transforms, motion bounds and loss-of-camera behavior have been independently validated on hardware.

## Configuration and calibration records

For reproducible experiments, record:

- Firmware versions and camera sensor/actual image resolution.
- Robot base/tool transforms, approach poses and commanded speeds.
- Camera focal distance, lighting, ROI, template and reference point selections.
- Slot and chip dimensions, how these were measured, and uncertainty.
- Slot-matching thresholds, image error and repeatability across static frames.
- Piezo DAC/driver voltage limits, OPEN/CLOSE timing and watchdog behavior.
- Strain-gauge zeroing, gain, filtering coefficient and displacement-fit parameters.

Do not commit passwords, private network credentials or sensitive laboratory access details.

## Testing and validation checklist

- [ ] Firmware builds and starts correctly after reset.
- [ ] Camera `/capture` responds with a correctly decoded image.
- [ ] Slot and chip references appear at the actual physical features.
- [ ] Multiple stationary images produce repeatable alignment estimates.
- [ ] Uncertain image matches and lost connections produce **no valid alignment claim**.
- [ ] Piezo voltage stays within actuator specifications across all commands.
- [ ] Jaw OPEN/CLOSE operation is verified independently of network ACK messages.
- [ ] NAU7802 baseline and strain response are reproducible.
- [ ] Robot preview and world-to-base transforms are checked before motion.
- [ ] P3/P4 approach and retract are physically collision-checked.
- [ ] Automatic camera-based world XY correction remains disabled until validated.

## Known limitations and future work

1. **Vision robustness:** Lighting, focus, glossy surfaces and fixture color changes affect matching. Improved ROI selection, repeatability studies and feature tracking are needed.
2. **Perspective and depth:** Chip and slot can be at different depths, so a single mm/pixel scale is not a general world-coordinate calibration.
3. **Autonomous correction:** True closed-loop XY correction requires a measured image Jacobian or calibrated camera model, uncertainty handling and enforced motion bounds.
4. **Sensing integration:** Strain-based jaw displacement/force estimates should be validated against independent physical measurements.
5. **Reproducibility:** Pin maps, BOM revisions, actual firmware sketch dependencies and performance results should be linked from the committed repository.

## Documentation to include

To make this repository a complete and reproducible project archive, consider adding the final design report, system wiring and power distribution, CAD and manufacturing files, firmware for both ESP32 controllers, calibration procedures, the approved integrated Python program, experimental datasets and test criteria. For readers who do not have access to the lab hardware, include representative screenshots and a non-hardware demonstration of image analysis.

## Contributors and attribution

**ME470 senior-design project team — University of Illinois Urbana–Champaign.** Add the full names and contributions of the project team, faculty adviser and laboratory collaborators as appropriate. Do not publish private contact details without permission.

## License

No license is asserted here. If the repository is intended for public reuse, select and add an explicit license after checking dependencies, third-party code and project-sharing requirements.

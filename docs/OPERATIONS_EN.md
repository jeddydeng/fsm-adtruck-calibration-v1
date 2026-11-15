# Black vehicle deployment and calibration runbook

This document is for maintainers and other agents. Use **black_vehicle**, not main
or white_truck. The Chinese operator guide is [BLACK_VEHICLE.md](BLACK_VEHICLE.md).
Do not infer physical GMSL directions, substitute another vehicle's calibration,
or modify live Autoware merely because a solver produced a file.

## Current measured sensor profile

The four fisheyes now connect directly to IPC USB at 800x600 MJPEG; Pi/gateway instructions below are legacy opt-in workflows, not current defaults. Fixed USB ports are front=9, rear=8.1, left=14, right=7. GMSL card0 channels 0/3/4/5/6/7 are rear-left/rear/front/front-left/front-right/rear-right; device nodes resolve dynamically. Measured intrinsics and the 2026-11-13 extrinsic results are documented in [the parameter directory](../config/black_vehicle/extrinsics/20261113/README.md). Degree and radian exports are separate. Live Autoware TF is not overwritten by a pull.

## Checkout and environment

```bash
mkdir -p ~/projects
cd ~/projects
git clone --branch black_vehicle --single-branch https://github.com/jeddydeng/fsm-adtruck-calibration-v1.git
cd fsm-adtruck-calibration-v1
git branch --show-current
# Existing Ubuntu 22.04 / ROS Humble with system dependencies:
PYTHON_BIN=/usr/bin/python3 ./install.sh --python-only
./scripts/build.sh
./install.sh --check
```

Every checkout needs its own .venv and ros_ws build/install. Never copy these from
another host. Use system Python 3.10 for Humble, not conda. A fresh dedicated
Ubuntu 22.04 can instead run PYTHON_BIN=/usr/bin/python3 ./install.sh --full;
this installs system/ROS/Python dependencies, builds, and verifies. Review
environment/apt.txt and requirement.txt. Run as a normal user; sudo is requested
only where needed. Re-login for video/dialout groups after full installation.

Existing ROS but missing native dependencies: install the apt list plus
ros-humble-{rmw-cyclonedds-cpp,robot-state-publisher,xacro,cv-bridge,rosbag2-storage-mcap}
after reviewing system changes, then repeat python-only/build/check. See Chinese
guide for copyable commands. Check branch and working-tree state before updates;
never force-reset local configurations. With a clean black_vehicle checkout use
git pull --ff-only, then reinstall dependencies and rebuild.

Defaults: config/vehicle.env, ROS domain 0, CycloneDDS, localhost-only.
Optional config/local.env overrides these; its example is black-specific.
New dependencies/ROS sources do not initialize the PCI card, configure sensor
network interfaces, install a Pi sender, or install Autoware.

## Hardware contract and boot sequence

- Four RoboSense lidars: top RSHELIOS_16P 6700/7789, left RSHELIOS 6701/7790,
  right RSHELIOS 6702/7791, rear RSE1 6699/7788. Preserve frame/topic mapping in
  config/black_vehicle/station.yaml and rslidar.yaml.
- Six GMSL inputs: /dev/video0,3,4,5,6,7, UYVY 1920x1080, internal trigger 10 Hz.
  Inputs 1/2 are empty; names are gmsl_videoN, not guessed viewing directions.
- Four Pi187 fisheyes: 192.168.1.187, native MJPEG 800x600 at 10 Hz;
  front=ID03, rear=ID02, left=ID01, right=ID04. Do not resize to 1600x1200.
- traffic_light_front is a retained fifteenth slot, enabled=true, installed=false,
  required=false. Missing traffic never blocks the other fourteen sensors.

Run ./drivers/black_vehicle/gmsl_camera_init.sh in the login terminal if needed.
Joint and GMSL intrinsic entry points initialize automatically. The included
supplier module is for **5.15.105-0515105-generic** only. Other kernels require a
supplier-compatible SDK selected with GMSL_SDK_BASH; never bypass vermagic checks.
Preserve vendor files, provenance and licenses. Do not use --force during capture.

GMSL admission compares the resolved video sysfs device with
/sys/class/xdma/xdma0_user/device and validates PCI ID 10ee:9038. Bus renumbering
is allowed; another card, missing identity or wrong ID is rejected. An explicit
expected_pci_address is still enforced for custom deployments. Both joint capture
and independent GMSL ROS publication use camera_identity.check_pci_camera.

Ensure lidar destination IPs match the IPC sensor NIC. Reuse existing publishers
and the local Pi gateway; do not bind duplicate UDP/HTTP ports. Joint startup
manages a gateway if absent. For fisheye-only intrinsic capture, check
http://127.0.0.1:8086/api/stream/status first; if absent keep
./scripts/start_pi_receiver.sh fisheye running in another terminal. The Pi sender
must already run on the Pi, not on the IPC. Independent GMSL ROS publication
(./drivers/black_vehicle/start_gmsl_ros.sh) conflicts with direct V4L2 capture.

Check disk mounting/free space before capture. CALIBRATION_DATA_ROOT can select
an actually mounted disk via config/local.env; an unmounted directory silently
uses the system filesystem. No 2 TB disk availability is assumed.

## 1. Intrinsics

Board: ChArUco 12x8, 0.070 m squares, 0.050 m markers, DICT_5X5_100;
outer 0.900x0.620 m, active 0.840x0.560 m. Verify printed geometry.

Run ./start_intrinsics.sh on the IPC desktop:
keys 1..6 select video0,3,4,5,6,7; 7/8/9/0 select front/rear/left/right fisheyes;
'-' is the optional traffic input and currently exits with an explicit skip.
Collect varied distances, tilts and center/edge/corner coverage. Stop in the
preview using q/w/e/a/s/d/z/x/c or terminal Ctrl+C, maximum 1200 seconds.
CAMERA_CAPTURE_HEADLESS=1 and CAMERA_CAPTURE_DURATION_SEC=60 support bounded
SSH diagnosis without a preview.

Default output: data/camera_data/NAME_TIMESTAMP/{raw_video_mjpg.avi,images/,capture.json}.
Exit 2 means fewer than 20 accepted ChArUco images, not a crash; video remains.
The default capture target is 70 views. A no-board recording is not calibration.

```bash
./solve_intrinsics.sh 1 /absolute/gmsl_video0_session
./solve_intrinsics.sh 7 /absolute/fisheye_front_session
```

The selected key must match the capture. Pinhole output is under output/intrinsics;
fisheye output is a timestamped directory containing camera_info.yaml/report.json.
Fisheye quality failure exits 3. Review quality reports, coverage, stability and
undistorted images; do not override failed quality flags. Copy approved CameraInfo
files to config/black_vehicle/intrinsics/NAME.yaml. For BEV also retain a root with
fisheye_NAME/{camera_info.yaml,report.json} for all four directions. Restart the
station after changing intrinsics so subsequent captures snapshot the new files.

## 2. Joint lidar/camera extrinsics

Use four 0.900x0.900 m Tag16h5 AprilGrid boards, 6 columns x 5 rows, 0.108 m tags,
horizontal gaps 0.0304 m, vertical gaps 0.065 m. Full layout/IDs/corner convention
are in config/boards.yaml and the black station profile, not arbitrary single tags.

Run ./start_joint.sh and visit http://127.0.0.1:8765. For remote access use
ssh -N -L 8765:127.0.0.1:8765 cityu02@100.93.32.20 and browse locally.
Keep the vehicle stationary; arrange front/rear/left/right targets in overlapping
roof-lidar/other-lidar/camera views. Move one board between saves through distinct
positions, ranges, heights and tilts; wait for fresh, unobstructed frames and for
each save to finish. Record board moves. Detection gates are advisory, not a
capture lock. Keep raw datasets even when detection needs later review.

Default output: data/raw_extrinsic_data/CAPTURE_ID, with cameras/, lidars/,
intrinsics/, configuration snapshots and manifest.json. Expect 4 PCD + 10 PNG,
complete_required_sensor_set=true, missing_optional_sensors=['traffic_light_front'].
Offline/stale sensors are skipped and recorded; save success alone does not
mean completeness or calibration validity. PCDs preserve full frame fields.

The supplied initial_extrinsics.yaml contains only the four lidar initial poses
from existing black Autoware. Add measured camera_link initial poses to a copy:
parent, xyz_m (meters), rpy_deg (fixed XYZ Euler, degrees).
camera_link uses X forward/Y left/Z up; optical uses X right/Y down/Z forward.
The transform maps child coordinates into the parent. Missing current intrinsics
or camera initial poses yields an explicit unsolved camera, never a fabricated fit.

```bash
./solve_joint.sh fixed-boards --data-root /absolute/captures \
  --initial /absolute/black_initial_with_cameras.yaml --output /absolute/result.yaml
```

Black fixed-boards dispatches the generic target solver using each capture's roof
board observations, not hard-coded historical Part1/2 vehicle names. Review quality
success, residuals, observations and independent projections/overlaps. At least
five valid observations and nondegenerate board-center geometry are required.
Output is referenced to the roof lidar; it does not automatically update Autoware.

## 3. Fisheye BEV

Use a separate dataset on flat ground with the stationary vehicle and four
face-up corner boards, preferably visible in adjacent fisheyes. Keep camera
resolution/focus unchanged. Capture 14 groups: 3 initial, 6 after moving all boards
outward by +/-0.45 m in EACH X/Y component, 5 after a second identical move.
Do not interpret 0.45 m as total diagonal distance. Preserve board orientation.

Create a text file listing exactly those 14 capture directory names, one per line
in stage order, no comments/blank lines. Keep the approved four intrinsic report
directories and actual black camera extrinsics. Replace every placeholder:

```bash
./solve_bev.sh detect --data-root /captures --group-list /groups.txt \
  --intrinsics-root /intrinsics --output /detections
./solve_bev.sh absolute --data-root /captures --detections /detections/board_detections.jsonl \
  --intrinsics-root /intrinsics --camera-extrinsics /black_extrinsics.yaml \
  --vehicle-roof-xyz-rpy X,Y,Z,ROLL,PITCH,YAW --output /baseline
./solve_bev.sh relative --data-root /captures --selected /groups.txt \
  --raw-index /detections/raw_image_index.txt --baseline /baseline --output /relative_bev
./solve_bev.sh verify --data-root /captures --package /relative_bev --baseline /baseline
```

The roof pose must be measured in the chosen vehicle/ground frame, translation
in meters, angles in degrees. Never silently accept the old vehicle's default.
Review reports, validation images and stitched previews. Remaps are 512x512
target-BEV-to-source maps with valid source positions inside 800x600. Passing
relative ground stitching does not establish absolute body-pose accuracy.

## Cleanup, optional traffic and validation

./stop.sh stops only this checkout's managed background processes and restores
Pi mode. It preserves pre-existing services. Foreground intrinsic capture,
manually started Pi receiver and GMSL ROS publisher stop in their own terminals
with Ctrl+C. Never remove power while writing. Do not kill unrelated Autoware.

Traffic camera workflow is retained: ./traffic_cam_start.sh, intrinsic '-', and
./solve_joint.sh traffic. Future deployment must set installed=true and validate
the publisher/topic, DDS settings, intrinsics and pose. Current absence is normal.

./install.sh --check is software/config validation. ./scripts/smoke_station.sh
uses isolated ROS domain 193 and synthetic publishers. Hardware acceptance
./scripts/validate_black_capture.sh opens real devices; run only while idle.
./scripts/validate_black_workflows.sh exercises the three synthetic solver flows;
outputs are explicitly SYNTHETIC and never installed as vehicle parameters.
CI covers both Humble and Jazzy software builds; black physical acceptance remains
Humble-only. See [BLACK_VALIDATION.md](BLACK_VALIDATION.md) for observed evidence,
not inferred hardware guarantees. Historical result/ and config/intrinsics/
artifacts are reference regressions, not black calibrations.

# USB CDC + Chessboard Hand-Eye Calibration

This calibration-only workflow is aligned to:
- HikRobot camera, 1280x960
- DJI C-board via `/dev/ttyACM0`
- SP `io::Gimbal` USB protocol
- 12x9 checkerboard squares => 11x8 internal corners
- 15 mm square size
- verified camera intrinsics in `configs/calibration.yaml`

## Coordinate convention

SP gimbal frame:
- +X forward
- +Y left
- +Z up

The measured DJI C-board axis relation is:

```yaml
R_gimbal2imubody: [0, -1, 0,
                   1,  0, 0,
                   0,  0, 1]
```

This maps the SP mechanical frame into the IMU body frame. With this matrix,
the converted SP pitch agrees with the C-board `raw_pitch` measurements.

## Build

```bash
cmake -S . -B build
cmake --build build --target capture_handeye_usb calibrate_robotworld_handeye_usb -j$(nproc)
```

## Capture

Fix the checkerboard rigidly. Keep the robot base fixed. Move only the rigid
camera + C-board gimbal assembly.

```bash
rm -rf assets/handeye_data
mkdir -p assets/handeye_data

./build/capture_handeye_usb \
  configs/calibration.yaml \
  --output-folder=assets/handeye_data
```

At each pose:
1. move the gimbal;
2. stop fully;
3. wait about 0.3-0.5 s;
4. confirm BOARD FOUND;
5. press S.

Each sample saves:
- `N.jpg`
- `N.txt` containing `w x y z`

Recommended first check: 8-12 varied poses.
Recommended final solve: 20-30 varied poses using both yaw and pitch.

## Solve

```bash
./build/calibrate_robotworld_handeye_usb \
  assets/handeye_data \
  --config-path=configs/calibration.yaml \
  --output=configs/handeye_result.yaml
```

For no per-image GUI:

```bash
./build/calibrate_robotworld_handeye_usb \
  assets/handeye_data \
  --config-path=configs/calibration.yaml \
  --output=configs/handeye_result.yaml \
  --no-display=true
```

The output contains:
- `R_gimbal2imubody`
- `R_camera2gimbal`
- `t_camera2gimbal`
- board-pose consistency diagnostics

`t_camera2gimbal` is in meters.

## Applying the result

Copy the following three keys from `configs/handeye_result.yaml` into the runtime
config used by `Solver`:
- `R_gimbal2imubody`
- `R_camera2gimbal`
- `t_camera2gimbal`

Also replace runtime camera intrinsics with the verified values from
`configs/calibration.yaml`.

Do not average old and new matrices.

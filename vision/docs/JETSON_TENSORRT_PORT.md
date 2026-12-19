# SP Vision 25 -> Jetson Orin NX 8GB TensorRT port

## What changed

The SP auto-aim pipeline remains:

`Camera -> YOLO -> Armor -> Solver(PnP) -> Tracker/EKF -> Aimer or Planner(MPC) -> original SP board/gimbal I/O`

Only the armor recognition backend was replaced. `YOLOTRT` uses the TensorRT/CUDA path copied from the provided Infantry project and the exact engine:

`assets/praysky_coord_noe2e_0331_640x640_fp16.engine`

The engine is checked as `[1,3,640,640] -> [1,30,18]`. Centered 114 letterbox, BGR->RGB, CHW normalization, model output decoding and the Infantry-to-SP Armor adapter are preserved from the provided Infantry code.

The original SP OpenVINO source files are still present, but Jetson builds do not compile them unless explicitly enabled.

## Jetson build

From the project root:

```bash
./scripts/check_jetson_env.sh
./scripts/build_jetson.sh
```

The default build options are:

```text
SP_ENABLE_LEGACY_OPENVINO=OFF
SP_ENABLE_AUTO_BUFF=OFF
SP_ENABLE_OMNIPERCEPTION=OFF
CMAKE_CUDA_ARCHITECTURES=87
```

This keeps the armor auto-aim/Tracker/Aimer/MPC path free of OpenVINO on Jetson. The original buff and omniperception code is retained in the repository but disabled because those modules still use separate OpenVINO models and cannot be replaced by the supplied armor engine.

## First test: mapping/unit test

```bash
cd build
ctest -R trt_mapping --output-on-failure
```

This checks all 12 PraySky classes, all four colors, the class/type mapping, PnP corner ordering and letterbox coordinate restoration.

## Second test: camera + TensorRT throughput only

Use the dedicated 1280x960 benchmark config. It does not require STM32/CAN and does not run PnP/control:

```bash
./build/trt_camera_benchmark configs/jetson_trt_benchmark.yaml
```

It prints a two-second window FPS and average FPS. This is the closest SP-side comparison to the provided Infantry detector benchmark.

## Full SP standard path

`configs/standard3.yaml` and `configs/standard4.yaml` now select `yolo_name: tensorrt` while retaining the original SP calibration, Tracker, Aimer and CAN configuration.

```bash
sudo ip link set can0 up type can bitrate <YOUR_BITRATE>
./build/standard configs/standard3.yaml
```

Use the same CAN setup your original SP code requires. The program still receives the original SP IMU/board data and sends the original SP `Command` through `CBoard`.

## Full SP MPC path

```bash
./build/standard_mpc configs/standard3.yaml
```

This keeps the original `Gimbal -> Solver -> Tracker -> Planner -> Gimbal::send()` path. The original auto-buff branch is compiled only when `SP_ENABLE_AUTO_BUFF=ON`.

## Camera changes

The SP HikRobot driver no longer forces 150 FPS and no longer sleeps 1 ms before every `MV_CC_GetImageBuffer`. Its one-frame queue now keeps the newest frame. Bayer conversion is explicitly to OpenCV BGR because the TensorRT preprocessor performs BGR->RGB itself.

Optional YAML keys:

```yaml
camera_width: 1280
camera_height: 960
disable_camera_fps_limit: true
```

Do not change camera resolution in a full PnP/control config unless the camera intrinsics match that exact resolution.

## TensorRT YAML keys

```yaml
yolo_name: tensorrt
trt_engine_path: assets/praysky_coord_noe2e_0331_640x640_fp16.engine
trt_min_confidence: 0.25
recognize_all: true
trt_model_bgr: false
trt_profile_gpu: false
trt_zero_copy_raw: false
trt_cuda_graph: false
trt_log_interval: 300
```

`recognize_all: true` lets the model adapter pass every valid class/color. The original SP `Tracker` still filters `enemy_color` exactly as before.

## Important validation order

1. Build and run `trt_mapping_test`.
2. Run `trt_camera_benchmark` and confirm camera/detector FPS.
3. Run `auto_aim_test` or `auto_aim_debug_mpc` with recorded/controlled data to inspect PnP and reprojection.
4. Confirm the camera intrinsics and hand-eye calibration match the active camera resolution.
5. Only then run `standard` or `standard_mpc` with the board/gimbal connected.

## Engine compatibility

The supplied `.engine` is copied byte-for-byte from the Infantry project. If TensorRT reports `Incompatible engine`, rebuild the engine from the original ONNX using the TensorRT version installed on that Jetson. The supplied archive does not contain the original PraySky ONNX, so this package cannot regenerate that specific engine by itself.

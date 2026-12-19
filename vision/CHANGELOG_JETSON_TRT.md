# Jetson TensorRT modification log

- Replaced the default SP armor YOLO backend with `YOLOTRT`.
- Copied the tested Infantry TensorRT runner, CUDA letterbox, decoder and Infantry->SP Armor adapter.
- Added the exact `praysky_coord_noe2e_0331_640x640_fp16.engine` (SHA256 `9bd2a6cdc141f914f47de17331c62cec37807111db824d0c3ddfc5d0d6221620`).
- Preserved SP Solver/PnP, Tracker/EKF, Aimer, Planner/TinyMPC and board/gimbal communication code.
- Replaced OpenVINO-based `MultiThreadDetector` internals with the same TensorRT `YOLO` interface.
- Made original OpenVINO armor backends optional and disabled by default on Jetson.
- Kept auto-buff and omniperception source code, but made them optional because the supplied armor engine cannot replace their separate OpenVINO models.
- Removed the HikRobot hard 150-FPS cap and 1-ms capture sleep.
- Changed HikRobot Bayer conversion to explicit OpenCV BGR to match the Infantry model preprocessing path.
- Changed HikRobot frame queue to keep the newest frame to reduce control latency.
- Added optional camera width/height YAML settings without forcing a new resolution in the full SP control configs.
- Fixed Tracker image-center sorting to use `center_norm`, removing the hard-coded 1440x1080 assumption.
- Added `trt_mapping_test`, `trt_camera_benchmark`, Jetson environment/build scripts and documentation.

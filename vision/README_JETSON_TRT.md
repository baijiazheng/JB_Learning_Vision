# Jetson Orin NX 8GB TensorRT version

This package is the original SP Vision 25 project with the **armor-recognition path** replaced by the TensorRT implementation from the provided Infantry project.

Start here:

```bash
./scripts/check_jetson_env.sh
./scripts/build_jetson.sh
cd build && ctest -R trt_mapping --output-on-failure && cd ..
./build/trt_camera_benchmark configs/jetson_trt_benchmark.yaml
```

Full original SP auto-aim chain (CAN/CBoard):

```bash
./build/standard configs/standard3.yaml
```

Full original SP MPC chain (serial Gimbal):

```bash
./build/standard_mpc configs/standard3.yaml
```

Detailed notes: `docs/JETSON_TENSORRT_PORT.md`.

The original OpenVINO source files are retained for reference. They are **not part of the default Jetson armor build**. Auto-buff and omniperception still require their own original models and are disabled by default; the supplied PraySky armor engine cannot replace those models.

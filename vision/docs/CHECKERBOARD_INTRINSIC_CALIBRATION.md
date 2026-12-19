# 棋盘格相机内参标定（Jetson + 海康）

本流程只使用海康相机，不需要 STM32、IMU、CAN 或 USB 虚拟串口。

当前配置按以下标定板设置：

- 12 x 9 个黑白方格
- 11 x 8 个内部角点
- 方格边长 15 mm
- 正式图像分辨率 1280 x 960

对应 `configs/calibration.yaml`：

```yaml
pattern_type: "chessboard"
pattern_cols: 11
pattern_rows: 8
center_distance_mm: 15
camera_width: 1280
camera_height: 960
```

> OpenCV 使用的是“内部角点数”，不是方格数量。如果你的“12 x 9”实际指 12 x 9 个内部角点，请把 `pattern_cols/rows` 改成 12/9。

## 1. 编译

```bash
cmake -S . -B build
cmake --build build --target capture_intrinsic calibrate_camera -j$(nproc)
```

## 2. 清理旧图片

```bash
rm -rf assets/camera_calibration
mkdir -p assets/camera_calibration
```

## 3. 采集图片

```bash
./build/capture_intrinsic configs/calibration.yaml \
  --output-folder=assets/camera_calibration
```

快捷键：

- `S`：只有完整检测到棋盘格时才保存原始图像
- `Q` / `ESC`：退出

建议采集 25~40 张：覆盖画面中央、四角、四边；包含近中远距离和不同俯仰/偏航倾角。不要连续保存大量几乎相同的姿态。

## 4. 标定

逐张显示角点：

```bash
./build/calibrate_camera assets/camera_calibration \
  --config-path=configs/calibration.yaml \
  --output=configs/camera_intrinsics.yaml
```

不显示图像、直接计算：

```bash
./build/calibrate_camera assets/camera_calibration \
  --config-path=configs/calibration.yaml \
  --output=configs/camera_intrinsics.yaml \
  --no-display=true
```

结果保存到 `configs/camera_intrinsics.yaml`，其中主要需要复制到正式配置的是：

```yaml
camera_matrix: [...]
distort_coeffs: [...]
```

同时程序会输出 `calibrateCamera RMS`、整体平均重投影误差和每张图片的平均重投影误差。

## 5. 注意

- 标定分辨率必须与正式运行分辨率保持一致。
- 标定板必须保持平整，不能使用明显弯曲的纸张。
- 图像不能过曝、严重欠曝或有明显运动模糊。
- 内参标定阶段不需要 IMU；手眼标定应在内参确认之后单独进行。

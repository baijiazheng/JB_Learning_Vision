import cv2
import numpy as np
import yaml
from pathlib import Path

CONFIG = "configs/camera_intrinsics.yaml"
IMAGE_DIR = Path("assets/intrinsic_verify")
OUTPUT_DIR = Path("assets/intrinsic_verify_results")

OUTPUT_DIR.mkdir(parents=True, exist_ok=True)

# 读取已经标定好的内参，不重新标定
with open(CONFIG, "r") as f:
    cfg = yaml.safe_load(f)

K = np.array(
    cfg["camera_matrix"],
    dtype=np.float64
).reshape(3, 3)

D = np.array(
    cfg["distort_coeffs"],
    dtype=np.float64
)

cols = int(cfg["pattern_cols"])
rows = int(cfg["pattern_rows"])
spacing = float(cfg["center_distance_mm"])

width = int(cfg["image_width"])
height = int(cfg["image_height"])

pattern = (cols, rows)

# 生成棋盘格三维点
objp = np.zeros((cols * rows, 3), np.float32)

objp[:, :2] = (
    np.mgrid[0:cols, 0:rows]
    .T.reshape(-1, 2)
    * spacing
)

criteria = (
    cv2.TERM_CRITERIA_EPS |
    cv2.TERM_CRITERIA_MAX_ITER,
    30,
    0.001
)

errors = []

images = sorted(
    p for p in IMAGE_DIR.iterdir()
    if p.suffix.lower() in
    (".jpg", ".jpeg", ".png", ".bmp")
)

print("Camera matrix:")
print(K)

print("Distortion:")
print(D)

print("\n===== Intrinsic verification =====")

for path in images:

    img = cv2.imread(str(path))

    if img is None:
        print(path.name, "READ FAILED")
        continue

    h, w = img.shape[:2]

    if (w, h) != (width, height):
        print(path.name, "SIZE MISMATCH")
        continue

    gray = cv2.cvtColor(
        img, cv2.COLOR_BGR2GRAY
    )

    found, corners = cv2.findChessboardCorners(
        gray,
        pattern,
        cv2.CALIB_CB_ADAPTIVE_THRESH |
        cv2.CALIB_CB_NORMALIZE_IMAGE
    )

    if not found:
        print(path.name, "BOARD NOT FOUND")
        continue

    corners = cv2.cornerSubPix(
        gray,
        corners,
        (11, 11),
        (-1, -1),
        criteria
    )

    # 固定内参，仅估计棋盘姿态
    ok, rvec, tvec = cv2.solvePnP(
        objp, corners, K, D
    )

    if not ok:
        print(path.name, "POSE FAILED")
        continue

    projected, _ = cv2.projectPoints(
        objp, rvec, tvec, K, D
    )

    diff = (
        corners.reshape(-1, 2)
        - projected.reshape(-1, 2)
    )

    distances = np.linalg.norm(diff, axis=1)

    mean_error = np.mean(distances)

    rms = np.sqrt(
        np.mean(distances ** 2)
    )

    errors.append(distances)

    print(
        f"{path.name}: "
        f"RMS={rms:.4f} px, "
        f"Mean={mean_error:.4f} px"
    )

    # 去畸变
    corrected = cv2.undistort(img, K, D)

    original = img.copy()
    cv2.drawFrameAxes(
        original,
        K,
        D,
        rvec,
        tvec,
        30.0,
        2
    )
    cv2.putText(
        original, "Original",
        (25, 45),
        cv2.FONT_HERSHEY_SIMPLEX,
        1, (0, 255, 0), 2
    )

    cv2.putText(
        corrected, "Undistorted",
        (25, 45),
        cv2.FONT_HERSHEY_SIMPLEX,
        1, (0, 255, 0), 2
    )

    comparison = np.hstack(
        (original, corrected)
    )

    cv2.imwrite(
        str(OUTPUT_DIR / path.name),
        comparison
    )

    preview = cv2.resize(
        comparison, (1280, 480)
    )

    cv2.imshow(
        "Intrinsic verification",
        preview
    )

    key = cv2.waitKey(0) & 0xff

    if key in (ord("q"), 27):
        break

cv2.destroyAllWindows()

if errors:
    all_errors = np.concatenate(errors)

    print("\n===== Final verification result =====")

    print("Valid images:", len(errors))

    print(
        "Overall RMS:",
        np.sqrt(np.mean(all_errors ** 2)),
        "px"
    )

    print(
        "Mean reprojection error:",
        np.mean(all_errors),
        "px"
    )

    print(
        "Maximum corner error:",
        np.max(all_errors),
        "px"
    )

else:
    print("No valid images found.")
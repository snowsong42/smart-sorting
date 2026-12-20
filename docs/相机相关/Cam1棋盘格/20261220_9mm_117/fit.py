"""Recompute only this Cam1 board session, without a device or firmware writes."""
import argparse
import csv
import json
from pathlib import Path

import cv2 as cv
import numpy as np

ROOT = Path(__file__).resolve().parent
GRID = np.array([(i, j) for j in range(13) for i in range(9)])


def detect(path):
    meta = json.loads(path.with_suffix(".json").read_text(encoding="utf8"))
    assert meta["camera"] == 1 and meta["ready"] and int(path.stem.split("_")[1]) == meta["capture_id"]
    img = cv.imdecode(np.frombuffer(path.read_bytes(), np.uint8), cv.IMREAD_GRAYSCALE)
    assert img.shape == (480, 640)
    flags = cv.CALIB_CB_NORMALIZE_IMAGE | cv.CALIB_CB_EXHAUSTIVE | cv.CALIB_CB_ACCURACY
    ok, corners = cv.findChessboardCornersSB(img, (9, 13), flags)
    if not ok:
        raise ValueError(f"Missing corners: {path}")
    grid = corners.astype(float).reshape(13, 9, 2)
    if grid[0, 0, 0] < grid[0, -1, 0]:
        grid = grid[:, ::-1]
    if grid[0, 0, 1] < grid[-1, 0, 1]:
        grid = grid[::-1]
    assert (np.diff(grid[..., 0], axis=1) < 0).all()
    assert (np.diff(grid[..., 1], axis=0) < 0).all()
    return grid.reshape(117, 2)


def fit(uv, xy, projective):
    # The lower right internal intersection is fixed at (0, 0).
    assert np.all(xy[0] == 0)
    p = uv - uv[0]
    a = np.zeros((len(p), 2, 6))
    a[:, 0, :2] = p
    a[:, 1, 2:4] = p
    a[:, :, 4:] = -xy[:, :, None] * p[:, None, :]
    cols = 6 if projective else 4
    b, _, rank, _ = np.linalg.lstsq(a.reshape(-1, 6)[:, :cols], xy.ravel(), rcond=None)
    assert rank == cols
    return np.array([[*b[:2], 0], [*b[2:4], 0], [*(b[4:] if projective else [0, 0]), 1]])


def predict(uv, origin, matrix):
    out = np.c_[uv - origin, np.ones(len(uv))] @ matrix.T
    assert np.all(out[:, 2] > 0.9)
    return out[:, :2] / out[:, 2:]


def stats(delta):
    e = np.linalg.norm(delta, axis=-1)
    return dict(mean=float(e.mean()), rmse=float(np.sqrt(np.mean(e**2))),
                p95=float(np.percentile(e, 95)), maximum=float(e.max()))


def validate(uv, xy, projective):
    # Hold out whole spatial patches, including edge points. Keep the known origin.
    blocks = GRID[:, 0] // 3 + 3 * (GRID[:, 1] * 3 // 13)
    errors = []
    for k in range(9):
        test = (blocks == k) & (np.arange(117) != 0)
        m = fit(uv[~test], xy[~test], projective)
        errors.extend(predict(uv[test], uv[0], m) - xy[test])
    assert len(errors) == 116
    return stats(errors)


def overlay(uv, source, dest):
    # 3x tray crop with camera pixel centres aligned to the overlay.
    im = cv.imdecode(np.frombuffer(source.read_bytes(), np.uint8), cv.IMREAD_COLOR)
    view = cv.resize(im[94:381, 158:410], None, fx=3, fy=3, interpolation=cv.INTER_CUBIC)
    pts = np.rint((uv - (158, 94)) * 3 + 1).astype(np.int32)
    for pt in pts:
        cv.circle(view, pt, 4, (25, 25, 25), -1, cv.LINE_AA)
        cv.circle(view, pt, 3, (0, 220, 255), -1, cv.LINE_AA)
    for end in (8, 108):
        cv.arrowedLine(view, pts[0], pts[end], (45, 55, 240), 3, cv.LINE_AA, tipLength=.046)
    cv.circle(view, pts[0], 9, (250, 255, 255), 2, cv.LINE_AA)
    cv.circle(view, pts[0], 6, (45, 55, 240), -1, cv.LINE_AA)
    for i, label, offset in [(0,"O (0, 0)",(15,41)),(8,"+X",( -65,8)),(108,"+Y",(10,-23)),
                              (116,"CAM 1   /   117 POINTS   /   640 x 480",(-90,-60))]:
        for color, thickness in [((20, 20, 20),5), ((255, 255, 255),2)]:
            cv.putText(view, label, pts[i] + offset, cv.FONT_HERSHEY_SIMPLEX, .75,
                       color, thickness, cv.LINE_AA)
    dest.write_bytes(cv.imencode(".png", view)[1].tobytes())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--width", type=float, default=90.0, help="Printed board width excluding margin, mm")
    parser.add_argument("--height", type=float, default=126.0, help="Printed board height excluding margin, mm")
    parser.add_argument("--out", type=Path, default=ROOT)
    args = parser.parse_args()
    assert args.width > 0 and args.height > 0
    paths = [ROOT / f"cam1_{i:03}.jpg" for i in range(6, 11)]
    frames = np.stack([detect(path) for path in paths])
    uv = frames.mean(axis=0)
    if np.linalg.norm(frames-uv, axis=2).max() > 0.5:
        raise ValueError("Check for motion between frames")
    pitch = [args.width / 10, args.height / 14]
    xy = GRID * pitch
    info = dict(opencv=cv.__version__, pitch_mm=pitch, origin_uv=uv[0].tolist(),
                jitter_px=stats(frames-uv), validation_points=116)
    for name, projective in (("affine",False), ("homography",True)):
        matrix = fit(uv, xy, projective)
        pred = predict(uv, uv[0], matrix)
        info[name] = dict(matrix_centered=matrix.tolist(), fit_mm=stats(pred-xy),
                          holdout_mm=validate(uv, xy, projective))
    predict(np.array([[0,0],[640,0],[0,480],[640,480]]), uv[0], matrix)
    # Same board in later frames. These frames never enter either fit.
    info["verification_mm"] = {
        str(i): stats(predict(detect(ROOT / f"cam1_{i:03}.jpg"), uv[0], matrix) - xy)
        for i in (11, 12)
    }
    args.out.mkdir(parents=True, exist_ok=True)
    with (args.out/"points.csv").open("w",encoding="utf-8-sig",newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["column_left","row_up","u","v","x_mm","y_mm","pred_x_mm","pred_y_mm","err_mm"])
        for ij, p, q, r in zip(GRID, uv, xy, pred):
            writer.writerow([*ij,*p,*q,*r,np.linalg.norm(r-q)])
    overlay(uv, paths[0], args.out/"corners.png")
    report = json.dumps(info, indent=2)
    (args.out/"calibration.json").write_text(report+"\n",encoding="utf-8")
    print(report)


if __name__ == "__main__":
    main()

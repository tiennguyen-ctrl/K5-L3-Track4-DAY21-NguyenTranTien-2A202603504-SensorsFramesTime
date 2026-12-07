"""Stretch ST3: RMS tái chiếu so với sai số f khi bàn cờ phủ ít hoặc phủ đều ảnh. Xem docs/STRETCH.md.

Mô phỏng hiệu chuẩn camera bằng bàn cờ phẳng (không dùng OpenCV): camera thật có f = 800 px, tâm ảnh
(640, 360), méo xuyên tâm k1 = -0.25, nhiễu góc 0,5 px. Hai cách chụp:
  * "giữa":  mọi góc của bàn cờ nằm trong vùng giữa ảnh (50 % chiều rộng và chiều cao);
  * "phủ đều": các góc bàn cờ trải khắp ảnh, gồm cả rìa.
Ước lượng f, cx, cy, k1 và pose từng ảnh bằng bình phương tối thiểu phi tuyến (Levenberg–Marquardt, tự viết).

Chạy từ thư mục gốc của repo:  python stretch/calib_coverage.py
Ghi results/stretch_ST3.json.
"""
from __future__ import annotations

import sys
from pathlib import Path

LAB = Path(__file__).resolve().parents[1]
if str(LAB) not in sys.path:
    sys.path.insert(0, str(LAB))

import numpy as np  # noqa: E402

from lib.io import write_json  # noqa: E402

F_TRUE, CX_TRUE, CY_TRUE, K1_TRUE = 800.0, 640.0, 360.0, -0.25
W, H = 1280, 720
NOISE_PX = 0.5
N_VIEWS = 12
N_TRIALS = 60
BOARD = np.array([(i * 0.04, j * 0.04, 0.0) for j in range(6) for i in range(9)])  # 9×6 góc, ô 4 cm
BOARD = BOARD - BOARD.mean(axis=0)


# ---------------------------------------------------------------- hình học
def rodrigues(r):
    th = np.linalg.norm(r)
    if th < 1e-12:
        return np.eye(3)
    k = r / th
    Kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(th) * Kx + (1 - np.cos(th)) * Kx @ Kx


def rodrigues_inv(R):
    th = np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))
    if th < 1e-12:
        return np.zeros(3)
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2 * np.sin(th))
    return th * v


def project(P, r, t, f, cx, cy, k1):
    Pc = P @ rodrigues(r).T + t
    xy = Pc[:, :2] / Pc[:, 2:3]
    xy = xy * (1 + k1 * np.sum(xy ** 2, axis=1, keepdims=True))
    return np.column_stack([f * xy[:, 0] + cx, f * xy[:, 1] + cy])


def sample_views(rng, coverage: str):
    """Sinh N_VIEWS bàn cờ có mọi góc nằm trong vùng cho phép của ảnh. Trả list (r, t)."""
    if coverage == "center":
        lo, hi = np.array([W * 0.25, H * 0.25]), np.array([W * 0.75, H * 0.75])
    else:
        lo, hi = np.array([20.0, 20.0]), np.array([W - 20.0, H - 20.0])
    views = []
    while len(views) < N_VIEWS:
        # tâm bàn cờ chọn theo pixel trong vùng cho phép, độ sâu và góc nghiêng ngẫu nhiên
        z = rng.uniform(0.5, 1.2) if coverage == "full" else rng.uniform(0.9, 1.6)
        u0, v0 = rng.uniform(lo, hi)
        t = np.array([(u0 - CX_TRUE) * z / F_TRUE, (v0 - CY_TRUE) * z / F_TRUE, z])
        axis = rng.normal(size=3)
        axis[2] *= 0.3
        r = axis / np.linalg.norm(axis) * np.radians(rng.uniform(15, 40))
        uv = project(BOARD, r, t, F_TRUE, CX_TRUE, CY_TRUE, K1_TRUE)
        if np.all(uv >= lo) and np.all(uv <= hi):
            views.append((r, t))
    return views


# ---------------------------------------------------------------- hiệu chuẩn
def init_pose(uv, K0):
    """Pose ban đầu của một ảnh từ homography (bàn cờ phẳng z = 0), bỏ qua méo."""
    xy = (uv - K0[:2, 2]) / K0[0, 0]
    X = BOARD[:, :2]
    A = []
    for (x, y), (u, v) in zip(X, xy):
        A.append([x, y, 1, 0, 0, 0, -u * x, -u * y, -u])
        A.append([0, 0, 0, x, y, 1, -v * x, -v * y, -v])
    H_ = np.linalg.svd(np.array(A))[2][-1].reshape(3, 3)
    h1, h2, h3 = H_[:, 0], H_[:, 1], H_[:, 2]
    lam = 1.0 / np.linalg.norm(h1)
    r1, r2, t = lam * h1, lam * h2, lam * h3
    if t[2] < 0:
        r1, r2, t = -r1, -r2, -t
    R = np.column_stack([r1, r2, np.cross(r1, r2)])
    U, _, Vt = np.linalg.svd(R)
    return rodrigues_inv(U @ Vt), t


def calibrate(obs, f0=700.0):
    """Ước lượng (f, cx, cy, k1) và pose từng ảnh bằng Levenberg–Marquardt. Trả (params, rms_px)."""
    K0 = np.array([[f0, 0, W / 2], [0, f0, H / 2], [0, 0, 1.0]])
    poses = [init_pose(uv, K0) for uv in obs]
    x = np.concatenate([[f0, W / 2, H / 2, 0.0], *[np.concatenate(p) for p in poses]])
    nv = len(obs)

    def residual(x):
        f, cx, cy, k1 = x[:4]
        out = []
        for v in range(nv):
            r, t = x[4 + 6 * v:7 + 6 * v], x[7 + 6 * v:10 + 6 * v]
            out.append((project(BOARD, r, t, f, cx, cy, k1) - obs[v]).ravel())
        return np.concatenate(out)

    lam = 1e-3
    res = residual(x)
    for _ in range(60):
        J = np.empty((res.size, x.size))
        for k in range(x.size):  # Jacobian bằng sai phân hữu hạn
            h = 1e-6 * max(1.0, abs(x[k]))
            xp = x.copy()
            xp[k] += h
            J[:, k] = (residual(xp) - res) / h
        JtJ, g = J.T @ J, J.T @ res
        improved = False
        for _ in range(10):
            step = np.linalg.solve(JtJ + lam * np.diag(np.diag(JtJ) + 1e-9), -g)
            new = residual(x + step)
            if new @ new < res @ res:
                x, res, lam, improved = x + step, new, max(lam / 3, 1e-9), True
                break
            lam *= 4
        if not improved or np.linalg.norm(step) < 1e-9:
            break
    return x[:4], float(np.sqrt(np.mean(res ** 2) * 2))  # rms = sqrt(mean ‖e‖²), mỗi điểm có 2 thành phần


def run_trial(rng, coverage):
    views = sample_views(rng, coverage)
    obs = [project(BOARD, r, t, F_TRUE, CX_TRUE, CY_TRUE, K1_TRUE) + rng.normal(0, NOISE_PX, (BOARD.shape[0], 2))
           for r, t in views]
    params, rms = calibrate(obs)
    return params, rms


def summarize(vals):
    a = np.abs(np.asarray(vals))
    return {"median": float(np.median(a)), "p95": float(np.percentile(a, 95)), "max": float(a.max())}


def main() -> int:
    out = {"setup": {"f_true_px": F_TRUE, "k1_true": K1_TRUE, "noise_px": NOISE_PX, "views": N_VIEWS,
                     "trials": N_TRIALS, "board": "9×6 góc, ô 4 cm"}}
    for coverage in ("center", "full"):
        rng = np.random.default_rng(2026)
        rms, ferr, cerr, kerr = [], [], [], []
        for _ in range(N_TRIALS):
            p, e = run_trial(rng, coverage)
            rms.append(e)
            ferr.append((p[0] - F_TRUE) / F_TRUE * 100.0)       # %
            cerr.append(np.hypot(p[1] - CX_TRUE, p[2] - CY_TRUE))  # px
            kerr.append(p[3] - K1_TRUE)
        out[coverage] = {"reprojection_rms_px": summarize(rms), "f_error_percent": summarize(ferr),
                         "f_error_px": summarize(np.array(ferr) * F_TRUE / 100.0),
                         "principal_point_error_px": summarize(cerr), "k1_error": summarize(kerr),
                         "f_error_percent_signed_mean": float(np.mean(ferr))}
        print(f"{coverage:>6}: RMS tái chiếu trung vị {out[coverage]['reprojection_rms_px']['median']:.3f} px, "
              f"sai số f trung vị {out[coverage]['f_error_percent']['median']:.2f} %, "
              f"p95 {out[coverage]['f_error_percent']['p95']:.2f} %, "
              f"sai số tâm ảnh trung vị {out[coverage]['principal_point_error_px']['median']:.1f} px")
    ratio = out["center"]["f_error_percent"]["median"] / max(out["full"]["f_error_percent"]["median"], 1e-12)
    out["f_error_ratio_center_over_full"] = float(ratio)
    write_json(LAB / "results" / "stretch_ST3.json", out)
    print(f"Sai số f ở cách chụp 'giữa' gấp {ratio:.1f} lần cách 'phủ đều'.")
    return 0


if __name__ == "__main__":
    sys.exit(main())

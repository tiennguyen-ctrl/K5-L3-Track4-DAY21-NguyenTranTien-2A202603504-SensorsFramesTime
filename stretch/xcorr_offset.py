"""Stretch ST2: ước lượng τ bằng cross-correlation yaw-rate odom ↔ LiDAR. Xem docs/STRETCH.md.

Không dùng camera. Ý tưởng: khi robot quay tại chỗ, góc của bức tường trong {L} thay đổi đúng bằng góc quay
của robot (ngược dấu). Ta so độ đổi góc tường giữa hai vòng quét liên tiếp (suy ra từ LiDAR) với độ đổi yaw
của odometry trong cùng khoảng thời gian, rồi tìm độ dịch thời gian τ làm hai chuỗi tương quan nhất.

Chạy từ thư mục gốc của repo:  python stretch/xcorr_offset.py
Ghi results/stretch_ST2.json.
"""
from __future__ import annotations

import sys
from pathlib import Path

LAB = Path(__file__).resolve().parents[1]
if str(LAB) not in sys.path:
    sys.path.insert(0, str(LAB))

import numpy as np  # noqa: E402

from lib.io import load_calib, load_log, write_json  # noqa: E402
from starter import timing  # noqa: E402

GRID_MS = np.arange(-50.0, 250.0 + 1e-9, 1.0)


def wall_angle_series(log, t0: float, t1: float) -> dict:
    """Góc đường thẳng tường trong {L} (rad, đã unwrap) và thời điểm hiệu dụng của từng vòng quét.

    Thời điểm hiệu dụng = scan_stamp + trung bình t_rel có trọng số đòn bẩy của các điểm tường (chưa trừ τ).
    """
    L = log.lidar
    stamps, angles, times = [], [], []
    for s in range(L["scan_stamp"].size):
        t_mid = L["scan_stamp"][s] + 0.05
        if not (t0 <= t_mid <= t1):
            continue
        m = (L["scan_id"] == s) & (L["label"] == 0)
        if m.sum() < 20:
            continue
        xy = L["points"][m][:, :2]
        c = xy - xy.mean(axis=0)
        _, _, vt = np.linalg.svd(c, full_matrices=False)
        angles.append(np.arctan2(vt[0, 1], vt[0, 0]) % np.pi)  # đường thẳng không có hướng: góc mod π
        # Góc đường thẳng bị chi phối bởi các điểm xa tâm (đòn bẩy lớn), nên thời điểm hiệu dụng của nó là
        # trung bình t_rel có trọng số bằng bình phương toạ độ dọc đường thẳng, không phải trung bình thường.
        w_lev = (c @ vt[0]) ** 2
        t_eff = float((w_lev * L["points"][m][:, 3]).sum() / w_lev.sum())
        times.append(L["scan_stamp"][s] + t_eff)
        stamps.append(s)
    # unwrap trên 2φ để chu kỳ π trở thành 2π
    phi = np.unwrap(2.0 * np.array(angles)) / 2.0
    return {"scan": np.array(stamps), "phi": phi, "t": np.array(times)}


def xcorr_tau(log, segment: str) -> dict:
    """τ làm cực đại tương quan giữa Δ(góc tường) của LiDAR và Δ(yaw) của odom trong đoạn."""
    t0, t1 = log.segment(segment)
    w = wall_angle_series(log, t0 - 0.3, t1 + 0.3)
    odom_t = log.odom["t"]
    # chỉ giữ vòng quét mà mọi τ trong lưới đều cho thời điểm truy vấn nằm trong khoảng odom
    ok = (w["t"] - GRID_MS.min() / 1000 <= odom_t[-1]) & (w["t"] - GRID_MS.max() / 1000 >= odom_t[0])
    t, phi = w["t"][ok], w["phi"][ok]
    d_lidar = -np.diff(phi)  # robot quay +ψ thì góc tường trong {L} giảm ψ
    corr = []
    for tau_ms in GRID_MS:
        _, _, yaw = timing.interp_pose(t - tau_ms / 1000.0, log.odom)
        d_odom = np.diff(yaw)
        corr.append(float(np.corrcoef(d_lidar, d_odom)[0, 1]) if np.std(d_odom) > 0 and np.std(d_lidar) > 0
                    else float("nan"))
    corr = np.array(corr)
    i = int(np.nanargmax(corr))
    tau_ms = float(GRID_MS[i])
    if 0 < i < len(corr) - 1:  # tinh chỉnh bằng parabol qua ba điểm quanh đỉnh
        y0, y1, y2 = corr[i - 1], corr[i], corr[i + 1]
        den = y0 - 2 * y1 + y2
        if den != 0:
            tau_ms += float(0.5 * (y0 - y2) / den) * float(GRID_MS[1] - GRID_MS[0])
    return {"segment": segment, "tau_ms": tau_ms, "peak_corr": float(corr[i]),
            "n_scan_pairs": int(d_lidar.size), "rms_d_yaw_deg": float(np.degrees(np.sqrt(np.mean(d_lidar ** 2)))),
            "corr": corr}


def main() -> int:
    log = load_log(LAB / "data" / "my_log")
    cal_path = LAB / "results" / "calib_corrected.json"
    cal = load_calib(cal_path) if cal_path.exists() else log.calib
    ref_tau, _ = timing.estimate_tau(log, cal)

    s3 = xcorr_tau(log, "S3")
    s1 = xcorr_tau(log, "S1")
    out = {
        "method": "cross-correlation giữa Δ(góc tường trong {L}) và Δ(yaw odom), không dùng camera",
        "tau_xcorr_S3_ms": s3["tau_ms"],
        "peak_corr_S3": s3["peak_corr"],
        "tau_estimate_tau_ms": ref_tau * 1000.0,
        "calib_used": str(cal_path.relative_to(LAB)) if cal_path.exists() else "calib.json",
        "diff_xcorr_minus_estimate_tau_ms": s3["tau_ms"] - ref_tau * 1000.0,
        "S3": {k: v for k, v in s3.items() if k != "corr"},
        "S1_straight_for_comparison": {k: v for k, v in s1.items() if k != "corr"},
        "corr_curve_S3": {"grid_ms": GRID_MS[::5].tolist(), "corr": s3["corr"][::5].tolist()},
        "corr_curve_S1": {"grid_ms": GRID_MS[::5].tolist(), "corr": s1["corr"][::5].tolist()},
    }
    write_json(LAB / "results" / "stretch_ST2.json", out)
    print(f"S3: τ xcorr = {s3['tau_ms']:.1f} ms (tương quan {s3['peak_corr']:.3f}); estimate_tau = {ref_tau * 1000:.1f} ms")
    print(f"S1 (chạy thẳng): τ xcorr = {s1['tau_ms']:.1f} ms, tương quan đỉnh chỉ {s1['peak_corr']:.3f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

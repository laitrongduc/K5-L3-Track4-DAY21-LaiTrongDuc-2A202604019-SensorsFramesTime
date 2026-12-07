"""CP4 · Chẩn đoán lệch khi đứng yên (slide 37–39, 52).

Khi robot đứng yên, độ trễ thời gian không gây lệch, nên mọi lệch giữa LiDAR và camera ở đoạn S0 đều do
sai số lắp đặt. Từ dữ liệu chỉ đo được ᶜT_L, nên lab quy ước coi ᴮT_C là đúng và sửa ᴮT_L (docs/FRAMES.md):
    ᴮT_L_mới = make_T(rot_z(theta) @ R_cũ, t_cũ + (0, d, 0))
"""
from __future__ import annotations

import numpy as np

from lib.poles import scan_centers

from . import camera, frames


def pole_residuals(log, calib: dict, segment: str = "S0") -> dict:
    """Độ lệch pixel giữa tâm cọc từ LiDAR (đã chiếu lên ảnh) và vị trí cọc camera phát hiện, trung bình theo từng cọc.

    Các bước:
      1. Lấy tâm cọc trong {L} (lib.poles.scan_centers) ở các vòng quét có scan_stamp thuộc đoạn;
         lấy trung bình theo từng cọc.
      2. Lấy (u, v) của camera có t_meas thuộc đoạn; lấy trung bình theo từng cọc.
      3. Đưa tâm LiDAR sang {C} bằng frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"]).
      4. Chiếu lên ảnh bằng camera.project.
    Chỉ giữ các cọc có ở cả hai nguồn.

    Trả dict các mảng (theo pole_id tăng dần): pole_id, Z (độ sâu trong {C}, m), du, dv (px, LiDAR − camera),
    c_L (n, 3) tâm trung bình trong {L}, uv_cam (n, 2).
    """
    t0, t1 = log.segment(segment)
    cen = scan_centers(log.lidar, calib["pole_radius"])
    stamps = log.lidar["scan_stamp"][cen["scan_id"]]
    m_lidar = (stamps >= t0) & (stamps <= t1)
    lidar_mean = {}
    for pid in np.unique(cen["pole_id"][m_lidar]):
        pm = m_lidar & (cen["pole_id"] == pid)
        lidar_mean[int(pid)] = cen["c_L"][pm].mean(axis=0)

    cam = log.camera
    m_cam = (cam["t_meas"] >= t0) & (cam["t_meas"] <= t1)
    cam_mean = {}
    for pid in np.unique(cam["pole_id"][m_cam]):
        pm = m_cam & (cam["pole_id"] == pid)
        cam_mean[int(pid)] = np.array([cam["u"][pm].mean(), cam["v"][pm].mean()], dtype=float)

    pole_ids = sorted(set(lidar_mean) & set(cam_mean))
    c_L = np.array([lidar_mean[pid] for pid in pole_ids], dtype=float)
    uv_cam = np.array([cam_mean[pid] for pid in pole_ids], dtype=float)
    T_C_L = frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"])
    c_C = frames.transform(T_C_L, c_L)
    uv_lidar, _ = camera.project(calib["K"], c_C)
    return {
        "pole_id": np.array(pole_ids, dtype=int),
        "Z": c_C[:, 2],
        "du": uv_lidar[:, 0] - uv_cam[:, 0],
        "dv": uv_lidar[:, 1] - uv_cam[:, 1],
        "c_L": c_L,
        "uv_cam": uv_cam,
    }


def classify_offset(Z, du, f: float) -> dict:
    """Phép thử slide 38: fit du = a + b/Z (bình phương tối thiểu).

    Lệch xoay θ cho Δu ≈ f·tanθ không đổi theo khoảng cách (số hạng a); lệch tịnh tiến d cho Δu ≈ f·d/Z (số hạng b).
    Trả {"a_px", "b_px_m", "theta_deg" = degrees(atan(a/f)), "d_m" = b/f,
         "kind": "rotation" nếu |d| < 0,01 m, "translation" nếu |a| < 1 px, ngược lại "both"}.
    Cần ít nhất 2 khoảng cách khác nhau; ít hơn thì ném ValueError.
    """
    Z = np.asarray(Z, float).reshape(-1)
    du = np.asarray(du, float).reshape(-1)
    if Z.size < 2 or np.unique(Z).size < 2:
        raise ValueError("Cần ít nhất 2 khoảng cách khác nhau")
    A = np.column_stack([np.ones_like(Z), 1.0 / Z])
    (a, b), *_ = np.linalg.lstsq(A, du, rcond=None)
    a, b = float(a), float(b)
    theta_deg = float(np.degrees(np.arctan(a / float(f))))
    d_m = float(b / float(f))
    if abs(d_m) < 0.01:
        kind = "rotation"
    elif abs(a) < 1.0:
        kind = "translation"
    else:
        kind = "both"
    return {
        "a_px": a,
        "b_px_m": b,
        "theta_deg": theta_deg,
        "d_m": d_m,
        "kind": kind,
    }


def refine_extrinsics(log, calib: dict, init: dict | None = None,
                      span_deg: float = 0.3, span_m: float = 0.03) -> tuple[dict, dict]:
    """Ước lượng (theta, d) bằng quét lưới, cực tiểu RMS pixel trên đoạn S0.

    init: kết quả classify_offset (dùng theta_deg, d_m làm tâm lưới); None thì tự gọi pole_residuals + classify_offset.
    Lưới thô: theta trong [theta_init − span_deg, theta_init + span_deg], d trong [d_init − span_m, d_init + span_m],
    mỗi chiều 31 điểm. Sau đó quét lưới mịn 31×31 quanh điểm tốt nhất, với bước bằng 1/10 bước của lưới thô.
    Trả (calib_mới, info) với calib_mới là bản sao calib có T_B_L đã sửa theo quy ước đầu tệp,
    info = {"theta_deg", "d_m", "rms_before_px", "rms_after_px"}.
    """
    r = pole_residuals(log, calib, "S0")
    if init is None:
        init = classify_offset(r["Z"], r["du"], calib["K"][0, 0])

    R0 = calib["T_B_L"][:3, :3].copy()
    t0 = calib["T_B_L"][:3, 3].copy()
    T_B_C = calib["T_B_C"]
    K = calib["K"]
    c_L = r["c_L"]
    uv_cam = r["uv_cam"]

    def make_T_B_L(theta_deg: float, d_m: float) -> np.ndarray:
        return frames.make_T(frames.rot_z(np.radians(theta_deg)) @ R0, t0 + np.array([0.0, d_m, 0.0]))

    def eval_rms(theta_deg: float, d_m: float) -> float:
        T_C_L = frames.lidar_to_camera_T(make_T_B_L(theta_deg, d_m), T_B_C)
        uv_hat, _ = camera.project(K, frames.transform(T_C_L, c_L))
        return camera.reprojection_rmse(uv_cam, uv_hat)

    rms_before = eval_rms(0.0, 0.0)

    def search_grid(th_center: float, d_center: float, th_half: float, d_half: float):
        th_grid = np.linspace(th_center - th_half, th_center + th_half, 31)
        d_grid = np.linspace(d_center - d_half, d_center + d_half, 31)
        best = (float("inf"), th_center, d_center)
        for th in th_grid:
            for d in d_grid:
                rms = eval_rms(float(th), float(d))
                if rms < best[0]:
                    best = (rms, float(th), float(d))
        return best

    _, best_th, best_d = search_grid(init["theta_deg"], init["d_m"], span_deg, span_m)
    best_rms, best_th, best_d = search_grid(best_th, best_d, span_deg / 10.0, span_m / 10.0)

    new_calib = {k: (v.copy() if isinstance(v, np.ndarray) else v) for k, v in calib.items()}
    new_calib["T_B_L"] = make_T_B_L(best_th, best_d)
    info = {
        "theta_deg": float(best_th),
        "d_m": float(best_d),
        "rms_before_px": float(rms_before),
        "rms_after_px": float(best_rms),
    }
    return new_calib, info

"""Run with:  python3 test_los_kalman.py   (or pytest)"""
import numpy as np
from los_kalman import (Camera, LOSKalmanPredictor, predict_once, azel_to_unit,
                        unit_to_azel, wrap_pi)

D = np.radians
CAM = Camera(fx=914.0, fy=912.0, cx=645.0, cy=355.0)
CAM_DIST = Camera(fx=914.0, fy=912.0, cx=645.0, cy=355.0, dist=(-0.28, 0.09, 0.001, -0.0005, 0.0))


def test_boresight_equals_camera_attitude():
    az, el = CAM.pixel_to_azel(CAM.cx, CAM.cy, D(30), D(10))
    assert np.allclose([az, el], [D(30), D(10)], atol=1e-12)


def test_signs():
    az, el = CAM.pixel_to_azel(CAM.cx + 100, CAM.cy - 100, 0.0, 0.0)
    assert az > 0 and el > 0          # right of centre -> east, above centre -> up


def test_roll_90_swaps_axes():
    # camera rolled 90 deg clockwise: a pixel to the right of centre now looks down
    az, el = CAM.pixel_to_azel(CAM.cx + 100, CAM.cy, 0.0, 0.0, D(90))
    assert abs(az) < 1e-12 and el < 0


def test_pixel_roundtrip_with_distortion():
    for u, v in [(100.0, 80.0), (645.0, 355.0), (1200.0, 650.0)]:
        az, el = CAM_DIST.pixel_to_azel(u, v, D(-70), D(25), D(5))
        u2, v2 = CAM_DIST.azel_to_pixel(az, el, D(-70), D(25), D(5))
        assert abs(u - u2) < 1e-6 and abs(v - v2) < 1e-6


def test_azel_unit_roundtrip():
    az, el = unit_to_azel(azel_to_unit(D(135), D(-40)))
    assert np.allclose([az, el], [D(135), D(-40)])


# ---- simulated truth: constant angular acceleration target, panning camera
def truth(t):
    az = D(20) + D(8) * t + 0.5 * D(3) * t * t
    el = D(5) + D(-2) * t + 0.5 * D(1.5) * t * t
    return az, el

def cam_att(t):
    return D(18) + D(6) * t, D(4) + D(-1) * t, 0.0      # yaw, pitch, roll
CAM_RATE = dict(yaw_rate=D(6), pitch_rate=D(-1))

def pix(cam, t):
    return np.array(cam.azel_to_pixel(*truth(t), *cam_att(t)))

def pix_va(cam, t, h=1e-4):
    v = (pix(cam, t + h) - pix(cam, t - h)) / (2 * h)
    a = (pix(cam, t + h) - 2 * pix(cam, t) + pix(cam, t - h)) / h**2
    return v, a


def test_one_shot_matches_truth():
    # noise-free centroid + v + a at t=0, look 1.5 s ahead
    for cam in (CAM, CAM_DIST):
        p0 = pix(cam, 0.0)
        v, a = pix_va(cam, 0.0)
        yaw, pitch, roll = cam_att(0.0)
        pr = predict_once(p0[0], p0[1], v, a, 1.5, yaw, pitch, roll, camera=cam, **CAM_RATE)
        az, el = truth(1.5)
        assert abs(pr.az - az) < D(0.01) and abs(pr.el - el) < D(0.01)
        assert abs(pr.az_rate - (D(8) + D(3) * 1.5)) < D(0.01)
        assert abs(pr.az_acc - D(3)) < D(0.01)
        # reprojected pixel agrees with where the target is in the future frame
        assert np.allclose(pr.pixel, pix(cam, 1.5), atol=0.5)


def test_ignoring_camera_rate_is_wrong():
    # same case, but without telling the filter the camera is panning
    p0 = pix(CAM, 0.0); v, a = pix_va(CAM, 0.0)
    yaw, pitch, roll = cam_att(0.0)
    pr = predict_once(p0[0], p0[1], v, a, 1.5, yaw, pitch, roll, fx=CAM.fx, fy=CAM.fy, cx=CAM.cx, cy=CAM.cy)
    assert abs(pr.az - truth(1.5)[0]) > D(5)


def run_sim(use_v, use_a, s=0.5, fps=30.0, T=4.0, seed=0):
    rng = np.random.default_rng(seed)
    kf = LOSKalmanPredictor(CAM, q_jerk=1e-4, sigma_px=1.5, sigma_v_px=15.0, sigma_a_px=150.0)
    err_kf, err_hold = [], []
    for k in range(int(T * fps)):
        t = k / fps
        p = pix(CAM, t) + rng.normal(0, 1.5, 2)
        v, a = pix_va(CAM, t)
        v = v + rng.normal(0, 15.0, 2); a = a + rng.normal(0, 150.0, 2)
        yaw, pitch, roll = cam_att(t)
        kf.update(t, p[0], p[1], v if use_v else None, a if use_a else None,
                  yaw=yaw, pitch=pitch, roll=roll, **CAM_RATE)
        if t < 1.0:                      # let it settle
            continue
        pr = kf.predict(s)
        az, el = truth(t + s)
        err_kf.append(np.hypot(wrap_pi(pr.az - az), pr.el - el))
        az0, el0 = CAM.pixel_to_azel(p[0], p[1], yaw, pitch, roll)   # baseline: assume it stays put
        err_hold.append(np.hypot(wrap_pi(az0 - az), el0 - el))
    rms = lambda e: np.degrees(np.sqrt(np.mean(np.square(e))))
    return rms(err_kf), rms(err_hold)


def test_filter_beats_hold_baseline():
    kf, hold = run_sim(True, True)
    assert kf < 0.15 * hold


def test_filter_works_from_centroid_only():
    kf, hold = run_sim(False, False)
    assert kf < 0.3 * hold


def test_azimuth_wrap():
    kf = LOSKalmanPredictor(CAM)
    for k in range(60):                  # target crosses due South (+-180 deg)
        t = k / 30.0
        az = wrap_pi(D(175) + D(10) * t)
        u, v = CAM.azel_to_pixel(az, 0.0, az, 0.0)   # camera tracks it
        kf.update(t, u, v, yaw=az, yaw_rate=D(10))
    pr = kf.predict(0.5)
    assert abs(wrap_pi(pr.az - wrap_pi(D(175) + D(10) * (59 / 30 + 0.5)))) < D(0.5)


def test_intrinsics_can_change_per_frame():
    # zoom lens: focal length doubles mid-track, target fixed in the world at az 5 deg
    kf = LOSKalmanPredictor(Camera(fx=900, fy=900, cx=640, cy=360))
    for k in range(40):
        f = 900.0 if k < 20 else 1800.0
        u = 640 + f * np.tan(D(5))
        kf.update(k / 30.0, u, 360.0, fx=f, fy=f)
    pr = kf.predict(0.5)
    assert abs(pr.az - D(5)) < D(0.01) and abs(pr.az_rate) < D(0.05)
    assert abs(pr.pixel[0] - (640 + 1800 * np.tan(D(5)))) < 0.5


def test_range_gives_position():
    cam = Camera(fx=900, fy=900, cx=640, cy=360, position=(10.0, 20.0, -50.0))
    pr = predict_once(640, 360, None, None, 0.0, D(90), 0.0, camera=cam, range_m=100.0)
    assert np.allclose(pr.position_world, [10.0, 120.0, -50.0], atol=1e-9)


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn(); print("ok  ", name)
    for label, uv, ua in [("centroid + v + a", True, True), ("centroid + v", True, False), ("centroid only", False, False)]:
        kf, hold = run_sim(uv, ua)
        print(f"0.5 s lookahead RMS error, {label:17s}: filter {kf:.3f} deg | hold-last-angle {hold:.3f} deg")

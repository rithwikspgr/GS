"""
Line-of-sight (LOS) Kalman predictor for a monocular camera.

Pipeline
--------
pixel centroid (x, y)
  -> undistort + K^-1                      (intrinsics: pinhole model)
  -> ray in the camera frame
  -> rotate by camera yaw / pitch / roll   (extrinsics: rotation part)
  -> azimuth / elevation in the world frame
  -> constant-acceleration Kalman filter on [az, az', az'', el, el', el'']
  -> propagate s seconds ahead
  -> predicted az/el state, LOS vector, and the pixel the target should land on

Frames
------
World  : NED, local level. x North, y East, z Down.
Body   : the thing the camera is bolted to (gimbal head or airframe).
         x forward, y right, z down. yaw/pitch/roll are aerospace 3-2-1 Euler angles.
Camera : OpenCV optical frame. x right, y down, z forward (the optical axis).

Azimuth   : angle of the LOS from North, positive towards East.   az = atan2(E, N)
Elevation : angle of the LOS above the horizon, positive up.      el = atan2(-D, hypot(N, E))

Units: radians and seconds inside the module, pixels for image quantities.

A single camera gives direction only. The filter state is angular for that reason.
Pass a range (from a rangefinder, depth camera or known target size) to get a 3D point.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

import numpy as np

# Body (x fwd, y right, z down) <- camera optical (x right, y down, z fwd)
R_BODY_FROM_CAM = np.array([[0.0, 0.0, 1.0],
                            [1.0, 0.0, 0.0],
                            [0.0, 1.0, 0.0]])


# --------------------------------------------------------------------------- rotations

def rot_x(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], dtype=float)


def rot_y(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], dtype=float)


def rot_z(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], dtype=float)


def R_world_from_body(yaw: float, pitch: float, roll: float = 0.0) -> np.ndarray:
    """Aerospace 3-2-1 sequence: yaw about Down, then pitch, then roll."""
    return rot_z(yaw) @ rot_y(pitch) @ rot_x(roll)


def wrap_pi(a):
    """Wrap an angle to (-pi, pi]."""
    return (np.asarray(a) + np.pi) % (2.0 * np.pi) - np.pi


def azel_to_unit(az: float, el: float) -> np.ndarray:
    """Unit LOS vector in NED from azimuth and elevation."""
    ce = np.cos(el)
    return np.array([ce * np.cos(az), ce * np.sin(az), -np.sin(el)])


def unit_to_azel(d: np.ndarray) -> Tuple[float, float]:
    n, e, dn = d
    return float(np.arctan2(e, n)), float(np.arctan2(-dn, np.hypot(n, e)))


# --------------------------------------------------------------------------- camera

@dataclass
class Camera:
    """
    Pinhole camera with optional Brown-Conrady distortion (OpenCV order).

    Intrinsics
        fx, fy : focal lengths in pixels
        cx, cy : principal point in pixels
        skew   : gamma, 0 for a normal sensor
        dist   : (k1, k2, p1, p2, k3) or None
    Extrinsics that do not change frame to frame
        R_mount  : body <- mount rotation. Identity when the camera looks straight
                   along body x. Put boresight misalignment here.
        position : camera centre C in the world (NED, metres). A bearing does not
                   depend on it. The module uses it only to turn a range into a 3D point.
    The part of the extrinsics that does change (yaw, pitch, roll) goes in per frame.
    """
    fx: float
    fy: float
    cx: float
    cy: float
    skew: float = 0.0
    dist: Optional[Sequence[float]] = None
    R_mount: Optional[np.ndarray] = None
    position: Optional[Sequence[float]] = None

    def __post_init__(self):
        self.K = np.array([[self.fx, self.skew, self.cx],
                           [0.0, self.fy, self.cy],
                           [0.0, 0.0, 1.0]])
        self.K_inv = np.linalg.inv(self.K)
        d = np.zeros(5) if self.dist is None else np.asarray(self.dist, dtype=float)
        self._dist = np.concatenate([d, np.zeros(5 - len(d))]) if len(d) < 5 else d[:5]
        self._R_mount = np.eye(3) if self.R_mount is None else np.asarray(self.R_mount, float)
        self._C = np.zeros(3) if self.position is None else np.asarray(self.position, float)

    @classmethod
    def from_fov(cls, width: int, height: int, hfov_deg: float, **kw) -> "Camera":
        """First guess from a datasheet: square pixels, principal point at the centre."""
        f = width / (2.0 * np.tan(np.radians(hfov_deg) / 2.0))
        return cls(fx=f, fy=f, cx=width / 2.0, cy=height / 2.0, **kw)

    # -- distortion
    def _distort(self, xn: float, yn: float) -> Tuple[float, float]:
        k1, k2, p1, p2, k3 = self._dist
        r2 = xn * xn + yn * yn
        radial = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3))
        xd = xn * radial + 2 * p1 * xn * yn + p2 * (r2 + 2 * xn * xn)
        yd = yn * radial + p1 * (r2 + 2 * yn * yn) + 2 * p2 * xn * yn
        return xd, yd

    def _undistort(self, xd: float, yd: float, iters: int = 20) -> Tuple[float, float]:
        if not np.any(self._dist):
            return xd, yd
        k1, k2, p1, p2, k3 = self._dist
        xn, yn = xd, yd
        for _ in range(iters):  # fixed-point iteration, same scheme as cv2.undistortPoints
            r2 = xn * xn + yn * yn
            radial = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3))
            dx = 2 * p1 * xn * yn + p2 * (r2 + 2 * xn * xn)
            dy = p1 * (r2 + 2 * yn * yn) + 2 * p2 * xn * yn
            xn, yn = (xd - dx) / radial, (yd - dy) / radial
        return xn, yn

    # -- pixel <-> camera-frame ray
    def pixel_to_ray(self, u: float, v: float) -> np.ndarray:
        """Unit ray in the camera frame through pixel (u, v)."""
        xd, yd, _ = self.K_inv @ np.array([u, v, 1.0])
        xn, yn = self._undistort(xd, yd)
        d = np.array([xn, yn, 1.0])
        return d / np.linalg.norm(d)

    def ray_to_pixel(self, d_cam: np.ndarray) -> Optional[Tuple[float, float]]:
        """Pixel hit by a camera-frame ray. None when the ray points behind the camera."""
        if d_cam[2] <= 1e-9:
            return None
        xd, yd = self._distort(d_cam[0] / d_cam[2], d_cam[1] / d_cam[2])
        u, v, _ = self.K @ np.array([xd, yd, 1.0])
        return float(u), float(v)

    # -- camera <-> world
    def R_world_from_cam(self, yaw: float, pitch: float, roll: float = 0.0) -> np.ndarray:
        """R_c in the Camera Calibration note: columns are the camera axes in the world."""
        return R_world_from_body(yaw, pitch, roll) @ self._R_mount @ R_BODY_FROM_CAM

    def pixel_to_azel(self, u, v, yaw, pitch, roll=0.0) -> Tuple[float, float]:
        d_world = self.R_world_from_cam(yaw, pitch, roll) @ self.pixel_to_ray(u, v)
        return unit_to_azel(d_world)

    def azel_to_pixel(self, az, el, yaw, pitch, roll=0.0) -> Optional[Tuple[float, float]]:
        d_cam = self.R_world_from_cam(yaw, pitch, roll).T @ azel_to_unit(az, el)
        return self.ray_to_pixel(d_cam)


# --------------------------------------------------------------------------- pixel motion -> angular motion

def pixel_motion_to_angular(cam: Camera, uv, v_px, a_px, att, att_rate=(0.0, 0.0, 0.0),
                            h: float = 1e-3):
    """
    Convert pixel position / velocity / acceleration into az/el angle, rate and
    acceleration in the world frame.

    Evaluates the full pixel -> az/el map at t = -h, 0, +h along
        p(t)   = uv + v_px t + 0.5 a_px t^2
        att(t) = att + att_rate t
    and takes central differences. That covers the Jacobian term, the curvature
    term (J' v) and the camera's own rotation, with no hand-derived Jacobians.

    att, att_rate : (yaw, pitch, roll) in rad and rad/s
    returns       : (az, el), (az_rate, el_rate), (az_acc, el_acc)
    """
    uv = np.asarray(uv, float)
    v_px = np.zeros(2) if v_px is None else np.asarray(v_px, float)
    a_px = np.zeros(2) if a_px is None else np.asarray(a_px, float)
    att = np.asarray(att, float)
    att_rate = np.asarray(att_rate, float)

    def angles(t):
        p = uv + v_px * t + 0.5 * a_px * t * t
        y, pch, r = att + att_rate * t
        return np.array(cam.pixel_to_azel(p[0], p[1], y, pch, r))

    a0 = angles(0.0)
    dp = angles(+h) - a0
    dm = angles(-h) - a0
    dp[0], dm[0] = wrap_pi(dp[0]), wrap_pi(dm[0])
    rate = (dp - dm) / (2.0 * h)
    acc = (dp + dm) / (h * h)
    return a0, rate, acc


# --------------------------------------------------------------------------- Kalman filter

def _F3(dt: float) -> np.ndarray:
    return np.array([[1.0, dt, 0.5 * dt * dt],
                     [0.0, 1.0, dt],
                     [0.0, 0.0, 1.0]])


def _Q3(dt: float, q: float) -> np.ndarray:
    """Discrete process noise for a constant-acceleration model driven by white jerk."""
    return q * np.array([[dt**5 / 20, dt**4 / 8, dt**3 / 6],
                         [dt**4 / 8,  dt**3 / 3, dt**2 / 2],
                         [dt**3 / 6,  dt**2 / 2, dt]])


def F_matrix(dt: float) -> np.ndarray:
    F = np.zeros((6, 6))
    F[:3, :3] = F[3:, 3:] = _F3(dt)
    return F


def Q_matrix(dt: float, q: float) -> np.ndarray:
    Q = np.zeros((6, 6))
    Q[:3, :3] = Q[3:, 3:] = _Q3(abs(dt), q)
    return Q


@dataclass
class Prediction:
    s: float                       # lookahead, seconds
    az: float                      # rad
    el: float                      # rad
    az_rate: float                 # rad/s
    el_rate: float                 # rad/s
    az_acc: float                  # rad/s^2
    el_acc: float                  # rad/s^2
    state: np.ndarray              # [az, az', az'', el, el', el'']
    cov: np.ndarray                # 6x6 covariance of `state`
    los_world: np.ndarray          # unit LOS vector, NED
    pixel: Optional[Tuple[float, float]]        # where the target lands in the image, or None if out of view
    position_world: Optional[np.ndarray] = None  # NED metres, only when a range was given

    def __str__(self):
        d = np.degrees
        px = "behind camera" if self.pixel is None else f"({self.pixel[0]:.1f}, {self.pixel[1]:.1f}) px"
        sig = d(np.sqrt(np.diag(self.cov)))
        out = (f"t+{self.s:.3f}s  az {d(self.az):+.3f} deg  el {d(self.el):+.3f} deg  "
               f"(1-sigma {sig[0]:.3f}, {sig[3]:.3f} deg)\n"
               f"         rate ({d(self.az_rate):+.3f}, {d(self.el_rate):+.3f}) deg/s   "
               f"acc ({d(self.az_acc):+.3f}, {d(self.el_acc):+.3f}) deg/s^2\n"
               f"         pixel {px}")
        if self.position_world is not None:
            out += f"\n         NED position {np.round(self.position_world, 2)} m"
        return out


class LOSKalmanPredictor:
    """
    Constant-acceleration Kalman filter on the target's azimuth and elevation.

    State  x = [az, az_rate, az_acc, el, el_rate, el_acc]   (world frame, rad / s)

    update(t, x, y, v, a, yaw, pitch, ...)  folds one detection into the state
    predict(s)                              looks s seconds ahead; leaves the filter untouched

    Noise knobs (all 1-sigma)
        sigma_px    centroid noise, px
        sigma_v_px  noise on the supplied pixel velocity, px/s
        sigma_a_px  noise on the supplied pixel acceleration, px/s^2
        q_jerk      white-jerk spectral density, (rad/s^3)^2 * s. Larger = target
                    manoeuvres more, filter trusts the model less.
    """

    def __init__(self, camera: Camera, q_jerk: float = 0.05, sigma_px: float = 1.0,
                 sigma_v_px: float = 10.0, sigma_a_px: float = 100.0):
        self.cam = camera
        self.q = q_jerk
        self._sig_px = (sigma_px, sigma_v_px, sigma_a_px)
        self._scale_noise()
        self.x: Optional[np.ndarray] = None
        self.P: Optional[np.ndarray] = None
        self.t: Optional[float] = None
        self._att = np.zeros(3)
        self._att_rate = np.zeros(3)

    def _scale_noise(self):
        f = 0.5 * (self.cam.fx + self.cam.fy)       # small-angle: 1 px ~ 1/f rad
        self.sig_ang, self.sig_rate, self.sig_acc = (sp / f for sp in self._sig_px)

    def set_intrinsics(self, fx=None, fy=None, cx=None, cy=None):
        """Swap in new intrinsics. None keeps the current value. Distortion, mount
        rotation and camera position carry over."""
        c = self.cam
        self.cam = Camera(fx=c.fx if fx is None else fx, fy=c.fy if fy is None else fy,
                          cx=c.cx if cx is None else cx, cy=c.cy if cy is None else cy,
                          skew=c.skew, dist=c.dist, R_mount=c.R_mount, position=c.position)
        self._scale_noise()

    # -- measurement
    def update(self, t: float, x: float, y: float,
               v: Optional[Sequence[float]] = None, a: Optional[Sequence[float]] = None,
               yaw: float = 0.0, pitch: float = 0.0, roll: float = 0.0,
               yaw_rate: float = 0.0, pitch_rate: float = 0.0, roll_rate: float = 0.0,
               fx: Optional[float] = None, fy: Optional[float] = None,
               cx: Optional[float] = None, cy: Optional[float] = None) -> np.ndarray:
        """
        t          timestamp of the frame, s
        x, y       centroid, px
        v          (vx, vy) pixel velocity, px/s      (None = not measured)
        a          (ax, ay) pixel acceleration, px/s^2 (None = not measured)
        yaw..roll  camera attitude at time t, rad
        *_rate     camera angular rates, rad/s. They remove the camera's own
                   motion from v and a. Leave at 0 for a static camera.
        fx, fy, cx, cy   intrinsics for this frame, px. Pass them when they change
                   (zoom lens, different crop or resolution). Omitted ones keep
                   their last value.
        """
        if any(p is not None for p in (fx, fy, cx, cy)):
            self.set_intrinsics(fx, fy, cx, cy)
        att = np.array([yaw, pitch, roll], float)
        att_rate = np.array([yaw_rate, pitch_rate, roll_rate], float)
        ang, rate, acc = pixel_motion_to_angular(self.cam, (x, y), v, a, att, att_rate)
        self._att, self._att_rate = att, att_rate

        # Build z, H, R from whichever of position / velocity / acceleration arrived
        rows, z, r = [0, 3], [ang[0], ang[1]], [self.sig_ang**2] * 2
        if v is not None:
            rows += [1, 4]; z += [rate[0], rate[1]]; r += [self.sig_rate**2] * 2
        if a is not None:
            rows += [2, 5]; z += [acc[0], acc[1]]; r += [self.sig_acc**2] * 2
        H = np.eye(6)[rows]
        z = np.array(z)
        R = np.diag(r)

        if self.x is None:                           # first detection initialises the filter
            self.x = np.zeros(6)
            self.x[rows] = z
            big = np.array([0, 1.0, 10.0, 0, 1.0, 10.0]) ** 2   # prior on unmeasured rate / acc
            self.P = np.diag(big)
            self.P[rows, rows] = r
            self.t = t
            return self.x.copy()

        dt = t - self.t
        F = F_matrix(dt)
        x_pred = F @ self.x
        P_pred = F @ self.P @ F.T + Q_matrix(dt, self.q)

        innov = z - H @ x_pred
        innov[0] = wrap_pi(innov[0])                 # azimuth wraps at +-180 deg
        S = H @ P_pred @ H.T + R
        K = P_pred @ H.T @ np.linalg.inv(S)
        self.x = x_pred + K @ innov
        self.x[0] = wrap_pi(self.x[0])
        I_KH = np.eye(6) - K @ H
        self.P = I_KH @ P_pred @ I_KH.T + K @ R @ K.T    # Joseph form keeps P symmetric
        self.t = t
        return self.x.copy()

    # -- lookahead
    def predict(self, s: float, yaw: Optional[float] = None, pitch: Optional[float] = None,
                roll: Optional[float] = None, range_m: Optional[float] = None) -> Prediction:
        """
        State s seconds after the last update.

        yaw/pitch/roll : camera attitude at that future time, used only to report the
                         predicted pixel. Default: last attitude carried forward at the
                         last supplied rates.
        range_m        : slant range to the target. With it you also get a NED position
                         (camera position + range * LOS).
        """
        if self.x is None:
            raise RuntimeError("call update() with at least one detection first")
        F = F_matrix(s)
        xs = F @ self.x
        xs[0] = wrap_pi(xs[0])
        Ps = F @ self.P @ F.T + Q_matrix(s, self.q)

        att = self._att + self._att_rate * s
        if yaw is not None:   att[0] = yaw
        if pitch is not None: att[1] = pitch
        if roll is not None:  att[2] = roll

        los = azel_to_unit(xs[0], xs[3])
        pixel = self.cam.azel_to_pixel(xs[0], xs[3], *att)
        pos = None if range_m is None else self.cam._C + range_m * los
        return Prediction(s=s, az=float(xs[0]), el=float(xs[3]),
                          az_rate=float(xs[1]), el_rate=float(xs[4]),
                          az_acc=float(xs[2]), el_acc=float(xs[5]),
                          state=xs, cov=Ps, los_world=los, pixel=pixel, position_world=pos)


def predict_once(x: float, y: float, v, a, s: float,
                 yaw: float, pitch: float, roll: float = 0.0,
                 fx: float = None, fy: float = None, cx: float = None, cy: float = None,
                 camera: Optional[Camera] = None, range_m: Optional[float] = None,
                 **kw) -> Prediction:
    """
    One detection in, one prediction out. Every quantity is an argument.

    x, y            centroid, px
    v, a            (vx, vy) px/s and (ax, ay) px/s^2, or None
    s               lookahead, s
    yaw, pitch, roll  camera attitude, rad
    fx, fy, cx, cy  intrinsics, px. Or pass a ready-made `camera` (needed for
                    distortion, mount misalignment or camera position).
    kw              goes to update(): yaw_rate, pitch_rate, roll_rate
    """
    if camera is None:
        if None in (fx, fy, cx, cy):
            raise ValueError("pass fx, fy, cx, cy or a Camera")
        camera = Camera(fx=fx, fy=fy, cx=cx, cy=cy)
    kf = LOSKalmanPredictor(camera)
    kf.update(0.0, x, y, v, a, yaw=yaw, pitch=pitch, roll=roll,
              fx=fx, fy=fy, cx=cx, cy=cy, **kw)
    return kf.predict(s, range_m=range_m)


if __name__ == "__main__":
    # ---- variable inputs: replace with live values ----
    fx, fy = 914.0, 914.0            # focal lengths, px
    cx, cy = 640.0, 360.0            # principal point, px
    x, y = 700.0, 320.0              # centroid, px
    v = (40.0, -15.0)                # pixel velocity, px/s
    a = (5.0, 2.0)                   # pixel acceleration, px/s^2
    s = 0.5                          # lookahead, s
    yaw, pitch, roll = np.radians([30.0, 10.0, 0.0])     # camera attitude from the IMU, rad
    yaw_rate, pitch_rate, roll_rate = 0.0, 0.0, 0.0      # camera rates from the gyro, rad/s
    # ---------------------------------------------------
    print(predict_once(x, y, v, a, s, yaw, pitch, roll, fx=fx, fy=fy, cx=cx, cy=cy,
                       yaw_rate=yaw_rate, pitch_rate=pitch_rate, roll_rate=roll_rate))

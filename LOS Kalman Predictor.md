## What It Does

A detector gives me the target's centroid $(x, y)$ in pixels, plus its pixel velocity $v$ and acceleration $a$. I want the target's position, velocity and acceleration $s$ seconds from now.

Code: `code/los_kalman/los_kalman.py`. Tests: `code/los_kalman/test_los_kalman.py`.

One camera gives a direction and no depth (see [[Camera Calibration#Intrinsic Matrix in Homogeneous Form]]). So the filter tracks the **line of sight (LOS)** to the target as two angles, azimuth and elevation, in the world frame. If I add a range later, the LOS times the range gives a 3D point.

$$\text{pixel } (x, y) \xrightarrow{\;K^{-1},\ \text{undistort}\;} \text{camera ray} \xrightarrow{\;R_c(\psi, \theta, \phi)\;} \text{world ray} \rightarrow (az, el) \xrightarrow{\;\text{Kalman}\;} \text{state at } t + s$$

## Frames

| Frame | Axes | Notes |
|---|---|---|
| World | NED: $x$ North, $y$ East, $z$ Down | Local level, fixed |
| Body | $x$ forward, $y$ right, $z$ down | The gimbal head or airframe the camera sits on |
| Camera | $x$ right, $y$ down, $z$ forward | OpenCV optical frame, same as [[Camera Calibration#Camera Frame]] |

- **Azimuth** $az = \operatorname{atan2}(E, N)$: angle from North, positive towards East.
- **Elevation** $el = \operatorname{atan2}(-D, \sqrt{N^2 + E^2})$: angle above the horizon, positive up.

## Intrinsics: Pixel → Camera Ray

$K^{-1}$ takes the pixel to normalised coordinates, and the Brown-Conrady model run backwards removes lens distortion (a fixed-point iteration, the same scheme `cv2.undistortPoints` uses):

$$\begin{bmatrix} x_d \\ y_d \\ 1 \end{bmatrix} = K^{-1}\begin{bmatrix} x \\ y \\ 1 \end{bmatrix} \qquad (x_d, y_d) \xrightarrow{\text{undistort}} (x_n, y_n) \qquad d^c = \frac{(x_n,\ y_n,\ 1)}{\lVert (x_n,\ y_n,\ 1) \rVert}$$

The code needs $f_x, f_y, c_x, c_y$ and takes skew and `(k1, k2, p1, p2, k3)` as optional. Before I calibrate, `Camera.from_fov(width, height, hfov_deg)` builds a first guess from the datasheet field of view.

## Extrinsics: Camera Ray → World Ray

The camera's yaw $\psi$, pitch $\theta$ and roll $\phi$ are the rotation part of the extrinsics. They change every frame, so they go in with each detection. Aerospace 3-2-1 order:

$$R_c = \underbrace{R_z(\psi)\,R_y(\theta)\,R_x(\phi)}_{\text{world} \leftarrow \text{body}}\ \underbrace{R_{\text{mount}}}_{\text{body} \leftarrow \text{mount}}\ \underbrace{\begin{bmatrix} 0 & 0 & 1 \\ 1 & 0 & 0 \\ 0 & 1 & 0 \end{bmatrix}}_{\text{body} \leftarrow \text{camera}} \qquad d^w = R_c\, d^c$$

- The last matrix relabels axes: the camera's $z$ (forward) is the body's $x$, camera $x$ (right) is body $y$, camera $y$ (down) is body $z$.
- $R_{\text{mount}}$ holds a fixed misalignment between the camera and the body. It defaults to $I$.
- This $R_c$ is the camera-to-world rotation from [[Camera Calibration#Camera Pose → Camera-to-World Matrix]]. The extrinsic matrix proper is $R = R_c^T$.
- The translation $C$ drops out. A direction has no position, so $C$ only matters once I have a range: $P^w = C + r\,d^w$.

Check: the pixel at the principal point with $\psi = 30°$, $\theta = 10°$ gives $az = 30°$, $el = 10°$.

## Pixel Velocity and Acceleration → Angular

$v$ and $a$ arrive in px/s and px/s². The filter state is angular, so I convert them. With $g$ the pixel-to-angle map above, the chain rule gives:

$$\dot{g} = J\,v + \frac{\partial g}{\partial \text{att}}\,\omega_{\text{cam}} \qquad\qquad \ddot{g} = J\,a + \dot{J}\,v + \dots$$

The code skips the hand-derived Jacobians. It evaluates $g$ at $t = -h, 0, +h$ along $p(t) = p + vt + \tfrac{1}{2}at^2$ with the camera attitude moving at its own rates, then takes central differences. That picks up the $\dot{J}v$ curvature term and the camera's rotation in one go.

The camera's rates matter. A target sitting still in the world slides across the image when the camera pans, and without `yaw_rate` and `pitch_rate` the filter reads that slide as target motion. In my test, leaving out a 6°/s pan put the 1.5 s prediction more than 5° off.

## The Filter

State, per axis a constant-acceleration model:

$$\mathbf{x} = \begin{bmatrix} az & \dot{az} & \ddot{az} & el & \dot{el} & \ddot{el} \end{bmatrix}^T$$

$$F_3(\Delta t) = \begin{bmatrix} 1 & \Delta t & \tfrac{1}{2}\Delta t^2 \\ 0 & 1 & \Delta t \\ 0 & 0 & 1 \end{bmatrix} \qquad F = \begin{bmatrix} F_3 & 0 \\ 0 & F_3 \end{bmatrix}$$

Process noise assumes white jerk with spectral density $q$:

$$Q_3 = q\begin{bmatrix} \Delta t^5/20 & \Delta t^4/8 & \Delta t^3/6 \\ \Delta t^4/8 & \Delta t^3/3 & \Delta t^2/2 \\ \Delta t^3/6 & \Delta t^2/2 & \Delta t \end{bmatrix}$$

Measurement: after the conversion above, each detection measures the state directly, so $H$ is rows of the identity. Angles come in with every detection. Rates join when I pass $v$, and accelerations when I pass $a$. $R$ is diagonal with $\sigma_{\text{angle}} \approx \sigma_{px}/f$.

Update is the standard one, with two details:

- The azimuth innovation wraps to $(-\pi, \pi]$, so a target crossing due South doesn't produce a 360° jump.
- The covariance update uses the Joseph form, which keeps $P$ symmetric.

## Predicting $s$ Seconds Ahead

$$\mathbf{x}(t + s) = F(s)\,\mathbf{x}(t) \qquad\qquad P(t + s) = F(s)\,P\,F(s)^T + Q(s)$$

`predict(s)` returns this without touching the filter, so I can ask for several lookaheads from one state. It also returns:

- the unit LOS vector in NED,
- the pixel the target should land on at $t + s$, using the camera attitude carried forward at its last rates (or one I pass in),
- a NED position, if I pass a range.

## Usage

```python
import numpy as np
from los_kalman import Camera, LOSKalmanPredictor, predict_once

# one detection in, one prediction out: every quantity is an argument
p = predict_once(x=700, y=320, v=(40, -15), a=(5, 2), s=0.5,
                 yaw=np.radians(30), pitch=np.radians(10),          # from the IMU
                 fx=914.0, fy=914.0, cx=640.0, cy=360.0)            # intrinsics
print(p)

# tracking loop
kf = LOSKalmanPredictor(Camera(fx, fy, cx, cy), q_jerk=0.05, sigma_px=1.0)
kf.update(t, x, y, v, a, yaw=yaw, pitch=pitch, roll=roll,
          yaw_rate=wz, pitch_rate=wy, roll_rate=wx,
          fx=fx, fy=fy, cx=cx, cy=cy)      # optional: only when the intrinsics change
p = kf.predict(0.5)        # p.az, p.el, p.az_rate, p.az_acc, p.pixel, p.cov ...
```

`fx, fy, cx, cy` are inputs like the rest. `update()` takes them per frame, so a zoom lens or a change of resolution mid-track works. Leave them out and the filter keeps the last values.

## Test Results

Simulated target with constant angular acceleration, camera panning at 6°/s, 30 fps, 1.5 px centroid noise, 0.5 s lookahead:

| Input | RMS error at $t + 0.5$ s |
|---|---|
| Filter, centroid + $v$ + $a$ | 0.14° |
| Filter, centroid only | 0.14° |
| No prediction (hold the last angle) | 8.3° |

Once the filter has a second or so of history, noisy $v$ and $a$ (15 px/s, 150 px/s²) add nothing over the centroid alone, because the filter builds better rate estimates from the centroid track. $v$ and $a$ earn their place in the first few frames, where a single detection with them already predicts the truth to under 0.01° with clean inputs.

## Limits

- Elevation near $\pm 90°$ is a singularity for az/el (azimuth becomes undefined). Fine for a target near the horizon, bad for one overhead.
- Constant angular acceleration is a model of convenience. A target flying a straight line at constant speed has a changing angular acceleration as it passes. A 3D state with range would handle that properly.
- The filter is linear because I convert measurements to angles before the update. Putting pixels in as the measurement would make it an EKF and give a more honest $R$ away from the image centre.
- $\sigma_{\text{angle}} \approx \sigma_{px}/f$ is a small-angle shortcut.
- Rolling shutter and the time offset between the camera frame and the attitude reading aren't modelled.

## Related

- [[Camera Calibration]] - where $K$, $[R \mid t]$ and the pixel-to-angle formulas come from.
- [[Kalman Filters]]
- [[PROJECT_CONTEXT]]

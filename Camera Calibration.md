## The Camera Matrix

The camera matrix $P$ maps a 3D point in the world to the pixel it lands on in the image. I built it in two stages:

- **Extrinsics** $[R \mid t]$ take a point from the world frame into the camera frame. They depend on where the camera sits and which way it points: a rotation matrix $R$ (3 degrees of freedom) and a translation vector $t$ (3 more).
- **Intrinsics** $K$ take a point from the camera frame onto the image, in pixels. They depend on the camera and lens: focal lengths $f_x, f_y$, principal point $(c_x, c_y)$ and skew $\gamma$. Lens distortion coefficients also count as intrinsics, but they sit outside $K$ (see [[#Lens Distortion]]).

$$\text{world point } (X^w, Y^w, Z^w) \xrightarrow{\;[R\,|\,t]\;} \text{camera point } (X^c, Y^c, Z^c) \xrightarrow{\;K\;} \text{pixel } (u, v)$$

**Camera calibration** means estimating these numbers for a real camera and lens. Everything below assumes a single (monocular) camera.

## Pinhole Camera Model

Real cameras have large apertures and many lenses, which makes them hard to model. So model them as a **pinhole camera** instead.

An ideal pinhole camera has an infinitesimally small aperture, a single point. Light from a given direction can only reach one point on the image plane (the sensor), and each point on the image plane gets light from one direction only.

### Aperture Size

With a larger aperture, light from many directions reaches each point on the sensor. The cones of light from neighbouring points overlap, and the overlap shows up as blur.

![[cc-aperture.jpg]]

Real cameras use large apertures (to collect more light) and lenses to cut this blur back down. The lenses bring their own errors:

- **Radial distortion:** straight lines bow outwards (barrel) or inwards (pincushion), worse towards the image edges. It's large enough to matter, but you can correct for it after calibration.
- **Tangential distortion:** comes from the lens not sitting perfectly parallel to the sensor. With a good camera and lens it's small enough to ignore in most cases.

The pinhole model captures neither, so using it on a real camera introduces some error. It's still the standard model: it's simple, and once distortion is corrected it's accurate enough.

### Lens Distortion

The standard model (Brown-Conrady, the one OpenCV uses). It acts on the **normalised** coordinates, which are the camera-frame coordinates divided by depth:

$$x_n = \frac{X^c}{Z^c} \qquad y_n = \frac{Y^c}{Z^c} \qquad r^2 = x_n^2 + y_n^2$$

$$x_d = x_n\left(1 + k_1 r^2 + k_2 r^4 + k_3 r^6\right) + 2p_1 x_n y_n + p_2\left(r^2 + 2x_n^2\right)$$

$$y_d = y_n\left(1 + k_1 r^2 + k_2 r^4 + k_3 r^6\right) + p_1\left(r^2 + 2y_n^2\right) + 2p_2 x_n y_n$$

- $k_1, k_2, k_3$ are the radial coefficients. The correction grows with $r$, the distance from the image centre. $k_1 < 0$ gives barrel distortion and $k_1 > 0$ gives pincushion.
- $p_1, p_2$ are the tangential coefficients.
- The distorted point $(x_d, y_d)$ then goes through $K$ like an undistorted one: $u = f_x x_d + c_x$, $v = f_y y_d + c_y$.

OpenCV stores them as `distCoeffs = (k1, k2, p1, p2, k3)`. Undistorting an image first lets me use the plain pinhole equations everywhere else in this note.

## Coordinate Systems

### World Frame

The world frame depends on the application. A common choice puts the $x$ and $y$ axes on the ground plane with $z$ pointing up.

### Camera Frame

For cameras, the convention is:

- The aperture sits at the origin.
- The image plane (sensor) sits **behind** the aperture, aligned with the $x$ and $y$ axes.
- The camera looks along the **positive $z$ axis**. This axis is also called the **optical axis** or **principal axis**, and it passes through the centre of the image plane.

![[cc-camera-frame.jpg]]

Computer graphics often has the camera looking down the negative $z$ axis instead. Everything here still holds with that convention, but a few signs in the formulas flip.

OpenCV takes $x$ right, $y$ **down** and $z$ forward, so $v$ grows downwards like image rows. That's the same reason I had to flip the subtraction for `pitch_error` in [[YOLOnotes#Telemetry Extraction]]. The video draws $y$ pointing up.

### Notation

- Capital letters ($F$, $W$, $H$, $U$) are in **millimetres**. Small letters ($f_x$, $w$, $h$, $u$) are in **pixels**.
- A superscript $c$ means camera-frame coordinates ($X^c$), and a superscript $w$ means world-frame coordinates ($X^w$).
- The sensor is $W \times H$ mm and $w \times h$ pixels.

## Intrinsic Matrix (K)

For now I assume the point's coordinates are already in the camera frame. I look at the setup from the top, so I see the $x$ and $z$ axes. The $y$ direction works the same way (it's the view from the side).

### Focal Length and Angle of View

The distance between the aperture and the image plane is the **focal length** $F$ (mm). The image plane sits behind the aperture, at $z = -F$.

The angle between the two most extreme rays the sensor can catch is the **angle of view**. Looking along $x$, this is the horizontal angle of view $\alpha_h$.

![[cc-focal-length-aov.jpg]]

The half-angle triangle (half the sensor width over the focal length) gives:

$$\tan\frac{\alpha_h}{2} = \frac{W/2}{F} \qquad\Rightarrow\qquad \alpha_h = 2\arctan\frac{W}{2F}$$

A longer focal length (or a smaller sensor) narrows the angle of view, which zooms in.

### Similar Triangles

Take a point (the corner of a cube) at $X^c$ across and $Z^c$ deep. Its light ray goes through the aperture and hits the image plane on the **other side** of the optical axis, so its image coordinate is negative. I call it $-U$. With the minus sign, $U$ has the same sign as $X^c$, which keeps the maths tidy (it's a choice, not a requirement).

The ray forms two similar triangles, one on each side of the aperture:

$$\large \frac{-U}{-F} = \frac{X^c}{Z^c} \qquad\Rightarrow\qquad U = F\,\frac{X^c}{Z^c}$$

![[cc-similar-triangles.jpg]]

This equation is the basis of the intrinsic matrix.

### From Millimetres to Pixels

If I double the focal length, the angle of view narrows and the camera sees a zoomed-in image. If I also double the size of the image plane, the angle of view goes back to what it was and the camera captures the same image again.

![[cc-scale-ambiguity.jpg]]

So infinitely many pinhole cameras give the same image (for a continuous image plane). I can show this by scaling both lengths on the left side by any factor $k$:

$$\frac{-kU}{-kF} = \frac{X^c}{Z^c}$$

Only the **ratio** of $U$ to $F$ matters, not their absolute sizes, so I can choose $k$ freely. Images are measured in pixels, so I pick $k$ to convert millimetres to pixels:

$$k = \frac{w}{W} \quad \text{(sensor width in pixels / sensor width in mm = pixels per mm)}$$

$$u = U\,\frac{w}{W} \qquad\qquad f_x = F\,\frac{w}{W}$$

$u$ is now the image coordinate of the point in pixels and $f_x$ is the focal length in pixels:

$$\large \frac{-u}{-f_x} = \frac{X^c}{Z^c}$$

The $y$ direction uses its own scale factor, $h/H$, so $f_y = F\,h/H$. $f_x$ and $f_y$ only come out equal when the pixels are square, which is why $K$ keeps them separate.

The angle of view in pixel terms:

$$\tan\frac{\alpha_h}{2} = \frac{w/2}{f_x} \qquad\Rightarrow\qquad f_x = \frac{w}{2\tan(\alpha_h/2)}$$

This gives a first estimate of $f_x$ from a datasheet's field of view before I've calibrated anything.

### Principal Point Offset

So far the image origin sits on the optical axis. Now the sensor is offset from the optical axis by $u_0$ in the $+x$ direction (already in pixels; if it's in mm, I convert it with the same $w/W$ factor).

The offset makes the measured image coordinate $-u'$ more negative by $u_0$:

$$-u' = -u - u_0 \qquad\Rightarrow\qquad -u = -u' + u_0$$

![[cc-principal-point-offset.jpg]]

Substituting into the pixel equation:

$$\frac{-u' + u_0}{-f_x} = \frac{X^c}{Z^c} \qquad\Rightarrow\qquad u' = f_x\,\frac{X^c}{Z^c} + u_0$$

Dropping the prime and multiplying through by $Z^c$, then doing the same for $y$ ($v$ is the image coordinate along $y$):

$$u\,Z^c = f_x X^c + u_0 Z^c$$
$$v\,Z^c = f_y Y^c + v_0 Z^c$$

$(u_0, v_0)$ is the **principal point**, written $(c_x, c_y)$ in OpenCV and in my handwritten notes. It's the pixel where the optical axis pierces the image, measured from the image origin (the top-left corner in practice). For a well-centred sensor it lands near $(w/2,\ h/2)$.

### Matrix Form (2 rows)

The two equations in matrix form:

$$\begin{bmatrix} Z^c u \\ Z^c v \end{bmatrix} = \begin{bmatrix} f_x & \gamma & u_0 \\ 0 & f_y & v_0 \end{bmatrix} \begin{bmatrix} X^c \\ Y^c \\ Z^c \end{bmatrix}$$

$\gamma$ is the **skew** (shear) of the image plane. An ideal pinhole camera has none. A real sensor can, if its pixel rows and columns aren't perpendicular from manufacturing error. In modern cameras $\gamma \approx 0$.

The usual intrinsic matrix has 3 rows, not 2. The missing row comes from homogeneous coordinates.

## Homogeneous Coordinates

### Definition

Cartesian coordinates describe any point in the plane as long as it isn't infinitely far away. On a line from the origin through $[3, 2]$, I can write every point's coordinates except the one at infinity.

Homogeneous coordinates add one dimension. By definition:

$$\large [x,\ y] \sim (xS,\ yS,\ S), \qquad S \neq 0$$

So $[3, 2]$ becomes $(3, 2, 1)$ with $S = 1$. $S = 2$ or $S = 3$ gives $(6, 4, 2)$ or $(9, 6, 3)$, and all of them are the same Cartesian point.

- Homogeneous coordinates are **not unique**. Multiplying all entries by any non-zero scalar leaves the point unchanged, since it only changes $S$.
- To get Cartesian coordinates back, divide the first entries by the last one: $(6, 4, 2) \rightarrow [6/2,\ 4/2] = [3, 2]$.
- $\sim$ means "equivalent" (the same point, possibly scaled differently), not "equal".

### Points at Infinity

Shrinking the last entry walks the point along the line: $(3, 2, 0.5) = (6, 4, 1)$, then $(3, 2, 0.25) = (12, 8, 1)$. As the last entry goes to 0 the point heads to infinity, and $(3, 2, 0)$ is **defined** as the point at infinity in the direction of the line.

![[cc-homogeneous-line.jpg]]

In 3D it works the same way, with one extra entry: $[X, Y, Z] \rightarrow (X, Y, Z, 1)$.

### Rotation and Translation in One Matrix

In Cartesian coordinates, moving a point takes a rotation (matrix multiplication) **and** a translation (vector addition). In homogeneous coordinates both fit into one matrix: the rotation goes in the top-left block and the translation in the last column.

$$\begin{bmatrix} \cos\theta & -\sin\theta \\ \sin\theta & \cos\theta \end{bmatrix}\begin{bmatrix} x \\ y \end{bmatrix} + \begin{bmatrix} t_x \\ t_y \end{bmatrix} \sim \begin{bmatrix} \cos\theta & -\sin\theta & t_x \\ \sin\theta & \cos\theta & t_y \\ 0 & 0 & 1 \end{bmatrix}\begin{bmatrix} xS \\ yS \\ S \end{bmatrix}$$

One matrix does the whole move, and one matrix inverse undoes it. I use this for the extrinsics.

### Intrinsic Matrix in Homogeneous Form

Converting the 2-row equation: the right side gets an extra row containing 1. For the equation to still hold, the new row of the matrix needs $1/Z^c$:

$$\begin{bmatrix} f_x & \gamma & u_0 \\ 0 & f_y & v_0 \\ 0 & 0 & 1/Z^c \end{bmatrix}\begin{bmatrix} X^c \\ Y^c \\ Z^c \end{bmatrix} = \begin{bmatrix} Z^c u \\ Z^c v \\ 1 \end{bmatrix}$$

Moving the $Z^c$ out of the matrix into the result:

$$\begin{bmatrix} f_x & \gamma & u_0 \\ 0 & f_y & v_0 \\ 0 & 0 & 1 \end{bmatrix}\begin{bmatrix} X^c \\ Y^c \\ Z^c \end{bmatrix} = \begin{bmatrix} Z^c u \\ Z^c v \\ Z^c \end{bmatrix}$$

The right side is a homogeneous vector, so it's equivalent to $s\,(u, v, 1)$ for some non-zero constant $s$:

$$\large \underbrace{\begin{bmatrix} f_x & \gamma & u_0 \\ 0 & f_y & v_0 \\ 0 & 0 & 1 \end{bmatrix}}_{K} \begin{bmatrix} X^c \\ Y^c \\ Z^c \end{bmatrix} = s\begin{bmatrix} u \\ v \\ 1 \end{bmatrix}$$

The matrix on the left is the **intrinsic matrix** $K$. Comparing the third rows shows $s = Z^c$, the depth of the point. Dividing the first two rows by $s$ gives the pixel:

$$u = \frac{f_x X^c + \gamma Y^c}{Z^c} + u_0 \qquad\qquad v = \frac{f_y Y^c}{Z^c} + v_0$$

The division by $Z^c$ throws the depth away. Every point along the ray through a pixel lands on that same pixel, so one image from a monocular camera can't tell me how far away something is. I need depth from somewhere else: a depth sensor, stereo, or an object of known size.

| Symbol | Meaning | Units | Notes |
|---|---|---|---|
| $f_x,\ f_y$ | Focal length in pixels along $x$ and $y$ | px | $f_x = F\,w/W$, $f_y = F\,h/H$. Equal for square pixels |
| $u_0,\ v_0$ (or $c_x,\ c_y$) | Principal point: where the optical axis hits the image | px | Near $(w/2,\ h/2)$ for a centred sensor |
| $\gamma$ | Skew between the pixel axes | px | 0 for an ideal pinhole, $\approx 0$ for modern sensors |
| $s$ | Homogeneous scale factor | same as $Z^c$ | $s = Z^c$, the depth along the optical axis |
| $F$ | Focal length | mm | Aperture to image plane |
| $W,\ H$ / $w,\ h$ | Sensor size | mm / px | $w/W$ = pixels per mm |

$K$ has 5 unknowns ($f_x, f_y, u_0, v_0, \gamma$), plus the distortion coefficients.

## Extrinsic Matrix [R | t]

### Why I Need It

So far $X^c, Y^c, Z^c$ were in the camera frame. In practice I know an object's position in the **world** frame, so before applying $K$ I have to transform it from the world frame into the camera frame. The matrix that does this is the **world-to-camera matrix**, also called the **extrinsic matrix**.

### Moving the Frame vs Moving the Point

2D example: the world frame has a point at $x = 1$. I rotate the world frame **counter-clockwise by 90°** so it lines up with the camera frame. The point itself doesn't move (a point doesn't care which coordinate system I describe it in), but its coordinates change: it now sits at $y = -1$.

![[cc-frame-vs-point-rotation.jpg]]

That's the same result as rotating the point's coordinates **clockwise** by 90°:

$$R(-90°)\begin{bmatrix} 1 \\ 0 \end{bmatrix} = \begin{bmatrix} 0 & 1 \\ -1 & 0 \end{bmatrix}\begin{bmatrix} 1 \\ 0 \end{bmatrix} = \begin{bmatrix} 0 \\ -1 \end{bmatrix}$$

Clockwise and counter-clockwise are inverses of each other, and the rule holds in general:

> If a transformation matrix describes how the **coordinate system** moves, its **inverse** describes how the **coordinates of objects** change.

### Camera Pose → Camera-to-World Matrix

In practice I know the camera's pose in the world: its rotation $R_c$ and its position $C$. The pose describes how to get from the world frame to the camera frame.

In the video's example, to get from the world frame to the camera frame I:

1. rotate about the **world** $z$ axis by about $-35°$,
2. then about the **world** $y$ axis by $30°$,
3. then about the **world** $x$ axis by about $144°$,
4. then move $-16$ mm along world $x$, $+16$ mm along world $y$ and $+20$ mm along world $z$.

Saying "about the world axes" matters. There are several ways to express rotations (fixed world axes vs the body's own axes, different orders), and they give different matrices. For rotations about fixed world axes, the first rotation sits rightmost in the product, so this pose is $R_c = R_x(144.7°)\,R_y(30°)\,R_z(-35.3°)$ (I checked the exact angles numerically). Plugging into the standard Euler rotation matrices gives:

$$R_c = \begin{bmatrix} \frac{1}{\sqrt2} & 0.5 & 0.5 \\ \frac{1}{\sqrt2} & -0.5 & -0.5 \\ 0 & \frac{1}{\sqrt2} & -\frac{1}{\sqrt2} \end{bmatrix} \qquad C = \begin{bmatrix} -16 \\ 16 \\ 20 \end{bmatrix}$$

![[cc-camera-pose-example.jpg]]

(The video names these $R$ and $t$. I've called them $R_c$ and $C$ because they're the camera's pose, and I want $R$ and $t$ free for the extrinsics.)

In homogeneous form the pose is one $4 \times 4$ matrix:

$$\begin{bmatrix} R_c & C \\ \mathbf{0}^T & 1 \end{bmatrix} = \begin{bmatrix} \frac{1}{\sqrt2} & 0.5 & 0.5 & -16 \\ \frac{1}{\sqrt2} & -0.5 & -0.5 & 16 \\ 0 & \frac{1}{\sqrt2} & -\frac{1}{\sqrt2} & 20 \\ 0 & 0 & 0 & 1 \end{bmatrix}$$

This matrix says how the **coordinate system** moves from world to camera. By the rule above, applied to **point coordinates** it does the opposite: it takes a point's camera coordinates and returns its world coordinates. So it's the **camera-to-world** matrix:

$$P^w = R_c\,P^c + C$$

### Inverting → World-to-Camera (Extrinsic) Matrix

I need world-to-camera, which is the inverse. Solving $P^w = R_c P^c + C$ for $P^c$:

$$P^c = R_c^{-1}\left(P^w - C\right) = R_c^T P^w - R_c^T C$$

$R_c^{-1} = R_c^T$ because rotation matrices are **orthonormal**: the columns are unit length and mutually perpendicular, so $R^T R = I$ (and $\det R = +1$). That gives the easy inverse formula for these transformation matrices:

$$\large \begin{bmatrix} R_c & C \\ \mathbf{0}^T & 1 \end{bmatrix}^{-1} = \begin{bmatrix} R_c^T & -R_c^T C \\ \mathbf{0}^T & 1 \end{bmatrix}$$

(Check: multiplying the two gives $\begin{bmatrix} R_c R_c^T & -R_c R_c^T C + C \\ \mathbf{0}^T & 1 \end{bmatrix} = I$.)

Naming the blocks of the result gives the extrinsic parameters:

$$\large R = R_c^T \qquad\qquad t = -R_c^T\,C \qquad\qquad P^c = R\,P^w + t$$

For the example: $t = (0,\ 1.86,\ 30.14)$. Applying the world-to-camera matrix to the world point $(-2.25,\ 11,\ 1.5)$:

$$\begin{bmatrix} \frac{1}{\sqrt2} & \frac{1}{\sqrt2} & 0 & 0 \\ 0.5 & -0.5 & \frac{1}{\sqrt2} & 1.86 \\ 0.5 & -0.5 & -\frac{1}{\sqrt2} & 30.14 \\ 0 & 0 & 0 & 1 \end{bmatrix}\begin{bmatrix} -2.25 \\ 11 \\ 1.5 \\ 1 \end{bmatrix} = \begin{bmatrix} 6.19 \\ -3.71 \\ 22.46 \\ 1 \end{bmatrix}$$

The last entry stays 1, so no rescaling is needed. The world coordinates are plain Cartesian coordinates in homogeneous shape so that I can rotate and translate them in one step. That means I can drop the last row and use the $3 \times 4$ matrix $[R \mid t]$:

$$\large [R \mid t]\begin{bmatrix} X^w \\ Y^w \\ Z^w \\ 1 \end{bmatrix} = \begin{bmatrix} X^c \\ Y^c \\ Z^c \end{bmatrix}$$

**Summary:** put the camera's world position and rotation into a matrix, invert it, and the result is the world-to-camera (extrinsic) matrix.

| Symbol | Meaning |
|---|---|
| $R_c$ | Camera orientation in the world. Its columns are the camera's $x, y, z$ axes written in world coordinates |
| $C$ | Camera position in the world (the camera centre) |
| $R = R_c^T$ | Extrinsic rotation, world → camera. Its rows are the camera axes in world coordinates |
| $t = -R\,C$ | Extrinsic translation: the **world origin** written in camera coordinates. It is **not** the camera's position. Going back: $C = -R^T t$ |

$[R \mid t]$ has 6 degrees of freedom: 3 for rotation and 3 for translation. My original note called $t$ a "translation matrix", but it's a $3 \times 1$ vector.

### Basic Rotation Matrices

I took this convention for the world frame:

- $+x$ to the right
- $+y$ upwards
- $+z$ out of the page, towards me (right-handed)

Rotating by $\theta$ about one axis (positive $\theta$ is counter-clockwise when looking down the axis towards the origin):

**Pitch** (rotation about the $x$ axis):

$$R_x(\theta) = \begin{bmatrix} 1 & 0 & 0 \\ 0 & \cos\theta & -\sin\theta \\ 0 & \sin\theta & \cos\theta \end{bmatrix}$$

**Yaw** (rotation about the $y$ axis):

$$R_y(\theta) = \begin{bmatrix} \cos\theta & 0 & \sin\theta \\ 0 & 1 & 0 \\ -\sin\theta & 0 & \cos\theta \end{bmatrix}$$

**Roll** (rotation about the $z$ axis):

$$R_z(\theta) = \begin{bmatrix} \cos\theta & -\sin\theta & 0 \\ \sin\theta & \cos\theta & 0 \\ 0 & 0 & 1 \end{bmatrix}$$

If the camera axes line up with the world axes, there's no rotation and $R = I$.

A general orientation is a product of these three, and the order matters: $R_x R_y R_z \neq R_z R_y R_x$. For rotations about the fixed world axes, I write the first rotation rightmost (the video example is $z$, then $y$, then $x$, giving $R_x R_y R_z$).

These matrices rotate a **point** counter-clockwise. If I use them to rotate the **frame** instead, the point's coordinates change by the transpose, as in [[#Moving the Frame vs Moving the Point]].

## The Camera Matrix P

The two stages:

$$\textbf{intrinsic:}\quad K\begin{bmatrix} X^c \\ Y^c \\ Z^c \end{bmatrix} = s\begin{bmatrix} u \\ v \\ 1 \end{bmatrix} \qquad\qquad \textbf{extrinsic:}\quad [R \mid t]\begin{bmatrix} X^w \\ Y^w \\ Z^w \\ 1 \end{bmatrix} = \begin{bmatrix} X^c \\ Y^c \\ Z^c \end{bmatrix}$$

Substituting the extrinsic result into the intrinsic equation:

$$s\begin{bmatrix} u \\ v \\ 1 \end{bmatrix} = \begin{bmatrix} f_x & \gamma & u_0 \\ 0 & f_y & v_0 \\ 0 & 0 & 1 \end{bmatrix}\begin{bmatrix} r_{11} & r_{12} & r_{13} & t_1 \\ r_{21} & r_{22} & r_{23} & t_2 \\ r_{31} & r_{32} & r_{33} & t_3 \end{bmatrix}\begin{bmatrix} X^w \\ Y^w \\ Z^w \\ 1 \end{bmatrix}$$

$$\large s\begin{bmatrix} u \\ v \\ 1 \end{bmatrix} = P\begin{bmatrix} X^w \\ Y^w \\ Z^w \\ 1 \end{bmatrix} \qquad\qquad P = K\,[R \mid t]$$

- $P$ is $3 \times 4$.
- It has $5 + 6 = 11$ degrees of freedom: 12 entries, minus 1 because the overall scale doesn't matter in homogeneous coordinates.
- To get a pixel, I multiply $P$ by the homogeneous world point, then divide the first two entries by the third.

## Going Backwards: Pixel + Depth → World

This is the guidance use case. A detector gives me the target's pixel $(u, v)$, for example the box centre from [[YOLOnotes#Telemetry Extraction]], and I want the target's world position $(X^w, Y^w, Z^w)$.

**Known:**

- Intrinsics $f_x, f_y, c_x, c_y$ (from calibration)
- Extrinsics $R, t$ (or the camera pose $R_c, C$)
- The pixel $(u, v)$
- The depth $Z^c$ from a depth camera reading. It has to be the depth along the optical axis, in the camera frame, converted to SI units (metres).

The depth is the piece [[#Intrinsic Matrix in Homogeneous Form]] said a single image throws away.

### Step 1: Pixel → Camera Frame

Rearranging $u = f_x\,X^c/Z^c + c_x$ (taking $\gamma = 0$):

$$\large X^c = \frac{(u - c_x)\,Z^c}{f_x} \qquad\qquad Y^c = \frac{(v - c_y)\,Z^c}{f_y}$$

In matrix form this is $K$ run backwards, which also covers $\gamma \neq 0$:

$$\begin{bmatrix} X^c \\ Y^c \\ Z^c \end{bmatrix} = Z^c\,K^{-1}\begin{bmatrix} u \\ v \\ 1 \end{bmatrix}, \qquad K^{-1}\Big|_{\gamma = 0} = \begin{bmatrix} \frac{1}{f_x} & 0 & -\frac{c_x}{f_x} \\ 0 & \frac{1}{f_y} & -\frac{c_y}{f_y} \\ 0 & 0 & 1 \end{bmatrix}$$

**Range vs depth:** a LiDAR or time-of-flight sensor often reports the range $r$ along the ray, not the depth $Z^c$. The point is $P^c = Z^c\,(x_n, y_n, 1)$ with $x_n = (u - c_x)/f_x$ and $y_n = (v - c_y)/f_y$, so $r = \lVert P^c \rVert = Z^c\sqrt{x_n^2 + y_n^2 + 1}$ and:

$$Z^c = \frac{r}{\sqrt{x_n^2 + y_n^2 + 1}}$$

### Step 2: Camera Frame → World Frame

Inverting $P^c = R\,P^w + t$:

$$\large \begin{bmatrix} X^w \\ Y^w \\ Z^w \end{bmatrix} = R^{-1}\left(\begin{bmatrix} X^c \\ Y^c \\ Z^c \end{bmatrix} - t\right) = R^T\left(\begin{bmatrix} X^c \\ Y^c \\ Z^c \end{bmatrix} - t\right)$$

$R^{-1} = R^T$ for a rotation matrix, and the transpose is cheaper and exact.

**Correction to my handwritten version.** I wrote this formula with $t$ as "the actual displacement relative to the world origin". In this formula $R$ and $t$ have to be the **extrinsics** (world → camera), and then $t$ is the world origin seen from the camera, not the camera's displacement. If what I have is the camera's pose (orientation $R_c$ and position $C$, say from GPS and an IMU), the formula is the camera-to-world matrix directly, with no inverse:

$$P^w = R_c\,P^c + C$$

Mixing the two conventions gives a wrong answer. With the video's numbers, $R_c^{-1}(P^c - C)$ returns $(1.75,\ 22.68,\ 19.21)$ instead of the true $(-2.25,\ 11,\ 1.5)$.

### Pixel Error to Gimbal Angles

I don't need depth for this. The pixel alone gives the **direction** to the target, which is enough to point a gimbal. Using the normalised coordinates from above (OpenCV frame, $y$ down):

$$\psi = \arctan(x_n) \qquad\qquad \theta = \arctan\left(\frac{-y_n}{\sqrt{x_n^2 + 1}}\right)$$

- $\psi$ is the yaw to the target. Positive means the target is to the right.
- $\theta$ is the pitch to the target. Positive means the target is above the boresight. The minus sign comes from $v$ growing downwards.

This turns the pixel deltas from my YOLO telemetry script into angles. The script put the crosshair at the frame centre, so with $(c_x, c_y)$ taken as the frame centre, $x_n$ = `yaw_error` $/ f_x$ and $-y_n$ = `pitch_error` $/ f_y$. For small offsets, $\theta \approx -\arctan(y_n)$.

## Calibration

Calibrating a camera means estimating $K$ and the distortion coefficients (and the pose $[R \mid t]$ of each calibration view). The standard method photographs a checkerboard of known square size from several angles, see [[Zhang's Method]]. OpenCV does it with `cv2.calibrateCamera`. The video stops before this part.

## Related

- [[YOLOnotes#Telemetry Extraction]] - the pixel errors that [[#Pixel Error to Gimbal Angles]] converts into angles.
- [[Kalman Filters#Coordinate Frame]] - a camera-derived position has to be in the filter's frame before fusing, which is what $[R \mid t]$ is for.
- [[OpenCV]]
- Source: [Computer Vision: The Camera Matrix](https://www.youtube.com/watch?v=Hz8kz5aeQ44) (mpr). Kyle Simek's [Dissecting the Camera Matrix](https://ksimek.github.io/2012/08/14/decompose/) covers the same material in writing.

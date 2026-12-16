# Team 16169 code: math equations (excluding Pedro Quickstart base code)

Excluded as upstream: `pedro/procedures/*`, `pedro/Tuning.java`, `FtcRobotController/`. Equations follow the code, not comments. Generated 2026-12-16.

# Part 1: Turret, camera, localization, core

# Turret core, localizer and robot-level math

Source paths below are relative to `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`.
Angles in code are radians unless a name ends in `_DEG`. Field frame = Pedro (inches, heading CCW +). Robot/turret frame: +x forward, +y left.

Notation used throughout: $\operatorname{wrap}(\cdot)$ = `Angle.normalizeSigned` (wrap to $(-\pi,\pi]$); $\operatorname{clip}(u,a,b)=\max(a,\min(b,u))$.

## TurretConstants.java

### Turret gear ratio (derived constant)
Servo degrees per turret degree of the compound train 60T→20T, 29T→117T.

$$G = \frac{20}{60}\cdot\frac{117}{29} \approx 1.345$$

where
- $G$ = `TURRET_GEAR_RATIO`

Source: `subsystems/turret/TurretConstants.java:32`

### Travel-limit clamp
Keeps a turret angle command inside the travel limits, whichever order they are given in.

$$\theta_{\text{out}} = \max\!\big(\min(\theta_{\min},\theta_{\max}),\ \min(\max(\theta_{\min},\theta_{\max}),\ \theta)\big)$$

where
- $\theta$ = requested turret angle (deg)
- $\theta_{\min}$ = `MIN_ANGLE_DEG` (-127), $\theta_{\max}$ = `MAX_ANGLE_DEG` (127)

Source: `subsystems/turret/TurretConstants.java:72-75`

## Turret.java

### Loop time step
Seconds since the previous `update()`.

$$\Delta t = \begin{cases}0 & \text{first loop}\\ (t_{\text{now}} - t_{\text{last}})/10^{9} & \text{otherwise}\end{cases}$$

where
- $t$ = `System.nanoTime()` (ns)

Source: `subsystems/turret/Turret.java:78`

### Slew-rate model of the turret angle (no feedback wire)
Rate-limited estimate of where the turret is, moving toward the last command at the servo's top speed.

$$\hat\theta_{k} = \hat\theta_{k-1} + \operatorname{clip}\!\big(\theta_{\text{cmd}} - \hat\theta_{k-1},\ -\omega_{\max}\Delta t,\ \omega_{\max}\Delta t\big),\qquad \omega_{\max} = \text{rad}(\texttt{SERVO\_MAX\_DEG\_PER\_SEC})$$

where
- $\hat\theta$ = `estimatedRad`, $\theta_{\text{cmd}}$ = `commandedRad` (last loop's command)
- `SERVO_MAX_DEG_PER_SEC` = 383

Source: `subsystems/turret/Turret.java:82-83`

### Turret degrees per unit of servo position
Converts servo position units to turret degrees through the servo travel and gear ratio.

$$D(s) = \frac{s\cdot R}{G}$$

where
- $s$ = servo direction sign `SERVO_A_DIRECTION` / `SERVO_B_DIRECTION` (both -1)
- $R$ = `AxonServo.RANGE_DEG` (355), $G$ = `TURRET_GEAR_RATIO` (≈1.345)

Source: `subsystems/turret/Turret.java:229-231`

### Measured turret angle from servo A feedback
Turret angle from the feedback-derived servo position; falls back to the slew model when there is no feedback.

$$\theta_{\text{meas}} = \begin{cases}\hat\theta & p_{fb}=\text{NaN}\\ \text{rad}\big((p_{fb} - z_A)\cdot D(s_A)\big) & \text{otherwise}\end{cases}$$

where
- $p_{fb}$ = `servoA.measuredPosition(FEEDBACK_VOLTS_AT_ZERO, FEEDBACK_VOLTS_AT_ONE)` (see AxonServo)
- $z_A$ = `SERVO_A_ZERO` (0.493), $s_A$ = `SERVO_A_DIRECTION` (-1)

Source: `subsystems/turret/Turret.java:84-87`

### "Robot still" test
The robot counts as still when its translational speed and turn rate are both below thresholds (velocity averaged over 0.1 s).

$$\text{still} \iff \sqrt{v_x^2+v_y^2} < v_{\text{still}}\ \wedge\ \left|\deg(\omega)\right| < \omega_{\text{still}}$$

where
- $(v_x, v_y, \omega)$ = `history.velocity(0.1)` (in/s, in/s, rad/s)
- $v_{\text{still}}$ = `STILL_SPEED_IN_PER_SEC` (1.0), $\omega_{\text{still}}$ = `STILL_TURN_DEG_PER_SEC` (2.0)

Source: `subsystems/turret/Turret.java:93-95`

### Still-hold hysteresis
While tracking and still, the aim is held until the desired angle drifts more than a deadband from the held one.

$$\theta_{\text{held}} \leftarrow \theta_{\text{des}}\ \text{ if not holding or } \left|\operatorname{wrap}(\theta_{\text{des}} - \theta_{\text{held}})\right| > \text{rad}(\texttt{STILL\_HOLD\_DEG});\qquad \theta_{\text{aim}} = \theta_{\text{held}}$$

Otherwise (moving, FIXED mode, or `STILL_HOLD_DEG` ≤ 0): $\theta_{\text{aim}} = \theta_{\text{des}}$.

where
- $\theta_{\text{des}}$ = `desiredRad` (tracking angle in TRACK, `fixedRad` in FIXED)
- `STILL_HOLD_DEG` = 0.75

Source: `subsystems/turret/Turret.java:103-112`

### Final turret command
The aim plus permanent offset (tracking only) plus driver trim, mapped to a reachable angle.

$$\theta_{\text{cmd}} = \operatorname{reachable}\!\big(\theta_{\text{aim}} + \theta_{\text{off}} + \theta_{\text{trim}}\big),\qquad \theta_{\text{off}} = \begin{cases}\text{rad}(\texttt{AIM\_OFFSET\_DEG}) & \text{TRACK}\\ 0 & \text{FIXED}\end{cases}$$

where
- `AIM_OFFSET_DEG` = -3 (source value), $\theta_{\text{trim}}$ = `trimRad` = rad(driver trim deg)

Source: `subsystems/turret/Turret.java:113-114`

### Pose-correction step size
Largest pose shift allowed this loop (rate limit, with Δt capped at 0.1 s).

$$\Delta_{\max} = \texttt{POSE\_CORRECTION\_IN\_PER\_SEC}\cdot \min(\Delta t,\ 0.1)$$

where
- `POSE_CORRECTION_IN_PER_SEC` = 6.0

Source: `subsystems/turret/Turret.java:126`

### Accumulated pose shift / total camera correction
Running sum of shifts moved into the pose, and the whole correction (still pending in tracker minus what was moved, since shifts are the negatives of the correction steps).

$$S_x \mathrel{+}= \delta_x,\quad S_y \mathrel{+}= \delta_y;\qquad C^{\text{tot}} = (c_x - S_x,\ c_y - S_y)$$

where
- $(\delta_x,\delta_y)$ = shift returned by `takePoseCorrection`
- $(c_x, c_y)$ = `tracker.correction()`

Source: `subsystems/turret/Turret.java:130-131, 150-153`

### Look-ahead pose prediction
Robot pose extrapolated `AIM_LOOKAHEAD_SEC` ahead at the current velocity.

$$\theta_p = \theta + \omega t_L,\qquad x_p = x + v_x t_L,\qquad y_p = y + v_y t_L$$

where
- $(x,y,\theta)$ = Pedro pose, $(v_x,v_y,\omega)$ = field velocity
- $t_L$ = `AIM_LOOKAHEAD_SEC` (0.08)

Source: `subsystems/turret/Turret.java:156-159`

### Turret pivot in field frame
Rotates the pivot's robot-frame offset by the heading and adds it to the robot position (also used in HiveTracker).

$$\begin{aligned}P_x &= x_p + o_x\cos\theta_p - o_y\sin\theta_p\\ P_y &= y_p + o_x\sin\theta_p + o_y\cos\theta_p\end{aligned}$$

where
- $o_x$ = `TURRET_OFFSET_X` (-1.29), $o_y$ = `TURRET_OFFSET_Y` (0.0)

Source: `subsystems/turret/Turret.java:161-162`

### Vector from pivot to aim point
$$d_x = A_x - P_x,\qquad d_y = A_y - P_y$$

where
- $(A_x, A_y)$ = `tracker.aimPoint()`

Source: `subsystems/turret/Turret.java:163-165`

### Turret pivot velocity (rigid-body)
Field velocity of the pivot: robot velocity plus $\omega \times r$ for the rotated pivot offset.

$$\begin{aligned}v^P_x &= v_x - \omega\,(o_x\sin\theta_p + o_y\cos\theta_p)\\ v^P_y &= v_y + \omega\,(o_x\cos\theta_p - o_y\sin\theta_p)\end{aligned}$$

Source: `subsystems/turret/Turret.java:170-171`

### Moving-shot lead (fixed-point iteration, 3 passes, capped)
Shifts the aim back along the pivot velocity by the ball flight time; repeated 3 times because flight time depends on the shifted distance.

$$\text{for } i=1..3:\quad \tau = T_f\!\left(\sqrt{(A_x - L_x - P_x)^2 + (A_y - L_y - P_y)^2},\ h_{\text{aim}}\right),\quad (L_x, L_y) = (v^P_x\tau,\ v^P_y\tau)$$
$$\text{if } \|L\| > L_{\max}:\ (L_x, L_y) \leftarrow (L_x, L_y)\cdot \frac{L_{\max}}{\|L\|}$$
$$\text{lead} = \sqrt{L_x^2+L_y^2},\qquad d_x \leftarrow d_x - L_x,\quad d_y \leftarrow d_y - L_y$$

where
- $L$ starts at $(0,0)$; only if `LEAD_MOVING_SHOTS` (true)
- $T_f$ = `Flywheel.flightSeconds(distance, height)` (defined in the shooter package)
- $h_{\text{aim}}$ = `tracker.aimHeight()` = `RAISED_CELL_HEIGHT` (59.5)
- $L_{\max}$ = `MAX_LEAD_IN` (40.0)

Source: `subsystems/turret/Turret.java:166-187`

### Target distance and tracking angle
Horizontal distance to the (lead-adjusted) aim point and the turret angle relative to the predicted robot heading.

$$d = \sqrt{d_x^2 + d_y^2},\qquad \theta_{\text{track}} = \operatorname{wrap}\!\big(\operatorname{atan2}(d_y, d_x) - \theta_p\big)$$

where
- $d$ = `targetDistance` (fed to the shot table)

Source: `subsystems/turret/Turret.java:188-189`

### Reachable equivalent angle
Among $\theta$ and $\theta\pm 2\pi$, the candidate inside the limits nearest the last command.

$$\theta^{*} = \arg\min_{k\in\{-1,0,1\},\ \theta_{\min}\le \theta+2\pi k \le \theta_{\max}} \left|\theta + 2\pi k - \theta_{\text{cmd,prev}}\right|$$

where
- $\theta_{\min} = \text{rad}(\min(\texttt{MIN\_ANGLE\_DEG},\texttt{MAX\_ANGLE\_DEG}))$, $\theta_{\max} = \text{rad}(\max(\cdot))$ (±127°)
- `reachable` = a candidate exists

Source: `subsystems/turret/Turret.java:193-205`

### Out-of-reach limit choice (hysteresis)
When no candidate fits, stay at the limit the turret is nearer to unless the target is more than a margin nearer the other limit.

$$\delta_{\min} = \left|\operatorname{wrap}(\operatorname{wrap}(\theta) - \theta_{\min})\right|,\quad \delta_{\max} = \left|\operatorname{wrap}(\operatorname{wrap}(\theta) - \theta_{\max})\right|,\quad m = \text{rad}(\texttt{OUT\_OF\_REACH\_SWITCH\_DEG})$$
$$\text{nearMax} \iff |\theta_{\text{cmd,prev}} - \theta_{\max}| < |\theta_{\text{cmd,prev}} - \theta_{\min}|$$
$$\theta^{*} = \begin{cases}\text{nearMax}: & \theta_{\min} \text{ if } \delta_{\min} + m < \delta_{\max}, \text{ else } \theta_{\max}\\ \text{else}: & \theta_{\max} \text{ if } \delta_{\max} + m < \delta_{\min}, \text{ else } \theta_{\min}\end{cases}$$

where
- `OUT_OF_REACH_SWITCH_DEG` = 30

Source: `subsystems/turret/Turret.java:210-216`

### Servo position from turret angle
Clamps the angle, then maps turret degrees to each servo's 0..1 position.

$$\phi = \operatorname{clampAngleDeg}(\deg\theta_{\text{cmd}}),\qquad p_A = z_A + \frac{\phi}{D(s_A)},\qquad p_B = z_B + \frac{\phi}{D(s_B)}$$

where
- $z_A$ = `SERVO_A_ZERO` (0.493), $z_B$ = `SERVO_B_ZERO` (0.493); $D$ as above
- ($p$ is then clipped to [0,1] in `AxonServo.setPosition`)

Source: `subsystems/turret/Turret.java:222-225` (same formula for telemetry at `:303`)

### On-target test and aim error
$$\text{onTarget} \iff \text{TRACK} \wedge \text{reachable} \wedge |\theta_{\text{cmd}} - \theta_{\text{meas}}| < \text{rad}(\texttt{ON\_TARGET\_TOLERANCE\_DEG}),\qquad e_{\deg} = \deg|\theta_{\text{cmd}} - \theta_{\text{meas}}|$$

where
- `ON_TARGET_TOLERANCE_DEG` = 2.0

Source: `subsystems/turret/Turret.java:254-260`

### "Still for" telemetry deltas
Changes since the robot stopped, used to separate gyro drift, camera correction and mechanical creep.

$$\Delta_{\text{aim}} = \deg\operatorname{wrap}(\theta_{\text{des}} - \theta_{\text{des},0}),\quad \Delta_{\text{hdg}} = \deg\operatorname{wrap}(\theta - \theta_0),\quad \Delta C = C^{\text{tot}} - C^{\text{tot}}_0,\quad \Delta_{\text{meas}} = \deg(\theta_{\text{meas}} - \theta_{\text{meas},0})$$

where
- subscript 0 = value latched in `trackStill` when the robot became still; elapsed $=(t-t_0)/10^9$ s

Source: `subsystems/turret/Turret.java:313-319`

## HiveTracker.java

### Measurement range and bearing
Horizontal distance and bearing of a sighting from the turret pivot.

$$r = \sqrt{f^2 + l^2},\qquad \beta = \operatorname{atan2}(l, f)$$

where
- $f$ = forward, $l$ = left (turret frame, in.); $\beta$ + = left

Source: `subsystems/turret/HiveTracker.java:64-65`

### Camera → turret frame transform (`cameraToTurret`)
Undoes the upside-down mount and the camera pitch, then rotates by camera yaw and adds the lens offset.

$$\sigma = \begin{cases}-1 & \texttt{CAMERA\_UPSIDE\_DOWN}\\ 1 & \text{otherwise}\end{cases},\quad c_r = \sigma x,\quad c_u = \sigma z$$
$$f_c = y\cos\alpha - c_u\sin\alpha,\qquad u_c = y\sin\alpha + c_u\cos\alpha,\qquad l_c = -c_r$$
$$\begin{aligned}f &= F_{cam} + f_c\cos\psi - l_c\sin\psi\\ l &= L_{cam} + f_c\sin\psi + l_c\cos\psi\\ h &= H_{cam} + u_c\end{aligned}$$

where
- $(x,y,z)$ = SDK `ftcPose` (x right, y out of lens, z up, in.)
- $\alpha$ = rad(`CAMERA_PITCH_DEG`) (55), $\psi$ = rad(`CAMERA_YAW_DEG`) (0)
- $F_{cam}$ = `CAMERA_FORWARD` (-2.97), $L_{cam}$ = `CAMERA_LEFT` (-3.11), $H_{cam}$ = `CAMERA_HEIGHT` (11.35)
- `CAMERA_UPSIDE_DOWN` = true

Source: `subsystems/turret/HiveTracker.java:318-337`

### Raised / lowered from height (deadband classifier)
$$\text{raised}(h) = \begin{cases}\text{true} & h > h_T + b\\ \text{false} & h < h_T - b\\ \text{unknown} & \text{otherwise}\end{cases}$$

where
- $h_T$ = `RAISED_HEIGHT_THRESHOLD` (52.0), $b$ = `RAISED_HEIGHT_DEADBAND` (3.0)

Source: `subsystems/turret/HiveTracker.java:340-344`

### Range gate
Sightings farther than the trusted range are dropped.

$$\text{use sighting} \iff r \le \texttt{MAX\_TRUSTED\_RANGE}\ (120)$$

Source: `subsystems/turret/HiveTracker.java:350`

### Turret frame → field (measured CELL position)
Uses the robot pose and turret angle interpolated to the frame's capture time.

$$\psi_T = \theta + \theta_t$$
$$P_x = x + o_x\cos\theta - o_y\sin\theta,\qquad P_y = y + o_x\sin\theta + o_y\cos\theta$$
$$M_x = P_x + f\cos\psi_T - l\sin\psi_T,\qquad M_y = P_y + f\sin\psi_T + l\cos\psi_T$$

where
- $(x,y,\theta)$ and $\theta_t$ = `history.at(frameTime)` pose and `turretRad`
- $o_x, o_y$ = `TURRET_OFFSET_X/Y` (-1.29, 0)

Source: `subsystems/turret/HiveTracker.java:355-360`

### Correction filter (with outlier rejection)
Low-pass filter of the implied odometry error, weighted by how much of the tag cluster was seen.

$$I = M - \text{prior},\qquad \Delta = I - C$$
- first sighting: $C \leftarrow I$
- if $\|\Delta\| > d_{out}$: count outlier; after $N_{out}$ in a row, $C \leftarrow I$; otherwise ignore
- else:
$$k = K\cdot \max\!\left(0.25,\ \frac{p}{100}\right),\qquad C \leftarrow C + k\,\Delta$$

where
- $C = (c_x, c_y)$ = `correctionX/Y`, prior from `priorPosition`
- $K$ = `FILTER_GAIN` (0.3), $p$ = `percentClusterFound` (0-100)
- $d_{out}$ = `OUTLIER_DISTANCE` (8.0), $N_{out}$ = `OUTLIER_FRAMES_TO_RESET` (4)

Source: `subsystems/turret/HiveTracker.java:410-433`

### Prior CELL position on the field
Known CELL opening position from field center, alliance side, cell end and raised/lowered reach.

$$\phi = \text{rad}(\texttt{FAR\_WALL\_DIRECTION\_DEG}),\quad \hat{u}_{far} = (\cos\phi, \sin\phi),\quad \hat{u}_{blue} = (\sin\phi, -\cos\phi)$$
$$\text{prior} = (X_c, Y_c) + s\,H\,\hat{u}_{blue} + e\,\rho\,\hat{u}_{far}$$

where
- $s = +1$ (BLUE) / $-1$ (RED); $e = +1$ (SCORING) / $-1$ (AUDIENCE)
- $\rho$ = `RAISED_CELL_REACH` (8.8) if raised else `LOWERED_CELL_REACH` (17.9)
- $(X_c,Y_c)$ = `FIELD_CENTER_X/Y` (72, 72), $H$ = `HIVE_SIDE_OFFSET` (12.75), `FAR_WALL_DIRECTION_DEG` = 90

Source: `subsystems/turret/HiveTracker.java:436-448`

### Aim point
$$A = \text{prior}(\text{raised cell}, \text{raised}=\text{true}) + (c_x, c_y)$$

Source: `subsystems/turret/HiveTracker.java:451-454`

### Hand correction to the pose (rate-limited transfer)
Moves at most $\Delta_{\max}$ of the correction into the pose per call; the aim point stays put because the same amount leaves the correction.

$$\|C\| = \sqrt{c_x^2 + c_y^2},\quad \text{skip if } \|C\| < 10^{-3} \text{ or } \|C\| > \texttt{MAX\_POSE\_CORRECTION\_IN}$$
$$\lambda = \min\!\left(1, \frac{\Delta_{\max}}{\|C\|}\right),\quad \text{step} = \lambda C,\quad C \leftarrow C - \text{step},\quad \text{pose shift} = -\text{step}$$

where
- `MAX_POSE_CORRECTION_IN` = 12.0; also skipped if `CORRECT_POSE` false, no correction, or $\Delta_{\max}\le 0$

Source: `subsystems/turret/HiveTracker.java:479-489`

### Timing: seconds since events, TIP answer window
$$t_{\text{tip}} = (t_{\text{now}} - t_{\text{expected}})/10^9,\qquad \text{answerDue} \iff \text{WAITING} \wedge t_{\text{tip}} < T_{settle} + T_{answer}$$
$$t_{\text{seen}} = \begin{cases}\infty & \text{never seen}\\ (t_{\text{now}} - t_{\text{last}})/10^9\end{cases}$$

where
- $T_{settle}$ = `TIP_SETTLE_SEC` (1.5), $T_{answer}$ = `TIP_ANSWER_SEC` (0.4)
- (old-CELL frames ignored while $t_{\text{tip}} < T_{settle}$; `FRAMES_TO_CONFIRM_TIP` = 3 consecutive frames to confirm)

Source: `subsystems/turret/HiveTracker.java:224, 233, 249, 470`

### Frame timestamp sanity / latency fallback
$$t_{\text{frame}} = \begin{cases}t_{\text{now}} - 10^9\,T_{lat} & t_f = 0 \ \vee\ t_{\text{now}} - t_f < 0 \ \vee\ t_{\text{now}} - t_f > 5\times10^{8}\ \text{ns}\\ t_f & \text{otherwise}\end{cases}$$

where
- $T_{lat}$ = `DEFAULT_CAMERA_LATENCY_SEC` (0.05)

Source: `subsystems/turret/HiveTracker.java:569-576`

### Camera exposure settle wait
Exposure is applied only once 50 ms have passed since switching to manual mode.

$$\text{apply} \iff t_{\text{now}} - t_{\text{mode}} \ge 5\times10^{7}\ \text{ns}$$

Source: `subsystems/turret/HiveTracker.java:297`

## PoseHistory.java

### Ring-buffer indexing
$$h \leftarrow (h+1) \bmod N,\qquad n \leftarrow \min(n+1, N),\qquad k_i = (h - i + N) \bmod N$$

where
- $N$ = capacity, $h$ = head, $n$ = size, $k_i$ = index of the $i$-th newest sample

Source: `subsystems/turret/PoseHistory.java:33-35, 44, 66`

### Shift all stored poses
$$(x_j, y_j, \theta_j) \leftarrow (x_j + \delta_x,\ y_j + \delta_y,\ \theta_j)$$

Source: `subsystems/turret/PoseHistory.java:46`

### Interpolated sample at a time
Linear interpolation between the bracketing samples (heading via the shortest wrapped difference); clamped to newest/oldest.

$$t = \frac{t_q - t_a}{t_b - t_a}$$
$$x = x_a + (x_b - x_a)t,\quad y = y_a + (y_b - y_a)t,\quad \theta = \theta_a + \operatorname{wrap}(\theta_b - \theta_a)\,t,\quad \theta_t = \theta_{t,a} + (\theta_{t,b} - \theta_{t,a})t$$

where
- $a$ = older sample ($t_a \le t_q$), $b$ = newer sample; $t_q \ge t_{\text{newest}}$ returns newest

Source: `subsystems/turret/PoseHistory.java:61-75, 91-98`

### Finite-difference field velocity
Average velocity over roughly the last window.

$$\Delta t = \frac{t_{\text{now}} - t_{\text{then}}}{10^9},\quad t_{\text{then}} = t_{\text{now}} - 10^9 W$$
$$v = \left(\frac{x_{\text{now}} - x_{\text{then}}}{\Delta t},\ \frac{y_{\text{now}} - y_{\text{then}}}{\Delta t},\ \frac{\operatorname{wrap}(\theta_{\text{now}} - \theta_{\text{then}})}{\Delta t}\right),\quad v = 0 \text{ if } \Delta t < 10^{-3}$$

where
- $W$ = `windowSec` (Turret passes 0.1)

Source: `subsystems/turret/PoseHistory.java:78-89`

## CorrectedLocalizer.java

### Software pose offset
Accumulates camera shifts and adds them to the wrapped localizer's pose (heading and velocities unchanged); reset to 0 on `setPose`/`reset`.

$$O \mathrel{+}= (\delta_x, \delta_y),\qquad (x, y, \theta)_{\text{out}} = (x_{in} + O_x,\ y_{in} + O_y,\ \theta_{in})$$

Source: `pedro/CorrectedLocalizer.java:27-30, 45-50`

## AxonServo.java

### Command clip
$$p_{\text{servo}} = \operatorname{clip}(p, 0, 1)$$

(PWM range set to `PWM_MIN_US`=500 .. `PWM_MAX_US`=2500 µs, so 0..1 spans `RANGE_DEG` = 355°.)

Source: `hardware/AxonServo.java:29, 34`

### Feedback voltage → servo position (two-point linear map)
$$p_{fb} = \frac{V - V_0}{V_1 - V_0}\quad (\text{NaN if no feedback or } V_1 = V_0)$$

where
- $V$ = analog feedback voltage, $V_0$ = volts at position 0, $V_1$ = volts at position 1 (turret: `FEEDBACK_VOLTS_AT_ZERO` 0.037, `FEEDBACK_VOLTS_AT_ONE` 3.2)

Source: `hardware/AxonServo.java:50-53`

## Alliance.java

### Red → blue pose (180° rotation about field center)
$$(x, y, \theta)_{\text{blue}} = (144 - x,\ 144 - y,\ \theta + \pi)$$

(identity for RED)

Source: `Alliance.java:25-28`

## MatchState.java

### Age of saved auto state and freshness test
$$a = \frac{t_{\text{now}} - t_{\text{saved}}}{10^9},\qquad \text{fresh} \iff \text{pose} \ne \text{null} \wedge t_{\text{saved}} \ne 0 \wedge a \le \texttt{MAX\_AGE\_SEC}$$

where
- `MAX_AGE_SEC` = 120.0

Source: `MatchState.java:37-43`

## Constants.java

### Foresight / Pinpoint configuration (values only)
This file only sets tuned parameters; the equations that use them are inside the Pedro library, not in team code. Values: piecewise proportional translational controllers (forward $k$ = 0.1129 below / 0.3056 from the 2.5 breakpoint; strafe 0.1580 / 0.4277, via `Controller.piecewise(secondary).put(2.5, primary)`), coast/brake proportional-feedforward 0.01760 / 0.01496, heading $k_p$ = 4.4289, heading brake coeffs (0.03202, 0.006176), linear brake diag(0.03771, 0.05082), quadratic brake diag(0.001809, 0.001300), max velocities 75.53 / 63.74 in/s, natural decelerations 111.95 / 142.62 in/s². Pinpoint pod offsets x = 3.16, y = -3.13 in. The 11.2:1 drive ratio ($\frac{64}{20}\cdot\frac{56}{16}$) is only in a comment. Exact use of the 2.5 breakpoint is defined by the library (not verified here).

Source: `pedro/Constants.java:40-75`

---

No math: `TurretCommands.java`, `Robot.java` (only calls/booleans: `readyToShoot = turret.isOnTarget() ∧ flywheel.isReady()`), `Constants.java` (configuration values only, see above).


# Part 2: Shooter, intake, test OpModes

# Equations: shooter, intake, pollen, and test/TeleOp OpModes

All paths are relative to `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`. Defaults are the values in the source as of 2026-12-16. Shared constants from outside these files: `AxonServo.RANGE_DEG` = 355 (servo travel over position 0..1), `TurretConstants.TURRET_GEAR_RATIO` = (20/60)(117/29), `TURRET_OFFSET_X` = -1.29 in, `TURRET_OFFSET_Y` = 0.

---

## Flywheel.java

### Loop time step
The time between loops in seconds (0 on the first loop). It drives the hood slew model.
$$\Delta t = \begin{cases} 0 & t_{\text{last}} = 0 \\ (t_{\text{now}} - t_{\text{last}})/10^{9} & \text{otherwise} \end{cases}$$
where
- $t_{\text{now}}, t_{\text{last}}$ = `System.nanoTime()` now and in the last loop (ns)

Source: `subsystems/shooter/Flywheel.java:96`

### Encoder ticks/s to wheel RPM
Converts each motor's encoder velocity to wheel RPM.
$$\omega = \frac{v_{\text{ticks}}}{N_{\text{TPR}}}\cdot 60, \qquad \omega_2 = \frac{v_{\text{ticks},2}}{N_{\text{TPR}}}\cdot 60$$
where
- $v_{\text{ticks}}$ = `motor.getVelocity()` (ticks/s); $v_{\text{ticks},2}$ = the same for `motor2`
- $N_{\text{TPR}}$ = `TICKS_PER_REV` = 28 (belt 1:1, so motor ticks = wheel ticks)

Source: `subsystems/shooter/Flywheel.java:100-101`

### Battery voltage compensation factor
Scales power so the wheel behaves the same at any battery voltage.
$$s_V = \frac{V_{\text{nom}}}{\max(V_{\text{bat}},\ 1.0)}$$
where
- $V_{\text{nom}}$ = `NOMINAL_VOLTAGE` = 13.0 V
- $V_{\text{bat}}$ = battery voltage from the hub's voltage sensor

Source: `subsystems/shooter/Flywheel.java:103`

### Velocity control law (feedforward + P, bang-bang below target, voltage-scaled, clamped)
The motor power for target speed $T$ and measured speed $\omega$.
$$P = \begin{cases}
0 & T \le 0 \\
1 & T - \omega > \Delta_{\text{full}} \\
\operatorname{clip}\!\Big(\big(K_S + K_V T + K_P (T - \omega)\big)\, s_V,\ \ \min(0, P_{\min})\, s_V,\ \ 1\Big) & \text{otherwise}
\end{cases}$$
$$P_{\min} = \begin{cases} 0 & \text{noReverse (set while } \texttt{FlywheelCommands.shoot}\text{ runs)} \\ \texttt{MIN\_POWER} & \text{otherwise}\end{cases}$$
where
- $T$ = `targetRpm`; $\omega$ = measured RPM
- $K_S$ = `KS` = 0.0867; $K_V$ = `KV` = 0.0001668 (power/rpm); $K_P$ = `KP` = 0.00200 (power/rpm)
- $\Delta_{\text{full}}$ = `FULL_POWER_BELOW_RPM` = 50 rpm
- `MIN_POWER` = -0.1
- $s_V$ = the voltage factor above

Source: `subsystems/shooter/Flywheel.java:108`, `subsystems/shooter/Flywheel.java:122-128`

### Open-loop power (tuner sweep)
When the Flywheel Tuner sets an open-loop power, it replaces the control law. The power is clipped to [0, 1] and not voltage-scaled.
$$P = \operatorname{clip}(P_{\text{open}}, 0, 1)$$
Source: `subsystems/shooter/Flywheel.java:104-107`, `subsystems/shooter/Flywheel.java:196`

### Shot boost window
The time window in which the boost runs, measured from when the feed starts.
$$t_{\text{start}} = t_{\text{feed}} + \tau_{\text{delay}}, \qquad t_{\text{end}} = t_{\text{start}} + \tau_{\text{boost}}$$
$$\text{boosting} = \big(t_{\text{start}} \le t < t_{\text{end}}\big) \wedge (T > 0) \wedge \big(\omega < T + \Delta_{\text{over}}\big)$$
where
- $\tau_{\text{delay}}$ = `SHOT_BOOST_DELAY_SEC` = 0.0 s; $\tau_{\text{boost}}$ = `SHOT_BOOST_SEC` = 0.3 s
- $\Delta_{\text{over}}$ = `SHOT_BOOST_MAX_OVER_RPM` = 40 rpm
- The window is only armed if `SHOT_BOOST` (default **false** in code) is true and $\tau_{\text{boost}} > 0$

Source: `subsystems/shooter/Flywheel.java:131-138`, `subsystems/shooter/Flywheel.java:177-181`

### Shot boost power override
While boosting, the power is at least the voltage-scaled boost power.
$$P \leftarrow \max\!\big(P,\ \min(1,\ P_{\text{boost}}\, s_V)\big)$$
where
- $P_{\text{boost}}$ = `SHOT_BOOST_POWER` = 1.0

Source: `subsystems/shooter/Flywheel.java:110`

### Ready test (wheel within tolerance long enough, and hood ready)
The wheel is ready once it has stayed within tolerance of its target for a set time and the hood is at its angle.
$$\text{inTol} = (T > 0) \wedge \big(|T - \omega| < \Delta_{\text{ready}}\big)$$
$$\text{ready} = \text{inTol continuously for } \ge \tau_{\text{ready}} \ \wedge\ \text{hood.isReady}$$
where
- $\Delta_{\text{ready}}$ = `READY_TOLERANCE_RPM` = 50 rpm; $\tau_{\text{ready}}$ = `READY_TIME_SEC` = 0.1 s

Source: `subsystems/shooter/Flywheel.java:115-117`, `subsystems/shooter/Flywheel.java:222-225`

### Shot detector (drop size and recovery time)
Detects a ball going through as a speed drop while the wheel is at speed. It records how far the speed dropped and how long the wheel took to recover.
$$\text{reset if } T \le 0 \ \vee\ |T - T_{\text{last}}| > \Delta_{\text{ready}}$$
$$\text{drop starts when atSpeed} \wedge \omega < T - \Delta_{\text{drop}}$$
$$\omega_{\min} \leftarrow \min(\omega_{\min}, \omega)\ \text{(during the drop)}$$
$$\text{drop} = \operatorname{round}(T_{\text{drop}} - \omega_{\min}), \qquad t_{\text{recovery}} = \frac{t_{\text{inTol}} - t_{\text{dropStart}}}{10^{9}}$$
where
- $\Delta_{\text{drop}}$ = `SHOT_DROP_RPM` = 50 rpm
- $T_{\text{drop}}$ = the target when the drop began; the drop ends the first loop the wheel is in tolerance again
- The last 6 (`RECENT_DROPS`) drops are kept

Source: `subsystems/shooter/Flywheel.java:140-166`

### Target clamp
Negative targets are not allowed.
$$T = \max(0, T_{\text{requested}})$$
Source: `subsystems/shooter/Flywheel.java:169`

### Stuck-wheel / backwards-motor-2 warnings
Telemetry-only checks for wiring and direction faults.
$$\text{stuck} = \big(P \ge 0.99 \wedge \omega \le 200\big)\ \text{continuously for} > 1.0\text{ s}$$
$$\text{motor2 backwards} = \text{motor2 present} \wedge \omega > 300 \wedge \omega_2 < -100$$
where
- `STUCK_RPM` = 200, `STUCK_SEC` = 1.0

Source: `subsystems/shooter/Flywheel.java:112-113`, `subsystems/shooter/Flywheel.java:287-293`

### Hood error
The absolute hood angle error.
$$e_{\text{hood}} = |\theta_{\text{hood}} - \theta_{\text{cmd}}|$$
Source: `subsystems/shooter/Flywheel.java:229`

### Shot table: piecewise-linear interpolation (RPM and shot angle vs. distance)
Interpolates the shot table linearly between rows and holds the end values outside the table.
$$f(d) = \begin{cases}
v_0 & d \le d_0 \ \text{or}\ d = \text{NaN}\\
v_{i-1} + \dfrac{d - d_{i-1}}{d_i - d_{i-1}}\,(v_i - v_{i-1}) & d_{i-1} < d \le d_i \\
v_{n-1} & d > d_{n-1}
\end{cases}$$
$$\text{RPM}(d) = f_{\texttt{TABLE\_RPM}}(d), \qquad \theta_{\text{shot}}(d) = f_{\texttt{TABLE\_SHOT\_DEG}}(d)$$
where
- $d$ = horizontal distance from turret pivot to the raised CELL (in), from `Turret.targetDistance()`
- $d_i$ = `TABLE_DISTANCE_IN` = {24, 36, 44, 60}
- `TABLE_RPM` = {2950, 3050, 3100, 3450}; `TABLE_SHOT_DEG` = {71, 67, 66, 65}

Source: `subsystems/shooter/Flywheel.java:244-250`, `subsystems/shooter/Flywheel.java:264-274`

### Flight time (for shooting while moving)
The time for a shot to reach a point at the given distance and aim height, computed from the table's launch angle only.
$$a = \theta_{\text{shot}}(d)\cdot\frac{\pi}{180}$$
$$\text{rise} = \max(d, 1)\tan a - (h_{\text{aim}} - h_{\text{launch}})$$
$$t_{\text{flight}} = \begin{cases} 1.5 & \text{rise} \le 0 \text{ or NaN} \\ \min\!\left(1.5,\ \sqrt{\dfrac{2\,\text{rise}}{g}}\right) & \text{otherwise}\end{cases}$$
where
- $h_{\text{aim}}$ = aim height (in); $h_{\text{launch}}$ = `LAUNCH_HEIGHT_IN` = 11.0 in
- $g$ = 386.09 in/s²
- Note: the code takes $\sqrt{2\,\text{rise}/g}$, the time to fall the height difference between the straight line at angle $a$ and the target. The javadoc gives a different-looking expression.

Source: `subsystems/shooter/Flywheel.java:257-262`

---

## Hood.java

### Shot-angle command clamp
Limits the commanded shot angle to the hood's range.
$$\theta_{\text{cmd}} = \operatorname{clip}(\theta, \theta_{\min}, \theta_{\max})$$
where
- $\theta_{\min}$ = `MIN_SHOT_DEG` = 65°; $\theta_{\max}$ = `MAX_SHOT_DEG` = 78°

Source: `subsystems/shooter/Hood.java:28`

### Slew-rate model (used when there is no feedback wire)
Estimates the hood angle by moving it toward the command at a limited rate.
$$\theta_{\text{est}} \leftarrow \theta_{\text{est}} + \operatorname{clip}\big(\theta_{\text{cmd}} - \theta_{\text{est}},\ -\dot\theta_{\max}\Delta t,\ \dot\theta_{\max}\Delta t\big)$$
where
- $\dot\theta_{\max}$ = `HOOD_MAX_DEG_PER_SEC` = 416 °/s

Source: `subsystems/shooter/Hood.java:33-36`

### Shot angle to servo position
The hood servo position for a shot angle.
$$p = p_{\text{steep}} + \frac{(\theta_{\text{steep}} - \theta)\, G_{\text{hood}}}{\sigma\, R_{\text{deg}}}$$
where
- $p_{\text{steep}}$ = `HOOD_SERVO_STEEP` = 0.4398; $\theta_{\text{steep}}$ = `HOOD_STEEP_SHOT_DEG` = 78°
- $G_{\text{hood}}$ = `HOOD_GEAR_RATIO` = 80/48 (servo degrees per hood degree)
- $\sigma$ = `HOOD_DIRECTION` = +1; $R_{\text{deg}}$ = `AxonServo.RANGE_DEG` = 355

Source: `subsystems/shooter/Hood.java:63-66`

### Servo position (feedback) to shot angle
The inverse of the map above, applied to the measured servo position.
$$\theta_{\text{hood}} = \theta_{\text{steep}} - \frac{(p_{\text{meas}} - p_{\text{steep}})\,\sigma\, R_{\text{deg}}}{G_{\text{hood}}}$$
where
- $p_{\text{meas}}$ = `servo.measuredPosition(HOOD_FEEDBACK_VOLTS_AT_ZERO=0.110, HOOD_FEEDBACK_VOLTS_AT_ONE=3.150)`. If it is NaN (no feedback), $\theta_{\text{hood}} = \theta_{\text{est}}$.

Source: `subsystems/shooter/Hood.java:39-44`

### Hood ready test
The hood is ready when its angle is within tolerance of the command.
$$|\theta_{\text{hood}} - \theta_{\text{cmd}}| < \Delta_{\text{hood}}$$
where
- $\Delta_{\text{hood}}$ = `HOOD_READY_TOLERANCE_DEG` = 1.0°

Source: `subsystems/shooter/Hood.java:51`

---

## FlywheelConstants.java

### Hood gear ratio (derived constant)
Servo degrees per hood degree (80T hood gear driven by a 48T servo gear).
$$G_{\text{hood}} = \frac{80}{48} \approx 1.667$$
Source: `subsystems/shooter/FlywheelConstants.java:96`

---

## Intake.java

### Encoder-check timer restart
The encoder-check timer restarts when the target starts from a stop or reverses direction.
$$\text{restart if } r = 0 \ \vee\ \operatorname{sgn}(r) \ne \operatorname{sgn}(r_{\text{prev}}); \quad t_{\text{run}} = \begin{cases}-1 & r=0\\ t_{\text{now}} & \text{else}\end{cases}$$
Source: `subsystems/intake/Intake.java:53`

### Motor RPM to hub velocity command (ticks/s)
Converts the target motor-shaft RPM to the hub's velocity setpoint in ticks per second.
$$v_{\text{ticks}} = \frac{r \cdot N_{\text{TPR}}}{60}$$
where
- $r$ = target motor-shaft RPM; $N_{\text{TPR}}$ = `TICKS_PER_REV` = 28

Source: `subsystems/intake/Intake.java:68`

### Measured RPM
Converts the encoder velocity to motor-shaft RPM.
$$r_{\text{meas}} = \frac{v_{\text{ticks}} \cdot 60}{N_{\text{TPR}}}$$
Source: `subsystems/intake/Intake.java:98`

### Encoder-failure detection
A motor's encoder counts as failed if, after the check time, its signed speed is still under a small share of the target.
$$\text{fail} = \frac{t_{\text{now}} - t_{\text{run}}}{10^9} \ge \tau_{\text{check}} \ \wedge\ r_{\text{meas}}\operatorname{sgn}(r) < f_{\text{fail}}\,|r|$$
where
- $\tau_{\text{check}}$ = `ENCODER_CHECK_SEC` = 0.5 s; $f_{\text{fail}}$ = `ENCODER_FAIL_FRACTION` = 0.05

Source: `subsystems/intake/Intake.java:69-74`

### Open-loop fallback power
After an encoder failure, the motor runs on plain power that is proportional to the target.
$$P = \operatorname{clip}\!\left(\frac{r}{r_{\text{full}}},\ -1,\ 1\right)$$
where
- $r_{\text{full}}$ = `OPEN_LOOP_FULL_RPM` = 6000

Source: `subsystems/intake/Intake.java:61`, `subsystems/intake/Intake.java:73`

### Transfer "ease" power (partial brake while intaking)
While intaking, the stopped transfer gives back a share of the voltage it generates, in the direction the balls are already turning it.
$$P_{\text{ease}} = \begin{cases} \min(\epsilon, \epsilon_{\max})\cdot\min\!\left(1, \dfrac{r_{\text{meas}}}{r_{\text{full}}}\right) & r_{\text{meas}} > 0 \\ 0 & \text{otherwise} \end{cases}$$
where
- $\epsilon$ = `TRANSFER_INTAKE_EASE` = 0.5; $\epsilon_{\max}$ = `TRANSFER_EASE_MAX` = 0.9
- This is used only when the mode is INTAKE and `INTAKE_RPM_B` = 0, and the encoder works. If $\epsilon \le 0$ or the encoder failed, the motor runs at target 0 instead.

Source: `subsystems/intake/Intake.java:81-95`, `subsystems/intake/Intake.java:152`

### Jam detection and unjam window
A stall is detected when motor A's current stays at or above a limit long enough. The roller bed then reverses for a fixed time.
$$\text{jammed} = I_A \ge I_{\text{jam}}\ \text{continuously for} \ge \tau_{\text{jam}} \quad(\text{disabled if } I_{\text{jam}} \le 0)$$
$$t_{\text{unjamEnd}} = t_{\text{now}} + \tau_{\text{unjam}}$$
where
- $I_{\text{jam}}$ = `JAM_CURRENT_AMPS` = 0 (off); $\tau_{\text{jam}}$ = `JAM_TIME_SEC` = 0.25 s; $\tau_{\text{unjam}}$ = `UNJAM_TIME_SEC` = 0.2 s
- During the window, $r_A$ = `EJECT_RPM_A` = -3600

Source: `subsystems/intake/Intake.java:130-136`, `subsystems/intake/Intake.java:156-165`

---

## IntakeCommands.java

### Timed feed
The feed command ends when the set time has passed since it started.
$$\text{done} = \frac{t_{\text{now}} - t_{\text{start}}}{10^9} \ge \tau$$
where
- $\tau$ = the `seconds` argument. `feedAll` uses `FEED_ALL_SEC` = 1.0 s.

Source: `subsystems/intake/IntakeCommands.java:41`, `subsystems/intake/IntakeCommands.java:48`

---

## Dropdown.java

### Settled-time model
The dropdown has no feedback, so it counts as down or up once the move time has passed since the last command.
$$\text{settled} = \frac{t_{\text{now}} - t_{\text{cmd}}}{10^9} \ge \tau_{\text{move}}$$
where
- $\tau_{\text{move}}$ = `DROPDOWN_MOVE_SEC` = 0.3 s

Source: `subsystems/intake/Dropdown.java:48-50`

---

## IntakeBallCounter.java

### Calibration validity (strictly increasing levels)
The current calibration counts as valid only if it has at least two levels, the first is positive, and the levels strictly increase.
$$\text{calibrated} = n \ge 2 \ \wedge\ A_0 > 0 \ \wedge\ A_i > A_{i-1}\ \forall i \ge 1$$
where
- $A_i$ = `AMPS_WITH_BALLS[i]` = {0, 0, 0, 0, 0} (not calibrated)

Source: `subsystems/intake/IntakeBallCounter.java:54-59`

### Current to count (nearest level, midpoint thresholds)
Rounds a current reading to the nearest calibrated level.
$$n(I) = \max\left\{ i \ge 1 : I \ge \frac{A_{i-1} + A_i}{2} \right\}\ (\text{or } 0 \text{ if none})$$
Source: `subsystems/intake/IntakeBallCounter.java:62-67`

### Low-pass filter (first-order, time-constant form)
Smooths motor A's current with a first-order filter. It starts only after the intake has run for the settle time.
$$k = \begin{cases} 1 & \tau_f \le 0 \\ \min(1, \Delta t/\tau_f) & \text{else} \end{cases}, \qquad I_f \leftarrow \begin{cases} I & I_f = \text{NaN} \\ I_f + (I - I_f)\,k & \text{else} \end{cases}$$
where
- $\tau_f$ = `COUNT_FILTER_SEC` = 0.15 s; $\Delta t = (t_{\text{now}} - t_{\text{last}})/10^9$
- The filter is skipped while $(t_{\text{now}} - t_{\text{intakeStart}})/10^9 <$ `COUNT_SETTLE_SEC` = 0.3 s

Source: `subsystems/intake/IntakeBallCounter.java:84-89`

### Sensor-fault detection
The reading counts as broken if the filtered current stays below a share of the empty level long enough.
$$\text{faulty} = I_f < s_{\text{fault}}\,A_0\ \text{continuously for} \ge \tau_{\text{fault}}$$
where
- $s_{\text{fault}}$ = `FAULT_BELOW_SHARE` = 0.3; $\tau_{\text{fault}}$ = `FAULT_SEC` = 0.2 s

Source: `subsystems/intake/IntakeBallCounter.java:91-103`

### Known-load average (self-scale sample)
The average current while the robot holds a known load.
$$I_{\text{full}} = \frac{1}{N}\sum_{k=1}^{N} I_k$$
where
- Sampling stops after `SCALE_SAMPLE_SEC` = 0.3 s. The average is kept only if it ran for at least `SCALE_MIN_SEC` = 0.1 s.

Source: `subsystems/intake/IntakeBallCounter.java:104-109`, `subsystems/intake/IntakeBallCounter.java:179-184`

### Self-zero (tare) and self-scale
Re-measures the empty current level on an empty robot. If a known-load reading is available, it also re-measures one ball's step.
$$\text{step} = (A_1 - A_0)\,s, \qquad I_{\text{empty}} = \frac{1}{N}\sum I_k, \qquad \delta = I_{\text{empty}} - A_0$$
$$\text{accept if } (I_{f,\max} - I_{f,\min}) < k_{\text{steady}}\,\text{step} \ \wedge\ |\delta| < k_{\text{tare}}\,\text{step}: \quad \text{offset} = \delta$$
$$s' = \frac{I_{\text{full}} - I_{\text{empty}}}{A_{b} - A_0}, \qquad s \leftarrow s' \text{ if } s_{\min} \le s' \le s_{\max}$$
where
- $s$ = current scale (starts at 1); $b$ = `fullBalls` (the known load)
- $k_{\text{steady}}$ = `TARE_STEADY_STEPS` = 0.4; $k_{\text{tare}}$ = `TARE_MAX_STEPS` = 0.75; averaged over `TARE_SEC` = 0.2 s
- $s_{\min}$ = `SCALE_MIN` = 0.6; $s_{\max}$ = `SCALE_MAX` = 1.6

Source: `subsystems/intake/IntakeBallCounter.java:124-149`

### Count from the corrected current
Removes the offset and scale before rounding the filtered current to a count.
$$n_{\text{now}} = n\!\left(A_0 + \frac{I_f - \text{offset} - A_0}{s}\right)$$
Source: `subsystems/intake/IntakeBallCounter.java:152-155`

### Count hold (debounce)
A new count is believed only after it has held for a set time.
$$\text{count} \leftarrow n_{\text{cand}} \text{ once } \frac{t_{\text{now}} - t_{\text{cand}}}{10^9} \ge \tau_{\text{hold}}$$
where
- $\tau_{\text{hold}}$ = `COUNT_HOLD_SEC` = 0.1 s

Source: `subsystems/intake/IntakeBallCounter.java:112-121`

### Ball-arriving test
Flags a ball on its way in when the count is 0 but the corrected current is already part of a step above empty.
$$\frac{I_f - \text{offset} - A_0}{s} > k_{\text{arr}}\,(A_1 - A_0) \quad (\text{only when count} = 0)$$
where
- $k_{\text{arr}}$ = `ARRIVING_STEPS` = 0.25

Source: `subsystems/intake/IntakeBallCounter.java:204-208`

### Instant reading
The count right now, before the hold time (the confirmed count while not measuring).
$$\text{reading} = \max(\text{count}, n_{\text{now}})$$
Source: `subsystems/intake/IntakeBallCounter.java:225-228`

---

## PollenMap.java

### Sighting-to-ball association (nearest neighbour within a gate)
Each sighting is matched to the nearest remembered ball within a merge radius. If there is none, it becomes a new ball.
$$b^* = \arg\min_{b} \sqrt{(x_b - x_s)^2 + (y_b - y_s)^2}\quad \text{s.t. } d \le r_{\text{merge}}$$
where
- $r_{\text{merge}}$ = `MERGE_IN` = 3.0 in

Source: `subsystems/pollen/PollenMap.java:72-92`

### Field point to robot frame (forward, left)
Rotates a field point into the robot frame.
$$\begin{bmatrix} f \\ \ell \end{bmatrix} = \begin{bmatrix} \cos h & \sin h \\ -\sin h & \cos h \end{bmatrix} \begin{bmatrix} x - x_r \\ y - y_r \end{bmatrix}$$
where
- $(x_r, y_r, h)$ = robot pose (Pedro, heading in radians)

Source: `subsystems/pollen/PollenMap.java:135-139`

### Camera view region
Tests whether a point is in the camera's reliable view: in front of the robot, within a range band, and inside the half-angle.
$$\text{inView} = f > 0 \ \wedge\ R_{\min} \le \sqrt{f^2 + \ell^2} \le R_{\max} \ \wedge\ \left|\operatorname{atan2}(\ell, f)\cdot\tfrac{180}{\pi}\right| \le \alpha$$
where
- $R_{\min}$ = `VIEW_MIN_IN` = 15; $R_{\max}$ = `VIEW_MAX_IN` = 60; $\alpha$ = `VIEW_HALF_ANGLE_DEG` = 27

Source: `subsystems/pollen/PollenMap.java:141-145`

### Intake zone (collected test)
A remembered ball inside this box while the intake runs counts as collected.
$$-z_b \le f \le z_m \ \wedge\ |\ell| \le w$$
where
- $z_m$ = `INTAKE_MOUTH_IN` = 10; $z_b$ = `INTAKE_ZONE_BEHIND_IN` = 6; $w$ = `INTAKE_ZONE_HALF_WIDTH_IN` = 7

Source: `subsystems/pollen/PollenMap.java:147-150`

### Gone / forget timers
Drops balls that should be visible but are not seen, and balls that have been out of view too long.
$$\text{gone} = \text{inView} \wedge \frac{t - t_{\text{inViewSince}}}{10^9} \ge \tau_{\text{gone}}, \qquad \text{forget} = \frac{t - t_{\text{lastSeen}}}{10^9} \ge \tau_{\text{forget}}$$
where
- $\tau_{\text{gone}}$ = `GONE_AFTER_SEC` = 0.4 s; $\tau_{\text{forget}}$ = `FORGET_AFTER_SEC` = 12.0 s

Source: `subsystems/pollen/PollenMap.java:98-110`

### Point in rectangle
Tests whether a point lies inside an axis-aligned field rectangle.
$$x_0 \le x \le x_1 \ \wedge\ y_0 \le y \le y_1$$
Source: `subsystems/pollen/PollenMap.java:130-132`

---

## FlywheelTuner.java

### Power normalized to nominal voltage
The power that would hold the same speed at nominal voltage.
$$P_{12} = \frac{P\, V}{V_{\text{nom}}}$$
where
- $P$ = applied sweep power; $V$ = mean battery voltage during the window; $V_{\text{nom}}$ = `NOMINAL_VOLTAGE` = 13.0

Source: `opmodes/FlywheelTuner.java:105-107`

### Steady-speed detection (window means)
Each sweep point waits until two consecutive window means agree, or until the maximum time runs out.
$$\bar\omega = \frac{1}{N}\sum \omega_k, \quad \bar V = \frac{1}{N}\sum V_k, \qquad \text{steady} = |\bar\omega - \bar\omega_{\text{prev}}| < \Delta_{\text{steady}}$$
where
- Windows are `SWEEP_WINDOW_SEC` = 0.5 s long and start after `SWEEP_MIN_SEC` = 1.5 s
- $\Delta_{\text{steady}}$ = `STEADY_RPM` = 15
- The point is taken anyway after `SWEEP_MAX_SEC` = 6.0 s
- Sweep powers `SWEEP_POWERS` = {0.2, 0.3, ..., 1.0}

Source: `opmodes/FlywheelTuner.java:303-327`

### Least-squares fit of KS, KV
Fits a straight line of normalized power against speed. Points slower than the minimum fit speed are left out.
$$P_{12} = K_S + K_V\,\omega$$
$$K_V = \frac{n\sum \omega P_{12} - \sum\omega \sum P_{12}}{n\sum\omega^2 - (\sum\omega)^2}, \qquad K_S = \frac{\sum P_{12} - K_V\sum\omega}{n}$$
where
- The sums run over points with $\omega \ge$ `MIN_FIT_RPM` = 300
- The fit fails if $n < 3$, $|\text{denominator}| < 10^{-9}$, or $K_V \le 0$
- The applied value is $K_S \leftarrow \max(0, K_S)$

Source: `opmodes/FlywheelTuner.java:329-367`

### Fit RMS error (in rpm)
The fit's error, with residuals converted from power to rpm.
$$\text{RMS} = \sqrt{\frac{1}{n}\sum \left(\frac{P_{12} - K_S - K_V\omega}{K_V}\right)^2}$$
Source: `opmodes/FlywheelTuner.java:353-358`

### Fitted top speed at nominal voltage
The speed at which the fitted feedforward reaches full power.
$$\omega_{\text{top}} = \frac{1 - K_S}{K_V}$$
Source: `opmodes/FlywheelTuner.java:362`

### Headroom warning
Warns when the fastest shot-table speed is too close to the fitted top speed.
$$\max(\texttt{TABLE\_RPM}) > 0.85\,\omega_{\text{top}}$$
Source: `opmodes/FlywheelTuner.java:611-613`

### Test speed adjust (init)
The dpad changes the KP test speed in steps of 100 rpm, with a floor of 500.
$$\omega_{\text{test}} \leftarrow \omega_{\text{test}} + 100, \qquad \omega_{\text{test}} \leftarrow \max(500, \omega_{\text{test}} - 100)$$
where
- `TEST_RPM` = 3700

Source: `opmodes/FlywheelTuner.java:183-184`

### Spin-up settle
The trial moves to the hold phase once the wheel has stayed within tolerance of the test speed long enough, or after a timeout.
$$|\omega - \omega_{\text{test}}| < \Delta_{\text{ready}} \text{ continuously for} \ge \tau_{\text{settle}} \quad\text{(or after 6 s)}$$
where
- $\Delta_{\text{ready}}$ = `READY_TOLERANCE_RPM` = 50; $\tau_{\text{settle}}$ = `HOLD_SETTLE_SEC` = 0.5 s

Source: `opmodes/FlywheelTuner.java:396-419`

### Speed wobble (standard deviation) and mean error
The standard deviation of the speed while holding (one-pass form) and its mean error from the test speed.
$$\bar\omega = \frac{\sum\omega}{N}, \qquad \sigma_\omega = \sqrt{\max\!\left(0,\ \frac{\sum\omega^2}{N} - \bar\omega^2\right)}, \qquad e = \bar\omega - \omega_{\text{test}}$$
where
- Measured over `RIPPLE_SEC` = 1.0 s (population standard deviation)

Source: `opmodes/FlywheelTuner.java:421-431`

### Burst drop detection (with hysteresis)
A ball is a drop below the test speed. The drop ends once the speed is back above half that margin.
$$\text{start: } \omega < \omega_{\text{test}} - \Delta_{\text{drop}}, \qquad \text{end: } \omega > \omega_{\text{test}} - \Delta_{\text{drop}}/2$$
where
- $\Delta_{\text{drop}}$ = `SHOT_DROP_RPM` = 50
- The lowest speed of the last drop and its time ($t_{\min}$) are tracked

Source: `opmodes/FlywheelTuner.java:454-468`

### Overshoot, settle, timeout
Tracks the largest overshoot after the drops and decides when the burst measurement is finished.
$$\text{overshoot} = \max(\text{overshoot},\ \omega - \omega_{\text{test}})\quad(\text{after} \ge 1 \text{ shot, not in a drop})$$
$$\text{settled} = t - t_{\text{settleStart}} \ge \tau_{\text{hold}}, \qquad \text{timedOut} = t > \tau_{\text{feed}} + \tau_{\text{timeout}}$$
where
- $\tau_{\text{hold}}$ = `SETTLE_HOLD_SEC` = 0.3; $\tau_{\text{feed}}$ = `IntakeConstants.FEED_ALL_SEC` = 1.0; $\tau_{\text{timeout}}$ = `RECOVERY_TIMEOUT_SEC` = 3.0
- The burst ends when $t \ge \tau_{\text{feed}}$ and (settled or timedOut)

Source: `opmodes/FlywheelTuner.java:470-482`

### Per-trial drop and recovery (averaged over bursts)
Each burst adds its drop and recovery time to the trial, and the trial reports the means.
$$\text{drop}_{\text{burst}} = \omega_{\text{test}} - \omega_{\min,\text{burst}}, \qquad t_{\text{rec}} = \begin{cases} t_{\text{settleStart}} - t_{\min} & \text{settled} \\ t - t_{\min} & \text{timed out}\end{cases}$$
$$\overline{\text{drop}} = \frac{\sum \text{drop}}{B}, \qquad \overline{t_{\text{rec}}} = \frac{\sum t_{\text{rec}}}{B}, \qquad \text{overshoot}_{\max} = \max(\cdot)$$
where
- $B$ = bursts in the trial (`BURSTS_PER_KP` = 1)

Source: `opmodes/FlywheelTuner.java:122-128`, `opmodes/FlywheelTuner.java:490-500`

### KP selection
Picks the KP with the fastest mean recovery among the trials that pass.
$$K_P^* = \arg\min_{\text{passing trials}} \overline{t_{\text{rec}}}, \qquad \text{pass} = B > 0 \wedge \neg\text{timedOut} \wedge \text{overshoot}_{\max} \le O_{\max} \wedge \sigma_\omega \le \sigma_{\max}$$
where
- $O_{\max}$ = `MAX_OVERSHOOT_RPM` = 50; $\sigma_{\max}$ = `MAX_RIPPLE_RPM` = 25
- Candidates are `KP_CANDIDATES` = {0, 0.0005, 0.001, 0.002, 0.004}. If none pass, the old KP is kept.

Source: `opmodes/FlywheelTuner.java:130-132`, `opmodes/FlywheelTuner.java:514-527`

---

## CameraBenchTest.java

### Manual exposure/gain steps (clamped to camera range)
The dpad steps exposure by 1 ms and gain by 10, clamped to the camera's range.
$$E \leftarrow \min(E+1, E_{\max}), \quad E \leftarrow \max(E-1, \max(E_{\min}, 1)), \quad G \leftarrow \min(G+10, G_{\max}), \quad G \leftarrow \max(G-10, G_{\min})$$
Source: `opmodes/CameraBenchTest.java:232-235`

### Decimation cycle
Button A cycles the decimation through its list.
$$i \leftarrow (i + 1) \bmod 4$$
where
- `DECIMATIONS` = {1, 2, 3, 4}

Source: `opmodes/CameraBenchTest.java:239`

### Turret jog (clamped)
The bumpers turn the turret in fixed steps, clamped to its travel limits.
$$\psi \leftarrow \operatorname{clip}(\psi \pm 5°,\ \psi_{\min},\ \psi_{\max})$$
where
- `JOG_DEG` = 5; $\psi_{\min}, \psi_{\max}$ = `TurretConstants.MIN/MAX_ANGLE_DEG`

Source: `opmodes/CameraBenchTest.java:252-256`

### Candidate exposures and evenly spaced gains
Keeps the exposures that fit the camera's range, and spreads the gains evenly from the camera's minimum to its maximum.
$$\mathcal{E} = \{e \in \texttt{TUNE\_EXPOSURES\_MS} : \max(E_{\min},1) \le e \le E_{\max}\}$$
$$S = \begin{cases}\max(1, \texttt{GAIN\_STEPS}) & G_{\max} > G_{\min} \\ 1 & \text{else}\end{cases}, \qquad G_i = \begin{cases} G_{\text{current}} & S = 1 \\ \operatorname{round}\!\left(G_{\min} + i\,\dfrac{G_{\max} - G_{\min}}{S - 1}\right) & \text{else}\end{cases}$$
where
- `TUNE_EXPOSURES_MS` = {1, 2, 3, 4, 5, 6, 8, 10, 12, 15, 20}; `GAIN_STEPS` = 4

Source: `opmodes/CameraBenchTest.java:310-325`

### Swing center (clamped so the swing stays in travel)
Centers the swing on the cluster so it stays in view.
$$\psi_c = \operatorname{clip}\!\left(\psi_{\text{meas}} + \beta\cdot\tfrac{180}{\pi},\ \psi_{\min} + A,\ \psi_{\max} - A\right)$$
where
- $\beta$ = `HiveTracker.measure(best).bearing` (rad); $A$ = `SWING_DEG` = 10

Source: `opmodes/CameraBenchTest.java:335-336`

### Sinusoidal turret swing
Swings the turret one full cycle per collect period, to bring in motion blur.
$$\psi(t) = \psi_c + A\sin\!\left(\frac{2\pi t}{T_c}\right)$$
where
- $T_c$ = `TUNE_COLLECT_SEC` = 1.0 s; $t$ = time since the tune started

Source: `opmodes/CameraBenchTest.java:360-361`

### Grid index decomposition
Turns the flat tune index into exposure and gain indices.
$$e = \lfloor k / |G| \rfloor, \qquad g = k \bmod |G|$$
Source: `opmodes/CameraBenchTest.java:347`, `opmodes/CameraBenchTest.java:379`

### Score per setting
The mean share of the target cluster's tags found per frame. A frame that misses the cluster scores 0.
$$\text{score}_{e,g} = \frac{1}{F}\sum_{\text{frames}} \frac{\text{percentClusterFound}}{100} \quad (0 \text{ if } F = 0)$$
where
- Frames are counted only after `TUNE_SETTLE_SEC` = 0.3 s; each setting runs `TUNE_SETTLE_SEC` + `TUNE_COLLECT_SEC` in total

Source: `opmodes/CameraBenchTest.java:369-381`, `opmodes/CameraBenchTest.java:388-396`

### Tie-break selection with headroom
Picks the shortest exposure, then the lowest gain, that ties the best score. It then takes one longer exposure if that still ties.
$$s^* = \max_{e,g}\text{score}_{e,g}; \quad \text{abort if } s^* < s_{\min}$$
$$(e^*, g^*) = \text{first } (e \uparrow, g \uparrow) \text{ with } \text{score}_{e,g} \ge s^* - \tau_{\text{tie}}$$
$$e^* \leftarrow e^* + 1 \ \text{ if } e^*+1 < |\mathcal{E}| \wedge \text{score}_{e^*+1, g^*} \ge s^* - \tau_{\text{tie}}$$
where
- $\tau_{\text{tie}}$ = `TIE` = 0.03; $s_{\min}$ = `MIN_SCORE` = 0.5

Source: `opmodes/CameraBenchTest.java:403-425`

### Turret pivot position and aim angle (telemetry)
Moves the robot pose to the turret pivot, then gives the turret angle that points at the aim point.
$$x_p = x_r + o_x\cos h - o_y\sin h, \qquad y_p = y_r + o_x\sin h + o_y\cos h$$
$$\psi_{\text{aim}} = \tfrac{180}{\pi}\,\operatorname{wrap}_{(-\pi,\pi]}\!\big(\operatorname{atan2}(y_a - y_p,\ x_a - x_p) - h\big)$$
where
- $(x_r, y_r, h)$ = `BENCH_POSE` = (72, 24, 90°)
- $o_x$ = `TURRET_OFFSET_X` = -1.29 in; $o_y$ = `TURRET_OFFSET_Y` = 0
- $(x_a, y_a)$ = `tracker.aimPoint()`; wrap = `Angle.normalizeSigned`

Source: `opmodes/CameraBenchTest.java:529-532`

---

## IntakeCurrentTest.java

### Level selection clamp
The dpad picks the ball count being recorded, from 0 to 4.
$$L \leftarrow \min(4, L+1), \qquad L \leftarrow \max(0, L-1)$$
Source: `opmodes/IntakeCurrentTest.java:50-51`

### Recorded level (mean current over a window)
Averages motor A's current over the recording window for one level.
$$A_L = \frac{\sum I_k}{\max(1, N)}, \qquad t_{\text{end}} = t_{\text{press}} + \tau_{\text{rec}}$$
where
- $\tau_{\text{rec}}$ = `RECORD_SEC` = 1.0 s; samples are taken only while intaking (and not unjamming)

Source: `opmodes/IntakeCurrentTest.java:55`, `opmodes/IntakeCurrentTest.java:63-69`

---

## MotorServoTest.java

### Motor test power step (clamped)
The dpad changes the test power in fixed steps, clamped between one step and full power.
$$P \leftarrow \operatorname{clip}(P \pm \Delta P,\ \Delta P,\ 1)$$
where
- $\Delta P$ = `POWER_STEP` = 0.1; the power resets to `START_POWER` = 0.3 on each new selection

Source: `opmodes/MotorServoTest.java:120-121`, `opmodes/MotorServoTest.java:143`

### Hold direction and applied motor power
The A and B buttons give the direction, and the applied power is that direction times the test power.
$$d = [A] - [B] \in \{-1, 0, 1\}, \qquad P_{\text{applied}} = d\,P$$
Source: `opmodes/MotorServoTest.java:123`, `opmodes/MotorServoTest.java:264`

### Device selection wrap
The selection wraps around the list of devices.
$$i \leftarrow i \bmod N \ (\text{floor mod})$$
Source: `opmodes/MotorServoTest.java:142`

### Partial dropdown travel
The servo position for a share of the dropdown's travel from stowed toward deployed.
$$p_{\text{to}} = p_{\text{stowed}} + \phi\,(p_{\text{deployed}} - p_{\text{stowed}})$$
where
- $\phi$ = `SOLO_DROPDOWN_FRACTION` = 0.25 for one servo alone, 1 for both together
- Left: `DROPDOWN_LEFT_STOWED` = 0.87 and `DROPDOWN_LEFT_DEPLOYED` = 0.465. Right: 0.485 and 0.892.

Source: `opmodes/MotorServoTest.java:150-160`

### Turret angle to servo position
Converts a turret angle to a servo position, as in `Turret.writeServos`.
$$k = \frac{G_t}{\sigma_s\,R_{\text{deg}}}, \qquad p = p_0 + \operatorname{clampAngle}(\psi)\cdot k$$
where
- $G_t$ = `TURRET_GEAR_RATIO` = (20/60)(117/29) ≈ 1.345
- $\sigma_s$ = `SERVO_A/B_DIRECTION`; $p_0$ = `SERVO_A/B_ZERO`; $R_{\text{deg}}$ = 355
- $\psi \in [-15°, 15°]$ (`SOLO_TURRET_DEG`) for one servo alone, or [`MIN_ANGLE_DEG`, `MAX_ANGLE_DEG`] for both

Source: `opmodes/MotorServoTest.java:176-180`

### Servo sweep (rate-limited fraction, linear interpolation)
Holding A or B moves the servo across its test range at a fixed rate.
$$\phi \leftarrow \operatorname{clip}\!\left(\phi + \frac{d\,\Delta t}{T_{\text{sweep}}},\ 0,\ 1\right), \qquad p = \operatorname{clip}\big(p_{\text{from}} + \phi\,(p_{\text{to}} - p_{\text{from}}),\ 0,\ 1\big)$$
where
- $T_{\text{sweep}}$ = `SWEEP_SEC` = 3.0 s

Source: `opmodes/MotorServoTest.java:221-223`, `opmodes/MotorServoTest.java:304`

---

## TurretTrackingTest.java

### Stick to Pedro manual drive
Maps the sticks to Pedro's manual drive inputs. Pedro takes strafe positive to the left and turn positive counterclockwise.
$$(\text{fwd}, \text{left}, \text{turn}) = (-y_L,\ -x_L,\ -x_R)$$
where
- $x_L, y_L, x_R$ = raw SDK stick values ($y$ reads up as negative)

Source: `opmodes/TurretTrackingTest.java:104`

### Trim and offsets
The bumpers trim the turret, and the dpad sets the speed and angle offsets for shot-table tuning.
$$\text{trim} \leftarrow \text{trim} \pm 1°, \qquad \Delta\omega \leftarrow \Delta\omega \pm 50, \qquad \Delta\theta \leftarrow \Delta\theta \pm 1°$$
Source: `opmodes/TurretTrackingTest.java:110-122`

### Shot target with tuning offsets
The flywheel speed and shot angle are the table values plus the offsets.
$$T = \text{RPM}(d) + \Delta\omega, \qquad \theta = \theta_{\text{shot}}(d) + \Delta\theta$$
where
- $d$ = `turret.targetDistance()`. This applies while right trigger > 0.5. $\theta$ is then clipped by `Hood.setShotAngle`.

Source: `opmodes/TurretTrackingTest.java:150-152`

---

## BioBuzzTeleOp.java

### Driver forward heading
The default field-centric zero: the direction the alliance's drivers face.
$$h_{\text{drv}} = \begin{cases} 0 & \text{RED} \\ \pi & \text{BLUE}\end{cases}$$
Source: `opmodes/BioBuzzTeleOp.java:99`

### Stick sign mapping
Flips the strafe and turn signs to match Pedro's convention.
$$\text{fwd} = v_{\text{fwd}}, \qquad \text{left} = -v_{\text{strafe}}, \qquad \text{turn} = -v_{\text{turn}}$$
where
- $v$ = `controls.value(...)`, which reads up and right as positive

Source: `opmodes/BioBuzzTeleOp.java:122-124`

### Field-centric heading
The heading passed to Pedro's `ManualDrive.fieldCentric`, which does the rotation in the library. When the reset button is pressed, $h_{\text{drv}} \leftarrow h$.
$$h_{\text{rel}} = h - h_{\text{drv}}$$
Source: `opmodes/BioBuzzTeleOp.java:126-128`

### Turret trim
The trim buttons change the turret trim by one degree.
$$\text{trim} \leftarrow \text{trim} + 1° \ (\text{left}), \qquad \text{trim} \leftarrow \text{trim} - 1° \ (\text{right})$$
Source: `opmodes/BioBuzzTeleOp.java:140-141`

---

## TeleOpControls.java

### Trigger as button
A trigger counts as pressed past halfway.
$$\text{down} = \text{trigger} > 0.5$$
Source: `opmodes/TeleOpControls.java:67-68`

### Stick axis sign convention
Flips the Y axes so that up is positive.
$$v_{LY} = -y_{L,\text{SDK}}, \qquad v_{RY} = -y_{R,\text{SDK}}, \qquad v_{LX} = x_L, \qquad v_{RX} = x_R$$
Source: `opmodes/TeleOpControls.java:85-88`

### Rising-edge press
A press is true only in the loop where the button goes down.
$$\text{pressed}_k = \text{down}_k \wedge \neg\,\text{down}_{k-1}$$
Source: `opmodes/TeleOpControls.java:142-144`

---

**No math:** `subsystems/shooter/FlywheelCommands.java` (only command composition; the shot gate is the boolean `turret.isOnTarget() && flywheel.isReady()`), `subsystems/intake/IntakeConstants.java` and `subsystems/intake/IntakeCountConstants.java` (literal constants only; the gear ratios such as 24T→64T are in comments, not code).


# Part 3: Calibration OpModes and Auto entry

# Calibration and Auto OpModes: equations

Paths are relative to `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`.
Shared constants used below: `AxonServo.RANGE_DEG` = 355, `TURRET_GEAR_RATIO` = (20/60)(117/29) ≈ 1.345,
`TURRET_OFFSET_X` = -1.29 in, `TURRET_OFFSET_Y` = 0, `MIN_ANGLE_DEG` = -127, `MAX_ANGLE_DEG` = 127.

## TurretCameraCalibration.java

### Loop time step
The loop period in seconds, from the nanosecond clock.

$$\Delta t = \frac{t_{now} - t_{last}}{10^{9}}$$

where
- $t_{now}, t_{last}$: `System.nanoTime()` now and at the previous loop (ns)

Source: `opmodes/TurretCameraCalibration.java:194`

### Manual drive mapping
Converts gamepad sticks to Pedro's drive inputs (forward, strafe left, turn CCW).

$$(f, s, \omega) = \left(-y_L\,k,\; -x_L\,k,\; -x_R\,k\right)$$

where
- $y_L, x_L$: left stick y and x; $x_R$: right stick x
- $k$: `DRIVE_SCALE` = 0.5

Source: `opmodes/TurretCameraCalibration.java:210-211`

### Robot speed estimate (low-pass filtered)
Ground speed from successive Pedro poses, smoothed by a first-order filter with a 0.1 s time constant.

$$v = \frac{\sqrt{(x_k - x_{k-1})^2 + (y_k - y_{k-1})^2}}{\Delta t}, \qquad \hat v \leftarrow \hat v + (v - \hat v)\,\min\!\left(1, \frac{\Delta t}{0.1}\right)$$

where
- $x_k, y_k$: current pose (in); $x_{k-1}, y_{k-1}$: previous pose
- $\hat v$: filtered speed `speed` (in/s); only updated when $\Delta t > 0$

Source: `opmodes/TurretCameraCalibration.java:361-368`

### Sweep stop angles
The turret stops at fixed offsets around the direction of the best-seen tag cluster, clipped to the travel limits.

$$\theta_c = \theta_{meas} + \mathrm{deg}(\beta), \qquad \theta_i = \mathrm{clip}\!\left(\theta_c + \delta_i,\; \theta_{min},\; \theta_{max}\right)$$

where
- $\theta_{meas}$: measured turret angle (deg, `turret.measuredDegrees()`)
- $\beta$: bearing of the cluster from `HiveTracker.measure(best).bearing` (rad)
- $\delta_i$: `SWEEP_OFFSETS_DEG` = {-20, -10, 0, 10, 20}
- $\theta_{min}, \theta_{max}$: `MIN_ANGLE_DEG`, `MAX_ANGLE_DEG`
- best cluster = the one with the largest `percentClusterFound`

Source: `opmodes/TurretCameraCalibration.java:261-265`, `:351-359`

### Arrival / recording timing
The turret has arrived when it is close to the command and the robot is still, or after a timeout; sightings are then recorded between the settle time and settle + collect time.

$$\text{arrived} \iff \left(|\theta_{cmd} - \theta_{meas}| < \epsilon_\theta \wedge \hat v < v_{still}\right) \vee t > t_{timeout}$$
$$\text{record if } t_{settle} \le t < t_{settle} + t_{collect}$$

where
- $\epsilon_\theta$: `ARRIVED_DEG` = 1.0; $v_{still}$: `STILL_IN_PER_SEC` = 0.5
- $t_{timeout}$: `ARRIVE_TIMEOUT_SEC` = 2.0
- $t_{settle}$: `SETTLE_SEC` = 0.6; $t_{collect}$: `COLLECT_SEC` = 0.6
- a cluster sighting is kept only if `percentClusterFound` ≥ `MIN_PERCENT_FOUND` = 50

Source: `opmodes/TurretCameraCalibration.java:283-299`, `:315`

### Parameter vector and start values
The four mount parameters the fit works on.

$$\mathbf p = (p_0, p_1, p_2, p_3) = \left(F,\; L,\; \phi,\; \begin{cases} 0 & \text{YAW\_IS\_TURRET\_ZERO} \\ \psi_{cam} & \text{otherwise}\end{cases}\right)$$

where
- $F$: `CAMERA_FORWARD` = -2.97 in; $L$: `CAMERA_LEFT` = -3.11 in
- $\phi$: `CAMERA_PITCH_DEG` = 55; $\psi_{cam}$: `CAMERA_YAW_DEG` = 0
- $p_3$ = turret zero error $e$ (deg) when `YAW_IS_TURRET_ZERO` = true (default), otherwise camera yaw
- free mask: $(F, L)$ free only if `FIT_POSITION` (default false); $\phi, p_3$ always free

Source: `opmodes/TurretCameraCalibration.java:397`, `:434-436`

### Field point of a sighting (forward model)
Turns one camera sighting into the field position of the CELL opening, through camera → turret → robot → field frames.

$$\psi = \begin{cases}\psi_{cam} & \text{YAW\_IS\_TURRET\_ZERO}\\ p_3 & \text{otherwise}\end{cases}, \qquad \theta_t = \theta_{meas} + \begin{cases}p_3 & \text{YAW\_IS\_TURRET\_ZERO}\\ 0 & \text{otherwise}\end{cases}$$
$$\mathbf t = (t_x, t_y, t_z) = \mathrm{cameraToTurret}(x_c, y_c, z_c;\, p_0, p_1, H, p_2, \psi, \text{upsideDown})$$
$$\vartheta = h + \mathrm{rad}(\theta_t)$$
$$P_x = X_r + o_x\cos h - o_y\sin h, \qquad P_y = Y_r + o_x\sin h + o_y\cos h$$
$$\mathbf f = \left(P_x + t_x\cos\vartheta - t_y\sin\vartheta,\;\; P_y + t_x\sin\vartheta + t_y\cos\vartheta,\;\; t_z\right)$$

where
- $(x_c, y_c, z_c)$: the cluster's raw `ftcPose` x, y, z
- $H$: `CAMERA_HEIGHT` = 11.35 in (never fitted)
- $X_r, Y_r, h$: robot pose (Pinpoint) at the sighting (in, in, rad)
- $o_x, o_y$: `TURRET_OFFSET_X` = -1.29, `TURRET_OFFSET_Y` = 0 (turret pivot in the robot frame)
- $\theta_{meas}$: measured turret angle (deg)
- `HiveTracker.cameraToTurret` is defined in `subsystems/turret/HiveTracker.java` (same math as `measure`)

Source: `opmodes/TurretCameraCalibration.java:439-452`

### CELL mean position
Each CELL's estimated position is the mean of the field points of its sightings.

$$\bar{\mathbf c}_k = \frac{1}{n_k}\sum_{i \in k} \mathbf f_i$$

where
- $n_k$: number of sightings of cluster $k$ (stored as the 4th element)

Source: `opmodes/TurretCameraCalibration.java:454-474`

### Residuals
Each sighting's field point minus its CELL mean, stacked three per sighting.

$$\mathbf r(\mathbf p) = \left[\, \mathbf f_1 - \bar{\mathbf c}_{k(1)},\; \dots,\; \mathbf f_N - \bar{\mathbf c}_{k(N)} \right] \in \mathbb R^{3N}$$

where
- $N$: number of usable sightings; $k(i)$: the CELL of sighting $i$
- usable = only CELLs seen at least twice; the fit needs $N \ge 6$

Source: `opmodes/TurretCameraCalibration.java:477-489`, `:395`, `:425-431`

### Cost and RMS
Sum of squared residuals, and the RMS distance per sighting (divided by $N$, not $3N$).

$$S(\mathbf p) = \sum_{j=1}^{3N} r_j^2, \qquad \mathrm{RMS} = \sqrt{\frac{S}{N}}$$

Source: `opmodes/TurretCameraCalibration.java:491-500`

### Numeric Jacobian (central differences)
Partial derivatives of every residual with respect to each free parameter; fixed columns stay zero.

$$J_{jk} = \frac{r_j(\mathbf p + h_k\mathbf e_k) - r_j(\mathbf p - h_k\mathbf e_k)}{2h_k} \;\; (k \text{ free}), \qquad J_{jk} = 0 \;\; (k \text{ fixed})$$

where
- $h_k$ = 0.01 for all four parameters

Source: `opmodes/TurretCameraCalibration.java:503-518`

### Levenberg-Marquardt step (normal equations with damping)
Solves the damped normal equations for a parameter step, with fixed parameters pinned to a zero step.

$$A = J^\top J, \qquad \mathbf g = J^\top \mathbf r$$
$$M = A + \lambda\,\mathrm{diag}\!\left(\max(A_{aa}, 10^{-9})\right), \qquad M\,\Delta\mathbf p = -\mathbf g$$
$$\text{fixed } a:\;\; M_{a\cdot} = M_{\cdot a} = 0,\; M_{aa} = 1,\; (-\mathbf g)_a = 0 \;\Rightarrow\; \Delta p_a = 0$$
$$\mathbf p' = \mathbf p + \Delta\mathbf p$$

where
- $\lambda$: damping, starts at $10^{-3}$

Source: `opmodes/TurretCameraCalibration.java:527-558`

### Levenberg-Marquardt damping update and stopping
Accepts a step only if it lowers the cost; shrinks the damping on success and grows it on failure.

$$\text{if } S(\mathbf p') < S(\mathbf p):\;\; \mathbf p \leftarrow \mathbf p',\;\; \lambda \leftarrow \max(\lambda/10,\, 10^{-9})$$
$$\text{else (or singular } M\text{)}:\;\; \lambda \leftarrow 10\lambda, \text{ retry while } \lambda < 10^{8}$$
$$\text{converged if } S_{old} - S_{new} < 10^{-9}\max(S_{new}, 10^{-9})$$

where
- at most 100 outer iterations; stops if no step improves at $\lambda < 10^8$
- $S_{new}$ is the cost after the accepted step

Source: `opmodes/TurretCameraCalibration.java:521-574`

### Outlier rejection and refit
Drops sightings far from their CELL mean, then refits from the first solution.

$$e_i = \left\| \mathbf f_i - \bar{\mathbf c}_{k(i)} \right\|_2, \qquad \text{keep } i \iff e_i \le \kappa \cdot \max(\mathrm{RMS}, 0.25)$$

where
- $\kappa$: `OUTLIER_RMS` = 3.0
- refit only if at least 6 kept and some were dropped; otherwise all are used
- dropped count = total samples − kept

Source: `opmodes/TurretCameraCalibration.java:401-417`

### Parameter standard errors
Approximate 1-sigma uncertainty of each free parameter from the inverse of $J^\top J$.

$$\nu = \max\!\left(1,\; 3N - n_{free} - 3\,n_{cells}\right), \qquad \sigma^2 = \frac{S}{\nu}$$
$$\sigma_{p_a} = \begin{cases}\sqrt{\sigma^2 \left[(J^\top J)^{-1}\right]_{aa}} & a \text{ free}\\ 0 & a \text{ fixed}\\ \text{NaN} & \text{singular or } [(J^\top J)^{-1}]_{aa} < 0\end{cases}$$

where
- $n_{free}$: number of free parameters; $n_{cells}$: number of CELLs (3 coordinates each)
- for fixed $a$, $(J^\top J)_{aa}$ is set to 1 before inverting

Source: `opmodes/TurretCameraCalibration.java:577-602`

### Linear solve (Gauss-Jordan with partial pivoting)
Solves $M\mathbf x = \mathbf b$ used by the LM step and the matrix inverse.

$$\text{pivot } q = \arg\max_{row \ge c} |a_{row,c}|, \;\; \text{fail if } |a_{q,c}| < 10^{-12}$$
$$a_{row,k} \leftarrow a_{row,k} - \frac{a_{row,c}}{a_{c,c}}\, a_{c,k} \quad (row \ne c), \qquad x_i = \frac{a_{i,n}}{a_{i,i}}$$

where
- $a$: augmented matrix $[M \mid \mathbf b]$, $n$ = size

Source: `opmodes/TurretCameraCalibration.java:604-629`

### Matrix inverse
Builds $M^{-1}$ column by column by solving against unit vectors.

$$M\,\mathbf x_c = \mathbf e_c \;\Rightarrow\; (M^{-1})_{\cdot c} = \mathbf x_c$$

Source: `opmodes/TurretCameraCalibration.java:631-642`

### Result constants
Maps the fitted parameters to the constants to write.

$$(F, L, \phi, \psi, e) = \begin{cases}(p_0, p_1, p_2, \psi_{cam}, p_3) & \text{YAW\_IS\_TURRET\_ZERO}\\ (p_0, p_1, p_2, p_3, 0) & \text{otherwise}\end{cases}$$

Source: `opmodes/TurretCameraCalibration.java:649-653`

### Turret degrees per servo unit
Turret rotation for a change of 1.0 in servo position.

$$D(d) = \frac{d \cdot R}{G}$$

where
- $d$: servo direction (`SERVO_A_DIRECTION` / `SERVO_B_DIRECTION`, ±1)
- $R$: `AxonServo.RANGE_DEG` = 355; $G$: `TURRET_GEAR_RATIO` ≈ 1.345

Source: `opmodes/TurretCameraCalibration.java:656-658`

### Servo zero correction from turret zero error
Shifts both servo zeros so the measured turret angle equals the real one.

$$z_A' = z_A - \frac{e}{D(d_A)}, \qquad z_B' = z_B - \frac{e}{D(d_B)}$$

where
- $z_A, z_B$: old `SERVO_A_ZERO`, `SERVO_B_ZERO`; $e$: fitted turret zero error (deg)

Source: `opmodes/TurretCameraCalibration.java:668-669`

## ServoCalibration.java

### Loop time step
$$\Delta t = \frac{t_{now} - t_{last}}{10^{9}}$$

Source: `opmodes/ServoCalibration.java:271`

### Stick shaping (deadband + square law)
Stick input is inverted (up = +), zeroed inside a deadband and squared with sign, so small pushes are slow.

$$y = -\text{stick}_y, \qquad s = \begin{cases} 0 & |y| < 0.05 \\ y\,|y| & \text{otherwise}\end{cases}$$

where
- 0.05: `STICK_DEADBAND`; applied to both the left (`stick`) and right (`rightStick`) sticks

Source: `opmodes/ServoCalibration.java:278-281`

### Step index wrap
Dpad down/up moves to the next/previous step with wrap-around.

$$i' = (i \pm 1) \bmod n_{steps}$$

Source: `opmodes/ServoCalibration.java:295`

### Turret angle to servo position
The servo position that puts the turret at a given angle.

$$p = z + \frac{\theta\, G}{d\, R}$$

where
- $z$: servo zero (`SERVO_A_ZERO` / `SERVO_B_ZERO`); $d$: direction (±1)
- $\theta$: turret angle (deg); $G$: `TURRET_GEAR_RATIO` ≈ 1.345; $R$: `AxonServo.RANGE_DEG` = 355
- every `Srv.set` then clips $p$ to $[0, 1]$

Source: `opmodes/ServoCalibration.java:672-674`, `:880`

### Turret reach (jog limit for limit steps)
Half the turret travel of a full servo sweep (about ±132 deg).

$$\theta_{reach} = \frac{R}{G}\cdot\frac{1}{2}$$

Source: `opmodes/ServoCalibration.java:831-833`

### Servo end-of-range check
Flags when a commanded servo position hits the end of its range.

$$\text{atEnd} = (p_A \le 0 \vee p_A \ge 1) \vee \left(B \text{ present} \wedge (p_B \le 0 \vee p_B \ge 1)\right)$$
$$\text{hood: } p_H = \text{Hood.servoPosition}(\alpha), \;\; \text{atEnd} = p_H \le 0 \vee p_H \ge 1$$

where
- `Hood.servoPosition(α)` = `HOOD_SERVO_STEEP` + (`HOOD_STEEP_SHOT_DEG` − α)·`HOOD_GEAR_RATIO`/(`HOOD_DIRECTION`·R) (defined in `subsystems/shooter/Hood.java:63-66`)

Source: `opmodes/ServoCalibration.java:693-699`, `:705-709`

### Dropdown mirror sign
Whether the right servo's numbers run opposite to the left's, from the stowed/deployed constants.

$$m = \begin{cases} -1 & \Delta_L = 0 \vee \Delta_R = 0 \\ \mathrm{sgn}(\Delta_L \Delta_R) & \text{otherwise}\end{cases}, \quad \Delta_L = L_{dep} - L_{st}, \;\; \Delta_R = R_{dep} - R_{st}$$

where
- $L_{st}, L_{dep}$: `DROPDOWN_LEFT_STOWED`, `DROPDOWN_LEFT_DEPLOYED`
- $R_{st}, R_{dep}$: `DROPDOWN_RIGHT_STOWED`, `DROPDOWN_RIGHT_DEPLOYED`

Source: `opmodes/ServoCalibration.java:682-686`

### Dropdown right servo from left (mirrored + trim)
The right servo follows the left one mirrored around the stowed positions, plus a trim.

$$p_R = R_{st} + m\,(p_L - L_{st}) + \tau, \qquad \text{saved } R_{dep} = \mathrm{clip}(p_R, 0, 1)$$

where
- $p_L$: left servo position; $\tau$: trim (dpad, steps of `TRIM_STEP` = 0.001)
- In DROPDOWN mode (nothing saved) the same formula uses the "up" positions found in the session: $p_R = R_{up} + m(p_L - L_{up}) + \tau$

Source: `opmodes/ServoCalibration.java:677-679`, `:622-632`; DROPDOWN-only variant `:532-540`

### JogStep value update
Moves one value with the stick (rate per second) and the dpad (fixed nudges), clipped to the step's range.

$$v \leftarrow \mathrm{clip}\!\left(v + \mathrm{sgn}(\sigma)\left(s\,r\,\Delta t + f\,[\text{right}] - f\,[\text{left}]\right),\; v_{min},\; v_{max}\right)$$

where
- $s$: shaped stick; $r$: rate (`JOG_RATE` = 0.15 /s for servo positions, `TURRET_JOG_DEG_PER_SEC` = 30, `HOOD_JOG_DEG_PER_SEC` = 20)
- $f$: fine step (`FINE_STEP` = 0.002, `TURRET_FINE_DEG` = 0.5, `HOOD_FINE_DEG` = 0.5)
- $\sigma$: stick sign, 1 by default; for "Hood steep end" $\sigma = -$`HOOD_DIRECTION`
- $[\cdot]$ = 1 if that dpad was pressed this loop, else 0
- ranges: servo steps $[0,1]$; turret limit steps $[-\theta_{reach}, \theta_{reach}]$; turret angle test $[\min(\theta_{min},\theta_{max}), \max(\theta_{min},\theta_{max})]$; hood flat limit $[20, \text{HOOD\_STEEP\_SHOT\_DEG}]$
- note: `FINE_STEP` = 0.002 is $0.002 \cdot 355 = 0.71°$ of servo and $0.71/1.345 \approx 0.53°$ of turret (the source comment says 0.26°)

Source: `opmodes/ServoCalibration.java:998-1011`; hood sign `:456`; ranges `:342`, `:400`, `:463`, `:584-585`

### PairStep update (main + trim)
Stick moves the main value; dpad adds or removes a trim step.

$$v_{main} \leftarrow \mathrm{clip}(v_{main} + s\,r\,\Delta t,\; v_{min}, v_{max}), \qquad \tau \leftarrow \tau + t_s\,([\text{right}] - [\text{left}])$$

where
- turret "trim B": main = turret angle (deg), $r$ = `TURRET_JOG_DEG_PER_SEC`, range $[\min(\theta_{min},\theta_{max}), \max(\cdot)]$, $\tau$ = servo B zero, $t_s$ = `TRIM_STEP`; drives $p_A = $ turretPosition($z_A$, $d_A$, θ), $p_B = $ turretPosition($\tau$, $d_B$, θ)
- dropdown: main = left servo position in $[0,1]$, $r$ = `JOG_RATE`

Source: `opmodes/ServoCalibration.java:1052-1061`; turret use `:379-394`

### Hood direction flip and steep-end save
Y flips the hood direction; saving the steep end sets the max shot angle.

$$\text{HOOD\_DIRECTION} \leftarrow -\text{HOOD\_DIRECTION}, \qquad \text{MAX\_SHOT\_DEG} = \text{HOOD\_STEEP\_SHOT\_DEG}$$

Source: `opmodes/ServoCalibration.java:446`, `:451`

### Hub current total
Total current of all hubs, to see whether the two turret servos fight.

$$I = \sum_{hubs} I_{hub}$$

Source: `opmodes/ServoCalibration.java:715-719`

### Feedback test points
The three angles the feedback test visits.

$$\text{turret: } \left(f\,\theta_{min},\; f\,\theta_{max},\; 0\right)$$
$$\text{hood: } \mu = m_h(\alpha_{max} - \alpha_{min}), \;\; \left(\alpha_{min} + \mu,\; \alpha_{max} - \mu,\; \tfrac{\alpha_{min}+\alpha_{max}}{2}\right)$$

where
- $f$: `TURRET_TEST_FRACTION` = 0.6; $m_h$: `HOOD_TEST_MARGIN` = 0.1
- $\alpha_{min}, \alpha_{max}$: `MIN_SHOT_DEG`, `MAX_SHOT_DEG`

Source: `opmodes/ServoCalibration.java:425`, `:476-480`

### Feedback voltage average per point
The mean feedback voltage after settling at each point.

$$\bar V_k = \frac{1}{n}\sum_{t \ge t_s} V(t), \quad \text{taken over } t_s \le t < t_s + t_a$$

where
- $t_s$: `SETTLE_SEC` = 1.0; $t_a$: `SAMPLE_SEC` = 0.3

Source: `opmodes/ServoCalibration.java:1127-1145`

### Feedback-voltage line fit (servo position → volts)
Fits a line through points 0 and 1 in servo position and extrapolates the voltage at positions 0 and 1.

$$\Delta V = \bar V_1 - \bar V_0 \quad (\text{fail if } |\Delta V| < 0.05)$$
$$p_0 = P(\theta_0), \;\; p_1 = P(\theta_1), \qquad k = \frac{\Delta V}{p_1 - p_0}$$
$$V_{@0} = \bar V_0 - k\,p_0, \qquad V_{@1} = V_{@0} + k$$

where
- $P$: angle → servo position (turretPosition with servo A zero/direction, or `Hood::servoPosition`)
- saved into `FEEDBACK_VOLTS_AT_ZERO/ONE` (turret) or `HOOD_FEEDBACK_VOLTS_AT_ZERO/ONE` (hood)

Source: `opmodes/ServoCalibration.java:1149-1160`, `:428-432`, `:483-487`

### Feedback linearity check
Interpolates the middle point's angle from its voltage and compares it to the commanded angle.

$$\theta_{mid} = \theta_0 + \frac{\bar V_2 - \bar V_0}{\Delta V}(\theta_1 - \theta_0), \qquad \varepsilon = \theta_{mid} - \theta_2, \quad \text{warn if } |\varepsilon| > \varepsilon_{max}$$

where
- $\varepsilon_{max}$: `MAX_LINEARITY_ERROR_DEG` = 2.0

Source: `opmodes/ServoCalibration.java:1161-1162`, `:1170`

### Servo speed (10–90 % rise time)
Servo speed from the time the feedback takes to go from 10 % to 90 % of the move from point 0 to point 1.

$$\text{progress}(t) = \frac{V(t) - \bar V_0}{\Delta V}$$
$$t_{10} = \min\{t : \text{progress} \ge 0.1\}, \qquad t_{90} = \min\{t : \text{progress} \ge 0.9\}$$
$$\omega_{max} = \frac{0.8\,|\theta_1 - \theta_0|}{t_{90} - t_{10}} \quad (\text{NaN if either is missing or } t_{90} \le t_{10})$$

where
- saved into `SERVO_MAX_DEG_PER_SEC` (turret) or `HOOD_MAX_DEG_PER_SEC` (hood) when not NaN

Source: `opmodes/ServoCalibration.java:1177-1190`

### Move-time test
Adjusts and runs the swing period for the dropdown move time.

$$T \leftarrow T + \delta \;[\text{right}], \qquad T \leftarrow \max(\delta, T - \delta) \;[\text{left}], \qquad \text{switch end when } t_{since} \ge T$$

where
- $T$: `DROPDOWN_MOVE_SEC`; $\delta$: `MOVE_TIME_STEP_SEC` = 0.01

Source: `opmodes/ServoCalibration.java:1245-1253`

### Intake motor RPM / ticks conversions
Converts motor-shaft RPM to encoder ticks per second and back, and to roller RPM.

$$v_{ticks/s} = \frac{d\cdot \text{rpm}\cdot N_{tpr}}{60}, \qquad \text{rpm}_{meas} = \frac{v_{enc}\cdot 60}{N_{tpr}}, \qquad \text{rpm}_{roller} = \frac{\text{rpm}_{meas}}{\rho}$$

where
- $d$: direction (+1 toward shooter, −1 eject); $N_{tpr}$: `MOTOR_TICKS_PER_REV` = 28
- $\rho$: `INTAKE_A_RATIO` = 0.375, `INTAKE_B_RATIO` = 0.387

Source: `opmodes/ServoCalibration.java:1301`, `:1362`, `:1406`

### Intake target RPM adjust
Dpad changes the target, bounded by the motor free speed and one step.

$$\text{rpm} \leftarrow \min(\text{rpm}_{max}, \text{rpm} + \delta) \;[\text{right}], \qquad \text{rpm} \leftarrow \max(\delta, \text{rpm} - \delta) \;[\text{left}]$$

where
- $\text{rpm}_{max}$: `MOTOR_MAX_RPM` = 6000; $\delta$: `INTAKE_RPM_STEP` = 100; start `INTAKE_TEST_RPM` = 6000

Source: `opmodes/ServoCalibration.java:1352-1353`

### Intake encoder-fault check
Stops a motor whose encoder reads too little (or the wrong way) after a grace time.

$$\text{fault} \iff t_{run} > t_g \;\wedge\; \text{rpm}_{meas}\cdot d < \phi\cdot \text{rpm}$$

where
- $t_g$: `NO_ENCODER_GRACE_SEC` = 0.5; $\phi$: `NO_ENCODER_FRACTION` = 0.05

Source: `opmodes/ServoCalibration.java:1364`

### Two turret servos on separate sticks
Each servo position moves with its own stick and nudges, clipped to $[0, 1]$.

$$p_A \leftarrow \mathrm{clip}\!\left(p_A + s_L\,r\,\Delta t + f[\text{dpad R}] - f[\text{dpad L}],\, 0, 1\right)$$
$$p_B \leftarrow \mathrm{clip}\!\left(p_B + s_R\,r\,\Delta t + f[\text{RB}] - f[\text{LB}],\, 0, 1\right)$$

where
- $r$: `JOG_RATE` = 0.15; $f$: `FINE_STEP` = 0.002

Source: `opmodes/ServoCalibration.java:1442-1445`

### Shot-table row: manual drive mapping
$$(f, s, \omega) = \left(-y_L\,k,\; -x_L\,k,\; -x_R\,k\right)$$

where
- $k$: `SHOT_DRIVE_SCALE` = 0.6

Source: `opmodes/ServoCalibration.java:1560-1561`

### Shot-table row: speed and angle adjust
Dpad changes the speed, bumpers change the shot angle within the hood range.

$$\omega \leftarrow \omega + \delta_\omega \;[\text{right}], \quad \omega \leftarrow \max(0, \omega - \delta_\omega) \;[\text{left}]$$
$$\alpha \leftarrow \min(\alpha_{max}, \alpha + \delta_\alpha) \;[\text{RB}], \quad \alpha \leftarrow \max(\alpha_{min}, \alpha - \delta_\alpha) \;[\text{LB}]$$
$$\alpha_{start} = \mathrm{clip}(\text{TABLE\_SHOT\_DEG}[row],\, \alpha_{min}, \alpha_{max})$$

where
- $\omega$: shot RPM; $\delta_\omega$: `SHOT_RPM_STEP` = 50
- $\alpha$: shot angle (deg); $\delta_\alpha$: `SHOT_DEG_STEP` = 1

Source: `opmodes/ServoCalibration.java:1551`, `:1568-1571`

### Shot-table speed window midpoint
After marking the low and high edges (swapped if reversed), the speed is set to their midpoint rounded to the nearest 10 rpm.

$$(\omega_L, \omega_H) \leftarrow (\min, \max)(\omega_L, \omega_H), \qquad \omega = 10\cdot \mathrm{round}\!\left(\frac{\omega_L + \omega_H}{20}\right)$$

Source: `opmodes/ServoCalibration.java:1616-1635`

### Shot-table shot sequence timing
Waits for readiness (or a timeout), feeds for the burst time, then holds 1 s; the wheel spins while a shot runs or the right trigger is held.

$$\text{fire} \iff (\text{flywheel ready} \wedge \text{turret on target}) \vee t > t_{ready}, \qquad \text{feed for } t_{feed}, \qquad \text{recover } 1.0\text{ s}$$
$$\omega_{target} = \begin{cases}\omega & \text{state} \ne \text{IDLE} \vee \text{RT} > 0.5\\ 0 & \text{otherwise}\end{cases}, \qquad \text{intake on (idle) if LT} > 0.3$$

where
- $t_{ready}$: `SHOT_READY_TIMEOUT_SEC` = 3.0; $t_{feed}$: `FEED_ALL_SEC` (IntakeConstants)

Source: `opmodes/ServoCalibration.java:1578-1608`

### Shot-table row save: distance rounding and closeness check
Stores the row at the measured target distance rounded to the nearest 0.5 in, and warns if another row is within 3 in.

$$d = \frac{\mathrm{round}(2\,d_{meas})}{2}, \qquad \text{warn if } \exists\, i \ne row': |d_i - d| < 3$$

where
- $d_{meas}$: `turret.targetDistance()` (in)

Source: `opmodes/ServoCalibration.java:1638-1648`

### Shot-table sort by distance
Reorders all three table arrays by ascending distance with one permutation and returns where the edited row went.

$$\pi = \mathrm{argsort}(d), \quad d_{\pi(0)} \le d_{\pi(1)} \le \dots, \qquad (d', \omega', \alpha')_i = (d, \omega, \alpha)_{\pi(i)}, \qquad row' = \pi^{-1}(row)$$

where
- Java's object `Arrays.sort` is stable, so equal distances keep their order

Source: `opmodes/ServoCalibration.java:1694-1711`

### Telemetry: distance from the row
$$\Delta d = d_{meas} - \text{TABLE\_DISTANCE\_IN}[row]$$

Source: `opmodes/ServoCalibration.java:1664-1665`

## BioBuzzAuto.java

### Start heading in degrees
The red start heading exposed in degrees for TeleOp.

$$\text{START\_HEADING} = \mathrm{deg}(h_{START})$$

Source: `opmodes/BioBuzzAuto.java:42`

### Init menu wrap-around
D-pad moves the menu line and cycles the routine with wrap-around.

$$\ell \leftarrow (\ell + n - 1) \bmod n \;[\text{up}], \qquad \ell \leftarrow (\ell + 1) \bmod n \;[\text{down}]$$
$$r \leftarrow (r + d + n_r) \bmod n_r$$

where
- $n$ = 7 menu lines; $n_r$ = number of `Routine` values; $d \in \{-1, +1\}$ (left/right)

Source: `opmodes/BioBuzzAuto.java:125-133`

### Start delay and pause clamps
Left/right change the start delay and the paths-only pause in steps, clamped.

$$t_{delay} \leftarrow \max\!\left(0, \min(T_{max}, t_{delay} + d\,\delta)\right), \qquad t_{pause} \leftarrow \max\!\left(0, \min(P_{max}, t_{pause} + d\,\delta_p)\right)$$

where
- $T_{max}$: `MAX_DELAY_SEC` = 15; $\delta$: `DELAY_STEP_SEC` = 0.5
- $P_{max}$: `MAX_PAUSE_SEC` = 10; $\delta_p$: `PAUSE_STEP_SEC` = 0.5

Source: `opmodes/BioBuzzAuto.java:136`, `:142`

### Elapsed time and start-delay wait
Match log time is elapsed seconds of the 30 s auto; the start delay is converted to ms.

$$t_{elapsed} = 30 - t_{left}, \qquad t_{wait,ms} = 1000\,t_{delay}$$

Source: `opmodes/BioBuzzAuto.java:185`, `:194`

### Pause at end of path
$$\text{PAUSE\_AT\_END\_SEC} = \begin{cases} t_{pause} & \text{PATHS\_ONLY} \\ 0 & \text{otherwise}\end{cases}$$

Source: `opmodes/BioBuzzAuto.java:161`

No math: RedAuto.java, BlueAuto.java (each only returns its `Alliance`; the red→blue pose rotation `Alliance.fromRed`, $(144 - x,\, 144 - y,\, h + \pi)$, lives in `Alliance.java:25-28`).


# Part 4: AutoBlocks

## AutoBlocks.java

Source file: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/AutoBlocks.java` (written below as `auto/AutoBlocks.java`). Field units are inches, Pedro field coordinates (0-144), headings in radians unless a constant says `_DEG`. Constants from other classes are given with the default found in their own file.

### Alliance mirroring (red-side frame)
Converts a field pose to the red-side frame (and back; the 180 deg rotation is its own inverse) before every red-written geometry test.

$$
\text{fromRed}(x, y, \theta) = \begin{cases} (x,\ y,\ \theta) & \text{red} \\ (144 - x,\ 144 - y,\ \theta + \pi) & \text{blue} \end{cases}
$$

where
- $(x, y, \theta)$ = pose (in., in., rad); the formula lives in `Alliance.fromRed`, and AutoBlocks calls it.

Source: `auto/AutoBlocks.java:376`, `:391`, `:1061`, `:2407`, `:2476` (formula in `Alliance.java:25-27`)

### Red-side rectangle mirrored to our alliance (`fieldRect`)
Maps a red-side rectangle $\{x_0, y_0, x_1, y_1\}$ to the blue alliance by the 180 deg field rotation, keeping min/max order.

$$
\text{rect}_{blue} = \{\,144 - x_1,\ 144 - y_1,\ 144 - x_0,\ 144 - y_0\,\}
$$

where
- $x_0, y_0, x_1, y_1$ = red-side rectangle corners (in.); red alliance returns it unchanged.

Source: `auto/AutoBlocks.java:605-608`

### Wrapped angle error (`angleError`)
Signed smallest angle from heading $a$ to heading $b$, wrapped to $(-\pi, \pi]$.

$$
e(a, b) = \operatorname{atan2}\big(\sin(b - a),\ \cos(b - a)\big)
$$

where
- $a$ = current heading (rad), $b$ = target heading (rad).

Source: `auto/AutoBlocks.java:1408-1411`

### Elapsed time conversions
Converts `System.nanoTime()` differences to milliseconds or seconds; feed time is accumulated per loop.

$$
t_{ms} = \frac{t_{now} - t_{since}}{10^{6}}, \qquad
T_{fed} \mathrel{+}= \frac{t_{now} - t_{last}}{10^{9}} \ \ (\text{only while intake mode} = \text{FEED})
$$

where
- $t_{now}, t_{since}, t_{last}$ = nanosecond timestamps;
- $T_{fed}$ = `volleyFedSec` (in `update`) or `fed[0]` (in `gatedFeed`), seconds fed this volley.

Source: `auto/AutoBlocks.java:716-718`, `:416`, `:1540`

### Garden (wall) pickup detection
A floor pickup gets a slow last stretch if its end point is close to a wall.

$$
\text{wallGap}(x_{end}, y_{end}) < \text{FRONT} + 3
$$

where
- $\text{wallGap}$ = `RobotShape.wallGap`, robot-center distance to the nearest wall (in.);
- `RobotShape.FRONT` = 9.48 in. (center to front plates).
- If true the path is rebuilt with `FLOOR_INTAKE_SPEED` = 35 in/s, its last `FLOOR_END_IN` = 5 in. at `FLOOR_END_SPEED` = 12 in/s.

Source: `auto/AutoBlocks.java:343-344`

### G409 timing gate
Intake under our HIVE frame is held off until the last volley's TIP has had time to land.

$$
\text{near} = \big(t_{lastVolley} \ne 0\big) \wedge \big(t_{ms}(t_{lastVolley}) < 1000 \cdot \texttt{G409\_CLEAR\_SEC}\big)
$$

where
- `G409_CLEAR_SEC` = 1.0 s; $t_{ms}$ = elapsed ms since the last volley ended.
- `floorIntake` waits until $t_{ms} \ge 1000\cdot$`G409_CLEAR_SEC`.

Source: `auto/AutoBlocks.java:350-352`, `:375`

### Under our half of the HIVE frame (point and path test)
Whether a red-side point, with the lowered dropdown's reach added, lies under our half of the HIVE frame; a path is tested at 41 samples.

$$
72 - H_x - R_d < x_r < 72 \quad\wedge\quad |y_r - 72| < H_y + R_d, \qquad t_k = \frac{k}{40},\ k = 0..40
$$

where
- $(x_r, y_r)$ = robot (or path sample) position in the red frame;
- $H_x$ = `HiveSide.FRAME_HALF_X` = 25.7 in., $H_y$ = `HiveSide.FRAME_HALF_Y` = 20.5 in.;
- $R_d$ = `RobotShape.DROPDOWN_DOWN_REACH` = 12.23 in.;
- $t_k$ = curve parameter of each path sample.

Source: `auto/AutoBlocks.java:377-378`, `:389-393`

### Distance gates in `update`
Distance thresholds that trigger the early dropdown drop and end the preload current measurement.

$$
\lVert p - p_{lineup} \rVert \le \texttt{DROPDOWN\_EARLY\_IN}, \qquad \lVert p - p_{start} \rVert > \texttt{PRELOAD\_MEASURE\_MAX\_IN}
$$

where
- $p$ = robot position; $p_{lineup}$ = FLOWER line-up (`dropEarlyAt`); $p_{start}$ = pose where the preload measurement began;
- `DROPDOWN_EARLY_IN` = 30 in.; `PRELOAD_MEASURE_MAX_IN` = 24 in.

Source: `auto/AutoBlocks.java:428`, `:440`

### Delayed-action timers in `update`
Time thresholds for raising the dropdown, stopping the intake after a FLOWER, and the G407 full-stop.

$$
t_{ms}(t_{stowAsked}) \ge \texttt{DROPDOWN\_STOW\_DELAY\_MS},\quad
t_{ms}(t_{keep}) \ge 1000\cdot\texttt{FLOWER\_INTAKE\_AFTER\_SEC},\quad
t_{ms}(t_{full}) \ge \texttt{FULL\_STOP\_MS}
$$

where
- `DROPDOWN_STOW_DELAY_MS` = 400 ms (with `dropdownCanSwing(DROPDOWN_STOW_CLEAR = 10)`), `FLOWER_INTAKE_AFTER_SEC` = 1.0 s, `FULL_STOP_MS` = 150 ms;
- the full-stop timer runs only while $\text{onBoard} \ge$ `MAX_HELD` = 4.

Source: `auto/AutoBlocks.java:423`, `:454`, `:462-466`

### POLLEN-on-board estimate (`onBoard`, `cameraCount`, `liveCount`)
Best count of balls on board from the intake current, the camera, or both.

$$
N_{onBoard} = C + \text{notYetIn}(C), \qquad
N_{cam} = F + N_{collected} - N_{collected@shot}, \qquad
N_{live} = \max\big(N_{onBoard},\ r + \text{notYetIn}(r)\big)
$$

where
- $C$ = `ballCounter.count()` (confirmed current count); $r$ = `ballCounter.reading()` (live, unconfirmed);
- $F$ = `fromPickups` (balls credited from pickups the camera can't see go in);
- $N_{collected}$ = `pollenMap.collected()`, $N_{collected@shot}$ = its value at the last volley.

Source: `auto/AutoBlocks.java:478`, `:488`, `:510-513`

### Camera balls not yet in the current count (`notYetIn`)
Counts camera-seen intakes newer than the current counter's lag window, minus what the current count already includes.

$$
L = 10^{9}\,(\texttt{COUNT\_FILTER\_SEC} + \texttt{COUNT\_HOLD\_SEC}),\qquad
n = \#\{\,i : t_i > t_{conf} - L\,\},\qquad
\text{notYetIn}(C) = \begin{cases} 0 & n = 0 \\ \max(0,\ b + n - C) & n > 0 \end{cases}
$$

where
- $t_i$ = nanotime the camera saw ball $i$ go in; $t_{conf}$ = `ballCounter.confirmedAtNanos()`;
- $b$ = current count recorded with the first ball in the window;
- `COUNT_FILTER_SEC`, `COUNT_HOLD_SEC` from `IntakeCountConstants`.

Source: `auto/AutoBlocks.java:496-507`

### Camera vs. current disagreement flag
Telemetry flags the counts as disagreeing when they differ by two or more.

$$
|N_{cam} - C| \ge 2
$$

Source: `auto/AutoBlocks.java:530`

### Pickup credit (`pickupEnds`)
Credits a pickup with its planned load minus balls left behind, but never less than what the camera saw go in.

$$
s = N_{collected} - N_{collected@pickup},\qquad
g = \max\big(\max(0,\ \text{load} - n_{left}),\ s\big),\qquad
F \mathrel{+}= g - s
$$

where
- $s$ = balls the camera saw go in during the pickup; $n_{left}$ = balls now seen in the pickup's area (for a FLOWER, only new ones);
- load = `p.load`; $F$ = `fromPickups`.

Source: `auto/AutoBlocks.java:552-560`

### Spare time after pickup i (`spareMs`, `outOfSpare`)
Milliseconds of AUTO beyond what the rest of the plan needs, and the give-up test.

$$
S_i = 1000\,\big(T_{left} - R_i\big),\qquad \text{outOfSpare} \iff S_i < \texttt{RETRY\_GIVE\_UP\_MS}
$$

where
- $T_{left}$ = `clock.secondsLeft()`; $R_i$ = `restAfter[i]` (s the plan still needs after pickup $i$); $S_i = 0$ when no plan or $i$ out of range;
- `RETRY_GIVE_UP_MS` = 250 ms.

Source: `auto/AutoBlocks.java:611-614`, `:169-171`

### Retry-if-short targets (`retryIfShort`)
How many balls a pickup should have given, and when a retry is allowed and judged.

$$
N_{full} = \min(\texttt{MAX\_HELD},\ \text{load}),\quad N_{want} = N_{full} - N_{knockedOff},\quad
\text{retry} \iff S_i \ge \texttt{RETRY\_NEEDS\_MS} \wedge N_{live} < N_{want}
$$

where
- `MAX_HELD` = 4, `RETRY_NEEDS_MS` = 2500 ms; $N_{knockedOff}$ = new floor balls the camera sees in the FLOWER area;
- a retry that leaves $N_{onBoard} \le N_{before}$ turns retries off.

Source: `auto/AutoBlocks.java:625-643`, `:645`, `:654`

### Count settle wait (`countDecides`)
Waits for the count to settle, at most `COUNT_DECIDE_MS` after the pickup drive ended.

$$
\text{settled} \ \vee\ t_{ms}(t_{driven}) \ge \texttt{COUNT\_DECIDE\_MS}
$$

where `COUNT_DECIDE_MS` = 250 ms.

Source: `auto/AutoBlocks.java:1142-1144`

### Camera look-back point and grab budget (`cameraCleanup`)
Backs off along the pickup's exit heading to look, and bounds each grab by the spare time.

$$
p_{look} = \big(x_{exit} + d\cos\phi,\ y_{exit} + d\sin\phi\big),\qquad
t_{grab} = \max\big(0,\ \min(\texttt{CAMERA\_GRAB\_MS},\ S_i - \texttt{CAMERA\_RETURN\_MS})\big)
$$
$$
\text{grab allowed} \iff S_i \ge \texttt{CAMERA\_RETURN\_MS} + 500,\qquad n_{room} = \texttt{MAX\_HELD} - N_{onBoard}
$$

where
- $d$ = `CAMERA_LOOK_BACK_IN` = 16 in., $\phi$ = `p.exitDeg` in radians;
- `CAMERA_GRAB_MS` = 2500, `CAMERA_RETURN_MS` = 1200; look ends once $t_{ms}(t_{lookStart}) \ge$ `CAMERA_LOOK_MS` (300) and $t_{ms}(t_{atLook}) \ge$ `CAMERA_LOOK_MIN_MS` (100).
- (Dormant: `USE_POLLEN_CAMERA` = false.)

Source: `auto/AutoBlocks.java:667-683`, `:691`, `:699`

### Wall ahead of a heading (`wallAhead`)
Distance from a point to the wall the (square-snapped) heading faces, on a 144 in. field.

$$
u = (\cos h, \sin h),\qquad
\text{wallAhead} = \begin{cases} 144 - x & |u_x| \ge |u_y|,\ u_x > 0 \\ x & |u_x| \ge |u_y|,\ u_x \le 0 \\ 144 - y & |u_x| < |u_y|,\ u_y > 0 \\ y & |u_x| < |u_y|,\ u_y \le 0 \end{cases}
$$

Source: `auto/AutoBlocks.java:1835-1838`

### Dropdown front edge to the wall (`wedgeToWall`)
Distance from the lowered dropdown's front edge to the wall the robot faces, in the red frame, using the measured far-wall distance.

$$
(f_x, f_y) = (x_r + R_d u_x,\ y_r + R_d u_y),\qquad
\text{wedgeToWall} = \begin{cases} 144 - f_x & |u_x| \ge |u_y|,\ u_x > 0 \\ f_x & |u_x| \ge |u_y|,\ u_x \le 0 \\ \texttt{FIELD\_IN} - f_y & |u_x| < |u_y|,\ u_y > 0 \\ f_y & |u_x| < |u_y|,\ u_y \le 0 \end{cases}
$$

where
- $(x_r, y_r, \theta_r)$ = red-frame pose, $u = (\cos\theta_r, \sin\theta_r)$;
- $R_d$ = `RobotShape.DROPDOWN_DOWN_REACH` = 12.23 in.; `FieldPoses.FIELD_IN` = 141.2 in.

Source: `auto/AutoBlocks.java:1057-1065`

### FLOWER stop gap by heading (`wedgeGap`)
Picks the stop gap: driving mostly along x means the alliance FLOWER, else the far FLOWER.

$$
g(h) = \begin{cases} \texttt{ALLIANCE\_FLOWER\_WEDGE\_GAP\_IN} & |\cos h| \ge |\sin h| \\ \texttt{FLOWER\_WEDGE\_GAP\_IN} & \text{otherwise} \end{cases}
$$

where `ALLIANCE_FLOWER_WEDGE_GAP_IN` = 3.0 in., `FLOWER_WEDGE_GAP_IN` = 2.0 in. The drive into a FLOWER is cut once $\text{wedgeToWall}(p) \le g(\theta)$.

Source: `auto/AutoBlocks.java:1054-1056`, `:768`

### Cutting the FLOWER path at the stop (`toStop`)
Finds the first path sample where the dropdown edge reaches the stop gap plus a short margin, and cuts the path there.

$$
t_k = \frac{k}{100},\ k = 1..100;\qquad t^{*} = \min\{\,t_k : \text{wedgeToWall}(c(t_k), h_1) \le g(h_1) + \texttt{FLOWER\_STOP\_SHORT\_IN}\,\}
$$

where
- $c(t)$ = path curve, $h_1$ = path end heading; `FLOWER_STOP_SHORT_IN` = 0.75 in.;
- the path is cut at $t^*$ unless $t^* \ge 0.99$ (then kept whole).

Source: `auto/AutoBlocks.java:784-796`

### Square heading (`squareHeading`)
Rounds a heading to the nearest multiple of 90 deg.

$$
h_{sq} = \operatorname{round}\!\left(\frac{h}{\pi/2}\right)\cdot\frac{\pi}{2}
$$

Source: `auto/AutoBlocks.java:1045-1047`

### Closest-point and off-line distances (`holdPointGap`, `offLine`, `lineUp`, `backOnLine`)
Hold point on a pickup's line (nearest point, but not past halfway) and the robot's distances to it and to the path.

$$
t_c = \operatorname{closestT}(c, p),\quad p_{hold} = c(\min(0.5,\ t_c)),\quad
\text{holdPointGap} = \lVert p - p_{hold}\rVert,\quad \text{offLine} = \lVert c(t_c) - p \rVert
$$

where $c$ = path curve, $p$ = robot position. Line-up only runs when $\text{holdPointGap} \le$ `LINE_UP_FAR_IN` = 24 in.

Source: `auto/AutoBlocks.java:1370-1377`, `:1387-1389`, `:1355-1356`

### Lined-up test (`linedUp`)
The robot may start a pickup only near its line and facing along it.

$$
\text{offLine} \le \texttt{LINE\_UP\_IN} \ \wedge\ |e(\theta, h_0)| \le \texttt{ENTRY\_MAX\_DEG}\cdot\frac{\pi}{180}
$$

where $h_0$ = pickup path start heading; `LINE_UP_IN` = 8 in., `ENTRY_MAX_DEG` = 15 deg.

Source: `auto/AutoBlocks.java:818-820`

### Back-on-line timeout and finish (`backOnLine`)
Time allowed to return to the line, and when it is done.

$$
T_{ms} = \texttt{TURN\_TIMEOUT\_MS} + \frac{1000\,\lVert p - p_{hold}\rVert}{\texttt{BACK\_ON\_LINE\_SPEED}} + \texttt{LINE\_UP\_PIN\_MS},\qquad
\text{done} \iff \lVert p - p_{hold}\rVert < \frac{\texttt{LINE\_UP\_IN}}{2} \wedge |e(\theta, h_0)| < \texttt{ALIGN\_DEG}
$$

where `TURN_TIMEOUT_MS` = 1000, `BACK_ON_LINE_SPEED` = 20 in/s, `LINE_UP_PIN_MS` = 2000, `LINE_UP_IN` = 8, `ALIGN_DEG` = 8 deg.

Source: `auto/AutoBlocks.java:1353-1364`

### Facing the line and not turning (`facingLine`, `notTurning`)
The dropdown may go down only when nearly square to the pickup and not mid-turn.

$$
|e(\theta, h_0)| \le \texttt{DROP\_ALIGN\_DEG}\cdot\frac{\pi}{180} \ \wedge\ |\omega| \le \texttt{DROP\_MAX\_TURN\_DEG\_PER\_SEC}\cdot\frac{\pi}{180}
$$

where $\omega$ = robot angular velocity (rad/s); `DROP_ALIGN_DEG` = 15, `DROP_MAX_TURN_DEG_PER_SEC` = 30.

Source: `auto/AutoBlocks.java:872-879`

### Straight-in test (`straightIn`)
Sideways sliding speed across the pickup line and the conditions for driving straight into a FLOWER without stopping.

$$
v_{side} = \big|\,\lVert v\rVert \sin(\theta_v - h_0)\,\big|
$$
$$
\text{straightIn} \iff \text{deployed} \wedge \text{offLine} \le \texttt{STRAIGHT\_IN\_OFF\_IN} \wedge v_{side} \le \texttt{STRAIGHT\_IN\_SIDE\_SPEED} \wedge |e(\theta, h_0)| \le \texttt{STRAIGHT\_IN\_DEG}
$$

where $v$ = robot velocity vector, $\theta_v$ = its direction; `STRAIGHT_IN_OFF_IN` = 1.0 in., `STRAIGHT_IN_SIDE_SPEED` = 3 in/s, `STRAIGHT_IN_DEG` = 5 deg.

Source: `auto/AutoBlocks.java:881-889`

### FLOWER press stop distance (`flowerHold`)
How far past the hold start the press may go: limited by the wall gap and by a maximum past the grab point.

$$
d_{past} = (x_0 - x_g)\cos h + (y_0 - y_g)\sin h,\qquad
s_{stop} = \min\big(\text{wedgeToWall}(p_0) - g(h),\ \texttt{FLOWER\_PUSH\_MAX\_IN} - d_{past}\big)
$$

where $p_0 = (x_0, y_0)$ = pose at hold start, with heading $h$ = the line's heading; $(x_g, y_g)$ = grab point (path end); `FLOWER_PUSH_MAX_IN` = 5 in. The hold ends at $t_{ms} \ge 1000\cdot$`FLOWER_HOLD_SEC` (1.0 s), $N_{live} \ge 4$, or out of spare time.

Source: `auto/AutoBlocks.java:913-915`, `:929-931`

### Legacy hold-ahead target (`flowerHold`, `FLOWER_PUSH_POWER` = 0)
Older hold mode: hold a point a fixed distance ahead of the robot along the line.

$$
a = (x - x_0)u_x + (y - y_0)u_y + \texttt{FLOWER\_PUSH\_IN},\qquad p_{hold} = (x_0 + a\,u_x,\ y_0 + a\,u_y,\ h)
$$

where $u = (\cos h, \sin h)$; `FLOWER_PUSH_IN` = 2.0 in. (only used if `FLOWER_PUSH_POWER` = 0; default 0.25).

Source: `auto/AutoBlocks.java:919`, `:925-926`

### Line-following PD drive (`driveAlong`)
Manual drive commands that move the robot along a line to a target depth, keep the heading square, and pull it onto the FLOWER's line.

$$
u = (\cos h, \sin h),\qquad a = (x - x_o)u_x + (y - y_o)u_y,\qquad v_\parallel = v_x u_x + v_y u_y
$$
$$
P = \operatorname{clamp}\big(K_p (a^{*} - a) - K_d\, v_\parallel,\ -P_{out},\ P_{in}\big)
$$
$$
\Omega = \operatorname{clamp}\big(K_t\, e(\theta, h),\ -\Omega_{max},\ \Omega_{max}\big)
$$
$$
o = -(x - x_l)u_y + (y - y_l)u_x,\qquad v_\perp = -v_x u_y + v_y u_x,\qquad
S = \operatorname{clamp}\big(-K_s\, o - K_d\, v_\perp,\ -S_{max},\ S_{max}\big)
$$

where
- $(x_o, y_o, h)$ = line origin and heading; $a^*$ = target distance along it (+ = deeper); $a$ = returned "along";
- $K_p$ = `FLOWER_POS_K` = 0.35, $K_d$ = `FLOWER_POS_D` = 0.05; $P_{in}, P_{out}$ = `maxIn`, `maxOut` arguments;
- $K_t$ = `FLOWER_PUSH_TURN_K` = 1.5, $\Omega_{max}$ = `FLOWER_PUSH_TURN_MAX` = 0.2;
- $(x_l, y_l)$ = point on the FLOWER line (`flowerLine`); $K_s$ = `FLOWER_SIDE_K` = 0.12, $S_{max}$ = `FLOWER_SIDE_MAX` = 0.18 ($S = 0$ with no FLOWER line);
- $(P, S, \Omega)$ go to `follower.manual(forward, strafe, turn)`.

Source: `auto/AutoBlocks.java:947-966`

### FLOWER shimmy targets (`flowerShimmy`)
Alternating back/forward targets for the shimmy, never deeper than where it started or the stop.

$$
a_{home} = \min\big(0,\ \text{wedgeToWall}(p_s) - g(h_s)\big),\qquad
a^{*}_m = \begin{cases} a_{home} - \texttt{FLOWER\_SHIMMY\_BACK\_IN} & m \text{ even} \\ a_{home} & m \text{ odd} \end{cases}
$$
$$
\text{next move} \iff |a^{*}_m - a| \le \texttt{FLOWER\_SHIMMY\_REACHED\_IN} \ \vee\ t_{move} \ge 1000\cdot\texttt{FLOWER\_SHIMMY\_MOVE\_SEC};\quad
\text{done} \iff m \ge 2\cdot\texttt{FLOWER\_SHIMMY\_CYCLES} \vee t \ge 1000\cdot\texttt{FLOWER\_SHIMMY\_SEC}
$$

where $p_s$ = start pose with $h_s$ = `squareHeading`; $m$ = move count; `FLOWER_SHIMMY_BACK_IN` = 1.0, `FLOWER_SHIMMY_REACHED_IN` = 0.3, `FLOWER_SHIMMY_MOVE_SEC` = 0.3, `FLOWER_SHIMMY_CYCLES` = 2, `FLOWER_SHIMMY_SEC` = 0.8; power cap `FLOWER_SHIMMY_POWER` = 0.22.

Source: `auto/AutoBlocks.java:1009-1023`

### FLOWER ease-off target (`flowerEaseOff`)
Backs off a fixed distance along the square line for a fixed time.

$$
a^{*} = -\texttt{FLOWER\_EASE\_OFF\_IN}\ \text{for}\ 1000\cdot\texttt{FLOWER\_EASE\_OFF\_SEC}\ \text{ms}
$$

where `FLOWER_EASE_OFF_IN` = 1.5 in., `FLOWER_EASE_OFF_SEC` = 0.4 s, power cap `FLOWER_EASE_OFF_POWER` = 0.25.

Source: `auto/AutoBlocks.java:1035-1039`

### Dropdown swing clearance with motion prediction (`dropdownCanSwing`)
Predicts the pose at the end of the dropdown move (constant velocity) and requires the swing to clear the wall at both poses.

$$
p' = \big(x + v_x T,\ y + v_y T,\ \theta + \omega T\big),\qquad
\min\big(\text{swingWallGap}(p),\ \text{swingWallGap}(p')\big) \ge c
$$

where $T$ = `IntakeConstants.DROPDOWN_MOVE_SEC` = 0.3 s; $c$ = `DROPDOWN_WALL_CLEAR` = 5 in. (default) or `DROPDOWN_STOW_CLEAR` = 10 in. when stowing; `RobotShape.swingWallGap` = swing arc to nearest wall/FLOWER.

Source: `auto/AutoBlocks.java:1123-1129`

### Early-drop heading gate (`dropWouldBeUndone`)
The early dropdown drop waits until nearly facing the FLOWER.

$$
|e(\theta, h_{lineup})| > \texttt{EARLY\_DROP\_MAX\_DEG}\cdot\frac{\pi}{180} \Rightarrow \text{wait}
$$

where `EARLY_DROP_MAX_DEG` = 15 deg (also waits while turning faster than `DROP_MAX_TURN_DEG_PER_SEC`).

Source: `auto/AutoBlocks.java:1093-1095`

### Back-out distance to raise the dropdown (`dropdownUpNow`)
How far to back straight away from the wall so the dropdown swing has room, and the back-out target.

$$
d_{need} = R_s + \texttt{DROPDOWN\_WALL\_CLEAR} + 1 - \text{wallAhead}(x, y, \theta),\qquad
p_{back} = (x - d_{need}\cos\theta,\ y - d_{need}\sin\theta,\ \theta)
$$

where $R_s$ = `RobotShape.DROPDOWN_SWING_REACH` = 14.42 in.; `DROPDOWN_WALL_CLEAR` = 5 in.; skipped if $d_{need} \le 0$. The raise then waits at most $1000\cdot$`DROPDOWN_MOVE_SEC` $+ 100$ ms.

Source: `auto/AutoBlocks.java:1184-1186`, `:1194`

### Turn threshold for raising the dropdown (`dropdownUpToTurn`)
Raise the dropdown before any in-place turn larger than a threshold.

$$
|e(\theta, h_{goal})| > \texttt{TURN\_DROPDOWN\_DOWN\_DEG}\cdot\frac{\pi}{180}
$$

where `TURN_DROPDOWN_DOWN_DEG` = 15 deg.

Source: `auto/AutoBlocks.java:1205-1206`

### Coasting distance and predicted stop point (`settleNearFlower`, `brakeNearWall`)
Constant-deceleration stopping distance and where the robot would coast to.

$$
d_{coast} = \frac{\lVert v\rVert^{2}}{2A},\qquad (x_c, y_c) = (x + d_{coast}\cos\theta_v,\ y + d_{coast}\sin\theta_v)
$$

where $A$ = `Router.ACCEL` = 90 in/s²; $\theta_v$ = direction of the velocity vector.

Source: `auto/AutoBlocks.java:1224-1225`, `:1426-1427`

### Settle-before-turn near a FLOWER (`settleNearFlower`)
Decides whether to hold before turning near a FLOWER, and how far out to wait for.

$$
c = \texttt{FLOWER\_HOLD\_IN} + \texttt{FLOWER\_SETTLE\_MARGIN\_IN}
$$
$$
\text{skip} \iff \dot d_{close} < \texttt{FLOWER\_SETTLE\_SPEED} \ \vee\ |e(\theta, h_{goal})| < \texttt{ALIGN\_DEG} \ \vee\ \min\big(\text{flowerGap}(x, y),\ \text{flowerGap}(x_c, y_c)\big) \ge c
$$
$$
d_{out} = \min\big(c,\ \text{flowerGap}(p_{at}) - 0.5\big),\qquad \text{release} \iff \dot d_{close} < \texttt{FLOWER\_SETTLE\_SPEED} \wedge \text{flowerGap}(p) \ge d_{out}
$$

where `RobotShape.FLOWER_HOLD_IN` = max(`CORNER_RADIUS`, `DROPDOWN_DOWN_SWEEP`) + 0.5; `FLOWER_SETTLE_MARGIN_IN` = 3, `FLOWER_SETTLE_SPEED` = 4 in/s, `ALIGN_DEG` = 8, timeout `FLOWER_SETTLE_MS` = 600; $p_{at}$ = the turn's hold point.

Source: `auto/AutoBlocks.java:1226-1236`

### Closing speed on the nearest FLOWER (`closingOnFlower`)
Finite-difference rate at which the gap to the nearest FLOWER shrinks.

$$
\dot d_{close} = \frac{\text{flowerGap}(x, y) - \text{flowerGap}(x + v_x\Delta t,\ y + v_y\Delta t)}{\Delta t},\qquad \Delta t = 0.05\ \text{s}
$$

Source: `auto/AutoBlocks.java:1241-1246`

### Step back from the middle line (`offMiddle`)
Slide away from the middle line until no corner can come within the margin.

$$
d_{need} = R_c + \texttt{MIDDLE\_MARGIN\_IN},\qquad
x^{*} = \begin{cases} X_m - d_{need} & x < X_m \\ X_m + d_{need} & x \ge X_m \end{cases},\qquad
\text{done} \iff |X_m - x| \ge d_{need} - 0.5
$$

where $R_c$ = `RobotShape.CORNER_RADIUS` = 11.61 in.; `Heading.MIDDLE_MARGIN_IN` = 5; $X_m$ = `Heading.MIDDLE_X` = 72; skipped if $|X_m - x| \ge d_{need}$.

Source: `auto/AutoBlocks.java:1275-1281`

### Turn point moved off the middle (`turnInPlace`)
When no turn direction clears the middle, the turn point is moved straight back from it.

$$
d_{need} = R_c + \texttt{MIDDLE\_TURN\_MARGIN\_IN} + 0.5,\qquad
x_{turn} = \begin{cases} X_m - d_{need} & x_p < X_m \\ X_m + d_{need} & \text{otherwise} \end{cases}
$$

where `Heading.MIDDLE_TURN_MARGIN_IN` = 3; the start clearance check uses `MIDDLE_TURN_START_CLEAR_IN` = 1.0 in.

Source: `auto/AutoBlocks.java:1309-1315`

### Turn completion (`turnAt`)
A turn's intermediate (via) heading counts as reached within 30 deg; the final heading within `ALIGN_DEG`.

$$
|e(\theta, h_{via})| < 30^\circ,\qquad |e(\theta, h)| < \texttt{ALIGN\_DEG}
$$

where `ALIGN_DEG` = 8 deg; each wait capped at `TURN_TIMEOUT_MS` = 1000.

Source: `auto/AutoBlocks.java:1332`, `:1336`

### Brake-near-wall test (`brakeNearWall`)
Brakes if the predicted coast point is close to any wall while still fast.

$$
g = \min(x_c,\ 144 - x_c,\ y_c,\ 144 - y_c),\qquad \text{brake} \iff \lVert v\rVert \ge \texttt{BRAKE\_SPEED} \wedge g < \texttt{BRAKE\_NEAR\_WALL\_IN}
$$

where `BRAKE_SPEED` = 12 in/s, `BRAKE_NEAR_WALL_IN` = 14 in.; ends when $\lVert v\rVert <$ `BRAKE_SPEED` or after `BRAKE_MS` = 500.

Source: `auto/AutoBlocks.java:1428-1432`

### Turret pre-aim during a turn (`preAimTurret`)
While the robot is far from its goal heading, the turret is held at the angle it will need once the turn is done.

$$
\text{turning} \iff |e(\theta, h_{goal})| > \texttt{PRE\_AIM\_TURN\_DEG}\cdot\frac{\pi}{180},\qquad \text{angle} = \text{turretAngleFrom}(x, y, h_{goal})
$$

where $h_{goal}$ = closest-point heading of the path being followed, else the in-place turn goal; `PRE_AIM_TURN_DEG` = 20.

Source: `auto/AutoBlocks.java:1476-1481`

### Volley aim window (`shootVolley`)
Pre-aim is suppressed until the volley timeout plus 200 ms.

$$
t_{aimUntil} = t_{start} + 10^{6}\,(\texttt{SHOOT\_TIMEOUT\_MS} + 200)
$$

where `SHOOT_TIMEOUT_MS` = 3000 ms (also the race timeout of the whole volley).

Source: `auto/AutoBlocks.java:1508`, `:1518`

### Feed completion (`gatedFeed`)
The gated feed is done once it has fed for the full feed time.

$$
T_{fed} \ge \texttt{FEED\_ALL\_SEC}
$$

where `IntakeConstants.FEED_ALL_SEC` = 1.0 s (`feedSec()`).

Source: `auto/AutoBlocks.java:1550`

### Close-enough shooter test and force-fire (`closeEnough`, `shooterReady`)
After a wait, a volley fires if the flywheel, hood and turret are within looser tolerances.

$$
\text{close} \iff \omega^{*} > 0 \wedge |\omega - \omega^{*}| \le \texttt{FORCE\_RPM\_SHARE}\cdot\omega^{*} \wedge \text{TRACK} \wedge \text{reachable} \wedge \varepsilon_{turret} \le \texttt{FORCE\_TURRET\_DEG} \wedge \varepsilon_{hood} \le \texttt{FORCE\_HOOD\_DEG}
$$
$$
\text{ready} \iff \text{strictlyReady} \ \vee\ \big(t_{ms}(t_{volley}) \ge \texttt{FORCE\_FIRE\_AFTER\_MS} \wedge \text{close}\big)
$$

where $\omega, \omega^*$ = flywheel rpm and target rpm; `FORCE_RPM_SHARE` = 0.06, `FORCE_TURRET_DEG` = 5, `FORCE_HOOD_DEG` = 4, `FORCE_FIRE_AFTER_MS` = 1200.

Source: `auto/AutoBlocks.java:1598-1609`

### Not-ready telemetry thresholds (`notReadyWhy`)
Which part of the shooter isn't ready.

$$
\omega^{*} \le 0 \ \vee\ |\omega - \omega^{*}| > \texttt{READY\_TOLERANCE\_RPM};\qquad \varepsilon_{hood} \ge \texttt{HOOD\_READY\_TOLERANCE\_DEG}
$$

where both constants are in `FlywheelConstants` (`READY_TOLERANCE_RPM` = 50 per the comments).

Source: `auto/AutoBlocks.java:1616-1618`

### Volley outcome and kept POLLEN (`volleyEnded`, `planned`)
Share of the feed that ran decides whether the volley fired; otherwise only that share counts as scored.

$$
\sigma = \begin{cases} 1 & \text{not shooting or } T_{full} \le 0 \\ \min\!\left(1,\ \dfrac{T_{fed}}{T_{full}}\right) & \text{otherwise} \end{cases},\qquad
\text{fired} \iff \sigma \ge \texttt{VOLLEY\_DONE\_SHARE}
$$
$$
n_{out} = \lfloor n\,\sigma \rfloor,\qquad n_{kept} = n - n_{out},\qquad
\text{planned}(b) = \begin{cases} n_{kept} & n_{kept} \ge 0 \\ b & \text{otherwise} \end{cases}
$$

where $T_{full}$ = `FEED_ALL_SEC` = 1.0 s, `VOLLEY_DONE_SHARE` = 0.8; $n$ = balls in the volley (counted, else planned); $b$ = planned balls.

Source: `auto/AutoBlocks.java:1661-1685`, `:1643`, `:1651`

### G407 pickup skip (`mustSkipPickup`)
With a held load, a pickup is skipped if it could take the robot past 4.

$$
\text{skip} \iff n_{kept} > 0 \wedge \big(N < 0 \ \vee\ N \ge \texttt{MAX\_HELD} \ \vee\ N + \min(\texttt{MAX\_HELD}, \text{load}) > \texttt{MAX\_HELD}\big)
$$

where $N$ = `onBoard()`, `MAX_HELD` = 4.

Source: `auto/AutoBlocks.java:1692-1696`

### Exit-shot stop search (`exitShotSpot`)
First point along the next leg that is far enough from the FLOWER's wall, at a shootable range from the up CELL, with the heading that faces the CELL.

$$
t_k = \frac{k}{60},\ k = 1..60;\quad \text{wallAhead}(c(t_k), \theta) \ge \texttt{SHOT\_OUT\_MIN\_IN}
$$
$$
d = \sqrt{(c_x - q_x)^2 + (c_y - q_y)^2},\quad \texttt{SHOT\_MIN\_DIST\_IN} \le d \le \texttt{SHOT\_MAX\_DIST\_IN},\quad
h = \operatorname{atan2}(c_y - q_y,\ c_x - q_x)
$$

where $q = c(t_k)$ = path sample; $(c_x, c_y)$ = up CELL aim point; $\theta$ = current (square) heading; `SHOT_OUT_MIN_IN` = 36, `SHOT_MIN_DIST_IN` = 32, `SHOT_MAX_DIST_IN` = 60; the first sample that also passes `hive.canShootFrom` is returned as $\{t, q_x, q_y, h\}$.

Source: `auto/AutoBlocks.java:1761-1775`

### Exit-shot approach and arrival (`exitShot`)
Back-dates the stow request so the dropdown rises at once, and tests arrival and aim at the stop.

$$
t_{stowAsked} = t_{now} - 10^{6}\cdot\texttt{DROPDOWN\_STOW\_DELAY\_MS},\qquad
\text{reached} \iff \lVert p - p_{spot}\rVert \le \texttt{EXIT\_SHOT\_REACHED\_IN},\qquad
|e(\theta, h_{spot})| \le \texttt{EXIT\_SHOT\_AIM\_DEG}
$$

where `DROPDOWN_STOW_DELAY_MS` = 400, `EXIT_SHOT_REACHED_IN` = 4, `EXIT_SHOT_AIM_DEG` = 10 (timeout `EXIT_SHOT_TURN_MS` = 800); the approach path's last `EXIT_SHOT_SLOW_IN` = 14 in. are capped at `EXIT_SHOT_SLOW_SPEED` = 12 in/s (rest 200 in/s).

Source: `auto/AutoBlocks.java:1791-1794`, `:1807`, `:1816-1817`

### Path completion clamp (`completionOn`)
Fraction of a path completed at the robot's closest point, clamped to [0, 1].

$$
\text{completion} = \operatorname{clamp}\big(\text{pathCompletion}(\operatorname{closestT}(c, p)),\ 0,\ 1\big)
$$

Source: `auto/AutoBlocks.java:1829-1832`

### Heading to the CELL from a leg's end
Heading the robot should face at a FLOWER line-up to shoot the up CELL.

$$
h_{cell} = \operatorname{atan2}(c_y - y_{end},\ c_x - x_{end})
$$

where $(c_x, c_y)$ = aim point; $(x_{end}, y_{end})$ = leg end pose.

Source: `auto/AutoBlocks.java:1880-1882`

### Leg re-route and pin-retry thresholds
Distance at which a travel leg is re-planned, and how long a pinned leg keeps retrying.

$$
d_{reroute} = \texttt{REROUTE\_IN} + 4,\qquad
\text{keep trying} \iff s < \texttt{PIN\_TRY\_SEC} \ \vee\ (\text{toPark} \wedge T_{left} > \texttt{PARK\_TRY\_UNTIL\_SEC})
$$

where `AutoPaths.REROUTE_IN` = 6 in. (so 10 in.); $s$ = seconds since first pinned; `PIN_TRY_SEC` = 3.0, `PARK_TRY_UNTIL_SEC` = 0.25; retry only when pinned more than `PIN_RETRY_FAR_IN` = 10 in. short (PARK legs: `AutoCommands.STALL_FAR_IN`).

Source: `auto/AutoBlocks.java:1860-1861`, `:2511`

### Leg end or here (`legEndOrHere`)
Hold point for a stop-then-shoot after a leg: the leg end if close, else where the robot is.

$$
p_{hold} = \begin{cases} p_{end} & \lVert p - p_{end}\rVert \le \texttt{LEG\_END\_HOLD\_IN} \\ p & \text{otherwise} \end{cases}
$$

where `LEG_END_HOLD_IN` = 6 in.

Source: `auto/AutoBlocks.java:1981-1984`

### Just left a FLOWER (`justLeftFlower`)
Whether the robot is still near a FLOWER's hold zone.

$$
\text{flowerGap}(x, y) < \texttt{FLOWER\_HOLD\_IN} + \texttt{FLOWER\_BLEND\_IN} + \texttt{JUST\_LEFT\_FLOWER\_IN}
$$

where `RobotShape.FLOWER_BLEND_IN` = 1.5, `JUST_LEFT_FLOWER_IN` = 6.

Source: `auto/AutoBlocks.java:1969-1972`

### Volley duration estimate (`volleySeconds`, `notReadyWait`)
Seconds a moving volley needs on the CELL's half.

$$
T_{volley} = \frac{\texttt{INTAKE\_SETTLE\_MS}}{1000} + \texttt{FEED\_ALL\_SEC} + \texttt{MOVING\_VOLLEY\_MARGIN\_SEC} + T_{spin} + T_{nr}
$$
$$
T_{nr} = \begin{cases} \texttt{FORCE\_FIRE\_AFTER\_MS}/1000 & \text{forced before} \wedge \text{shooting} \wedge \neg\text{ready} \wedge T_{spin} = 0 \\ 0 & \text{otherwise} \end{cases}
$$

where `INTAKE_SETTLE_MS` = 200, `FEED_ALL_SEC` = 1.0, `MOVING_VOLLEY_MARGIN_SEC` = 0.35, `FORCE_FIRE_AFTER_MS` = 1200.

Source: `auto/AutoBlocks.java:2002-2015`

### Flywheel spin-up time estimate (`spinUpSeconds`)
Remaining spin-up time, proportional to the missing share of target speed.

$$
\omega^{*}_{ref} = \max\big(\omega^{*},\ \text{rpmForDistance}(60)\big),\qquad
w = \operatorname{clamp}\!\left(1 - \frac{\omega}{\omega^{*}_{ref}},\ 0,\ 1\right),\qquad
T_{spin} = \begin{cases} 0 & w < 0.05 \\ \texttt{SPIN\_UP\_SEC}\cdot w & \text{otherwise} \end{cases}
$$

where $\omega$ = flywheel rpm, $\omega^*$ = target rpm; `Flywheel.rpmForDistance(60)` = shot-table rpm at 60 in.; `SPIN_UP_SEC` = 1.1 s; $T_{spin} = 0$ when not shooting.

Source: `auto/AutoBlocks.java:2018-2023`

### Time left on the CELL's half (`secondsLeftOnSide`)
Time to cover the distance to the crossing, accelerating at a constant rate up to a speed cap (trapezoid profile without the braking part).

$$
v_{max} = \begin{cases} \text{cap} & \text{cap} > 0 \\ \texttt{SIDE\_VMAX} & \text{otherwise} \end{cases},\qquad
v_0 = \min(v_{max}, \lVert v\rVert),\qquad
d_1 = \frac{v_{max}^2 - v_0^2}{2a}
$$
$$
T = \begin{cases} \dfrac{-v_0 + \sqrt{v_0^2 + 2 a d}}{a} & d \le d_1 \\[2ex] \dfrac{v_{max} - v_0}{a} + \dfrac{d - d_1}{v_{max}} & d > d_1 \end{cases}
$$

where $d$ = path distance to the crossing (from `crossing`; $T = \infty$ if none); $a$ = `SIDE_ACCEL` = 110 in/s², `SIDE_VMAX` = 70 in/s.

Source: `auto/AutoBlocks.java:2030-2038`

### Crossing point along a path (`crossing`)
Samples the rest of the path from the robot's closest point, accumulates arc length, and returns where the volley must be over.

$$
t_i = t_0 + (1 - t_0)\frac{i}{n},\quad n = 60,\qquad
s_0 = 0,\quad s_i = s_{i-1} + \lVert c(t_i) - c(t_{i-1})\rVert
$$
$$
\text{toFlower} = \text{flowerToo} \wedge \text{flowerGap}(c(t_n)) < \texttt{VOLLEY\_FLOWER\_END\_IN}
$$
$$
i^{*} = \min\{\,i \ge 1 : \neg\text{onRaisedSide}(c(t_i)) \ \vee\ (\text{toFlower} \wedge s_n - s_i < \texttt{VOLLEY\_FLOWER\_ROOM\_IN})\,\},\qquad \text{result} = (t_{i^*},\ s_{i^*})\ \text{else}\ (1, \infty)
$$

where $t_0$ = `closestT` of the robot; `VOLLEY_FLOWER_ROOM_IN` = 12 in.

Source: `auto/AutoBlocks.java:2057-2077`

### Derived constant `VOLLEY_FLOWER_END_IN`
A leg counts as ending at a FLOWER when its end is within the hold zone plus 8 in.

$$
\texttt{VOLLEY\_FLOWER\_END\_IN} = \texttt{RobotShape.FLOWER\_HOLD\_IN} + 8
$$

where `FLOWER_HOLD_IN` = max(`CORNER_RADIUS` 11.61, `DROPDOWN_DOWN_SWEEP`) + 0.5.

Source: `auto/AutoBlocks.java:2050`

### Moving-volley start and leg speed cap (`shootDuringFromHere`)
Fire on the move once the remaining time on the CELL's half covers the volley; otherwise slow the leg so it does.

$$
\text{fire} \iff \text{canShootHere} \wedge T_{onSide}(\text{cap}) \ge T_{volley}
$$
$$
v_{cap} = \min\!\left(\texttt{SIDE\_VMAX},\ \frac{s_{cross}}{T_{volley} + \texttt{MOVING\_VOLLEY\_MARGIN\_SEC}}\right),\qquad
\text{slow leg allowed} \iff \frac{s_{cross}}{T_{volley} + \texttt{MOVING\_VOLLEY\_MARGIN\_SEC}} \ge \texttt{MIN\_VOLLEY\_SPEED}
$$

where $s_{cross}$ = distance from `crossing(path, true)`; `SIDE_VMAX` = 70 in/s, `MOVING_VOLLEY_MARGIN_SEC` = 0.35 (added again on top of $T_{volley}$, which already includes it), `MIN_VOLLEY_SPEED` = 15 in/s; the cap applies from the robot's $t_0$ to $t_{cross}$ (`paths.capUntil`); $v_{cap}$ reset to 0 if the cap couldn't be applied. Full-speed moving volley is used when not on the raised side or $T_{onSide}(0) \ge T_{volley}$.

Source: `auto/AutoBlocks.java:1902-1903`, `:1911-1916`, `:1920`, `:1926`

### Held-volley retry time check (`turnAndShoot`)
A pinned, held volley is retried only with enough AUTO time for it and PARK.

$$
T_{left} \ge \texttt{HELD\_VOLLEY\_RETRY\_SEC} + T_{park},\qquad
T_{park} = \begin{cases} \text{needs}(\text{parkNeedsPlan}) & \text{plan given} \\ \texttt{PARK\_NEEDS\_SEC} & \text{otherwise} \end{cases}
$$

where `HELD_VOLLEY_RETRY_SEC` = 2.0, `PARK_NEEDS_SEC` = 2.0; up to `HELD_VOLLEY_TRIES` = 2 retries.

Source: `auto/AutoBlocks.java:1956-1957`

### Mode-dependent time checks (`needs`, `lastNeeds`, `plan`)
Selects the moving or stop-then-shoot figure of a time check.

$$
\text{needs}(m, s) = \begin{cases} m & \texttt{SHOOT\_WHILE\_DRIVING} \\ s & \text{otherwise} \end{cases},\qquad
\text{lastNeeds}(n) = \begin{cases} n_0 & \texttt{SHOOT\_WHILE\_DRIVING} \\ n_2 & |n| > 2 \wedge \text{knownEmpty} \\ n_1 & \text{otherwise} \end{cases}
$$

where `SHOOT_WHILE_DRIVING` = false; `restAfter` is picked the same way from `restAfter[0]` / `restAfter[1]`.

Source: `auto/AutoBlocks.java:2571-2583`, `:2092`

### Last-pickup time check (`planFrom`, `forcedExtra`, `failedTipExtra`)
The last pickup is taken only if AUTO time covers its need plus penalties for a failed TIP and for force-fired volleys.

$$
T_{left} \ge \text{lastNeeds}(n) + E_{tip} + E_{forced},\qquad
E_{forced} = \begin{cases} 2\cdot\texttt{FORCE\_FIRE\_AFTER\_MS}/1000 & \text{forced before} \wedge \text{shooting} \\ 0 \end{cases},\qquad
E_{tip} = \begin{cases} \texttt{FAILED\_TIP\_EXTRA\_SEC} & \text{tip check on} \wedge \text{tip failed} \\ 0 \end{cases}
$$

where `FORCE_FIRE_AFTER_MS` = 1200 (so 2.4 s), `FAILED_TIP_EXTRA_SEC` = 3.0.

Source: `auto/AutoBlocks.java:2144`, `:2188-2194`

### Trip time estimate for a refill/detour (`tripSeconds`)
Rough seconds to drive to a pickup, take it, shoot, and still park.

$$
v_s = \min(40,\ \lVert v\rVert),\qquad
T_{drive} = \begin{cases} \text{Router.seconds}(\text{route}, v_s) & \text{finite} \\ \lVert p_r - p_{entry}\rVert / 30 & \text{otherwise} \end{cases}
$$
$$
T_{drive}' = T_{drive}\cdot\texttt{DRIVE\_ESTIMATE\_SCALE} + \texttt{DRIVE\_ESTIMATE\_ADD\_SEC}
$$
$$
T_{trip} = T_{drive}' + T_{take} + T_{vol} + T_{park} + \texttt{REFILL\_MARGIN\_SEC} + T_{leave}
$$

where
- $p_r$ = robot in red frame; `DRIVE_ESTIMATE_SCALE` = 1.5, `DRIVE_ESTIMATE_ADD_SEC` = 0.5;
- $T_{take}$ = 0 if not taking, else `TAKE_MIDDLE_SEC` = 2.8 / `TAKE_GARDEN_SEC` = 2.0 / `TAKE_FLOWER_SEC` = 3.6;
- $T_{vol}$ = `STANDING_VOLLEY_SEC` (0.9) + `FEED_ALL_SEC` (1.0) if stop-then-shoot and onBoard > 0, else 0;
- $T_{park}$ = needs(parkNeedsPlan) or `PARK_NEEDS_SEC` = 2.0; `REFILL_MARGIN_SEC` = 1.0;
- $T_{leave}$ = `PARK_LEAVE_MARGIN_SEC` = 2.0 when starting from PARK, else 0.

Source: `auto/AutoBlocks.java:2406-2419`

### Refill pickup choice and trip gates (`refillPickup`, `next`)
Picks the pickup on the up CELL's half with the smallest trip time, and goes only if AUTO has that time.

$$
q^{*} = \arg\min_{q \in \text{side},\ q\ \text{untaken}} T_{trip}(q),\qquad \text{go} \iff T_{left} \ge T_{trip}(q^{*})
$$

where side = {alliance FLOWER, GARDEN} if the up CELL is near, else {far FLOWER}; falls back to the middle. `next` uses the same $T_{left} \ge T_{trip}$ test for a shooting trip (without take) and for the next planned pickup.

Source: `auto/AutoBlocks.java:2366-2383`, `:2280`, `:2287`

### Park drive estimate (`parkDriveSeconds`, `toPark`)
Seconds to drive to PARK, scaled like the trip estimate; a post-volley drive to PARK goes if it fits.

$$
T_{parkDrive} = T_{drive}\cdot\texttt{DRIVE\_ESTIMATE\_SCALE} + \texttt{DRIVE\_ESTIMATE\_ADD\_SEC},\qquad \text{park after} \iff T_{left} \ge T_{parkDrive}
$$

where $T_{drive}$ = Router estimate to PARK at $v_s = \min(40, \lVert v\rVert)$, or $\lVert p_r - p_{PARK}\rVert/30$ if infinite or NaN.

Source: `auto/AutoBlocks.java:2475-2481`, `:2466`

### Position "at" / "parked" tests (`legTo`, `afterPark`)
Distance thresholds for being at a pickup end and for being parked.

$$
\lVert p - p_{at}\rVert \le \texttt{AT\_IN},\qquad \lVert p - p_{PARK}\rVert < \texttt{PARKED\_IN}
$$

where `AT_IN` = 12 in., `PARKED_IN` = 4 in.

Source: `auto/AutoBlocks.java:2333`, `:2304`

### Tuned-spot stop detection and cutoff (`shootFromTunedSpot`)
The robot counts as stopped after staying under a speed for a dwell time; the volley is cut off near the end of AUTO.

$$
\text{still} \iff \lVert v\rVert \le \texttt{TUNED\_STOP\_SPEED}\ \text{continuously for}\ \ge \texttt{TUNED\_STILL\_MS},\qquad
\text{cut off} \iff T_{left} \le \texttt{TUNED\_PARK\_SEC}
$$

where `TUNED_STOP_SPEED` = 2 in/s, `TUNED_STILL_MS` = 150 (capped by `TUNED_STOP_MS` = 1000), `TUNED_PARK_SEC` = 4.5; the drive's last `TUNED_SLOW_IN` = 10 in. at `TUNED_SLOW_SPEED` = 12 in/s (rest 1000 in/s).

Source: `auto/AutoBlocks.java:2505`, `:2514-2518`, `:2524`

### Missed-TIP retry and generic time gates (`shouldRetryTip`, `ifTimeLeft`)
Time checks that gate a retry and any step.

$$
T_{left} \ge \texttt{RETRY\_TIP\_MIN\_SEC},\qquad \text{ifTimeLeft}(s) \iff \texttt{PATHS\_ONLY} \vee T_{left} \ge s
$$

where `RETRY_TIP_MIN_SEC` = 12 s; the `toPark` call uses $s$ = needs(parkNeeds).

Source: `auto/AutoBlocks.java:2538`, `:2603-2606`, `:2471`


# Part 5: Other auto code and tools

# Equations: `auto/` package (except AutoBlocks) and `tools/`

Notation used throughout: field coordinates are Pedro inches (0-144), headings in radians unless marked deg.
$\operatorname{wrap}(\alpha)=\operatorname{atan2}(\sin\alpha,\cos\alpha)\in(-\pi,\pi]$ (also Pedro's `Angle.normalizeSigned`);
$\operatorname{norm}(\alpha)\in[0,2\pi)$ is Pedro's `Angle.normalize`; $\operatorname{clamp}(v,a,b)=\max(a,\min(b,v))$.
Alliance mirroring (`Alliance.fromRed`, 180 deg rotation about field center), as used by every file below:
$$(x,y,\theta)_{\text{blue}}=(144-x,\;144-y,\;\theta+\pi)$$

Base path `J` = `TeamCode/src/main/java/org/firstinspires/ftc/teamcode`.

---

## Heading.java

### faceHive interpolator (face the HIVE, then blend to the end heading)
Heading that points the front at the HIVE aim point, then after `until` of path completion blends linearly to the end heading.
$$\theta_{face}=\operatorname{atan2}(y_H-y(t),\;x_H-x(t)),\qquad s=\frac{c(t)-u}{1-u}$$
$$\theta(t)=\begin{cases}\text{flowerSafe}(\theta_{face}) & u\ge 1\ \text{or}\ c(t)\le u\\ \text{flowerSafe}\big(\theta_{face}+\operatorname{wrap}(\theta_{end}-\theta_{face})\,s\big) & \text{otherwise}\end{cases}$$
where
- $(x(t),y(t))$ = point on the curve at parameter $t$; $c(t)$ = `curve.pathCompletion(t)` (0-1)
- $(x_H,y_H)$ = `FieldPoses.HIVE_AIM` = (59.25, 72) red side, mirrored for blue
- $u$ = `until`; $\theta_{end}$ = alliance-rotated end heading

Source: `J/auto/Heading.java:108`

### holdThen interpolator (square heading, then turn)
Holds a fixed heading until `until`, then blends linearly to the end heading.
$$s=\frac{c(t)-u}{1-u},\qquad \theta(t)=\text{flowerSafe}\big(\theta_{hold}+\operatorname{wrap}(\theta_{end}-\theta_{hold})\,s\big)\quad(c(t)>u,\ u<1)$$
otherwise $\theta(t)=\text{flowerSafe}(\theta_{hold})$.
where
- $\theta_{hold}$ = `squareDeg` (rotated for alliance), $\theta_{end}$ = `endDeg`, $u$ = `until`

Source: `J/auto/Heading.java:292`

### aimInterpolator, aiming phase (volley still to come)
Heading as close to the end heading as the turret reach allows, with walls and FLOWERs respected; falls back to facing the CELL.
$$\theta_{cell}=\operatorname{atan2}(y_c-y,\;x_c-x),\qquad r=\operatorname{rad}(\text{reachDeg}()),\qquad d=\operatorname{wrap}(\theta_{end}-\theta_{cell})$$
$$h=\text{wallSafe}\big(x,y,\;\theta_{cell}+\operatorname{clamp}(d,-r,r)\big)$$
$$\text{if } \big|\operatorname{wrap}(\theta_{cell}-h)\big|>\operatorname{rad}\!\big(\min(\texttt{MAX\_ANGLE\_DEG},-\texttt{MIN\_ANGLE\_DEG})-\texttt{TURRET\_MARGIN\_DEG}-10\big):\quad h=\text{wallSafe}(x,y,\theta_{cell})$$
$$\theta(t)=\text{flowerSafe}(h)$$
(this branch returns directly; it does not take the release branch's extra outer `wallSafe`.)
where
- $(x_c,y_c)$ = `Aim.cellX`, `Aim.cellY` (default 59.25, 63.2)
- `TURRET_MARGIN_DEG` = 5 (HiveSide); `MIN/MAX_ANGLE_DEG` from TurretConstants (about ±132)

Source: `J/auto/Heading.java:124-134`

### aimInterpolator, release phase (volley done)
After the volley, ease from the released heading to the end heading with a smoothstep over `ALIGN_BY` of the remaining leg.
$$\theta_{from}=\begin{cases}\theta_{end}&\text{releasedHeading is NaN}\\ \text{releasedHeading}&\text{else}\end{cases},\qquad L=\max\big(10^{-6},\,(1-t_r)\,\texttt{ALIGN\_BY}\big)$$
$$s_0=\operatorname{clamp}\!\left(\frac{c(t)-t_r}{L},0,1\right),\qquad s=s_0^2(3-2s_0)$$
$$\theta_{to}=\begin{cases}\text{Aim.endHeading}&\text{faceCellAtEnd and endHeading}\neq\text{NaN}\\ \theta_{end}&\text{else}\end{cases}$$
$$h=\begin{cases}\theta_{from}&\text{waitDropdown}\\ \theta_{from}+\operatorname{wrap}(\theta_{to}-\theta_{from})\,s&\text{else}\end{cases},\qquad \theta(t)=\text{flowerSafe}(\text{wallSafe}(x,y,h))$$
where
- $t_r$ = `Aim.releasedAt`; `ALIGN_BY` = 0.7

Source: `J/auto/Heading.java:136-146`

### flowerSafe
Blends the heading toward square-to-the-FLOWER-wall by the hold weight, after the middle-line fix.
$$h'=\text{middleSafe}(h),\qquad \theta=\begin{cases}\operatorname{norm}(h')&\text{no FLOWER close}\\ \operatorname{norm}\big(h'+\operatorname{wrap}(\phi-h')\,w\big)&\text{else}\end{cases}$$
where
- $(w,\phi)$ = `RobotShape.flowerHold(x,y)` (weight 0-1, heading that faces that FLOWER's wall)

Source: `J/auto/Heading.java:154`

### middleSafe (robot-position correction)
If the real robot is nearer the middle than the path point (same side), re-fit the heading for a turn in place there.
Condition:
$$(x_r<72)=(x<72)\ \wedge\ |72-x_r|<|72-x|$$
$$\sigma=\begin{cases}1&x_r<72\\-1&\text{else}\end{cases},\qquad \text{room}=|72-x_r|-\texttt{MIDDLE\_TURN\_MARGIN\_IN},\qquad h_{fit}=\text{fitMiddle}(x_r,h,\texttt{MIDDLE\_TURN\_MARGIN\_IN})$$
$$h\leftarrow h_{fit}\ \text{ if }\ \text{reachAlongX}(h_{fit},\sigma)\le\text{room}$$
where
- $x_r$ = `robotX` (robot's x now); `MIDDLE_X` = 72; `MIDDLE_TURN_MARGIN_IN` = 3

Source: `J/auto/Heading.java:173-186`

### middleSafeOnPath (long way round near the middle)
Near the middle, a big turn (>90 deg) goes the long way if that keeps the robot off the middle; then fit.
$$\sigma=\operatorname{sign}(72-x),\qquad \text{room}=|72-x|-\texttt{MIDDLE\_MARGIN\_IN}\quad(\text{return }h\text{ if room}\ge\texttt{CORNER\_RADIUS})$$
$$d=\operatorname{wrap}(h-\theta_0),\qquad d_{long}=\begin{cases}d-2\pi&d>0\\d+2\pi&\text{else}\end{cases},\qquad q=\theta_0+\operatorname{sign}(d_{long})\,\tfrac{\pi}{2}\quad(\text{if }|d|>\tfrac{\pi}{2})$$
$$\text{turned}=\big|\operatorname{wrap}(h-\theta_r)\big|\le\operatorname{rad}(\texttt{TURNED\_DEG})\ \wedge\ \big|\operatorname{wrap}(q-\theta_r)\big|>\operatorname{rad}(\texttt{SWING\_BACK\_DEG})$$
$$h\leftarrow q\ \text{ if }\ \neg\text{turned}\wedge \text{routeReach}(\theta_0,d_{long},\sigma)<\text{routeReach}(\theta_0,d,\sigma);\qquad \text{return fitMiddle}(x,h,\texttt{MIDDLE\_MARGIN\_IN})$$
where
- $\theta_0$ = `legStartHeading`, $\theta_r$ = `robotHeading`; `MIDDLE_MARGIN_IN` = 5; `TURNED_DEG` = 30; `SWING_BACK_DEG` = 135; `CORNER_RADIUS` = 11.61

Source: `J/auto/Heading.java:188-208`

### fitMiddle
Smallest heading change (1 deg steps, both ways) for the outline to stay `margin` off x = 72.
$$\sigma=\operatorname{sign}(72-x),\qquad \text{room}=|72-x|-m$$
$$\text{return }h\text{ if room}\ge \texttt{CORNER\_RADIUS}\ \vee\ \text{reachAlongX}(h,\sigma)\le\text{room}$$
$$a_{d,\pm}=h\pm\operatorname{rad}(d),\ d=1..180:\quad \text{first }a\text{ with }\text{reachAlongX}(a,\sigma)\le\text{room}\Rightarrow\operatorname{norm}(a);\ \text{else }\operatorname{norm}\big(\arg\min_a \text{reachAlongX}(a,\sigma)\big)$$
Source: `J/auto/Heading.java:211-222`

### middleTurnVia
Intermediate heading for an in-place turn that should go the long way round near the middle.
$$d=\operatorname{wrap}(\theta_{to}-\theta_{from}),\quad d_{long}=d\mp2\pi,\quad R_s=\text{routeReach}(\theta_{from},d,\sigma)$$
$$\text{NaN if room}\ge\texttt{CORNER\_RADIUS}\ \vee\ R_s\le\text{room}\ \vee\ \text{routeReach}(\theta_{from},d_{long},\sigma)\ge R_s;\quad\text{else }\operatorname{norm}\!\left(\theta_{from}+\tfrac{d_{long}}{2}\right)$$
where room $=|72-x|-$ `MIDDLE_TURN_MARGIN_IN` (3).

Source: `J/auto/Heading.java:228-235`

### anyTurnClear / turnClearOfMiddle
Whether an in-place turn (either way / the short way) keeps `margin` off the middle.
$$\text{anyTurnClear}=\text{room}\ge\texttt{CORNER\_RADIUS}\ \vee\ \min\big(\text{routeReach}(\theta_f,d,\sigma),\text{routeReach}(\theta_f,d_{long},\sigma)\big)\le\text{room}$$
$$\text{turnClearOfMiddle}=\text{room}\ge\texttt{CORNER\_RADIUS}\ \vee\ \text{routeReach}(\theta_f,\operatorname{wrap}(\theta_t-\theta_f),\sigma)\le\text{room}$$
where room $=|72-x|-m$.

Source: `J/auto/Heading.java:238-252`

### routeReach
Farthest the outline reaches toward the middle during a turn, sampled at 13 points.
$$\text{routeReach}(\theta_f,\Delta,\sigma)=\max_{i=0..12}\ \text{reachAlongX}\!\left(\theta_f+\Delta\,\tfrac{i}{12},\ \sigma\right)$$
Source: `J/auto/Heading.java:268`

### wallSafe
Within corner reach of a wall, limits the tilt from the nearest square heading so a square robot's corners stay off the wall.
$$\text{HALF}=\frac{\texttt{CORNER\_RADIUS}}{\sqrt2},\qquad g=\min(x,144-x,y,144-y)+0.5,\qquad k=\frac{g}{\text{HALF}}$$
$$\text{if }k\ge\sqrt2:\ h;\qquad \text{tilt}_{max}=\begin{cases}0&k\le1\\ \arcsin\!\left(\frac{k}{\sqrt2}\right)-\frac{\pi}{4}&\text{else}\end{cases}$$
$$h_{sq}=\operatorname{round}\!\left(\frac{h}{\pi/2}\right)\frac{\pi}{2},\qquad \theta=h_{sq}+\operatorname{clamp}\big(\operatorname{wrap}(h-h_{sq}),-\text{tilt}_{max},\text{tilt}_{max}\big)$$
(from the square-robot half-extent $\text{HALF}\,(|\cos a|+|\sin a|)=\text{HALF}\sqrt2\sin(a+\pi/4)$.)

Source: `J/auto/Heading.java:275-289`

### rotate (alliance heading)
$$\theta_{field}=\text{fromRed}(0,0,\theta_{red}).\theta=\begin{cases}\theta_{red}&\text{red}\\ \theta_{red}+\pi&\text{blue}\end{cases}$$
Source: `J/auto/Heading.java:302`

---

## Aim.java

### reachDeg
How far off the robot's front the up CELL may be while a volley is still to come.
$$\text{reach}=\max\big(0,\ \min(\texttt{MAX\_ANGLE\_DEG},-\texttt{MIN\_ANGLE\_DEG})-\texttt{AIM\_LAG\_DEG}\big)$$
where `AIM_LAG_DEG` = 45.

Source: `J/auto/Aim.java:26`

### releaseAt / release
Completion fraction at which the turn to the end heading starts.
$$t_r=\operatorname{clamp}(c,0,1),\qquad c=\text{pathCompletion}\big(\text{closestT}(\text{leg},p_{robot})\big)\ (\text{release; }0\text{ if no leg})$$
Source: `J/auto/Aim.java:89`, `J/auto/Aim.java:96-104`

---

## AutoClock.java

### secondsLeft
$$t_{left}=\begin{cases}\texttt{AUTO\_SECONDS}&\text{not started}\\ \texttt{AUTO\_SECONDS}-\dfrac{t_{now,ns}-t_{start,ns}}{10^9}&\text{else}\end{cases}$$
where `AUTO_SECONDS` = 30.0.

Source: `J/auto/AutoClock.java:13`

---

## FieldPoses.java

### pose (degrees to radians)
$$\theta=\theta_{deg}\cdot\frac{\pi}{180}$$
Source: `J/auto/FieldPoses.java:15`

### START
Start pose from the B/C tile seam and the robot's CAD footprint.
$$\text{START}=(\texttt{START\_SEAM\_X}+\texttt{LEFT},\ \texttt{BACK},\ 90^\circ)=(48+6.79,\ 6.96,\ 90^\circ)=(54.79,6.96,90^\circ)$$
Source: `J/auto/FieldPoses.java:41`

### SCORING_FLOWER_X
$$x_{SF}=\texttt{START\_SEAM\_X}+0.4=48.4$$
Source: `J/auto/FieldPoses.java:72`

### TUNED_SHOT
Point straight ahead of START where the turret pivot is exactly `TUNED_SHOT_DISTANCE_IN` from the near CELL opening.
$$x_{cell}=72-12.75=59.25,\qquad y_{cell}=72-8.8=63.2$$
$$\text{TUNED\_SHOT}=\left(x_S,\ \ y_{cell}+1.29-\sqrt{D^2-(x_{cell}-x_S)^2},\ \ 90^\circ\right)$$
where
- $x_S$ = `START.x()` (54.79); $D$ = `TUNED_SHOT_DISTANCE_IN` = 44; 1.29 = `PIVOT_BEHIND` (turret pivot behind wheel center)

Source: `J/auto/FieldPoses.java:107-112`

---

## RobotShape.java

### dropdownReach (table interpolation)
Linear interpolation in an 8-deg-step CAD table of how far ahead the dropdown reaches.
$$i=\operatorname{clamp}\!\left(\frac{\alpha}{8},0,N-1\right),\qquad k=\min(N-2,\lfloor i\rfloor),\qquad r=S_k+(S_{k+1}-S_k)(i-k)$$
where
- $\alpha$ = degrees up from down (0 down, 144 stowed = `DROPDOWN_TRAVEL_DEG`); $S$ = `SWING` table (19 values, 12.23 … 7.75); $N=19$

Source: `J/auto/RobotShape.java:37`

### wallGap
$$g(x,y)=\min(x,\ 144-x,\ y,\ 144-y)$$
Source: `J/auto/RobotShape.java:44`

### pointsWallGap / swingWallGap
Wall gap of the two points `ahead` in front and ±`half` to the sides.
$$x_\pm=x+a\cos\theta\mp h\sin\theta,\quad y_\pm=y+a\sin\theta\pm h\cos\theta\quad(\text{side}=\pm1:\ x=x+a c-\text{side}\,h s,\ y=y+a s+\text{side}\,h c)$$
$$\text{gap}=\min\big(g(x_+,y_+),g(x_-,y_-)\big),\qquad \text{swingWallGap}=\text{pointsWallGap}(\text{pose},\texttt{DROPDOWN\_SWING\_REACH},\texttt{DROPDOWN\_HALF\_WIDTH})$$
where `DROPDOWN_SWING_REACH` = 14.42, `DROPDOWN_HALF_WIDTH` = 4.93.

Source: `J/auto/RobotShape.java:49-62`

### Derived constants
$$\texttt{FLOWER\_ZONE\_IN}=\texttt{DROPDOWN\_SWING\_REACH}+5=19.42$$
$$\texttt{DROPDOWN\_DOWN\_SWEEP}=\sqrt{\texttt{DROPDOWN\_DOWN\_REACH}^2+\texttt{DROPDOWN\_HALF\_WIDTH}^2}=\sqrt{12.23^2+4.93^2}\approx13.19$$
$$\texttt{FLOWER\_HOLD\_IN}=\max(\texttt{CORNER\_RADIUS},\texttt{DROPDOWN\_DOWN\_SWEEP})+0.5\approx13.69$$
$$\texttt{LEAVE\_FLOWER\_IN}=\texttt{DROPDOWN\_SWING\_REACH}+11=25.42$$
Source: `J/auto/RobotShape.java:72`, `:112`, `:118`, `:158`

### FLOWERS (four positions incl. blue by 180 deg rotation)
$$\{(0,y_{AF},\pi),\ (x_{SF},144,\tfrac{\pi}{2}),\ (144,144-y_{AF},0),\ (144-x_{SF},0,-\tfrac{\pi}{2})\}$$
where $y_{AF}$ = `ALLIANCE_FLOWER_GRAB.y` (46.813), $x_{SF}$ = `SCORING_FLOWER_GRAB.x` (48.4); third value = heading facing the wall.

Source: `J/auto/RobotShape.java:94`

### reachAlongX
Farthest the rectangular footprint reaches along ±x at heading $\theta$ (max over the four corners).
$$\text{reach}(\theta,\sigma)=\max_{f\in\{\texttt{FRONT},-\texttt{BACK}\}}\ \max_{l\in\{\texttt{LEFT},-\texttt{RIGHT}\}}\ \sigma\,(f\cos\theta-l\sin\theta)$$
where `FRONT` = 9.48, `BACK` = 6.96, `LEFT` = 6.79, `RIGHT` = 6.90, $\sigma=\pm1$.

Source: `J/auto/RobotShape.java:104`

### gapTo (point to axis-aligned FLOWER box distance) and flowerGap
FLOWER footprint as an axis-aligned box against its wall; distance from a point to the box.
Side-wall FLOWER ($f_x\in\{0,144\}$): $x\in[0,D]$ or $[144-D,144]$, $y\in[f_y-W,f_y+W]$. End-wall FLOWER: $x\in[f_x-W,f_x+W]$, $y\in[0,D]$ or $[144-D,144]$.
$$d=\sqrt{\max(0,x_0-x,x-x_1)^2+\max(0,y_0-y,y-y_1)^2},\qquad \text{flowerGap}(x,y)=\min_{F}\ d_F$$
where $D$ = `FLOWER_DEPTH` = 5.04, $W$ = `FLOWER_HALF_WIDTH` = 3.5.

Source: `J/auto/RobotShape.java:85`, `:139-146`

### flowerHold
Weight (1 inside the hold distance, linear to 0 over the blend distance) for keeping square to the nearest FLOWER's wall.
$$b=\min_F \text{gapTo}(F,x,y),\qquad \text{null if } b\ge \texttt{FLOWER\_HOLD\_IN}+\texttt{FLOWER\_BLEND\_IN}$$
$$w=\min\!\left(1,\ \frac{\texttt{FLOWER\_HOLD\_IN}+\texttt{FLOWER\_BLEND\_IN}-b}{\texttt{FLOWER\_BLEND\_IN}}\right),\qquad \phi=\text{facing of nearest }F$$
where `FLOWER_BLEND_IN` = 1.5.

Source: `J/auto/RobotShape.java:128`

### outOfFlowerZone / inFlowerZone
In-zone test and the back-out target straight away from the FLOWER's wall.
$$\text{along}=\begin{cases}|y-f_y|&\text{side wall}\\|x-f_x|&\text{end wall}\end{cases},\quad \text{out}=\begin{cases}|x-f_x|&\text{side wall}\\|y-f_y|&\text{end wall}\end{cases}$$
$$\text{in zone}\iff \text{along}\le\texttt{FLOWER\_ZONE\_HALF\_WIDTH}\ \wedge\ \text{out}<\texttt{FLOWER\_ZONE\_IN}$$
$$e=\max\Big(\max\big(\texttt{FLOWER\_ZONE\_IN},\ \texttt{FLOWER\_DEPTH}+\texttt{FLOWER\_HOLD\_IN}+\texttt{FLOWER\_BLEND\_IN}\big)+0.5,\ \texttt{LEAVE\_FLOWER\_IN}\Big)$$
Target: side wall $(e\text{ or }144-e,\ y,\ \theta)$; end wall $(x,\ e\text{ or }144-e,\ \theta)$.
where `FLOWER_ZONE_HALF_WIDTH` = 12.

Source: `J/auto/RobotShape.java:149-173`

---

## Router.java

### Derived constant
$$\texttt{FLOWER\_CLEAR}=\texttt{FLOWER\_HOLD\_IN}+\texttt{FLOWER\_BLEND\_IN}+2.5\approx17.69$$
Source: `J/auto/Router.java:33`

### route: tangent control points and middle-point search
Builds a 5-point Bezier (start, depart tangent point, middle, approach tangent point, end) and keeps the lowest-cost one.
$$\mathbf d_A=(\cos\phi_A,\sin\phi_A),\quad \mathbf d_B=(\cos\phi_B,\sin\phi_B)\quad(\mathbf 0\text{ if free})$$
$$P_0=\text{from},\quad P_1=\text{from}+a\,\mathbf d_A,\quad P_3=\text{to}-b\,\mathbf d_B,\quad P_4=\text{to}$$
$$M=\tfrac12(P_1+P_3)\ \ (i=-1),\qquad M=\big((i\bmod n_c)\,\Delta,\ \lfloor i/n_c\rfloor\,\Delta\big),\ \ n_c=\left\lfloor\frac{\texttt{MAX\_X}}{\Delta}\right\rfloor+1,\ \ M_y\le144$$
$$\text{points}=[P_0,\ \text{free}_A?\text{toward}(P_0,M):P_1,\ M,\ \text{free}_B?\text{toward}(P_4,M):P_3,\ P_4],\qquad \text{best}=\arg\min\ \text{cost}(\text{points},v_0)$$
where
- $\phi_A,\phi_B$ = `departDeg`, `approachDeg` (rad); $a,b\in$ reach list (fine: {8,12,16,20,26,32,40,48}, else {10,20,32})
- $\Delta$ = 3 (fine) or 8; `MAX_X` = 68; $v_0$ = `startSpeed`

Source: `J/auto/Router.java:48-97`

### twoMiddles (6-point Bezier grid search)
$$n_c=\left\lfloor\frac{68}{6}\right\rfloor+1,\ n_r=\left\lfloor\frac{144}{6}\right\rfloor+1,\quad M_1=\big((i\bmod n_c)6,\lfloor i/n_c\rfloor6\big),\ M_2=\big((j\bmod n_c)6,\lfloor j/n_c\rfloor6\big)$$
$$\text{skip if hiveGap}(M_1)<1\ \vee\ \text{hiveGap}(M_2)<1;\qquad [P_0,P_1,M_1,M_2,P_4,P_5],\ \ P_1=P_0+a\mathbf d_A\text{ or toward}(P_0,M_1),\ P_4=P_5-b\mathbf d_B\text{ or toward}(P_5,M_2)$$
where `TWO_MIDDLE_STEP` = 6, $a,b\in\{8,14,20,28,40\}$.

Source: `J/auto/Router.java:104-128`

### toward (free-end tangent point)
$$\Delta=M-E,\ d=\|\Delta\|,\qquad k=\frac{\min(\texttt{FREE\_END\_IN},\,d/2)}{\max(d,10^{-6})},\qquad P=E+k\,\Delta$$
where `FREE_END_IN` = 8.

Source: `J/auto/Router.java:140`

### p (rounding to 3 decimals)
$$q'=\frac{\operatorname{round}(1000\,q)}{1000}$$
Source: `J/auto/Router.java:146`

### bez (de Casteljau Bezier evaluation)
$$Q_i^{(0)}=P_i,\qquad Q_i^{(r)}=(1-t)\,Q_i^{(r-1)}+t\,Q_{i+1}^{(r-1)},\qquad B(t)=Q_0^{(n-1)}$$
Source: `J/auto/Router.java:231`

### cost: sampling and arc length
$$s_i=B\!\left(\tfrac{i}{N}\right),\ i=0..N,\qquad \Delta s_i=\|s_i-s_{i-1}\|,\qquad L=\sum_{i=1}^N\Delta s_i\quad(L<10^{-6}\Rightarrow\infty)$$
where $N$ = 48.

Source: `J/auto/Router.java:151-160`

### cost: clearance checks (infeasible = infinity)
With $\ell_i=\sum_{j\le i}\Delta s_j$ (distance along), any sample violating these makes cost $=\infty$:
$$x_i>\texttt{MAX\_X}\ \vee\ \text{hiveGap}(s_i)<\texttt{HIVE\_CLEAR}$$
$$\text{flowerGap}(s_i)<\texttt{FLOWER\_CLEAR}\ \wedge\ \neg(\text{startAtFlower}\wedge\ell_i<\texttt{END\_ZONE\_IN})\ \wedge\ \neg(\text{endAtFlower}\wedge L-\ell_i<\texttt{END\_ZONE\_IN})$$
$$\text{need}=\min\big(\texttt{WALL\_CLEAR},\ [\ell_i<\texttt{END\_ZONE\_IN}]\,(g_0-0.5),\ [L-\ell_i<\texttt{END\_ZONE\_IN}]\,(g_N-0.5)\big),\qquad g(s_i)<\text{need}$$
$$\text{startAtFlower}=\text{flowerGap}(s_0)<\texttt{FLOWER\_CLEAR}+12,\quad \text{endAtFlower}=\text{flowerGap}(s_N)<\texttt{FLOWER\_CLEAR}+12$$
where `HIVE_CLEAR` = 11.8, `WALL_CLEAR` = 9, `END_ZONE_IN` = 10, $g_0,g_N$ = wall gaps at the ends.

Source: `J/auto/Router.java:161-176`

### cost: curvature speed limit
Discrete curvature from heading change between adjacent chords; lateral-acceleration speed cap.
$$h_1=\operatorname{atan2}(\Delta y_i,\Delta x_i),\ h_2=\operatorname{atan2}(\Delta y_{i+1},\Delta x_{i+1}),\qquad \kappa_i=\frac{|\operatorname{wrap}(h_2-h_1)|}{\max\!\big(10^{-6},\ (\Delta s_i+\Delta s_{i+1})/2\big)}$$
$$v_i=\begin{cases}\texttt{VMAX}&\kappa_i<10^{-6}\\ \min\!\left(\texttt{VMAX},\sqrt{\texttt{LATERAL}/\kappa_i}\right)&\text{else}\end{cases},\qquad \kappa_0=\kappa_N=0$$
where `VMAX` = 60 in/s, `LATERAL` = 110 in/s².

Source: `J/auto/Router.java:178-188`

### cost: accelerate / brake passes
$$v_0\leftarrow\min(v_0,v_{start}),\quad v_N=0$$
$$\text{forward: } v_i\leftarrow\min\!\left(v_i,\sqrt{v_{i-1}^2+2\,\texttt{ACCEL}\,\Delta s_i}\right),\qquad \text{backward: } v_i\leftarrow\min\!\left(v_i,\sqrt{v_{i+1}^2+2\,\texttt{ACCEL}\,\Delta s_{i+1}}\right)$$
where `ACCEL` = 90 in/s².

Source: `J/auto/Router.java:189-192`

### cost: end-into-wall and wall-approach-speed checks
$$g_N<\texttt{WALL\_APPROACH\_IN}\ \wedge\ \text{into}(s_{N-1},s_N,s_N)>\texttt{END\_INTO\_WALL}\Rightarrow\infty$$
$$g_0<\texttt{WALL\_APPROACH\_IN}\ \wedge\ \text{into}(s_0,s_1,s_0)>\texttt{END\_INTO\_WALL}\Rightarrow\infty$$
For $i=N-1..1$ with distance from the end $\sum\Delta s\ge 8$ and $g(s_i)<\texttt{WALL\_APPROACH\_IN}$:
$$\mathbf t=s_{i+1}-s_{i-1},\qquad \tau=\frac{n_{wall}\cdot\mathbf t}{\|\mathbf t\|},\qquad \tau\,v_i>\texttt{WALL\_APPROACH\_SPEED}\Rightarrow\infty$$
where $n_{wall}\cdot\mathbf t$ is $-t_x$ (x = 0 wall nearest), $t_x$ (x = 144), $-t_y$ (y = 0), $t_y$ (y = 144); `WALL_APPROACH_IN` = 14, `WALL_APPROACH_SPEED` = 25, `END_INTO_WALL` = 0.5.

Source: `J/auto/Router.java:193-207`

### cost: travel time
$$T=\sum_{i=1}^{N}\frac{\Delta s_i}{\max\!\big(2,\ (v_i+v_{i-1})/2\big)}$$
Source: `J/auto/Router.java:208-210`

### into
Component of the direction a→b pointing into the wall nearest p (sine of approach angle; negative = away).
$$\text{into}(a,b,p)=\frac{n_{wall(p)}\cdot(b-a)}{\|b-a\|}\quad(0\text{ if }\|b-a\|<10^{-6})$$
Source: `J/auto/Router.java:214`

### wallGap / hiveGap
$$g(x,y)=\min(x,144-x,y,144-y)$$
$$\text{hiveGap}(x,y)=\sqrt{\max(\max(X_0-x,0),\,x-X_1)^2+\max(\max(Y_0-y,0),\,y-Y_1)^2}$$
where `HIVE_X0` = 46, `HIVE_X1` = 48.6, `HIVE_Y0` = 50, `HIVE_Y1` = 91.4.

Source: `J/auto/Router.java:223-229`

---

## Leg.java

### approachDeg
Direction of travel arriving at the end: from the last control point more than 0.5 in. from the end.
$$\phi=\operatorname{deg}\big(\operatorname{atan2}(y_{end}-y_i,\ x_{end}-x_i)\big),\quad i=\max\{i:\ \|P_{end}-P_i\|>0.5\}\ (\text{NaN if none})$$
Source: `J/auto/Leg.java:92`

---

## AutoPaths.java

### travelPath: off-path check
$$t^*=\text{closestT}(\text{planned},p),\qquad \text{off}=\|B(t^*)-p\|$$
Use planned if off $\le$ `REROUTE_IN` and $t^*>0.01$; if $t^*\le0.01$ restart the same curve with $P_0=p$; else re-route.
where `REROUTE_IN` = 6.

Source: `J/auto/AutoPaths.java:78-90`

### travelPath: re-route departure and stopping distance
$$\mathbf v_{red}=\begin{cases}\mathbf v&\text{red}\\-\mathbf v&\text{blue}\end{cases},\quad v=\|\mathbf v_{red}\|,\quad \phi_{dep}=\begin{cases}\operatorname{deg}(\angle\mathbf v_{red})&v>10\\\text{NaN}&\text{else}\end{cases}$$
$$d_{stop}=\frac{v^2}{2\,\texttt{ACCEL}},\qquad g_{now}=g(x,y),\qquad g_{then}=g\big(x+d_{stop}\cos\angle\mathbf v,\ y+d_{stop}\sin\angle\mathbf v\big)$$
$$\phi_{dep}\leftarrow\text{NaN if } g_{then}<g_{now}-1\ \wedge\ g_{then}<\texttt{WALL\_CLEAR}+\texttt{BRAKE\_WALL\_MARGIN\_IN}$$
$$\text{route}(\text{red pose},\phi_{dep},\text{leg end},\text{leg.approachDeg},\ \min(v,40),\ \text{coarse})$$
where `Router.ACCEL` = 90, `WALL_CLEAR` = 9, `BRAKE_WALL_MARGIN_IN` = 3.

Source: `J/auto/AutoPaths.java:92-105`

### closestT
Coarse-to-fine search for the curve parameter nearest a point.
$$t_0=\arg\min_{t\in\{0,0.01,\dots,1\}}\|B(t)-p\|^2$$
$$\text{for }\delta=0.005,0.0025,\dots>10^{-4}:\quad t\leftarrow\arg\min_{t'\in\{t,\,t-\delta,\,t+\delta\}\cap[0,1]}\|B(t')-p\|^2$$
Source: `J/auto/AutoPaths.java:115`

### slowEnd
Splits the curve so its last `lastIn` inches run at the end speed cap.
$$L=\text{curve length};\qquad L\le \ell+0.5\Rightarrow\text{whole path at }v_{end};\qquad t_{split}=1-\frac{\ell}{L}$$
Split by de Casteljau at $t_{split}$ (left part capped at `cap`, braking at `SLOW_END_BRAKING` = 0.9, coasting down to $v_{end}$; right part capped at $v_{end}$):
$$\text{left}_k=Q_0^{(k)},\qquad \text{right}_{n-1-k}=Q_{n-1-k}^{(k)},\qquad Q_i^{(k+1)}=(1-t_s)Q_i^{(k)}+t_sQ_{i+1}^{(k)}$$
where $\ell$ = `lastIn` (`SIDE_END_IN` = 16 for side arrivals), $v_{end}$ = `endCap` (`SIDE_END_SPEED` = 12).

Source: `J/auto/AutoPaths.java:138-165`

### capUntil (sub-curve from tStart, split at tSplit)
Keeps the right part from $t_{start}$ and re-maps the split parameter, then de Casteljau splits.
$$\text{applies only if } 0.01<t_{split}<0.99;\qquad \text{if } 0.01<t_{start}<t_{split}-0.01:\ \ t_{split}'=\frac{t_{split}-t_{start}}{1-t_{start}}$$
Source: `J/auto/AutoPaths.java:182-212`

### cut / legUntil
Left part of a de Casteljau split at $t$ (the curve from its start to $t$).
$$\text{left}_k=Q_0^{(k)},\quad Q_i^{(k+1)}=(1-t)Q_i^{(k)}+tQ_{i+1}^{(k)}$$
Source: `J/auto/AutoPaths.java:241-251`

### fromHere
$$\text{null if } \|p_{now}-p_{target}\|<1.0$$
Source: `J/auto/AutoPaths.java:228`

---

## HiveSide.java

### onRaisedSide
Whether a pose can shoot into the up CELL: not under the HIVE frame, past the midline margin, in front of the opening within the side angle, and at least the shortest table distance.
$$(x,y)=\begin{cases}(x,y)&\text{red}\\(144-x,144-y)&\text{blue}\end{cases}$$
$$\text{false if } |x-72|<\texttt{FRAME\_HALF\_X}\wedge|y-72|<\texttt{FRAME\_HALF\_Y}$$
$$\text{false if near: } y\ge\texttt{MIDLINE\_Y}-\texttt{SIDE\_MARGIN\_IN};\qquad \text{far: } y\le\texttt{MIDLINE\_Y}+\texttt{SIDE\_MARGIN\_IN}$$
$$\text{out}=\begin{cases}a_y-y&\text{near}\\y-a_y&\text{far}\end{cases},\qquad \text{side}=|x-a_x|$$
$$\text{ok}\iff \text{out}\ge\texttt{SHOOT\_MIN\_FRONT\_IN}\ \wedge\ \operatorname{deg}(\operatorname{atan2}(\text{side},\text{out}))\le\texttt{SHOOT\_MAX\_SIDE\_DEG}\ \wedge\ \sqrt{\text{side}^2+\text{out}^2}\ge\texttt{TABLE\_DISTANCE\_IN}[0]$$
where $(a_x,a_y)$ = `tracker.aimPoint()` (mirrored to red); `FRAME_HALF_X` = 25.7, `FRAME_HALF_Y` = 20.5, `MIDLINE_Y` = 72, `SIDE_MARGIN_IN` = 4, `SHOOT_MIN_FRONT_IN` = 20, `SHOOT_MAX_SIDE_DEG` = 55.

Source: `J/auto/HiveSide.java:84-95`

### turretAngleFrom
Turret angle (deg, 0 = front, + = left) from the turret pivot to the aim point.
$$p_x=x+o_x\cos h-o_y\sin h,\qquad p_y=y+o_x\sin h+o_y\cos h$$
$$a=\operatorname{atan2}(a_y-p_y,\ a_x-p_x)-h,\qquad \text{angle}=\operatorname{deg}\big(\operatorname{wrap}(a)\big)$$
where $o_x$ = `TurretConstants.TURRET_OFFSET_X` = -1.29 (pivot behind center), $o_y$ = `TURRET_OFFSET_Y` = 0.0.

Source: `J/auto/HiveSide.java:98`

### turretReaches
$$\texttt{MIN\_ANGLE\_DEG}+\texttt{TURRET\_MARGIN\_DEG}\le a\le\texttt{MAX\_ANGLE\_DEG}-\texttt{TURRET\_MARGIN\_DEG}$$
where `TURRET_MARGIN_DEG` = 5.

Source: `J/auto/HiveSide.java:108`

### headingToCell
$$\theta=\operatorname{atan2}(a_y-y,\ a_x-x)$$
Source: `J/auto/HiveSide.java:119`

### scored / sync (tip counting)
$$\text{count}\leftarrow\text{count}+n_{balls};\qquad \text{count}\ge\texttt{TIP\_AT}\Rightarrow \text{count}\leftarrow0,\ \text{tips}\leftarrow\text{tips}+1$$
Failed tip seen by camera: $\text{count}\leftarrow\texttt{TIP\_AT}-1,\ \ \text{tips}\leftarrow\max(0,\text{tips}-1)$. Other camera change: $\text{count}\leftarrow0$, tips + 1.
where `TIP_AT` = 8, initial count `START_COUNT` = 4.

Source: `J/auto/HiveSide.java:131-170`

---

## AutoCommands.java

### Wrapped heading change (used by every stall check)
$$\Delta\theta_{deg}=\operatorname{deg}\big|\operatorname{atan2}(\sin(\theta-\theta_{last}),\cos(\theta-\theta_{last}))\big|$$
Source: `J/auto/AutoCommands.java:85`, `:148`, `:261`

### follow: stall guard and settle
$$\text{moved}\iff \|p-p_{last}\|>\texttt{STALL\_MOVE\_IN}\ \vee\ \Delta\theta_{deg}>\texttt{STALL\_TURN\_DEG}$$
$$\text{stalled}\iff \neg\text{moved for }\frac{t_{ns}-t_{lastMove}}{10^6}>\texttt{STALL\_MS},\qquad \text{gaveUp}=d_{end}>\texttt{STALL\_FAR\_IN}$$
$$\text{settle done}\iff \|p-p_{end}\|\le\texttt{SETTLE\_IN}\ \vee\ \frac{t_{ns}-t_{ended}}{10^6}\ge\texttt{SETTLE\_TIMEOUT\_MS}$$
where `STALL_MS` = 700, `STALL_MOVE_IN` = 0.75, `STALL_TURN_DEG` = 5, `STALL_FAR_IN` = 3, `SETTLE_IN` = 1.0, `SETTLE_TIMEOUT_MS` = 600; $d_{end}$ = `follower.distanceToEndpoint()`.

Source: `J/auto/AutoCommands.java:145-167`

### pauseAtEnd: arrival and duration
$$\text{reset stall timer if } \|p-p_{held}\|\le\texttt{STALL\_FAR\_IN}\ \vee\ \|p-p_{last}\|>\texttt{STALL\_MOVE\_IN}\ \vee\ \Delta\theta_{deg}>\texttt{STALL\_TURN\_DEG}$$
$$\Delta h=\operatorname{deg}\operatorname{wrap}(\theta-\theta_{target}),\qquad \Delta h_{held}=\operatorname{deg}\operatorname{wrap}(\theta-\theta_{held})$$
$$\text{arrived}\iff\big(\|p-p_{held}\|\le\texttt{PAUSE\_ARRIVE\_IN}\wedge|\Delta h_{held}|\le\texttt{PAUSE\_ARRIVE\_DEG}\wedge\|\mathbf v\|<\texttt{PAUSE\_STILL\_SPEED}\big)\ \vee\ \frac{t-t_{0}}{10^6}\ge\texttt{PAUSE\_ARRIVE\_MAX\_MS}$$
$$t_{left}=\max\!\left(0,\ \texttt{PAUSE\_AT\_END\_SEC}-\frac{t-t_{arrived}}{10^9}\right),\qquad \text{done}\iff\frac{t-t_{arrived}}{10^9}\ge\texttt{PAUSE\_AT\_END\_SEC}$$
where `PAUSE_ARRIVE_IN` = 1.0, `PAUSE_ARRIVE_DEG` = 3, `PAUSE_STILL_SPEED` = 2 in/s, `PAUSE_ARRIVE_MAX_MS` = 2500, `PAUSE_AT_END_SEC` = 0 (default).

Source: `J/auto/AutoCommands.java:81-107`

### pastEnd
Robot is past the end of the path if within `PAST_END_IN` of the end and on the far side along the end tangent.
$$\|p-B(1)\|\le\texttt{PAST\_END\_IN}\ \wedge\ \big(B(1)-B(0.98)\big)\cdot\big(p-B(1)\big)>0$$
where `PAST_END_IN` = 12.

Source: `J/auto/AutoCommands.java:200`

### followLeg: off-path re-plan, pin retry
$$\text{re-plan if replans}<\texttt{MAX\_REPLANS}\ \wedge\ \text{checks}\bmod5=0\ \wedge\ \|B(\text{closestT}(p))-p\|>\text{offLimit}$$
$$\text{far}=d_{end}>\texttt{STALL\_FAR\_IN},\qquad \text{shortOfEnd}=\text{far}\wedge d_{end}>\text{retryFarIn}\wedge\text{closestT}(p)<\texttt{PIN\_RETRY\_BEFORE\_T}\wedge\neg\text{pastEnd}$$
$$\text{retry if shortOfEnd}\wedge\text{keepTrying}\!\left(\frac{t-t_{pinned}}{10^9}\right):\quad t_{retry}=t+\texttt{PIN\_RETRY\_MS}\cdot10^6\ \text{ns}$$
where `MAX_REPLANS` = 3, `PIN_RETRY_BEFORE_T` = 0.97, `PIN_RETRY_MS` = 400.

Source: `J/auto/AutoCommands.java:250-283`

---

## tools/pp_to_legs.py

### fmt (rounding)
Rounds to 3 decimals and strips trailing zeros: $\operatorname{round}(v,3)$.

Source: `tools/pp_to_legs.py:17`

### linear heading collapse and start-heading warning
$$|\theta_s-\theta_e|<10^{-9}\Rightarrow\text{constant}(\theta_s);\qquad |\theta_{start,path}-\theta_{start,pose}|>1^\circ\Rightarrow\text{warning}$$
Source: `tools/pp_to_legs.py:42`, `tools/pp_to_legs.py:87`

---

## tools/autosim/sim/FastSim.java

### SimDrive.drive: mecanum normalization
Wheel mix and scaling so no wheel exceeds 1.
$$\mathbf w=\big(f-s-r,\ f+s+r,\ f+s-r,\ f-s+r\big),\qquad m=\max(1,\max_i|w_i|),\qquad (f,s,r)\leftarrow\frac{(f,s,r)}{m}$$
$$\text{coast}\iff |f|+|s|+|r|<10^{-6}$$
where $f,s,r$ = forward, strafe, turn powers.

Source: `tools/autosim/sim/FastSim.java:43-47`

### SimDrive.maxScaling
Largest $\lambda\in[0,1]$ such that $\mathbf a+\lambda\mathbf b$ keeps every wheel within ±1.
$$\lambda=\operatorname{clamp}\!\Big(\min\big(1,\ \{t\ge0:\ t=\tfrac{1-a_i}{b_i}\ \text{or}\ \tfrac{-1-a_i}{b_i},\ |b_i|\ge10^{-9}\}\big),0,1\Big)$$
Source: `tools/autosim/sim/FastSim.java:48`

### SimDrive.interpolateVelocity
Elliptical-ish max speed in direction $t$ from forward and strafe maxima.
$$v(t)=\frac{1}{\dfrac{|\cos t|}{x}+\dfrac{|\sin t|}{y}}$$
Source: `tools/autosim/sim/FastSim.java:53`

### SimLoc.state: robot-to-field velocity
$$v_x=v_f\cos\theta-v_s\sin\theta,\qquad v_y=v_f\sin\theta+v_s\cos\theta,\qquad \omega$$
Source: `tools/autosim/sim/FastSim.java:63`

### SimLoc.coast
Constant-deceleration coast toward zero.
$$\text{coast}(v,a,\Delta t)=\begin{cases}0&|v|\le a\Delta t\\ v-\operatorname{sign}(v)\,a\Delta t&\text{else}\end{cases}$$
Source: `tools/autosim/sim/FastSim.java:65`

### SimLoc.update: drivetrain dynamics and pose integration
First-order velocity response under power, constant-decel coasting when powers are zero, then Euler pose integration.
$$\Delta t=\min\!\left(0.05,\ \frac{t_{ns}-t_{last}}{10^9}\right)$$
Powered:
$$v_f\mathrel{+}=A_F\left(P_f-\frac{v_f}{V_F}\right)\Delta t,\quad v_s\mathrel{+}=A_S\left(P_s-\frac{v_s}{V_S}\right)\Delta t,\quad \omega\mathrel{+}=A_W\left(P_r-\frac{\omega}{W_{max}}\right)\Delta t$$
Coasting: $v_f=\text{coast}(v_f,N_F,\Delta t)$, $v_s=\text{coast}(v_s,N_S,\Delta t)$, $\omega=\text{coast}(\omega,N_W,\Delta t)$. Fault `slowturn`: $\omega=\operatorname{clamp}(\omega,-0.6,0.6)$. Fault `pin`: all velocities 0.
$$x\mathrel{+}=(v_f\cos\theta-v_s\sin\theta)\Delta t,\quad y\mathrel{+}=(v_f\sin\theta+v_s\cos\theta)\Delta t,\quad \theta\leftarrow\big((\theta+\omega\Delta t)\bmod2\pi+2\pi\big)\bmod2\pi$$
where $V_F$ = 75.5, $V_S$ = 63.7 in/s (overridable by `-Dvmax`), $W_{max}$ = 5.5 rad/s, $A_F$ = 170, $A_S$ = 150, $A_W$ = 25, $N_F$ = 112.0, $N_S$ = 142.6, $N_W$ = 8.

Source: `tools/autosim/sim/FastSim.java:57`, `:66-77`

### SimLoc.flowers: solid FLOWER collision
Outline points (edges of the footprint, 16 x 12 grid, plus dropdown tips) are pushed out of each FLOWER box along its normal and the into-box velocity is removed.
$$q_{field}=\big(x+f\cos\theta-l\sin\theta,\ y+f\sin\theta+l\cos\theta\big)$$
Boxes $[x_0,x_1]\times[y_0,y_1]$ with normal $\mathbf n$: $(0..D,\ y_{AF}\pm W,\ +x)$, $(144-D..144,\ 144-y_{AF}\pm W,\ -x)$, $(x_{SF}\pm W,\ 144-D..144,\ -y)$, $(144-x_{SF}\pm W,\ 0..D,\ +y)$.
$$\text{push}=\max_{q\in\text{box}}\begin{cases}x_1-q_x&n_x>0\\q_x-x_0&n_x<0\\y_1-q_y&n_y>0\\q_y-y_0&n_y<0\end{cases},\qquad \text{into}=-(\mathbf v\cdot\mathbf n)$$
$$\text{into}>0:\ \mathbf v\leftarrow\mathbf v+\text{into}\,\mathbf n;\qquad (x,y)\leftarrow(x,y)+\text{push}\,\mathbf n;\qquad v_f=v_x\cos\theta+v_y\sin\theta,\ v_s=-v_x\sin\theta+v_y\cos\theta$$
Impact speed recorded = max into.
where grid steps $(\texttt{FRONT}+\texttt{BACK})/16$ and $(\texttt{LEFT}+\texttt{RIGHT})/12$; $D$ = `FLOWER_DEPTH`, $W$ = `FLOWER_HALF_WIDTH`.

Source: `tools/autosim/sim/FastSim.java:84-107`

### SimLoc.walls: field-wall collision
Bounding box of the four corners and two dropdown tips is pushed back inside [0,144]; into-wall velocity zeroed; impact speed recorded.
$$d_x=\begin{cases}-\min x&\min x<0\\144-\max x&\max x>144\\0\end{cases},\quad d_y\ \text{likewise}$$
$$d_x\neq0\wedge v_xd_x<0:\ \text{impact}=\max(\text{impact},|v_x|),\ v_x=0;\quad (\text{same for }y);\quad (x,y)\mathrel{+}=(d_x,d_y)$$
then $v_f,v_s$ from $v_x,v_y$ as above.

Source: `tools/autosim/sim/FastSim.java:115-129`

### footprint
Outline sample points in the robot frame: 9 points along each side, 5 interior points on front/back, and the dropdown tips if past the front.
$$f_i=-\texttt{BACK}+i\,\frac{\texttt{FRONT}+\texttt{BACK}}{8},\ i=0..8;\qquad l_i=-\texttt{RIGHT}+i\,\frac{\texttt{LEFT}+\texttt{RIGHT}}{6},\ i=1..5$$
$$\text{tips}=(r_{dd},\pm\texttt{DROPDOWN\_HALF\_WIDTH})\ \text{if } r_{dd}>\texttt{FRONT}$$
Source: `tools/autosim/sim/FastSim.java:139`

### Intake current calibration
$$\texttt{AMPS\_WITH\_BALLS}=[e,\ e+k,\ e+2k,\ e+3k,\ e+4k]$$
where $e$ = `AMPS_EMPTY` (1.2), $k$ = `AMPS_PER_BALL` (0.6).

Source: `tools/autosim/sim/FastSim.java:160`

### Bump and turret/distance hooks
$$\text{bump: }(x,y,\theta)\leftarrow(x+\Delta x,\ y+\Delta y,\ \theta+\operatorname{rad}(\Delta\theta))$$
$$\text{desiredDeg}=\text{turretAngleFrom}(p),\qquad \text{distanceIn}=\sqrt{(a_x-x)^2+(a_y-y)^2}$$
Source: `tools/autosim/sim/FastSim.java:244-245`, `:267`

### Pause metrics
$$\text{pausePush}=\max\Big(\text{pausePush},\sqrt{P_f^2+P_s^2}\Big)\ \text{once pinned for } t-t_{pin}>\tfrac{\texttt{STALL\_MS}}{1000}+0.1$$
$$\text{real}=\|p_{real}-(p_x,p_y)\|,\qquad \text{off}=|\Delta h|$$
Source: `tools/autosim/sim/FastSim.java:284-294`

### Dropdown swing angle and wall gap
$$\alpha=\text{upness}\cdot\texttt{DROPDOWN\_TRAVEL\_DEG},\qquad r_{dd}=\text{dropdownReach}(\alpha),\qquad \text{gap}=\text{pointsWallGap}(p,r_{dd},\texttt{DROPDOWN\_HALF\_WIDTH})$$
counted near if gap < `AutoBlocks.DROPDOWN_WALL_CLEAR`.

Source: `tools/autosim/sim/FastSim.java:303-308`

### Passing a FLOWER: outline-to-box distance
"Taking it" exemption and minimum distance from footprint edge points to each FLOWER box.
$$\text{takingIt}=|\text{along offset}|<3\ \wedge\ \operatorname{deg}\big|\operatorname{wrap}(\theta-\phi_{wall})\big|<8$$
$$g=\sqrt{\max(0,b_{x0}-x,x-b_{x1})^2+\max(0,b_{y0}-y,y-b_{y1})^2},\qquad \text{passGap}=\min g$$
over edge points $f=-\texttt{BACK}+k\frac{\texttt{FRONT}+\texttt{BACK}}{8}$, $l=-\texttt{RIGHT}+k\frac{\texttt{LEFT}+\texttt{RIGHT}}{6}$; $\phi_{wall}=\pi,0,\pi/2,-\pi/2$.

Source: `tools/autosim/sim/FastSim.java:311-327`

### G409: under the HIVE after a tip
$$72-\texttt{FRAME\_HALF\_X}<x<72\ \wedge\ |y-72|<\texttt{FRAME\_HALF\_Y}\ \Rightarrow\ \text{underAfterTip}=t-t_{tip}$$
(coordinates mirrored $(144-x,144-y)$ for blue; checked over footprint points while intaking.)

Source: `tools/autosim/sim/FastSim.java:332-339`

### G402: distance past the middle
$$\text{over}=\begin{cases}x_q-72&\text{red}\\72-x_q&\text{blue}\end{cases},\qquad \text{otherSide}=\max\ \text{over}\ \text{over footprint points}$$
Source: `tools/autosim/sim/FastSim.java:341-347`

### Turn at a FLOWER and front gap
$$w\ge1:\ \text{flowerTurn}=\max\Big(\text{flowerTurn},\ \operatorname{deg}\big|\operatorname{wrap}(\theta-\phi)\big|\Big)$$
$$\text{in zone: flowerFront}=\min(\cdot,\ \text{pointsWallGap}(p,\texttt{FRONT},6.7)),\quad \text{flowerDrop}=\min(\cdot,\ \text{pointsWallGap}(p,r_{dd},\texttt{DROPDOWN\_HALF\_WIDTH}))$$
Source: `tools/autosim/sim/FastSim.java:348-356`

### Ball arrival during a pickup
$$n_{come}=\max\big(0,\ n_{field}-[\text{first take}]\,n_{hidden}\big)$$
The $(i{+}1)$-th ball comes in when
$$\begin{cases}\text{completion}\ge0.95\,\dfrac{i+1}{n_{come}}&\text{following and } t>t_{take}+0.1\\ t\ge t_{ended}+0.08\,(i+1)&\text{stopped}\end{cases}$$
and the robot holds < 4 (else counts a G407 "5th offered" loop).

Source: `tools/autosim/sim/FastSim.java:367`, `:385-390`

### Wall penetration of a 16 in. square
$$q=\big(x+8c_x\cos\theta-8c_y\sin\theta,\ y+8c_x\sin\theta+8c_y\cos\theta\big),\ c_x,c_y\in\{-1,1\},\qquad \text{pen}=\max(-q_x,q_x-144,-q_y,q_y-144)$$
Source: `tools/autosim/sim/FastSim.java:416-421`

### Loose-ball pickup window (robot frame)
$$\text{fwd}=\Delta x\cos\theta+\Delta y\sin\theta,\quad \text{lf}=-\Delta x\sin\theta+\Delta y\cos\theta,\qquad -4<\text{fwd}<10\ \wedge\ |\text{lf}|<7$$
Source: `tools/autosim/sim/FastSim.java:425-428`

### Feeding checks and recording
$$\text{worst}=\max|\text{turretAngleFrom}(p)|,\quad \text{aimWorst}=\max|\text{turretAngleFrom}(p)-\text{angle}|,\quad \text{recorded turret}=\operatorname{clamp}(\text{desiredDeg},\texttt{MIN\_ANGLE\_DEG},\texttt{MAX\_ANGLE\_DEG})$$
Each loop adds $\Delta t=0.02$ s to its time category; sim clock advances 20 ms per loop. Stop when $t>\text{doneAt}+3$ (PATHS ONLY) or $t>\max(\text{doneAt}+0.3,30)$.

Source: `tools/autosim/sim/FastSim.java:415`, `:431-446`

### PARK depth in the LOADING ZONE
Deepest footprint point's distance inside the zone rectangle (negative = outside).
$$\text{deepest}=\max_{q}\ \min\big(\texttt{LOADING\_ZONE\_DEPTH}-q_x,\ q_y-\texttt{LOADING\_ZONE\_Y0},\ \texttt{LOADING\_ZONE\_Y1}-q_y\big)$$
(blue mirrored), computed at the end pose and at the 30 s pose.
where `LOADING_ZONE_DEPTH` = 11, `Y0` = 96, `Y1` = 120.

Source: `tools/autosim/sim/FastSim.java:470-483`

---

## tools/autosim/sim/simclock/Clock.java and Faults.java

### Clock
$$\text{millis}=\left\lfloor\frac{t_{ns}}{10^6}\right\rfloor,\qquad t_{ns}\mathrel{+}=\lfloor\text{ms}\cdot10^6\rfloor$$
Source: `tools/autosim/sim/simclock/Clock.java:6-7`

### Faults.on (time window)
$$t=\frac{t_{ns}-t_{start}}{10^9},\qquad \text{on}\iff t_0\le t<t_0+\text{dur}$$
Source: `tools/autosim/sim/simclock/Faults.java:41`

---

## tools/autosim/stubs (sim stand-ins with real math)

### Dropdown.upness
$$p=\min\!\left(1,\ \frac{(t-t_{moved})/10^9}{\texttt{DROPDOWN\_MOVE\_SEC}}\right),\qquad \text{upness}=\begin{cases}1-p&\text{down}\\p&\text{up}\end{cases}\ (1\text{ before any move});\qquad \text{settled}\iff \tfrac{t-t_{moved}}{10^9}\ge\texttt{DROPDOWN\_MOVE\_SEC}$$
Source: `tools/autosim/stubs/org/firstinspires/ftc/teamcode/subsystems/intake/Dropdown.java:6`, `:10`

### Intake.readCurrentA
$$I=I_0+I_{off}+k\,s\,\min(n,4)+\sigma\,\mathcal N(0,1)+\begin{cases}I_{sp}\left(1-\dfrac{\tau}{T_{sp}}\right)&\tau<T_{sp}\\0\end{cases}\quad(\text{intaking});\qquad I=0.3+0.05\,\mathcal N(0,1)\ \text{otherwise}$$
where $I_0$ = `AMPS_EMPTY` 1.2, $k$ = `AMPS_PER_BALL` 0.6, $s$ = `ACTUAL_PER_BALL_SCALE` 1, $I_{off}$ = `ACTUAL_OFFSET` 0, $\sigma$ = `NOISE_AMPS` 0.12, $I_{sp}$ = `SPIKE_AMPS` 3.0, $T_{sp}$ = `SPIKE_SEC` 0.15, $\tau$ = seconds since intake started, $n$ = balls.

Source: `tools/autosim/stubs/org/firstinspires/ftc/teamcode/subsystems/intake/Intake.java:17-19`

### Intake.simStep (feed rate)
$$\text{fedSec}\mathrel{+}=\Delta t;\quad \text{while } n>0\wedge\text{fedSec}\ge\frac{1}{\texttt{FEED\_BALLS\_PER\_SEC}}:\ n\leftarrow n-1,\ \text{fedSec}\mathrel{-}=\frac{1}{\texttt{FEED\_BALLS\_PER\_SEC}}$$
where `FEED_BALLS_PER_SEC` = 20.

Source: `tools/autosim/stubs/org/firstinspires/ftc/teamcode/subsystems/intake/Intake.java:21`

### PollenTracker.Sighting and field of view
$$\text{fwd}=\Delta x\cos\theta+\Delta y\sin\theta,\quad \text{left}=-\Delta x\sin\theta+\Delta y\cos\theta,\quad r=\sqrt{\Delta x^2+\Delta y^2},\quad \beta=\operatorname{atan2}(\text{left},\text{fwd})$$
$$\text{seen}\iff \text{fwd}\ge12.6\ \wedge\ r\le72\ \wedge\ |\operatorname{deg}\beta|\le30$$
Source: `tools/autosim/stubs/org/firstinspires/ftc/teamcode/subsystems/pollen/PollenTracker.java:10-16`

### Flywheel.update (`-Dshooter=real`)
Control law, first-order motor model with coast-down, hood slew limit, and ready window.
$$P=\begin{cases}0&r^*\le0\\1&r^*-r>\texttt{FULL\_POWER\_BELOW\_RPM}\\ \operatorname{clamp}\big(K_S+K_Vr^*+K_P(r^*-r),0,1\big)&\text{else}\end{cases}$$
$$r\mathrel{+}=\begin{cases}\dfrac{R_{free}P-r}{\tau}\Delta t&P>0\\[4pt]-\dfrac{r}{\tau_c}\Delta t&P=0\end{cases}$$
$$\text{hood}\mathrel{+}=\operatorname{clamp}\big(\text{hood}^*-\text{hood},-\dot h_{max}\Delta t,\ \dot h_{max}\Delta t\big)$$
$$\text{ready}\iff |r^*-r|<\texttt{READY\_TOLERANCE\_RPM}\text{ for}\ge\texttt{READY\_TIME\_SEC}\ \wedge\ |\text{hood}-\text{hood}^*|<\texttt{HOOD\_READY\_TOLERANCE\_DEG}$$
where $r^*$ = target rpm, $R_{free}$ = `FREE_RPM` 6000, $\tau$ = `TAU_SEC` 0.6 (`-DflyTau`), $\tau_c$ = `COAST_TAU_SEC` 4 (`-DflyCoast`), $\dot h_{max}$ = `HOOD_MAX_DEG_PER_SEC`; $K_S,K_V,K_P$ from `FlywheelConstants`.

Source: `tools/autosim/stubs/org/firstinspires/ftc/teamcode/subsystems/shooter/Flywheel.java:15-19`, `:24-25`

### Flywheel shot-table interpolation and default model
Piecewise-linear interpolation in the shot table (clamped at both ends).
$$f(d)=\begin{cases}v_0&d\le x_0\\ v_{i-1}+(v_i-v_{i-1})\dfrac{d-x_{i-1}}{x_i-x_{i-1}}&x_{i-1}<d\le x_i\\ v_{n-1}&d>x_{n-1}\end{cases}$$
Default (not real) model: $r^*=3000+10d$; ready when $\frac{t-t_{since}}{10^9}>0.8$; reported rpm $=\text{off}\cdot r^*\min(1,t/0.8)$ with off = 0.97 under fault `offspeed`, else 1.
where $x$ = `TABLE_DISTANCE_IN`, $v$ = `TABLE_RPM` or `TABLE_SHOT_DEG`.

Source: `tools/autosim/stubs/org/firstinspires/ftc/teamcode/subsystems/shooter/Flywheel.java:21-22`, `:24`, `:29`

### Turret.update / isOnTarget (`-Dshooter=real`)
$$\theta^*=\operatorname{clamp}(\text{desired or hold},\texttt{MIN\_ANGLE\_DEG},\texttt{MAX\_ANGLE\_DEG})\ (+3\text{ under fault turretoff})$$
$$\theta\mathrel{+}=\operatorname{clamp}\big(\theta^*-\theta,\ -\dot\theta_{max}\Delta t,\ \dot\theta_{max}\Delta t\big),\qquad \text{onTarget}\iff|\text{desired}-\theta|<\texttt{ON\_TARGET\_TOLERANCE\_DEG}$$
$$\text{aimError}=|\theta^*-\theta|,\qquad \text{reachable}\iff \texttt{MIN\_ANGLE\_DEG}\le a\le\texttt{MAX\_ANGLE\_DEG}$$
where $\dot\theta_{max}$ = `SERVO_MAX_DEG_PER_SEC`.

Source: `tools/autosim/stubs/org/firstinspires/ftc/teamcode/subsystems/turret/Turret.java:13-22`

### HiveTracker (sim camera timing and aim point)
$$\text{NOT\_TIPPED if willFail}\wedge\tfrac{t-t_{tip}}{10^9}>\max(\texttt{TIP\_SETTLE\_SEC}+0.1,\ \text{tiplate});\qquad \text{TIPPED if }\neg\text{willFail}\wedge\tfrac{t-t_{tip}}{10^9}>\texttt{SEEN\_SEC}$$
$$\text{tipAnswerDue}\iff\text{WAITING}\wedge\tfrac{t-t_{tip}}{10^9}<\texttt{TIP\_SETTLE\_SEC}+\texttt{TIP\_ANSWER\_SEC}$$
$$\text{aimPoint}=\big(\text{red}?59.25:84.75,\ \ \text{AUDIENCE}?63.2:80.8\big)\quad(84.75=144-59.25,\ 80.8=144-63.2)$$
where `SEEN_SEC` = 1.2.

Source: `tools/autosim/stubs/org/firstinspires/ftc/teamcode/subsystems/turret/HiveTracker.java:36-47`

---

## tools/autosim/paths_only.py

### inside (front plate depth into a FLOWER)
$$(\text{lat},\text{dist})=\begin{cases}(|y-f_y|,|x-f_x|)&\text{side-wall FLOWER}\\(|x-f_x|,|y-f_y|)&\text{end-wall FLOWER}\end{cases},\qquad \text{inside}=\max\big(0,\ \max_{\text{lat}<\text{HALF}+7}(\text{DEPTH}+\text{FRONT}-\text{dist})\big)$$
where FRONT = 9.48, DEPTH = 5.04, HALF = 3.5; FLOWERS at (0, 46.813), (48.4, 144), (144, 97.187), (95.6, 0).

Source: `tools/autosim/paths_only.py:29-37`

### Pause pass/fail tolerances
$$d>\max(1.0,\ \text{inside}(p_x,p_y)+0.3)\Rightarrow\text{fail};\qquad \text{deg}>3\Rightarrow\text{fail};\qquad t_{short}<t_{want}-0.1\Rightarrow\text{fail}$$
Source: `tools/autosim/paths_only.py:69-73`

### Red/blue mirror check
$$\Delta h=\big|\big((h+180-h_b)+180\big)\bmod360-180\big|$$
$$\text{mismatch}\iff |144-x-x_b|>0.15\ \vee\ |144-y-y_b|>0.15\ \vee\ \Delta h>1.5,\qquad \text{expected blue}=(144-x,\ 144-y,\ (h+180)\bmod360)$$
Source: `tools/autosim/paths_only.py:88-91`

### Run thresholds
distToPark ≥ 2 fails; past the middle > 0; widest FLOWER turn > 30 deg; FLOWER pass < 0.5 in.; wall hit > 15 in/s; FLOWER hit > 15 in/s.

Source: `tools/autosim/paths_only.py:46-58`

---

## tools/autosim/check_verify.py

### Pass/fail predicates
$$\text{distToPark}\ge\texttt{PARK\_IN}\,(2.0);\ \ \text{at 30 s depth}<\texttt{PARK\_DEPTH\_IN}\,(1.0);\ \ \text{FLOWER turn}>\texttt{FLOWER\_TURN\_DEG}\,(30)$$
$$\text{FLOWER pass}<\texttt{FLOWER\_PASS\_IN}\,(0.5);\ \ \text{past middle}>0;\ \ \text{under HIVE after tip}<\texttt{TIP\_CLEAR\_SEC}\,(1.0);\ \ \max(n_{30},n_{end})>0;\ \ \text{boosts}\neq\text{volleys}$$
Aggregates: worst wall = max, worst turn = max, worst pass = min, worst mid = max (printed as $-\text{worst\_mid}$), worst park = min, worst tip = min.

Source: `tools/autosim/check_verify.py:22-114`

---

## tools/autosim/pick.py

### ok (run acceptance)
$$\text{ok}\iff \text{ok}\wedge\text{bad}=0\wedge\text{holds}=0\wedge\text{park}<2\wedge\text{done}\le\text{lim}\wedge\text{wallhit}\le\texttt{WALL\_HIT}\,(20)\wedge(\text{middle}\le0\ \text{or none})$$
$$\text{lim}=30-\begin{cases}0.5&\text{order}=\text{HOG}\\ \texttt{MARGIN}=1.5&\text{else}\end{cases};\quad \text{stopped run: lim}=30;\quad \text{mid4 run: lim}=29.5$$
Source: `tools/autosim/pick.py:21-23`, `:114-116`

### Half-second rounding
$$\text{half\_down}(v)=\frac{\lfloor2v\rfloor}{2},\qquad \text{half\_up}(v)=\frac{\lceil2v\rceil}{2}$$
Source: `tools/autosim/pick.py:26-31`

### guards (time-check needs)
$$g_{last}=\max_{\text{runs}}\ \text{half\_up}(t_{done}-t_{start,last}+1),\qquad g_{park}=\max_{\text{runs}}\ \text{half\_up}(t_{done}-t_{start,park}+1)$$
where $t_{start}$ = time the piece starts (the leg, or the standing volley just before it).

Source: `tools/autosim/pick.py:58-76`

### rest (time still needed after each pickup)
$$\text{rest}_i=\begin{cases}\text{half\_up}\big(\max_{\text{runs}}(t_{done}-t_{start,i})+1\big)&\text{any}\\30&\text{none}\end{cases}$$
Source: `tools/autosim/pick.py:79-88`

### Tip estimate and spare start delay
$$\text{tips}_{lo}=\text{tips}+\text{half\_down}\!\left(\frac{\text{count}}{\texttt{TIP\_AT}}\right),\qquad \text{tips}_{hi}=\max\!\big(\text{tips}_{lo},\ \text{tips}_{mid4}+\text{half\_down}(\text{count}_{mid4}/\texttt{TIP\_AT})\big)$$
$$\text{spare}=\max\big(0,\ \text{half\_down}(30-t_{done}-1)\big)$$
where `TIP_AT` = 8.

Source: `tools/autosim/pick.py:126-127`, `:143`

### Ranking keys
Per pickup set: sort by $(t_{done,moving},\ t_{done,stopped})$; "faster" lists orders with $t<t_{best}-0.5$. Final sort by $(-(\text{tips}_{lo}+\text{tips}_{hi}),\ \text{id}\neq\text{HOG},\ -|\text{order}|,\ t_{done})$.

Source: `tools/autosim/pick.py:122`, `:148`, `:152`

---

## tools/autosim/search.py

### Order enumeration
All ordered subsets of the 4 pickups, plus a trailing MID where it is not already last and MID appears at most once:
$$\sum_{n=0}^{4}\frac{4!}{(4-n)!}=1+4+12+24+24=65\ \text{orders, plus appended-MID variants}$$
Source: `tools/autosim/search.py:15-22`

---

## tools/autosim/record.py

### bump_for
Bump time and a diagonal shove that stays on the field and off the HIVE.
$$t_b=\operatorname{round}\big(\min(0.45\,t_{done},\ 12),1\big),\qquad \text{frame}=\arg\min_f|f_t-t_b|$$
$$\text{accept }(\Delta x,\Delta y)\in\{(12,-12),(12,12),(-12,12),(-12,-12)\}\text{ if }14<x+\Delta x<66\wedge14<y+\Delta y<130\wedge\neg(34<x'<61\wedge38<y'<104)$$
Source: `tools/autosim/record.py:31-39`

---

## tools/autosim/build_data.py

### START and TUNED_SHOT reconstruction, status thresholds
$$\text{START}=(\operatorname{round}(\texttt{START\_SEAM\_X}+\text{left},3),\ \text{back},\ 90),\qquad \text{TUNED\_SHOT}=(x_{START},\ \operatorname{round}(\text{back}+n,3),\ \theta)$$
(the TUNED_SHOT regex `START.y() + n` no longer matches FieldPoses, so this branch is skipped.)
Status: wallhit > 20 = "drives into a wall"; done > 28.5 = "too slow". Sort key $(\text{status}\ne\text{menu},\ -|\text{order}|,\ t_{done}\text{ or }99)$.

Source: `tools/autosim/build_data.py:20-23`, `:55`, `:59`, `:70`

---

## tools/autosim/menu/index.html

### Alliance flip and SVG y-axis
$$\text{flip}(x,y)=\begin{cases}(144-x,144-y)&\text{BLUE}\\(x,y)&\text{RED}\end{cases},\qquad Y(y)=144-y,\qquad h_{draw}=\begin{cases}h+180&\text{BLUE}\\h\end{cases}$$
Source: `tools/autosim/menu/index.html:176`, `:208`

### bez (de Casteljau) and leg polyline
$$Q_i\leftarrow(1-t)Q_i+tQ_{i+1}\ \text{(as Router.bez)},\qquad \text{leg drawn at } t=i/30,\ i=0..30$$
Source: `tools/autosim/menu/index.html:177-178`

### frameAt (binary search and interpolation with heading wrap)
$$k=\begin{cases}\min\!\left(1,\dfrac{t-t_a}{t_b-t_a}\right)&t_b>t_a\\0\end{cases},\qquad \Delta h=\big((h_b-h_a+540)\bmod360\big)-180$$
$$(x,y,h)=\big(x_a+(x_b-x_a)k,\ y_a+(y_b-y_a)k,\ h_a+\Delta h\,k\big)$$
Source: `tools/autosim/menu/index.html:185-186`

### Turret arrow angle
$$\theta_{turret}=\operatorname{deg}\operatorname{atan2}(c_y-q_y,\ c_x-q_x),\qquad c=\text{flip}(59.25,\ \text{up near}?63.2:80.8)$$
Source: `tools/autosim/menu/index.html:208`

### Side panel figures
$$\text{spare}=\max\!\left(0,\frac{\lfloor2(30-t_{done}-1)\rfloor}{2}\right),\qquad \text{tips}=\text{tips}_{hive}+\frac{\lfloor2\,\text{count}/7\rfloor}{2}$$
(note: the page uses 7 POLLEN per tip, while `HiveSide.TIP_AT` and pick.py use 8.)

Source: `tools/autosim/menu/index.html:221-222`

### Timeline speed and scale
$$v_i=\frac{\sqrt{(x_{i+1}-x_{i-1})^2+(y_{i+1}-y_{i-1})^2}}{\max(0.05,\ t_{i+1}-t_{i-1})},\qquad \text{driving}\iff v_i>4$$
$$X(t)=\frac{\min(t,32)}{32}\cdot100\%,\qquad W(a,b)=\frac{\max(0.2,b-a)}{32}\cdot100\%,\qquad T_{click}=\operatorname{clamp}\!\left(\frac{x_{click}-x_{left}}{w}\cdot32,0,30\right)$$
Playback: $\Delta t=\min(0.1,\ (\text{now}-\text{last})/1000)$, $T=\min(\text{end},T+\Delta t\cdot\text{rate})$, end $=\min(30,\max(t_{done}+0.5,1))$.

Source: `tools/autosim/menu/index.html:216`, `:240-250`, `:278`

---

No math: `J/auto/Pickup.java`, `J/auto/Routine.java`, `tools/autosim/emit_routines.py`, `tools/autosim/setlegs.py`, `tools/autosim/sim/LegGen.java` (only calls `Router.route` / `Router.seconds`), `tools/autosim/*.sh`, and the stubs `BioBuzzTeleOp`, `Constants`, `Robot`, `PollenConstants`, `VisionPortal`, `Telemetry`, `RobotLog`, `Autonomous`, `OpMode`, `Gamepad`, `HardwareMap`.

# Control

The library moves the motor in one of four ways at a time: the position loop,
the speed loop, open-loop drive and homing. This page gives each one's
equations and block diagram, then the protections that apply in all of them
and the motor model the tests run against. [architecture.md](architecture.md)
shows how the classes fit together and the order `run()` checks things in.

The symbols used throughout:

| Symbol | Meaning | Set by | Default |
| --- | --- | --- | --- |
| $y$ | encoder count | `encoderRead()` | |
| $r$ | target position, counts | `moveTo()`, `move()` | the count at construction |
| $P_{\max}$ | largest PWM | `setMaxPWM()` | 255 |
| $s$ | PWM skip, the smallest PWM that turns the motor | `setPWMSkip()` | 50 |
| $a$ | position deadband, counts | `setAccuracy()` | 30 |
| $K_p, K_i, K_d$ | position gains | `setPIDTunings()` | 0.1, 0.2, 0.1 |
| $n^{*}$, $\hat n$ | target and measured speed, RPM | `setSpeedRPM()`, `getMeasuredSpeedRPM()` | |
| $\mathrm{CPR}$ | encoder counts per output revolution | `DCMotorTacho` constructor | |
| $\Delta$ | speed sample interval, ms | `DCMotorTacho` constructor | 50 |

$\operatorname{sat}_X(z)$ clamps $z$ to $[-X, X]$, and
$\operatorname{clamp}(z, lo, hi)$ clamps it to $[lo, hi]$.

## Position loop

`DCMotorServo::run()`, after `moveTo()` or `move()`.

![The position loop. The target x from moveTo or move is clamped to the travel limits to give r. The error e = r − y passes a deadband: inside it the output is 0 and the PID is not run. Outside it PID_v1 runs every 50 ms: the integral I adds Ki·Ts·e and is clamped to ±U, and the output u = Kp·e + I − (Kd/Ts)(y − previous y) is clamped to ±U, where U = Pmax − s. PWM shaping adds the skip s to |u|, caps it at Pmax and restores the sign of u, maps u = 0 to 0, and sets the drive to 0 if its sign is opposite to e's. The drive goes to motorWrite, and the encoder count y is fed back. When |u| + s reaches Pmax the integral is reset to 0.](figures/position-loop.svg)

The target is clamped to the travel limits when it is set, if limits are set:

$$
r = \operatorname{clamp}(x,\ x_{\min},\ x_{\max})
$$

Inside the deadband, $|e| < a$ with $e = r - y$, the motor gets no drive and
the PID is not computed, so its integral is kept for the next move.

Outside it, [PID_v1](https://github.com/br3ttb/Arduino-PID-Library)
computes once per sample time, $T_s = 50$ ms. Its integral and output are
both clamped to $\pm U$, and its derivative acts on the count, not the error,
so a new target does not kick it:

$$
I_k = \operatorname{sat}_U\left(I_{k-1} + K_i T_s\, e_k\right)
$$

$$
u_k = \operatorname{sat}_U\left(K_p e_k + I_k - \frac{K_d}{T_s}\left(y_k - y_{k-1}\right)\right),
\qquad U = P_{\max} - s
$$

$U$ is set when `setMaxPWM()` runs, and at construction with the defaults,
so it is $255 - 50 = 205$ until `setMaxPWM()` is called.

PWM shaping then turns $u$ into the drive $v$. The skip is added to the
magnitude, so any nonzero output turns the motor:

$$
p = \min\left(|u| + s,\ P_{\max}\right),
\qquad
v = \begin{cases} 0 & u = 0 \\ \operatorname{sgn}(u)\, p & u \ne 0 \end{cases}
$$

A drive away from the target is dropped, since near zero error a small output
of the wrong sign, from the integral or the derivative, would otherwise
become a full kick of $s$ backwards:

$$
\operatorname{sgn}(v) \ne \operatorname{sgn}(e) \implies v = 0
$$

While the drive is saturated, $|u| + s \ge P_{\max}$, the integral is reset to
0 after each computation. A long move would otherwise wind it up and leave the
motor sitting outside the deadband after it coasts past the target.

`finished()` is true when $|r - y| < a$, the drive is 0 and no homing move is
running.

## Speed loop

`DCMotorTacho::run()`, after `setSpeedRPM()` with a nonzero speed. It drives
the motor through `DCMotorServo::drive()`, so the open-loop protections below
apply to it.

![The speed loop. The target speed n* from setSpeedRPM feeds a feedforward f = sgn(n*)·Ps + n*·CPR/(60·kv) and, less the measured speed n̂, the error e. On each speed sample the PI trim updates its integral, I = sat_L(I + Ki·e·Δt), and the trim t = sat_L(Kp·e + I); the integral is frozen while t or f + t is at its limit in the direction of e. The drive is u = sat_Pmax(f + t), rounded to pwm, which goes to drive(pwm): an endstop or limit in the drive direction brakes. The motor's encoder count c feeds the speed estimate every Δ ms, n̂ = 60000/CPR · (c_k − c_(k−N))/(t_k − t_(k−N)), over N = min(⌈50/Δ⌉, 10) samples, about 50 ms, and n̂ is fed back.](figures/speed-loop.svg)

The speed is measured once per interval $\Delta$, over the last
$N = \min\left(\lceil 50 / \Delta \rceil,\ 10\right)$ samples, about 50 ms, so
a slow shaft still moves more than a count or two:

$$
\hat n = \frac{60\,000}{\mathrm{CPR}} \cdot \frac{c_k - c_{k-N}}{t_k - t_{k-N}}
$$

with $c$ in counts and $t$ in ms. After a start from rest, homing or a stall,
the window restarts, so $N$ grows from 1.

The feedforward is the drive the motor needs at the target speed with no
correction, from `setFeedforward(pwmStatic, kv)`. Its second term is present
only when $k_v > 0$:

$$
f = \operatorname{sgn}(n^{*})\, P_s + \frac{n^{*} \cdot \mathrm{CPR}}{60\, k_v}
$$

On each new sample, with $e = n^{*} - \hat n$ and $\Delta t$ the time since the
last sample in seconds, a PI trim corrects around it, bounded by $L$ from
`setTrimLimit()` (default 255):

$$
I \leftarrow \operatorname{sat}_L\left(I + K_i\, e\, \Delta t\right),
\qquad
t = \operatorname{sat}_L\left(K_p e + I\right)
$$

$$
u = \operatorname{sat}_{P_{\max}}\left(f + t\right),
\qquad
\mathit{pwm} = \operatorname{round}(u)
$$

The integral is not updated while the correction or the output is at its
limit in the error's direction (conditional integration):

$$
\left(e > 0 \land \left(K_p e + I \ge L \lor f + K_p e + I \ge P_{\max}\right)\right)
\lor
\left(e < 0 \land \left(K_p e + I \le -L \lor f + K_p e + I \le -P_{\max}\right)\right)
$$

So a held shaft banks at most $L$ of drive. The defaults are $K_p = 0.6$ PWM
per RPM, $K_i = 3.0$ PWM per RPM-second and no feedforward, a plain PI on PWM.
Between samples the last $\mathit{pwm}$ is driven again.

A target of 0 brakes the motor and resets $I$ and the drive. The speed is
still measured, so the reading follows the shaft to rest.

## Open-loop drive

`DCMotorServo::drive(pwm)`, called every pass in place of `run()`, by your
code or by the speed loop.

![Open-loop drive. drive(pwm) first makes the target follow the shaft, r = y, with the PID off. If an endstop or a travel limit lies in the drive direction it brakes and sets r to the clamped position. Otherwise the drive v = sat_Pmax(pwm) goes to motorWrite. While v is not 0 the stall watch runs: a move of at least m counts restarts its window; no such move for T_stall ms brakes and latches a stall, and while latched run() and drive() do nothing until clearStall().](figures/open-loop.svg)

$$
r \leftarrow y,
\qquad
v = \operatorname{sat}_{P_{\max}}(\mathit{pwm})
$$

The target follows the shaft, so a later `run()` holds where the motor is.
`drive()` does nothing while homing or while a stall is latched. The drive is
blocked, and the motor braked, when it points at a triggered endstop or past
a travel limit (the limits only if set):

$$
\left(\mathit{pwm} < 0 \land \left(\text{min endstop} \lor y \le x_{\min}\right)\right)
\lor
\left(\mathit{pwm} > 0 \land \left(\text{max endstop} \lor y \ge x_{\max}\right)\right)
$$

## Homing

`startHoming(d, pwm, max_travel)`, progressed by `run()`.

![Homing. startHoming(d, pwm, max_travel) drives at a constant v = d·p_h, with p_h = clamp(pwm, min(s, Pmax), Pmax). Every run() checks, top to bottom: the endstop on side d is triggered, which ends homed; the stall watch is on, the motor has been driven, and |y − y_w| < m for T_stall, which also ends homed; max_travel > 0 and |y − y_0| ≥ max_travel, which ends not homed. Homed brakes, zeroes the encoder and sets r = clamp(0). Not homed brakes and sets r = y. If none is true it keeps driving, and with no endstop on side d and no stall watch homing ends not homed.](figures/homing.svg)

The motor runs at a constant drive toward side $d = \pm 1$:

$$
v = d \cdot p_h,
\qquad
p_h = \operatorname{clamp}\left(\mathit{pwm},\ \min(s, P_{\max}),\ P_{\max}\right)
$$

Travel limits are bypassed and a latched stall is cleared at the start. A
stall during homing marks the end of travel, not a fault. On success the
encoder is zeroed there and the target becomes
$r = \operatorname{clamp}(0)$, inside the travel limits if they are set.

## Protections

These apply whichever way the motor is moving.

**Travel limits**, `setTravelLimits(min, max)`: every target from `moveTo()`
and `move()` is clamped into $[x_{\min}, x_{\max}]$, and `drive()` brakes at
them.

**Endstops**, `attachEndstops(minStop, maxStop)`: in the position loop, when
the target lies beyond a triggered endstop,

$$
\left(e < 0 \land \text{min endstop}\right) \lor \left(e > 0 \land \text{max endstop}\right)
$$

`run()` brakes and pulls the target to the shaft, $r \leftarrow y$, so a later
switch release cannot cause an uncommanded move. Motion away from the endstop
is still allowed.

**Stall watch**, `enableStallDetection(T_stall, m)`: while the motor is
driven, by `run()` or `drive()`, a window $(y_w, t_w)$ starts when the drive
becomes nonzero and restarts whenever the shaft has moved
$|y - y_w| \ge m$ counts (default $m = 4$). If it has not moved that far for
$T_{\mathrm{stall}}$ ms, the motor is braked and a stall latched:

$$
|y - y_w| < m \ \land\ t - t_w \ge T_{\mathrm{stall}}
\implies \text{brake, latch}
$$

While latched, `run()` and `drive()` do nothing until `clearStall()`.

## The motor model

The host tests in `tests/` drive a first-order model of a geared DC motor,
`tests/motor_model.h`. It is not a measured motor. It is enough to check the
loops' logic, not their tuning on real hardware.

![The test motor model. The drive v passes a dead zone and gain, ω* = sgn(v)·Kv·max(|v| − D, 0), then a first-order lag, τ·dω/dt = ω* − ω, and the encoder integrates ω to the count y. In the tests Kv = 24.3 counts/s per PWM step, D = 10, τ = 30 ms, stepped every 1 ms, and a held shaft has ω = 0.](figures/motor-model.svg)

$$
\omega^{*} = \operatorname{sgn}(v)\, K_v \max\left(|v| - D,\ 0\right),
\qquad
\tau\, \dot\omega = \omega^{*} - \omega,
\qquad
\dot y = \omega
$$

with $K_v = 24.3$ counts/s per PWM step, $D = 10$ and $\tau = 30$ ms, stepped
every 1 ms.

## Figures

Each figure above is a TikZ `standalone` file in `figures/src/`, sharing
`dcmotorservo-fig.sty`, built to the committed SVG by
`scripts/build_figures.sh [name]` (pdflatex and `pdftocairo`, from
poppler-utils). Commit the source and the SVG together. CI checks that every
source has a committed SVG and compiles.

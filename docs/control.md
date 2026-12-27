# Control

The library moves the motor in one of four ways at a time: the position loop,
the speed loop, open-loop drive and homing. This page gives each one's
equations and block diagram, then the protections that apply in all of them
(homing watches only its own endstop)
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
| $n^{*}$, $\hat n$ | target and measured speed, RPM | `setSpeedRPM()`; read by `getMeasuredSpeedRPM()` | |
| $P_s$ | static PWM, the feedforward's offset | `setFeedforward()` | |
| $k_v$ | feedforward slope, counts/s per PWM step | `setFeedforward()` | |
| $\mathrm{CPR}$ | encoder counts per output revolution | `DCMotorTacho` constructor | |
| $\Delta$ | speed sample interval, ms | `DCMotorTacho` constructor | 50 |

$\mathrm{sat}_X(z)$ clamps $z$ to $[-X, X]$, and
$\mathrm{clamp}(z, lo, hi)$ clamps it to $[lo, hi]$.

In the block diagrams $G(s)$ is the driver, motor and encoder together, from
the drive to the count, and $z^{-1}$ is a delay of one sample. A small graph
in a block is a nonlinearity, its parameter written underneath, and a dashed
line is a condition that switches something rather than a signal.

## Position loop

`DCMotorServo::run()`, after `moveTo()` or `move()`.

![Block diagram of the position loop: r minus y gives e, which passes a deadband a and the PI term Kp + Ki·Ts/(1 − z⁻¹); the derivative Kd(1 − z⁻¹)/Ts of y is subtracted, the sum saturates at ±U to give u, the skip offset s and a gate that opens when sgn v ≠ sgn e give v, which drives G(s) to y. A dashed line from the saturation resets the integral.](figures/position-loop.svg)

The target is clamped to the travel limits when it is set, if limits are set:

$$
r = \mathrm{clamp}(x,\ x_{\min},\ x_{\max})
$$

Inside the deadband, $|e| < a$ with $e = r - y$, the motor gets no drive and
the PID is not computed, so its integral is kept for the next move. A halt
(`stop()`, `drive()`, an endstop hold or a stall) clears it: re-arming the
PID sets its integral to the output, which a halt has zeroed.

The figure reads left to right. Outside the deadband, [PID_v1](https://github.com/br3ttb/Arduino-PID-Library)
computes once per sample time, $T_s = 0.05$ s (50 ms; PID_v1 works in
seconds). Its integral and output are
both clamped to $\pm U$, and its derivative acts on the count, not the error,
so a new target does not kick it:

$$
I_k = \mathrm{sat}_U\left(I_{k-1} + K_i T_s\, e_k\right)
$$

$$
u_k = \mathrm{sat}_U\left(K_p e_k + I_k - \frac{K_d}{T_s}\left(y_k - y_{k-1}\right)\right),
\qquad U = P_{\max} - s
$$

$U$ is $255 - 50 = 205$ with the defaults. `setPWMSkip()` and `setMaxPWM()`
both update it, in either order. If the skip is not below `maxPWM`, the PID
library ignores the new limits and $U$ keeps its last value.

PWM shaping then turns $u$ into the drive $v$. The skip is added to the
magnitude, so any nonzero output turns the motor:

$$
p = \min\left(|u| + s,\ P_{\max}\right),
\qquad
v = \begin{cases} 0 & u = 0 \\ \mathrm{sgn}(u)\, p & u \ne 0 \end{cases}
$$

A drive away from the target is dropped, since near zero error a small output
of the wrong sign, from the integral or the derivative, would otherwise
become a full kick of $s$ backwards:

$$
\mathrm{sgn}(v) \ne \mathrm{sgn}(e) \implies v = 0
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

![Block diagram of the speed loop: n* minus the estimate n̂ gives e, which passes the PI term Kp + Ki·Δt/(1 − z⁻¹) and a saturation ±L to give the trim t; the feedforward F of n* adds f, the sum saturates at ±Pmax to give pwm, which drives G(s) to the count c; the estimate 60000(1 − z⁻ᴺ)/(CPR·N·Δ) of c gives n̂. A dashed line from both saturations holds the integral.](figures/speed-loop.svg)

$F$ in the figure is the feedforward, and the block in the feedback path is
the speed estimate, a difference over the last $N$ samples. The speed is
measured once per interval $\Delta$, over the last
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
f = \mathrm{sgn}(n^{*})\, P_s + \frac{n^{*} \cdot \mathrm{CPR}}{60\, k_v}
$$

On each new sample, with $e = n^{*} - \hat n$ and $\Delta t$ the time since the
last sample in seconds, a PI trim corrects around it, bounded by $L$ from
`setTrimLimit()` (default 255):

$$
I \leftarrow \mathrm{sat}_L\left(I + K_i\, e\, \Delta t\right),
\qquad
t = \mathrm{sat}_L\left(K_p e + I\right)
$$

$$
u = \mathrm{sat}_{P_{\max}}\left(f + t\right),
\qquad
\mathit{pwm} = \mathrm{round}(u)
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

![Block diagram of open-loop drive: pwm saturates at ±Pmax and passes a switch, opened by an endstop or limit ahead of y, to give v, which drives G(s) to y.](figures/open-loop.svg)

$$
r \leftarrow y,
\qquad
v = \mathrm{sat}_{P_{\max}}(\mathit{pwm})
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

`startHoming(d, pwm, max_travel)`, progressed by `run()`. It returns false,
and does not start, for $d = 0$ or when nothing could detect the end of
travel: no endstop on side $d$ and the stall watch off. `stop()` cancels it.

![Flowchart of homing: startHoming() drives at d·p_h; if neither the endstop on side d nor the stall watch is left it brakes, not homed; if the endstop on side d is triggered, or the motor has stalled, it brakes, zeroes the encoder and is homed; else if the travel has reached max_travel it brakes, not homed; else it keeps driving.](figures/homing.svg)

The motor runs at a constant drive toward side $d = \pm 1$:

$$
v = d \cdot p_h,
\qquad
p_h = \mathrm{clamp}\left(\mathit{pwm},\ \min(s, P_{\max}),\ P_{\max}\right)
$$

Travel limits are bypassed and a latched stall is cleared at the start. A
stall during homing marks the end of travel, not a fault, and counts only
with the stall watch enabled. A `max_travel` of 0 sets no bound. On success the
encoder is zeroed there and the target becomes
$r = \mathrm{clamp}(0)$, inside the travel limits if they are set.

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

Two of the host tests in `tests/` drive a first-order model of a geared DC motor,
`tests/motor_model.h`. It is not a measured motor. It is enough to check the
loops' logic, not their tuning on real hardware.

![Block diagram of the test motor model: v passes a dead zone D and the gain Kv to give ω*, a first-order lag 1/(τs + 1) to give ω, and an integrator 1/s to give y.](figures/motor-model.svg)

$$
\omega^{*} = \mathrm{sgn}(v)\, K_v \max\left(|v| - D,\ 0\right),
\qquad
\tau\, \dot\omega = \omega^{*} - \omega,
\qquad
\dot y = \omega
$$

with $K_v = 24.3$ counts/s per PWM step, $D = 10$ and $\tau = 30$ ms, stepped
every 1 ms.

## Figures

How the figures are built: [architecture.md](architecture.md#figures).

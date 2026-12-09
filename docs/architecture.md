# Architecture

How the two classes fit together, what one pass of each `run()` does, and
which state the motor is in. [control.md](control.md) has the equations and
block diagrams of each control loop.

## Layers

The library has no pin logic. Your sketch passes `DCMotorServo` four
functions: write a signed PWM, brake, read the encoder and reset it, and
optionally endstop readers. `DCMotorServo` runs the position loop on PID_v1
and owns the protections. `DCMotorTacho` is an optional speed loop on top of
one `DCMotorServo`, and drives the motor through `drive()`.

![The layers, top to bottom: your sketch calls DCMotorTacho, the speed loop, and DCMotorServo directly. DCMotorTacho drives DCMotorServo through drive(pwm). DCMotorServo, which holds the position loop, drive(), homing and the protections, uses PID_v1 and your four functions and optional endstops, which reach the driver, motor and encoder.](figures/layers.svg)

## One pass of `DCMotorServo::run()`

Call `run()` on every pass of `loop()`. It checks homing, a latched stall, a
triggered endstop in the direction of the target and the deadband, in that
order, before it runs the PID. "Endstop ahead" means the target lies beyond
a triggered endstop: the motor is braked and the target pulled to the shaft,
$r = y$, so a later switch release cannot cause an uncommanded move. "PID and
shaping" is the [position loop](control.md#position-loop).

![One pass of run(): if homing, take a homing step. Else if a stall is latched, stay braked. Else if an endstop is ahead, brake and set r = y. Else if the error is inside the deadband, v = 0; otherwise run the PID and shaping. Both then go to motorWrite(v) and the stall watch.](figures/run.svg)

## One pass of `DCMotorTacho::run()`

Call it in place of the servo's `run()` when the motor is under speed control.
While the servo is homing or stall-latched the speed loop is held and the
servo's `run()` does the work. A target of 0 brakes, and the speed is still
measured. Otherwise a new drive is computed once every interval $\Delta$, and
the last one is driven on every pass; see the [speed loop](control.md#speed-loop).

![One pass of tacho.run(): if the servo is homing or stalled, call servo.run(). Else if the target speed is 0, brake and keep measuring. Else if the interval has elapsed, measure the speed and compute a new pwm. Then servo.drive(pwm).](figures/tacho-run.svg)

## States

What the motor is doing, and the calls that move it between states. Homing
ends homed at an endstop or a stall, or not homed after `max_travel`, on
`stop()`, or when nothing is left that could detect the end of travel.

![The states. From Holding: moveTo() to Moving, drive() to Driving, startHoming() to Homing. Moving returns to Holding when |e| < a, or goes to EndstopHold at an endstop, which returns to Holding with r = y. Driving returns on stop(). Homing returns when done. Moving and Driving go to Stalled on a stall. clearStall() returns to Moving toward the unchanged target, which is Holding at once after a stall from Driving, since drive() keeps r = y.](figures/states.svg)

## Figures

Every figure here and in [control.md](control.md) is built from a source in
`figures/src/`. The block and state diagrams are TikZ `standalone` files
sharing `dcmotorservo-fig.sty`, which also sets the colours: blue for the
control law, green for sensing, grey for a shaping nonlinearity, warm for the
motor, red for a protection. The flowcharts are Mermaid, drawn with
`mermaid.json` in the same font and colours.

`scripts/build_figures.sh [name]` builds both through PDF to the committed
SVGs, with pdflatex or `mmdc` (mermaid-cli), then `pdftocairo` from
poppler-utils, so every SVG carries its Latin Modern glyphs as outlines. The
Mermaid build needs the Latin Modern Roman font installed. Commit the source
and the SVG together. CI checks that every source has a committed SVG and
that the TikZ sources compile.

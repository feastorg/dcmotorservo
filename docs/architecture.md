# Architecture

How the two classes fit together, what `run()` does on each pass, and which
state the motor is in. [control.md](control.md) has the equations and block
diagrams of each control loop.

## Layers

The library has no pin logic. Your sketch passes four functions to
`DCMotorServo`, which runs the position loop on PID_v1 and owns the
protections. `DCMotorTacho` is an optional speed loop on top of one
`DCMotorServo`, which drives the motor through `drive()`.

```mermaid
flowchart TB
    APP["your sketch:<br/>moveTo(), setSpeedRPM(),<br/>startHoming(), run()"]
    subgraph LIB["DCMotorServo library"]
        TACHO["DCMotorTacho<br/>speed loop:<br/>feedforward + PI trim"]
        SERVO["DCMotorServo<br/>position loop, drive(),<br/>homing, stall watch,<br/>endstops, travel limits"]
        PID["PID_v1<br/>(br3ttb/PID)"]
    end
    subgraph HW["your functions"]
        W["MotorWriteFunc<br/>signed PWM"]
        B["MotorBrakeFunc"]
        R["EncoderReadFunc"]
        Z["EncoderWriteFunc"]
        E["EndstopReadFunc<br/>(optional)"]
    end
    DRV["driver IC<br/>(LMD18200, L298N, ...)<br/>motor and encoder"]

    APP -- "speed mode" --> TACHO
    APP -- "position mode,<br/>open loop, homing" --> SERVO
    TACHO -- "drive(pwm),<br/>getActualPosition()" --> SERVO
    SERVO --> PID
    SERVO --> W & B & R & Z & E
    W & B & R & Z & E --> DRV
```

## One pass of `DCMotorServo::run()`

Call `run()` on every pass of `loop()`. It checks, in this order, homing, a
latched stall, a triggered endstop and the deadband, before it runs the PID.

```mermaid
flowchart TD
    S(["loop() calls run()"]) --> H{{"homing?"}}
    H -- yes --> HM["homing step:<br/>endstop, stall<br/>or max_travel<br/>ends it, else<br/>drive at d·p_h"]
    H -- no --> ST{{"stall<br/>latched?"}}
    ST -- yes --> X1["nothing:<br/>stays braked"]
    ST -- no --> RD["y = encoder count<br/>e = r − y"]
    RD --> EN{{"target beyond<br/>a triggered<br/>endstop?"}}
    EN -- yes --> X2["brake,<br/>r = y"]
    EN -- no --> DB{{"|e| < accuracy?"}}
    DB -- yes --> X3["drive 0,<br/>PID held"]
    DB -- no --> P["PID_v1 computes u<br/>(every 50 ms)"]
    P --> SAT{{"|u| + skip<br/>≥ maxPWM?"}}
    SAT -- yes --> RI["integral = 0"]
    SAT -- no --> SH
    RI --> SH["p = min(|u| + skip,<br/>maxPWM)<br/>v = sgn(u)·p<br/>v = 0 if u = 0<br/>or v points<br/>away from r"]
    X3 --> MW
    SH --> MW["motorWrite(v)"]
    MW --> SW{{"stall watch on<br/>and v ≠ 0?"}}
    SW -- yes --> SC{{"moved ≥ m counts<br/>within T_stall?"}}
    SC -- no --> LT["brake,<br/>latch stall"]
```

## One pass of `DCMotorTacho::run()`

Call it in place of the servo's `run()` when the motor is under speed control.

```mermaid
flowchart TD
    S(["loop() calls<br/>tacho.run()"]) --> H{{"servo homing<br/>or stall<br/>latched?"}}
    H -- yes --> HR["reset I and drive,<br/>servo.run(),<br/>restart the speed window"]
    H -- no --> Z{{"target<br/>speed 0?"}}
    Z -- yes --> ZB["reset I and drive,<br/>servo.stop() brakes,<br/>keep measuring speed"]
    Z -- no --> M{{"Δ ms since<br/>last sample?"}}
    M -- yes --> U["measure n̂,<br/>update I, trim,<br/>new pwm"]
    M -- no --> D
    U --> D["servo.drive(pwm)"]
```

## States

What the motor is doing, and the calls that move it between states. Every
state that drives the motor can end in a stall when the stall watch is on.

```mermaid
stateDiagram-v2
    direction LR
    [*] --> Holding
    Holding --> Moving: moveTo() / move()<br/>outside the deadband
    Moving --> Holding: |e| < accuracy
    Moving --> EndstopHold: target beyond<br/>a triggered endstop
    EndstopHold --> Holding: r = y
    Holding --> Driving: drive(pwm) /<br/>setSpeedRPM(n ≠ 0)
    Driving --> Holding: stop() /<br/>setSpeedRPM(0)
    Holding --> Homing: startHoming()
    Moving --> Homing: startHoming()
    Homing --> Holding: endstop or stall<br/>(homed, y = 0)
    Homing --> Holding: max_travel or stop()<br/>(not homed)
    Moving --> Stalled: no movement<br/>for T_stall
    Driving --> Stalled: no movement<br/>for T_stall
    Stalled --> Holding: clearStall()
```

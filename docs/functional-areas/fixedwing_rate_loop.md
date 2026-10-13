---
title: Fixed-wing rate PID loop — signal flow and units
page_id: fixedwing_rate_loop
---

# Fixed-wing rate PID loop

Traced from source for the **bolt** platform as configured by the glider ground
station (`gui_GliderControlTest.py`). Every line is annotated with its physical
unit, because four different unit systems meet in this loop and the sign
conventions are not obvious.

## 0. Executive summary

* The **attitude (outer) loop is bypassed entirely.** The GUI forces
  `flightmode.stabMode{Roll,Pitch,Yaw} = 0` (RATE), so this is a pure
  single-loop rate controller. `pidRoll`/`pidPitch`/`pidYaw` still run, but
  their outputs are discarded and the PIDs are reset every tick.
* **Feedforward acts on the setpoint, not the error** (`outFF = kff * desired`).
  With the current gains it is the *dominant* term — roughly 4x the
  proportional term at full stick.
* **The total PID output clamp is disabled** (`DEFAULT_PID_OUTPUT_LIMIT = 0.0`).
  The only limit is the `int16` saturation at ±32767.
* There are **three independent sign flips** between gyro and servo horn
  (measurement negate, post-PID negate, mixer sign), plus a per-channel invert.
* The surfaces are driven as **standard 1.0–2.0 ms servo PWM at 50 Hz**.

---

## 1. Main block diagram

```
                                                                   ATTITUDE_RATE = 500 Hz   (dt = 2.000 ms)
                                                                   inside RATE_MAIN_LOOP = 1000 Hz
 ┌──────────────┐
 │ Ground       │  send_setpoint(r, p, y, thrust=10001)
 │ station      │───────────────────── CRTP port 3 (RPYT), 3x float32 ─────────────┐
 │ (Qt GUI)     │  [deg/s]  limits ±25 deg/s                                       │
 └──────────────┘                                                                  │
                                                                                   v
                                                        ┌────────────────────────────────────────┐
                                                        │ crtp_commander_rpyt.c                  │
                                                        │ stabMode{Roll,Pitch,Yaw} = RATE (0)    │
                                                        │  => setpoint->mode.* = modeVelocity    │
                                                        └────────────────────────────────────────┘
                                                                                   │ setpoint->attitudeRate.{roll,pitch,yaw}
                                                                                   │ [deg/s]
                                                                                   v
                                     ┌───────────────────────────────────────────────────────────────┐
                                     │ controller_pid.c : controllerPid()                            │
                                     │                                                               │
                                     │  attitudeControllerCorrectAttitudePID(...)   <-- OUTER LOOP   │
                                     │        │                                        RUNS BUT ITS  │
                                     │        └─> rateDesired.{roll,pitch}  ──X  OVERWRITTEN (L114-121)
                                     │            rateDesired.yaw           ──X  OVERWRITTEN (L122)  │
                                     │                                          + PIDs reset         │
                                     └───────────────────────────────────────────────────────────────┘
                                                                                   │
                                                          rateDesired.{roll,pitch,yaw}  [deg/s]
                                                                                   │
        ══════════════════════════════════════════════════════════════════════════ v ═══════════════════
                    RATE PID — one identical instance per axis (pidRollRate / pidPitchRate / pidYawRate)
        ═══════════════════════════════════════════════════════════════════════════════════════════════

   r(t) = desired                                                                       ┌──────────────┐
   [deg/s]  ────────────────────────────────────────────────────────────────────────────>│ kff          │──┐
        │                                                                                │ [cnt/(deg/s)]│  │
        │                                                                                └──────────────┘  │
        │                                                                                   outFF [cnt]    │
        │                                                                                                  │
        │         e(t)                          ┌──────────────┐                                           │
        │      ┌──────> [deg/s] ───────────────>│ kp           │──────────────────────────────────────────┐ │
        v      │                                │ [cnt/(deg/s)]│                        outP [cnt]        │ │
      ┌───┐    │                                └──────────────┘                                          │ │
      │ + │────┤                                                                                          │ │
      │ − │    │        ┌───────────────┐       ┌──────────────┐                                          │ │
      └───┘    └───────>│  ∫ · dt       │──────>│ ki           │──────────────────────────────────────┐   │ │
        ^               │  clamp ±iLim  │       │ [cnt/deg]    │            outI [cnt]                │   │ │
        │               └───────────────┘       └──────────────┘                                      │   │ │
        │                 integ [deg]                                                                │   │ │
        │  y(t) = measured                                                                            v   v v
        │  [deg/s]                                                                                  ┌─────────┐
        ├──────────────> ┌──────────────────┐   ┌──────────────┐   ┌──────────────┐                  │    Σ    │
        │                │ −(y[n] − y[n−1]) │──>│  1/dt        │──>│ lpf2p (opt)  │──> ┌──────┐      └─────────┘
        │                │  DERIV ON MEAS.  │   │ [deg/s²]     │   │ cutoff 30 Hz │    │ kd   │───────────^│
        │                └──────────────────┘   └──────────────┘   └──────────────┘    │[cnt·s│  outD [cnt] │
        │                  (no derivative kick)                                        │/deg] │            │
        │                                                                              └──────┘            │
        │                                                                                                  │
        │                                                                                                  v
        │                                                                                    ┌───────────────────────────┐
        │                                                                                    │ constrain(±outputLimit)   │
        │                                                                                    │ outputLimit = 0 => OFF    │
        │                                                                                    └───────────────────────────┘
        │                                                                                                  │
        │                                                                                                  v
        │                                                                                    ┌───────────────────────────┐
        │                                                                                    │ saturateSignedInt16()     │
        │                                                                                    │      ±32767 [cnt]         │
        │                                                                                    └───────────────────────────┘
        │                                                                                                  │
        │                                                                          control->{roll,pitch,yaw}│ [cnt] int16
   ┌────┴─────────────────────────┐                                                                        │
   │ sensors->gyro  [deg/s]       │                                              control->yaw = −control->yaw  (L133)
   │  roll  =  +gyro.x            │                                                                        │
   │  pitch =  −gyro.y   <-- NEG  │                                                                        │
   │  yaw   =  +gyro.z            │                                                                        │
   │ (BMI088, 1 kHz, deg/s)       │                                                                        │
   └──────────────────────────────┘                                                                        │
        ═══════════════════════════════════════════════════════════════════════════════════════════════════ v ══
                                          SERVO MIXER  (stabilizer.c :: channelServoPwm / toServoPwm)
        ═════════════════════════════════════════════════════════════════════════════════════════════════════

    for each output channel M1..M4:
        surface = fwSurfMap.m<n>Surf     0 = unused -> hold 32767      1 = roll/aileron
                                         2 = pitch/elevator            3 = yaw/rudder
        axisSign = fwServo.{roll,pitch,yaw}Sign          (defaults: roll −1, pitch −1, yaw +1)
        if fwSurfMap.m<n>Inv:  axisSign = −axisSign

        ┌──────────────────────────────────────────────────────────┐
        │  pwm = trim<Axis>  +  axisSign · control-><axis>          │   [cnt]
        │  clamp 0 .. 65535                                        │
        └──────────────────────────────────────────────────────────┘
                 ^
                 └── stabilizer.trim{Roll,Pitch,Yaw}  [cnt]  PARAM_PERSISTENT
                     32767 = mechanical centre

                              │ motorPwm.motors.m1..m4  [cnt] 0..65535
                              v
        ┌──────────────────────────────────────────────────────────┐
        │  actuator LPF  (optional, stabilizer.c setMotorRatios)   │
        │  lpf2p @ 1000 Hz, fwActLpf.cutoffHz                      │
        │  fwActLpf.enable = 0 in current config  => BYPASSED      │
        └──────────────────────────────────────────────────────────┘
                              │
                              v
        ┌──────────────────────────────────────────────────────────┐
        │ motorsSetRatio -> motorsBLConv16ToBits                   │
        │   pulse = 1.000 ms + (cnt / 65535) · 1.000 ms            │
        │   BLMC_PERIOD = 0.02 s  => 50 Hz frame                   │
        └──────────────────────────────────────────────────────────┘
                              │
                              v
                    SERVO PULSE  1.000 – 2.000 ms @ 50 Hz
                    32767 cnt  ->  1.500 ms  (centre)
                              │
                              v
                    ┌───────────────────┐
                    │  control surface  │  mechanical deflection [deg]
                    │  deflection       │  (set by servo travel + linkage)
                    └───────────────────┘
                              │
                              v
                    ┌───────────────────┐
                    │  AIRFRAME         │  aero moment -> body rate
                    │  (plant)          │
                    └───────────────────┘
                              │
                              └────────> back to gyro (loop closed)
```

## 2. Mermaid version (renders in VS Code / GitHub)

```mermaid
flowchart LR
    GUI["Ground station<br/>±25 deg/s"] -->|"CRTP RPYT<br/>[deg/s]"| CMD["crtp_commander_rpyt<br/>stabMode = RATE"]
    CMD -->|"setpoint.attitudeRate<br/>[deg/s]"| OW{{"rateDesired<br/>(outer loop overwritten)"}}
    OW -->|"r [deg/s]"| SUM(("Σ<br/>e = r − y"))
    OW -->|"r [deg/s]"| KFF["kff<br/>cnt/(deg/s)"]
    SUM -->|"e [deg/s]"| KP["kp<br/>cnt/(deg/s)"]
    SUM -->|"e [deg/s]"| INT["∫dt, clamp ±iLimit<br/>[deg]"]
    INT --> KI["ki<br/>cnt/deg"]
    GYRO["BMI088 gyro<br/>roll +gx / pitch −gy / yaw +gz<br/>[deg/s]"] -->|"y [deg/s]"| SUM
    GYRO -->|"y [deg/s]"| DER["−Δy/dt<br/>deriv on measurement<br/>[deg/s²]"]
    DER --> LPF["lpf2p (opt)"] --> KD["kd<br/>cnt·s/deg"]
    KP --> ADD(("Σ"))
    KI --> ADD
    KD --> ADD
    KFF --> ADD
    ADD -->|"[cnt]"| SAT["outputLimit = 0 (off)<br/>int16 sat ±32767"]
    SAT -->|"control.roll/pitch/yaw [cnt]<br/>yaw negated"| MIX["Mixer<br/>pwm = trim + sign·cmd<br/>clamp 0..65535"]
    TRIM["stabilizer.trim*<br/>32767 = centre"] --> MIX
    MIX --> ALPF["actuator LPF<br/>(disabled)"]
    ALPF --> PWM["1.000–2.000 ms<br/>@ 50 Hz"]
    PWM --> SURF["surface deflection [deg]"]
    SURF --> PLANT["airframe"]
    PLANT -->|"body rate"| GYRO
```

## 3. Signals and units

| Signal | Source | Unit | Notes |
|---|---|---|---|
| stick command | GUI | deg/s | clamped to ±25 (`*_rate_limit`) |
| `setpoint->attitudeRate.*` | `crtp_commander_rpyt.c` | deg/s | `modeVelocity` because stabMode = RATE |
| `rateDesired.*` | `controller_pid.c` | deg/s | outer loop output discarded |
| `sensors->gyro.{x,y,z}` | BMI088 | deg/s | `stabilizer_types.h:167` |
| `pid->error` | `pid.c:62` | deg/s | `desired − measured` |
| `pid->integ` | `pid.c:108` | deg | `Σ error·dt`, clamped ±iLimit |
| `pid->deriv` | `pid.c:94-100` | deg/s² | on **measurement**, negated |
| `outP,outI,outD,outFF` | `pid.c` | PWM counts | summed additively |
| `control->{roll,pitch,yaw}` | `attitude_pid_controller.c` | PWM counts, int16 | ±32767 |
| `motorPwm.motors.m*` | `stabilizer.c` | PWM counts | 0..65535 |
| servo pulse | `motors.c` | ms | 1.000–2.000 @ 50 Hz |

### Gain units

Because the output is PWM counts and the input is deg/s:

| Gain | Unit | Meaning |
|---|---|---|
| `kp` | counts / (deg/s) | |
| `ki` | counts / deg | integral of deg/s is deg |
| `kd` | counts·s / deg | |
| `kff` | counts / (deg/s) | same as kp, but multiplies the **setpoint** |

Useful conversion: **1 count = 1000 µs / 65535 = 0.01526 µs**, so
**±32767 counts = ±500 µs** of pulse width.

## 4. The math, block by block

From `src/utils/src/pid.c`:

```
e[n]     = r[n] − y[n]                               [deg/s]
outP     = kp · e[n]                                 [cnt]
Δ        = −(y[n] − y[n−1])                          [deg/s]   <- measurement, negated
deriv    = lpf2p( Δ / dt )                           [deg/s²]
outD     = kd · deriv                                [cnt]
integ   += e[n] · dt      clamp ±iLimit              [deg]
outI     = ki · integ                                [cnt]
outFF    = kff · r[n]                                [cnt]     <- SETPOINT, not error
u[n]     = outP + outD + outI + outFF                [cnt]
u[n]     = constrain(u, ±outputLimit)   (skipped, outputLimit == 0)
u[n]     = saturateSignedInt16(u)                    ±32767
```

Then `stabilizer.c`:

```
pwm = clamp( trim + axisSign · u , 0, 65535 )        [cnt]
pulse_ms = 1.000 + pwm/65535                          [ms]
```

## 5. Default / current gains

`src/platform/interface/platform_defaults_bolt.h` (rate loop, `dt = 0.002 s`):

| Axis | kp | ki | kd | kff | iLimit |
|---|---|---|---|---|---|
| roll rate | **−100.0** | 25.0 | 0.0 | 0.0 | 33.3 |
| pitch rate | **−200.0** | 25.0 | 0.0 | 0.0 | 33.3 |
| yaw rate | +100.0 | 25.0 | 0.0 | 0.0 | 166.7 |

The negative roll/pitch `kp` in the platform header is intentional: it absorbs
one of the sign flips in the surface linkage. All `pid_rate.*` params are
`PARAM_PERSISTENT`, so the **flash value overrides this header** — read them
back from the deck, do not trust the source defaults.

Currently tuned values (`glider_pid_defaults.json`), note the sign is now
positive and the sign flip is carried by `fwServo.*Sign = −1` instead:

| Axis | kp | ki | kd | kff |
|---|---|---|---|---|
| pitch | 175.0 | 0.0 | 0.0 | **675.0** |
| yaw | 200.0 | 0.0 | 0.0 | **600.0** |
| roll | 75.0 | 0.0 | 0.0 | **600.0** |

## 6. Worked example — full pitch stick, aircraft not yet responding

Command 25 deg/s, gyro still reading 0, `trimPitch = 30000`, `surfM* = 2`,
`servoPitchSign = −1`:

```
r      = +25.0 deg/s          y = 0.0 deg/s          e = +25.0 deg/s
outFF  = 675 · 25.0  = 16875 cnt      <-- 79 % of the total
outP   = 175 · 25.0  =  4375 cnt      <-- 21 %
outI   = 0 (ki = 0)          outD = 0 (kd = 0)
u      = 21250 cnt            (no saturation; limit is ±32767)

pwm    = 30000 + (−1)(21250) = 8750 cnt
pulse  = 1.000 + 8750/65535  = 1.134 ms
centre = 1.000 + 30000/65535 = 1.458 ms
                                 -> −324 µs from trim, ~65 % of one-side travel
```

Two things fall out of this:

* **Feedforward dominates.** At full stick it contributes 4x the proportional
  term. The loop behaves mostly like a direct stick-to-surface mixer with a
  rate-damping correction layered on, which is a reasonable architecture for a
  glider but means `kff` — not `kp` — sets the control authority you feel.
* **kff cannot saturate at the current stick limits.** `32767 / 675 = 48.5 deg/s`
  is needed to saturate, and the GUI clamps at 25 deg/s. Raising
  `pitch_rate_limit` above ~48 deg/s would start clipping the FF path.

## 7. Counts -> pulse width -> normalised deflection, in depth

### 7.1 The two PWM channels have swapped names

`motors.h:59-87` defines two sets of macros under
`CONFIG_MOTORS_ESC_PROTOCOL_ONESHOT125`, and **the names are deliberately
crossed over.** The comments in the header say so:

| Macro family | Header comment | Actually drives | Frame | Pulse range |
|---|---|---|---|---|
| `MOTORS_BL_PWM_*` | *"naming kept for Motor but values are for servo"* | **M1-M4 control surfaces** | 50 Hz | 1000-2000 µs |
| `SERVO_BL_PWM_*` | *"naming kept for Servo but values are for Motor"* | **propulsion ESC** | 2000 Hz | 125-250 µs |

So `MOTORS_*` is the servo path and `SERVO_*` is the ESC path. Read them
backwards or nothing makes sense.

### 7.2 The exact chain for a control surface

```
control->pitch  [int16 counts, ±32767]
      │
      │  pwm = clamp(trim + axisSign·cmd, 0, 65535)        stabilizer.c:336-349
      v
motorPwm.motors.mN  [uint16 counts, 0..65535]
      │
      │  CCR = CNT_FOR_HIGH + (cnt · CNT_FOR_HIGH)/65535   motors.c:106-109
      │      = 3230 + (cnt · 3230)/65535                   <-- INTEGER DIVISION
      v
timer compare register  [3230 .. 6460 ticks]
      │
      │  tick = PRESCALE_RAW / TIM_CLOCK_HZ = 26/84e6 = 309.5238 ns
      v
pulse width  [999.762 .. 1999.524 µs]   frame = 64615 ticks = 19.99993 ms = 50.000 Hz
```

Computed from the macros exactly as the compiler evaluates them (note
`TIM_CLOCK_HZ/0xFFFF` is *integer* division, giving 1281, then
`1281·0.02 + 1 = 26.62` truncates to **26**):

| | value |
|---|---|
| `MOTORS_BL_PWM_PRESCALE_RAW` | 26 (prescaler register = 25) |
| timer tick | 309.5238 ns |
| `CNT_FOR_PERIOD` | 64615 ticks -> 19.9999 ms -> **50.000 Hz** |
| `CNT_FOR_HIGH` | 3230 ticks -> **999.762 µs** |

### 7.3 One count is *not* the resolution

The count is 16-bit but the timer only has **3231 distinct compare values**
between the 1 ms and 2 ms endpoints:

```
CCR spans 3230 .. 6460          =>  3231 distinct pulse widths
65536 counts / 3231 steps       =>  20.284 counts per real step
effective resolution            =>  11.66 bits, not 16
one real step                   =>  0.3095 µs
```

Demonstrated — counts 0 through 20 all produce the identical pulse:

| count | CCR | pulse (µs) | normalised |
|---|---|---|---|
| 0 | 3230 | 999.762 | −1.0000 |
| 1 | 3230 | 999.762 | −1.0000 |
| 20 | 3230 | 999.762 | −0.9994 |
| **21** | **3231** | **1000.071** | −0.9994 |
| 8192 | 3633 | 1124.500 | −0.7500 |
| 16384 | 4037 | 1249.548 | −0.5000 |
| 30000 | 4708 | 1457.238 | −0.0844 |
| 32767 | 4844 | 1499.333 | 0.0000 |
| 49151 | 5652 | 1749.429 | +0.5000 |
| 65535 | 6460 | 1999.524 | +1.0000 |

So the often-quoted "1 count = 0.01526 µs" is the *nominal* scale factor, not an
achievable step. Nothing moves until ~20 counts have accumulated.

Practical consequence, using the current gains — the error needed to move the
surface by one real step:

```
kp  = 175 cnt/(deg/s)   ->  20.284/175 = 0.116 deg/s of error
kff = 675 cnt/(deg/s)   ->  20.284/675 = 0.030 deg/s of stick
```

Both far below gyro noise, so the quantisation is not a practical deadband.
It would start to matter if `kp` dropped below about 20.

### 7.4 Normalised deflection, −1 to +1

Define the natural normalisation against the int16 saturation:

```
u = control-><axis> / 32767          u ∈ [−1, +1]
```

Then, folding in the mixer and the timer:

```
pwm      = trim + axisSign · 32767 · u
pulse_µs = 999.762 · (1 + pwm/65535)
```

**With `trim = 32767` (mechanical centre)** this collapses to a clean symmetric
form:

```
pulse_µs ≈ 1499.6 + 499.9 · axisSign · u
```

| u | pulse | meaning |
|---|---|---|
| −1 | 999.8 µs | full one way |
| 0 | 1499.3 µs | centre |
| +1 | 1999.5 µs | full the other way |

Converting to mechanical angle needs the servo's own travel spec, which the
firmware does not know. For a typical analogue servo at 120° over the
1000-2000 µs span:

```
1 real timer step   = 0.3095 µs  ->  0.037 ° of servo arm
full ±1 command     = ±500 µs    ->  ±60 °
```

### 7.5 Your non-centre trim costs authority on one side

`stabilizer.trimPitch = 30000`, not 32767. That is 1457.238 µs — an offset of
**−42.1 µs** from centre, which is the point of a trim. But the command range
is still ±32767, and the mixer clamps at 0:

```
servoPitchSign = −1   ->   pwm = 30000 − cmd
cmd = +30000  ->  pwm = 0        (pulse floors at 999.762 µs)
cmd = +32767  ->  pwm = −2767    ->  CLAMPED to 0
```

So positive pitch authority runs out at `u = 30000/32767 = +0.9156`, while
negative pitch still has full travel to `pwm = 62767`. **8.4 % of one-sided
authority is unreachable.**

Is that reachable in flight? With `kff = 675`, `kp = 175`, stick limit 25 deg/s:

```
worst case needs   675·25 + 175·e  >  30000
                   e > (30000 − 16875)/175 = 75 deg/s of rate error
```

You would need the airframe rotating at −50 deg/s while commanding +25 deg/s.
Unlikely in a trimmed glide, plausible in a botched launch or a stall break —
which is exactly when you least want asymmetric elevator authority. Worth
knowing rather than acting on.

### 7.6 The propulsion ESC uses completely different numbers

The same `motorsBLConv16ToBits` *shape* appears in `servo.c:63-66` but with the
`SERVO_*` macros, giving a genuine OneShot125 signal:

| | value |
|---|---|
| prescaler | `PRESCALE_RAW = 1` (register = 0), tick = 11.9048 ns |
| frame | 42000 ticks = 500.000 µs = **2000 Hz** |
| pulse | `0 -> 125.000 µs`, `32767 -> 187.488 µs`, `65535 -> 250.000 µs` |
| resolution | 10501 steps = **13.36 bits** |

`throttle = 0` maps to a 125 µs pulse, not zero output — 125 µs is OneShot125's
*idle*, i.e. "armed, zero throttle."

Note also that `servo_MIN_us` (125) and `servo_MAX_us` (250) are **dead
variables**: the code that used them is commented out at `servo.c:223-225`, and
`servoSetAngle` passes the raw count straight through. They are still exposed as
`PARAM_PERSISTENT` params (`servoMINus`, `servoMAXus`), so writing them appears
to work and changes nothing. Only `servo_range` has an effect, and only as an
upper clamp via `saturateAngle`.

### 7.7 Summary table

| Quantity | Control surfaces (M1-M4) | Propulsion ESC |
|---|---|---|
| Frame rate | 50.000 Hz (20.0 ms) | 2000 Hz (500 µs) |
| Pulse range | 999.762 – 1999.524 µs | 125.000 – 250.000 µs |
| Timer tick | 309.5238 ns | 11.9048 ns |
| Distinct steps | 3231 (11.66 bits) | 10501 (13.36 bits) |
| Counts per real step | 20.284 | 6.24 |
| µs per real step | 0.3095 | 0.0119 |
| Centre / idle | 32767 cnt = 1499.333 µs | 0 cnt = 125 µs |
| Driven by | rate PID via mixer | `servo.servoAngle` param or fast stream |

## 8. Gotchas found while tracing

1. **The outer attitude loop is dead code in this configuration.** It is
   computed every tick at 500 Hz and then discarded. `rateDesired.yaw` is
   overwritten *unconditionally* (`controller_pid.c:122`), so the yaw attitude
   PID can never contribute even if `stabModeYaw` were set to ANGLE.
2. **`DEFAULT_PID_OUTPUT_LIMIT = 0.0` disables the output clamp**, because
   `pid.c:137` guards on `outputLimit != 0`. The effective limit is the int16
   saturation. Setting it to a nonzero value would *enable* a tighter limit —
   the opposite of what the name suggests.
3. **Three sign inversions in series.** Pitch measurement is negated at
   `controller_pid.c:126` (`-sensors->gyro.y`); yaw command is negated
   *after* the PID at `controller_pid.c:133`; the mixer applies
   `fwServo.*Sign`. Plus per-channel `fwSurfMap.m*Inv`. A surface moving the wrong way
   can be fixed in four different places — pick one convention and stay there.
4. **Feedforward is on the setpoint.** `outFF = kff · desired` bypasses the
   error junction completely, so it is open-loop authority. It does not
   stabilise anything; it only makes the stick feel direct.
5. **The derivative is on the measurement and pre-negated**, so `kd` should be
   positive for damping — the sign is already handled in `pid.c:82`.
6. **50 Hz servo frame.** `BLMC_PERIOD = 0.02` means a 20 ms update period on
   the surfaces, even though the rate PID runs at 500 Hz. The loop's effective
   actuator bandwidth is set by the servo frame and the servo's own slew, not
   by the PID rate.

# embedded-pid-rs

A `no_std` PID controller in Q16.16 fixed-point arithmetic, paired with a
voltage-regulator simulation harness.  Built as a portfolio project to
demonstrate embedded Rust fundamentals applicable to AI silicon firmware.

---

## Why this exists

The job description asks for embedded Rust, RTOS primitives, and firmware
experience close to hardware.  This project hits all three:

| Concept | Where it appears |
|---|---|
| `no_std` / bare-metal crate | `pid-core` compiles with zero OS dependencies |
| Fixed-point arithmetic | Q16.16 `Fixed` type replaces all floats in the controller |
| Anti-windup | Integral clamping — essential on actuator-saturated loops |
| RTOS task model | Sim ticks mimic a periodic task with separate plant sub-stepping |
| Voltage-regulator domain | Boost converter topology from real power-electronics work |
| Step response analysis | Settling time, overshoot, Q16.16 dead-zone artefact |

---

## Project layout

```
pid-core/       no_std library — Fixed type + Pid struct
  src/lib.rs
sim/            std simulation harness
  src/main.rs   Boost-converter plant model + control loop → CSV
plot.py         Matplotlib step-response plot
```

---

## Quick start

```bash
# Run all tests
cargo test

# Run simulation, save CSV, plot
cargo run -p sim > step_response.csv
python3 plot.py step_response.csv
```

Requires Rust stable ≥ 1.65 and Python 3 with `matplotlib`.

---

## pid-core: design decisions

### Fixed-point format — Q16.16

Every value is a signed 32-bit integer where the real number equals
`raw / 65 536`.  Range ≈ ±32 767.999.

Multiplication uses a 64-bit intermediate to avoid overflow:

```rust
pub fn mul(self, rhs: Self) -> Self {
    Self(((self.0 as i64 * rhs.0 as i64) >> 16) as i32)
}
```

No `std`, no `alloc`, no floats — the entire controller state is 11 × `i32`.

### Derivative pre-scaling

Rather than storing `kd` and computing `kd * (Δe / dt)` each tick (which
requires a runtime division), the constructor precomputes `kd / dt`:

```
kd_per_dt = (kd_raw × 65 536) / dt_raw         [Q16.16]
```

This avoids both runtime division and the overflow that would occur if `inv_dt`
were stored in Q16.16 for very small `dt` values (e.g. 10 µs → raw = 1,
`1/dt` = 100 000 which exceeds i32 range).

### Anti-windup

The integral accumulator is clamped to a constructor-supplied `[min, max]`
range every tick, before the P + I + D sum is formed.  This is the simplest
effective strategy for systems with hard actuator limits (e.g. duty cycle
cannot exceed 100 %).

### Q16.16 dead zone (steady-state error)

With `dt = 1 ms` and gains tuned for this plant, the minimum detectable error
that advances the integrator is:

```
error_min = 1 LSB / (ki × dt) ≈ 1/65 536 / (50 × 0.001) ≈ 0.3 mV
```

However, the *integral increment* per tick is `error × dt` as a Q16.16 multiply.
When `error_raw × dt_raw < 65 536` the increment rounds to zero.  For
`dt_raw = 66` (representing 1 ms), the threshold is `error_raw > 992`,
i.e. `error_v > 15 mV`.

This explains the observed 7.9 mV residual at 15 V (0.05 %).  Fixes in order
of increasing complexity: widen the integral accumulator to `i64`, use a higher
`dt` resolution, or apply integrator dithering.

---

## Simulation: plant model

The sim uses a linearised first-order small-signal model of the boost
converter's output voltage:

```
dV_out/dt = (G_dc · D − V_out) / τ
```

| Parameter | Value | Notes |
|---|---|---|
| `G_dc` | 20 V | Effective DC gain from duty to voltage |
| `τ` | 5 ms | Output-voltage time constant |
| `dt_ctrl` | 1 ms | PID sample period (1 kHz) |
| `dt_plant` | 0.1 ms | Plant sub-step (10× finer for smooth plots) |

The full nonlinear boost converter is a second-order underdamped plant
(f₀ ≈ 663 Hz, Q ≈ 2.1) with a right-half-plane zero that limits achievable
bandwidth.  A production controller would add a notch filter or switch to
current-mode control to tame the resonance; the linearised model faithfully
captures the regulated voltage dynamics.

### Step response (12 V → 15 V at t = 50 ms)

```
Pre-step:  11.997 V  (−0.03 % error, limited by Q16.16 dead zone)
Overshoot: ~15.75 V  (~5 %)
Settling:  ~110 ms   (to within 1 % of 15 V)
SS error:   7.9 mV   (Q16.16 integral dead zone, 0.05 %)
```

---

## Control loop — embedded analogy

```
┌──────────────────────────────────────────────────────────┐
│  RTOS task  @ 1 kHz                                      │
│                                                          │
│  v_meas ← ADC sample        (f64 → Fixed boundary)      │
│  duty   ← pid.update(v_meas) (entirely Q16.16 Fixed)    │
│  PWM    ← duty              (Fixed → peripheral register)│
└──────────────────────────────────────────────────────────┘
         ↕  10× sub-steps (continuous plant)
┌──────────────────────────────────────────────────────────┐
│  Physical plant (boost converter / RC model)             │
└──────────────────────────────────────────────────────────┘
```

In firmware, `pid.update()` would be called from an interrupt handler or a
high-priority RTOS task.  The `Pid` struct is `Send` + `Sync`-friendly
(plain data, no interior mutability) and fits in a few cache lines.

---

## Running the tests

```
cargo test
```

Seven unit tests exercise:
- Q16.16 multiply precision and clamp
- Pure-P, pure-I, and combined behaviour
- Anti-windup saturation
- Zero-error identity
- Derivative sign and magnitude

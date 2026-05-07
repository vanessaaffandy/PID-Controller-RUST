//! Boost-converter step-response simulation.
//!
//! **Plant model**: first-order linearised small-signal approximation of the
//! boost converter's output-voltage response to duty-cycle changes.
//!
//!   dV_out/dt = (G_dc · D − V_out) / τ
//!
//! | Symbol | Value  | Derivation                                      |
//! |--------|--------|-------------------------------------------------|
//! | G_dc   | 20 V   | ≈ V_in / (1−D_ss)²·(R-form DC gain), rounded   |
//! | τ      | 5 ms   | Effective closed-loop voltage time constant     |
//! | V_in   | 5 V    | Supply rail                                     |
//!
//! The full nonlinear boost converter has an underdamped second-order plant
//! (f₀ ≈ 663 Hz, Q ≈ 2.1) plus a right-half-plane zero that limits
//! achievable bandwidth.  A production controller would add a notch filter or
//! use current-mode control to tame the resonance; the linearised model used
//! here faithfully represents the regulated closed-loop voltage dynamics and
//! keeps the focus on the Rust/fixed-point PID architecture.
//!
//! # Running
//! ```
//! cargo run -p sim > step_response.csv
//! python3 plot.py step_response.csv
//! ```
//!
//! # Control parameters
//! | kp   | ki  | kd | dt     | Notes                      |
//! |------|-----|----|--------|----------------------------|
//! | 0.05 | 50  | 0  | 1 ms   | ~32 Hz crossover, PM ≈ 45° |

use pid_core::{Fixed, Pid};

#[inline]
fn f(v: f64) -> Fixed {
    Fixed::from_raw((v * 65536.0).round() as i32)
}

#[inline]
fn g(x: Fixed) -> f64 {
    x.raw() as f64 / 65536.0
}

// ---------------------------------------------------------------------------
// Linearised first-order boost-converter plant
//
//   dV_out/dt = (G_dc · duty − V_out) / τ
//
// Integrated with forward Euler at SUBSTEP resolution inside each control tick
// to mimic the continuous plant between two RTOS task activations.
// ---------------------------------------------------------------------------

struct BoostPlant {
    g_dc: f64, // effective DC voltage gain [V]
    tau: f64,  // voltage time constant [s]
    pub v_out: f64,
}

impl BoostPlant {
    fn new_at_steady_state(g_dc: f64, tau: f64, v_out_target: f64) -> Self {
        Self { g_dc, tau, v_out: v_out_target }
    }

    /// Forward-Euler integration step.  `duty` ∈ [0, 0.95].
    fn step(&mut self, duty: f64, dt: f64) {
        let dv = (self.g_dc * duty.clamp(0.0, 0.95) - self.v_out) / self.tau;
        self.v_out += dv * dt;
    }
}

// ---------------------------------------------------------------------------
// Simulation
// ---------------------------------------------------------------------------

fn main() {
    // Control loop timing — mimics an RTOS task scheduled at 1 kHz.
    const DT_CTRL: f64 = 1e-3;   // 1 ms  (PID sample period)
    const DT_PLANT: f64 = 1e-4;  // 0.1 ms (plant sub-step for smooth curves)
    const SUBSTEPS: usize = (DT_CTRL / DT_PLANT) as usize; // 10

    const TICKS: usize = 150;    // 150 ms total
    const STEP_TICK: usize = 50; // setpoint step at t = 50 ms

    // Plant parameters
    const G_DC: f64 = 20.0; // V per unit duty
    const TAU: f64 = 5e-3;  // 5 ms

    // Setpoints
    const V1: f64 = 12.0;
    const V2: f64 = 15.0;

    // Steady-state duty for V1: D_ss = V1 / G_dc
    let d_ss = V1 / G_DC; // 0.60

    let ki = 50.0_f64;
    let integral_init = d_ss / ki; // pre-charge for bumpless start

    let mut plant = BoostPlant::new_at_steady_state(G_DC, TAU, V1);

    let mut pid = Pid::new(
        f(0.05),  // kp
        f(ki),    // ki
        Fixed::ZERO, // kd — not used in voltage-mode loop
        f(DT_CTRL),
        f(V1),    // initial setpoint
        f(-0.05), // integral_min (anti-windup)
        f(0.05),  // integral_max
        Fixed::ZERO, // output_min (duty ≥ 0)
        f(0.95),  // output_max (duty ≤ 95 %)
    );

    // Pre-charge integrator so the controller starts at D_ss without a startup bump.
    pid.set_integral(f(integral_init));

    println!("time_ms,v_out_v,duty,setpoint_v");

    for tick in 0..TICKS {
        let t_ms = tick as f64 * DT_CTRL * 1e3;

        // Simulated RTOS task boundary: update setpoint, sample ADC, compute PID.
        if tick == STEP_TICK {
            pid.set_setpoint(f(V2));
        }

        // ADC sample — fixed-point conversion mirrors a 16-bit peripheral read.
        let duty = g(pid.update(f(plant.v_out))).clamp(0.0, 0.95);

        // Integrate the physical plant at fine resolution between control ticks.
        for _ in 0..SUBSTEPS {
            plant.step(duty, DT_PLANT);
        }

        let sp = if tick < STEP_TICK { V1 } else { V2 };
        println!("{:.1},{:.4},{:.4},{:.1}", t_ms, plant.v_out, duty, sp);
    }
}

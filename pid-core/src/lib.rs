//! Bare-metal PID controller in Q16.16 fixed-point arithmetic.
//!
//! Compiles with `#![no_std]` — no heap, no floats, no OS.
//! Drop this crate directly into a Cortex-M / RISC-V firmware image.
//!
//! # Fixed-point format
//! Every [`Fixed`] value stores a signed Q16.16 number: the raw `i32`
//! divided by 65 536 gives the real value.  Range ≈ ±32 767.999.
//!
//! # Derivative implementation note
//! The controller stores `kd / dt` precomputed at construction time.
//! This avoids a runtime division and keeps the derivative term well-scaled
//! even when `dt` is very small (e.g. 1 µs loops would overflow a naïve
//! `inv_dt` representation in Q16.16).
#![no_std]

const FRAC: u32 = 16;
const SCALE: i64 = 1 << FRAC; // 65 536

// ---------------------------------------------------------------------------
// Fixed-point type
// ---------------------------------------------------------------------------

/// Signed Q16.16 fixed-point number.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct Fixed(i32);

impl Fixed {
    pub const ZERO: Self = Self(0);
    pub const ONE: Self = Self(1 << FRAC);

    /// Construct from a whole integer.
    #[inline]
    pub const fn from_int(n: i32) -> Self {
        Self(n << FRAC)
    }

    /// Construct from raw Q16.16 bits (e.g. from a register or lookup table).
    #[inline]
    pub const fn from_raw(raw: i32) -> Self {
        Self(raw)
    }

    /// Return the raw Q16.16 bits.
    #[inline]
    pub const fn raw(self) -> i32 {
        self.0
    }

    /// Truncate to integer part (toward zero).
    #[inline]
    pub const fn to_int(self) -> i32 {
        self.0 >> FRAC
    }

    /// Multiply two Q16.16 values via 64-bit intermediate to avoid overflow.
    #[inline]
    pub fn mul(self, rhs: Self) -> Self {
        Self(((self.0 as i64 * rhs.0 as i64) >> FRAC) as i32)
    }

    /// Saturating add — wraps to i32::MIN/MAX instead of panicking.
    #[inline]
    pub fn saturating_add(self, rhs: Self) -> Self {
        Self(self.0.saturating_add(rhs.0))
    }

    /// Saturating subtract.
    #[inline]
    pub fn saturating_sub(self, rhs: Self) -> Self {
        Self(self.0.saturating_sub(rhs.0))
    }

    /// Clamp to the inclusive range `[min, max]`.
    #[inline]
    pub fn clamp(self, min: Self, max: Self) -> Self {
        if self.0 < min.0 {
            min
        } else if self.0 > max.0 {
            max
        } else {
            self
        }
    }
}

impl core::fmt::Debug for Fixed {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "Fixed(raw={})", self.0)
    }
}

// ---------------------------------------------------------------------------
// PID controller
// ---------------------------------------------------------------------------

/// Discrete-time PID controller operating in Q16.16 fixed-point.
///
/// All state fits in this struct — no allocations, no global variables.
/// Intended to be placed in a static or on the stack of an RTOS task.
///
/// # Usage
/// ```ignore
/// let mut pid = Pid::new(kp, ki, kd, dt, setpoint,
///                        integral_min, integral_max,
///                        output_min,  output_max);
/// loop {
///     let measurement = adc_read();
///     let duty = pid.update(measurement);
///     pwm_set(duty);
///     rtos_delay_until_next_tick();
/// }
/// ```
pub struct Pid {
    kp: Fixed,
    ki: Fixed,
    /// kd / dt — precomputed to avoid runtime division and range issues.
    kd_per_dt: Fixed,
    dt: Fixed,
    setpoint: Fixed,
    integral: Fixed,
    prev_error: Fixed,
    integral_min: Fixed,
    integral_max: Fixed,
    output_min: Fixed,
    output_max: Fixed,
}

impl Pid {
    /// Construct the controller.
    ///
    /// * `kp`, `ki`, `kd` — PID gains
    /// * `dt`             — control tick period (seconds)
    /// * `setpoint`       — initial target value
    /// * `integral_min/max` — anti-windup clamp on the accumulator
    /// * `output_min/max`   — saturation limits on the final control signal
    pub fn new(
        kp: Fixed,
        ki: Fixed,
        kd: Fixed,
        dt: Fixed,
        setpoint: Fixed,
        integral_min: Fixed,
        integral_max: Fixed,
        output_min: Fixed,
        output_max: Fixed,
    ) -> Self {
        // kd / dt in Q16.16 = (kd_raw * SCALE) / dt_raw
        let kd_per_dt_raw = if dt.0 > 0 {
            ((kd.0 as i64 * SCALE) / dt.0 as i64)
                .clamp(i32::MIN as i64, i32::MAX as i64) as i32
        } else {
            0
        };
        Self {
            kp,
            ki,
            kd_per_dt: Fixed(kd_per_dt_raw),
            dt,
            setpoint,
            integral: Fixed::ZERO,
            prev_error: Fixed::ZERO,
            integral_min,
            integral_max,
            output_min,
            output_max,
        }
    }

    /// Change the setpoint without resetting integrator state.
    #[inline]
    pub fn set_setpoint(&mut self, sp: Fixed) {
        self.setpoint = sp;
    }

    /// Seed the integrator (useful for bumpless transfer or pre-charging).
    #[inline]
    pub fn set_integral(&mut self, val: Fixed) {
        self.integral = val.clamp(self.integral_min, self.integral_max);
    }

    /// Zero the integrator and derivative history.
    /// Call after a large setpoint step if overshoot is unacceptable.
    #[inline]
    pub fn reset(&mut self) {
        self.integral = Fixed::ZERO;
        self.prev_error = Fixed::ZERO;
    }

    /// Compute the next control output for a given plant measurement.
    ///
    /// Must be called exactly once per control tick at the rate `dt`.
    pub fn update(&mut self, measurement: Fixed) -> Fixed {
        let error = self.setpoint.saturating_sub(measurement);

        // D term: backward-difference derivative, pre-scaled by 1/dt.
        let d_raw = error.saturating_sub(self.prev_error);
        self.prev_error = error;

        // I term: rectangular-rule integration with anti-windup clamp.
        self.integral = self
            .integral
            .saturating_add(error.mul(self.dt))
            .clamp(self.integral_min, self.integral_max);

        let p = self.kp.mul(error);
        let i = self.ki.mul(self.integral);
        let d = self.kd_per_dt.mul(d_raw);

        p.saturating_add(i)
            .saturating_add(d)
            .clamp(self.output_min, self.output_max)
    }
}

// ---------------------------------------------------------------------------
// Tests (uses std via the test harness, which is normal even in no_std crates)
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    fn f(v: f64) -> Fixed {
        Fixed::from_raw((v * 65536.0).round() as i32)
    }
    fn g(x: Fixed) -> f64 {
        x.raw() as f64 / 65536.0
    }

    #[test]
    fn fixed_mul_precision() {
        assert!((g(f(1.5).mul(f(2.5))) - 3.75).abs() < 1e-3);
        assert!((g(f(-1.0).mul(f(3.0))) + 3.0).abs() < 1e-3);
    }

    #[test]
    fn fixed_clamp() {
        assert_eq!(f(5.0).clamp(f(0.0), f(1.0)), f(1.0));
        assert_eq!(f(-1.0).clamp(f(0.0), f(1.0)), f(0.0));
        assert_eq!(f(0.5).clamp(f(0.0), f(1.0)), f(0.5));
    }

    #[test]
    fn p_only_output() {
        // Pure proportional: output = kp * error, clamped.
        let mut pid = Pid::new(
            f(0.5),   // kp
            Fixed::ZERO, Fixed::ZERO,
            f(0.001), // dt
            f(10.0),  // setpoint
            f(-100.0), f(100.0),
            Fixed::ZERO, f(1.0), // output [0, 1]
        );
        // error = 10, kp*error = 5.0 → clamped to output_max = 1.0
        assert!((g(pid.update(Fixed::ZERO)) - 1.0).abs() < 0.01);
    }

    #[test]
    fn integral_accumulation() {
        // Pure integral: each tick integral += error * dt, output = ki * integral.
        let mut pid = Pid::new(
            Fixed::ZERO,
            f(1.0),   // ki
            Fixed::ZERO,
            f(0.1),   // dt
            f(1.0),   // setpoint
            f(-100.0), f(100.0),
            f(-1000.0), f(1000.0),
        );
        // measurement = 0, error = 1 every tick
        // tick 1: integral = 0.1, output = 0.1
        assert!((g(pid.update(Fixed::ZERO)) - 0.1).abs() < 0.01);
        // tick 2: integral = 0.2, output = 0.2
        assert!((g(pid.update(Fixed::ZERO)) - 0.2).abs() < 0.01);
    }

    #[test]
    fn anti_windup_clamps_integral() {
        let mut pid = Pid::new(
            Fixed::ZERO,
            f(1.0),   // ki
            Fixed::ZERO,
            f(0.1),   // dt
            f(100.0), // large setpoint → persistent error
            f(-1.0), f(1.0), // integral clamped to [-1, 1]
            f(-1000.0), f(1000.0),
        );
        for _ in 0..10_000 {
            pid.update(Fixed::ZERO);
        }
        // ki * integral_max = 1.0 * 1.0 = 1.0 — must not exceed this
        let out = pid.update(Fixed::ZERO);
        assert!(g(out) <= 1.01, "windup not clamped: {}", g(out));
    }

    #[test]
    fn zero_error_gives_zero_output_with_zero_integral() {
        let mut pid = Pid::new(
            f(1.0), f(1.0), f(1.0),
            f(0.001),
            f(5.0),
            f(-10.0), f(10.0),
            f(-100.0), f(100.0),
        );
        // Measurement exactly at setpoint, integral not yet accumulated.
        // error = 0 → p=0, d=0; integral still 0 → i=0.
        assert_eq!(pid.update(f(5.0)), Fixed::ZERO);
    }

    #[test]
    fn derivative_opposes_rapid_change() {
        // kd only; measurement drops suddenly — derivative should produce positive output.
        let mut pid = Pid::new(
            Fixed::ZERO, Fixed::ZERO,
            f(1.0),   // kd
            f(0.001), // dt → kd/dt = 1000
            f(0.0),   // setpoint = 0
            f(-100.0), f(100.0),
            f(-1000.0), f(1000.0),
        );
        pid.update(f(0.0)); // prime prev_error = 0
        // Now measurement drops to -1: error goes from 0 to +1 → positive d term.
        let out = pid.update(f(-1.0));
        assert!(g(out) > 0.0, "expected positive D output, got {}", g(out));
    }
}

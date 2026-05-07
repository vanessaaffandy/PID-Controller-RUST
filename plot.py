#!/usr/bin/env python3
"""Plot the step-response CSV produced by `cargo run -p sim`.

Usage:
    cargo run -p sim > step_response.csv
    python3 plot.py step_response.csv
"""

import sys
import csv
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec


def load(path):
    with open(path) as fh:
        reader = csv.DictReader(fh)
        rows = list(reader)
    t  = [float(r["time_ms"])    for r in rows]
    v  = [float(r["v_out_v"])    for r in rows]
    d  = [float(r["duty"])       for r in rows]
    sp = [float(r["setpoint_v"]) for r in rows]
    return t, v, d, sp


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else "step_response.csv"
    t, v, d, sp = load(path)

    fig = plt.figure(figsize=(10, 6))
    fig.suptitle(
        "Boost Converter — Voltage-Mode PI Step Response\n"
        "G_dc = 20 V, τ = 5 ms  |  kp = 0.05, ki = 50  |  1 kHz control loop  |  Q16.16 fixed-point",
        fontsize=9,
    )

    gs = gridspec.GridSpec(2, 1, hspace=0.4)

    # Output voltage + setpoint
    ax1 = fig.add_subplot(gs[0])
    ax1.plot(t, v, label="V_out (measured)", color="steelblue", linewidth=1.5)
    ax1.step(t, sp, label="Setpoint", color="firebrick",
             linewidth=1.0, linestyle="--", where="post")
    ax1.set_ylabel("Voltage (V)")
    ax1.set_title("Output Voltage")
    ax1.legend(loc="lower right", fontsize=8)
    ax1.grid(True, alpha=0.3)

    # Duty cycle
    ax2 = fig.add_subplot(gs[1], sharex=ax1)
    ax2.plot(t, d, color="darkorange", linewidth=1.5)
    ax2.set_ylabel("Duty Cycle")
    ax2.set_xlabel("Time (ms)")
    ax2.set_title("PWM Duty Cycle (PID Output)")
    ax2.set_ylim(0, 1)
    ax2.grid(True, alpha=0.3)

    out = "step_response.png"
    plt.savefig(out, dpi=150, bbox_inches="tight")
    print(f"Saved {out}")
    plt.show()


if __name__ == "__main__":
    main()

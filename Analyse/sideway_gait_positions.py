#!/usr/bin/env python3
"""
Prints the foot positions (x, y, z in body coordinates) of every leg for one
iteration of SidewayGait (t = 0..99 -> phase 0.00 .. 0.99), exactly as
WalkSideway() would send them to the IK.

Port of SidewayGait::ICRectangleFootMotion / SetFootBaseDefault / Update.
Values are rounded to float32 where the C++ code stores floats, so the
phase-boundary comparisons behave like on the ESP32.

Usage:
    python3 sideway_gait_positions.py              # table for all legs
    python3 sideway_gait_positions.py --leg 2      # only leg 2
    python3 sideway_gait_positions.py --step 5     # print every 5th step
    python3 sideway_gait_positions.py --csv > out.csv
    python3 sideway_gait_positions.py --plot       # needs matplotlib
"""
import argparse
import math
import struct

STRIDE = 40.0
F_HEIGHT = 25.0


def f32(v):
    """Round to float32 (C++ 'float')."""
    return struct.unpack("f", struct.pack("f", v))[0]


def transition(phase, start, length):
    return f32((phase - start) / length)


def foot_motion(phase, leg):
    """SidewayGait::ICRectangleFootMotion -> (x, y, z)"""
    x = y = z = 0.0
    flag_front = leg in (0, 1)
    flag_left = leg in (1, 2)

    # x
    x = -20.0 if flag_left else 30.0

    # y
    if phase <= 0 or phase >= 1.0:
        y = -0.5 * STRIDE
    elif 0 < phase <= 0.40:
        y_phase = f32(phase - 0.2) if flag_front else phase
        if y_phase <= 0.05:
            y = -0.5 * STRIDE
        elif y_phase <= 0.15:
            y = STRIDE * (transition(y_phase, 0.05, 0.10) - 0.5)
        elif y_phase <= 0.20:
            y = 0.5 * STRIDE
        # NOTE: no else -> in C++ y stays 0 (initialised) for y_phase > 0.20
    elif 0.40 < phase < 0.5:
        y = 0.5 * STRIDE * (1 - transition(phase, 0.4, 0.10))
    elif phase <= 0.9:
        y = 0.0
    elif phase <= 1.0:
        y = -0.5 * STRIDE * transition(phase, 0.9, 0.10)

    # z
    if phase <= 0 or 0.40 < phase:
        z = 0.0
    else:
        z_phase = f32(phase - 0.2) if flag_front else phase
        if z_phase < 0 or 0.2 < z_phase:
            z = 0.0
        elif z_phase <= 0.05:
            z = F_HEIGHT * transition(z_phase, 0, 0.05)
        elif z_phase <= 0.15:
            z = F_HEIGHT
        elif z_phase <= 0.20:
            z = F_HEIGHT * (1 - transition(z_phase, 0.15, 0.05))

    return f32(x), f32(y), f32(z)


def foot_base_default():
    """SidewayGait::SetFootBaseDefault"""
    height, dx_init, dy_init = 80.0, 10.0, 60.0
    base_x, base_y = 50.0, 50.0
    return [
        (base_x + dx_init, base_y + dy_init, -height),    # leg 0
        (-base_x - dx_init, base_y + dy_init, -height),   # leg 1
        (-base_x - dx_init, -base_y - dy_init, -height),  # leg 2
        (base_x + dx_init, -base_y - dy_init, -height),   # leg 3
    ]


PHASE_OFFSET = {0: 0.50, 1: 0.00, 2: 0.00, 3: 0.50}


def leg_phase(phase, leg):
    # C++: float leg_phase = fmod(phase + offset, 1.0);
    return f32(math.fmod(phase + PHASE_OFFSET[leg], 1.0))


def update(phase, fb):
    """SidewayGait::Update -> list of (leg_phase, x, y, z) for legs 0..3"""
    out = []
    for leg in range(4):
        lp = leg_phase(phase, leg)
        fx, fy, fz = foot_motion(lp, leg)
        bx, by, bz = fb[leg]
        out.append((lp, f32(bx + fx), f32(by + fy), f32(bz + fz)))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--leg", type=int, choices=range(4), help="show only this leg")
    ap.add_argument("--step", type=int, default=1, help="print every n-th step")
    ap.add_argument("--steps", type=int, default=100, help="steps per iteration")
    ap.add_argument("--csv", action="store_true", help="CSV output")
    ap.add_argument("--plot", action="store_true", help="plot with matplotlib")
    args = ap.parse_args()

    fb = foot_base_default()
    legs = [args.leg] if args.leg is not None else range(4)

    rows = []  # (t, phase, leg, leg_phase, x, y, z)
    for t in range(args.steps):
        phase = f32(t / args.steps)
        res = update(phase, fb)
        for leg in range(4):
            lp, x, y, z = res[leg]
            rows.append((t, phase, leg, lp, x, y, z))

    if args.plot:
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(3, 1, sharex=True, figsize=(9, 8))
        for leg in legs:
            ts = [r[0] / args.steps for r in rows if r[2] == leg]
            for ax, idx, name in zip(axes, (4, 5, 6), "xyz"):
                ax.plot(ts, [r[idx] for r in rows if r[2] == leg], label=f"leg {leg}")
                ax.set_ylabel(f"{name} [mm]")
                ax.grid(True)
        axes[0].legend(ncol=4)
        axes[2].set_xlabel("phase")
        plt.tight_layout()
        plt.show()
        return

    if args.csv:
        print("t,phase,leg,leg_phase,x,y,z")
        for t, ph, leg, lp, x, y, z in rows:
            if leg in legs and t % args.step == 0:
                print(f"{t},{ph:.2f},{leg},{lp:.2f},{x:.1f},{y:.1f},{z:.1f}")
        return

    # Table: one line per step, legs side by side
    header = " t  phase |" + "|".join(
        f" leg{l} (ph)   x      y      z  " for l in legs
    )
    print(header)
    print("-" * len(header))
    for t in range(0, args.steps, args.step):
        res = update(f32(t / args.steps), fb)
        cells = []
        for l in legs:
            lp, x, y, z = res[l]
            cells.append(f" {lp:4.2f}   {x:6.1f} {y:6.1f} {z:6.1f} ")
        print(f"{t:3d}  {t / args.steps:4.2f}  |" + "|".join(cells))


if __name__ == "__main__":
    main()

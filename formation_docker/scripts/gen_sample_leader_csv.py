#!/usr/bin/env python3
"""Generate a synthetic 'human-RC-like' leader trajectory CSV for a first
smoke-test of stage0_replay_test, before you have a real recorded bag from
the field. Includes slow drift, a sharp turn, and a sudden stop -- the three
patterns most likely to stress the CBF (see Stage 0 discussion).

Usage: python3 gen_sample_leader_csv.py > sample_leader.csv
"""
import math

dt = 0.05  # 20 Hz, matches control_rate_hz default
t = 0.0
x, y, z = 0.0, 0.0, -1.5  # NED: z negative = above ground

print("# t,leader_x,leader_y,leader_z")


def emit():
    print(f"{t:.3f},{x:.4f},{y:.4f},{z:.4f}")


emit()

# phase 1: slow straight drift, 6s
for _ in range(int(6 / dt)):
    x += 0.3 * dt
    t += dt
    emit()

# phase 2: sharp turn (90 deg over 2s) while moving
heading = 0.0
for _ in range(int(2 / dt)):
    heading += (math.pi / 2) / (2 / dt)
    x += 0.3 * math.cos(heading) * dt
    y += 0.3 * math.sin(heading) * dt
    t += dt
    emit()

# phase 3: sudden stop (simulates RC pilot panic-stop), hold 3s
for _ in range(int(3 / dt)):
    t += dt
    emit()

# phase 4: resume along new heading, 5s
for _ in range(int(5 / dt)):
    x += 0.3 * math.cos(heading) * dt
    y += 0.3 * math.sin(heading) * dt
    t += dt
    emit()

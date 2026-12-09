#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Replays an IMU recording from control_stub.py --record as a moving racket.

Left: a small tennis racket moving and rotating inside a cube-shaped room
(default 40 cm). The IMU sits at the top of the grip; the racket head points
along the board's forward axis (towards the ESP32 end of the breadboard, where
the orange cable runs) and the string face lies in the board plane. A trail
shows the recent path of the head. Right: specific force, angular velocity and
the estimated position with a moving time cursor. Playback follows the
controller's t0 timeline in real time (or faster/slower with --speed).

This is a rough visualisation only, not the project's sensor fusion (that
belongs to the Pi physics):
- Orientation: angular velocity is integrated and tilt is pulled towards
  gravity with a simple complementary (Mahony-style) correction while the
  board is not accelerating. Yaw drifts; the initial heading is arbitrary and
  turned so the racket starts pointing away from the viewer.
- Calibration: rest periods (steady |a|, little rotation) give the gyro bias
  and an accelerometer offset fitted so |a| = 1 g in every resting pose. The
  MPU-6050 clone reads about 10.4 m/s² lying flat but 9.8 m/s² on edge; left
  uncorrected, every tilt looks like a constant acceleration.
- Position: gravity is removed from the rotated specific force and the result
  is integrated twice. Velocity is reset to zero at rest (zero-velocity update
  with linear drift removal per motion segment); segments longer than
  LONG_SEGMENT_S are additionally high-pass filtered. The position drifts back
  to the room centre only while the board rests and is softly limited to the
  room. Expect shapes, not true distances. A perfectly smooth move below
  about 0.3 m/s² without any rotation cannot be told apart from rest and is
  lost; a hand-held move always carries enough tremor and rotation.

Requirements: pip install matplotlib numpy
Usage:        python replay_imu.py RECORDING.csv [--speed 0.5] [--forward +y]
              python replay_imu.py RECORDING.csv --save racket.mp4   (or .gif)
"""

import argparse
import bisect
import math
import pathlib
import time

import matplotlib
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from plot_imu import AXIS_COLORS, BLUE, GRID, ORANGE, TEXT, TEXT_2, load, style

GRAVITY = 9.80665
TILT_GAIN = 2.0          # rad/s per unit of gravity direction error
STILL_TOLERANCE = 0.2    # correct tilt only while |a| is within 20 % of 1 g

# Rest detection: steady |a| (low spread over STEADY_S), little rotation,
# |a| close to 1 g after calibration, all for at least STILL_MIN_S.
STEADY_S = 0.1
STEADY_ACC_M_S2 = 0.15
STILL_GYRO_RAD_S = 0.15
STILL_ACC_M_S2 = 0.3
STILL_MIN_S = 0.5      # shorter calm spans occur in the middle of slow lifts
MIN_CALIBRATION_S = 0.5  # rest time needed to fit the offsets, otherwise none
LONG_SEGMENT_S = 6.0     # motion segments longer than this get a velocity high-pass
VELOCITY_HIGHPASS_S = 1.0
RECENTER_S = 10.0        # time constant of the return to the centre while resting
TRAIL_S = 0.8            # length of the head trail
SAVE_FPS = 30

# Racket geometry in metres along the forward axis, IMU at u = 0. Scaled down
# (about 30 cm long) so it fits the default room.
GRIP = (-0.10, 0.0)
GRIP_HALF_WIDTH = 0.012
THROAT_END = 0.05
HEAD_CENTER = 0.125
HEAD_HALF_LENGTH = 0.075
HEAD_HALF_WIDTH = 0.055
STRINGS = 7              # per direction

AXES = {"+x": (0, 1), "-x": (0, -1), "+y": (1, 1), "-y": (1, -1)}


def quat_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
                     w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                     w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def quat_to_matrix(q):
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def initial_quat(acc):
    # Rotate the measured gravity direction (body frame) onto world +z.
    a = acc / np.linalg.norm(acc)
    axis = np.cross(a, [0.0, 0.0, 1.0])
    s, c = np.linalg.norm(axis), a[2]
    if s < 1e-9:
        return np.array([1.0, 0, 0, 0]) if c > 0 else np.array([0.0, 1, 0, 0])
    angle = math.atan2(s, c)
    axis /= s
    return np.concatenate([[math.cos(angle / 2)], axis * math.sin(angle / 2)])


def orientations(acc, gyr, t):
    """Body-to-world rotation matrix per sample, world +z up."""
    q = initial_quat(acc[0])
    out = np.empty((len(t), 3, 3))
    for i in range(len(t)):
        dt = t[i] - t[i - 1] if i else 0.0
        omega = gyr[i].copy()
        norm = np.linalg.norm(acc[i])
        if abs(norm - GRAVITY) < STILL_TOLERANCE * GRAVITY:
            # Gravity direction expected in the body frame vs. measured.
            expected = quat_to_matrix(q).T @ np.array([0.0, 0.0, 1.0])
            omega += TILT_GAIN * np.cross(acc[i] / norm, expected)
        angle = np.linalg.norm(omega) * dt
        if angle > 0:
            axis = omega / np.linalg.norm(omega)
            q = quat_mul(q, np.concatenate([[math.cos(angle / 2)], axis * math.sin(angle / 2)]))
            q /= np.linalg.norm(q)
        out[i] = quat_to_matrix(q)
    return out


def face_yaw(rotations, forward):
    """Turns the world about z so the racket initially points along +y."""
    f = rotations[0] @ forward
    if math.hypot(f[0], f[1]) < 0.2:
        # Racket starts (almost) vertical: use the face normal's heading instead.
        f = -(rotations[0] @ np.array([0.0, 0.0, 1.0]))
    yaw = math.pi / 2 - math.atan2(f[1], f[0])
    c, s = math.cos(yaw), math.sin(yaw)
    turn = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    return turn @ rotations


def moving_average(x, samples):
    samples = max(1, samples | 1)
    pad = samples // 2
    padded = np.pad(x, ((pad, pad), (0, 0)), mode="edge")
    kernel = np.ones(samples) / samples
    return np.column_stack([np.convolve(padded[:, k], kernel, mode="valid")
                            for k in range(x.shape[1])])


def sample_rate(t):
    return len(t) / max(t[-1] - t[0], 1e-6)


def steady(acc, gyr, rate):
    """Samples with a steady specific force magnitude and little rotation."""
    norm = np.linalg.norm(acc, axis=1)
    spread = np.sqrt(np.maximum(
        moving_average(norm[:, None] ** 2, int(STEADY_S * rate))[:, 0]
        - moving_average(norm[:, None], int(STEADY_S * rate))[:, 0] ** 2, 0.0))
    return (spread < STEADY_ACC_M_S2) & (np.linalg.norm(gyr, axis=1) < STILL_GYRO_RAD_S)


def calibrate(acc, gyr, t):
    """Gyro bias and accelerometer offset from the rest periods (zeros without)."""
    rate = sample_rate(t)
    rest = steady(acc, gyr - np.median(gyr, axis=0), rate)
    if rest.sum() < MIN_CALIBRATION_S * rate:
        return np.zeros(3), np.zeros(3)
    gyro_bias = np.median(gyr[rest], axis=0)
    rest &= steady(acc, gyr - gyro_bias, rate)
    samples = acc[rest]
    # Damped Gauss-Newton fit of |a - offset| = 1 g; the small damping keeps
    # axes that never pointed along gravity at a zero offset without pulling
    # observed axes towards zero (a pose held for 1 s gives 200 samples).
    offset, damping = np.zeros(3), 1.0
    for _ in range(30):
        d = samples - offset
        norm = np.linalg.norm(d, axis=1)
        jacobian = -d / norm[:, None]
        step = np.linalg.solve(jacobian.T @ jacobian + damping * np.eye(3),
                               jacobian.T @ (norm - GRAVITY) + damping * offset)
        offset -= step
    return offset, gyro_bias


def positions(acc, gyr, t, rotations, half_room):
    """Rough IMU position in metres, room centre at the origin."""
    dt = np.diff(t, prepend=t[0])
    rate = sample_rate(t)

    linear = np.einsum("nij,nj->ni", rotations, acc) - np.array([0.0, 0.0, GRAVITY])

    still = (steady(acc, gyr, rate)
             & (np.abs(np.linalg.norm(acc, axis=1) - GRAVITY) < STILL_ACC_M_S2))
    window = max(1, int(STILL_MIN_S * rate))
    still = np.convolve(still, np.ones(window), mode="same") >= window - 0.5
    # Assume rest at both ends so a recording stopped mid-swing does not drift away.
    still[0] = still[-1] = True

    velocity = np.zeros_like(linear)
    start = None
    for i in range(1, len(t)):
        velocity[i] = velocity[i - 1] + 0.5 * (linear[i] + linear[i - 1]) * dt[i]
        if not still[i]:
            if start is None:
                start = i - 1
            continue
        if start is not None:
            # The board is at rest again: spread the residual velocity (drift)
            # linearly over the motion segment.
            ramp = np.linspace(0.0, 1.0, i - start + 1)[1:, None]
            velocity[start + 1:i + 1] -= ramp * velocity[i]
            if i - start > LONG_SEGMENT_S * rate:
                # Too long for linear drift removal alone (e.g. continuous swinging).
                segment = velocity[start + 1:i]
                segment -= moving_average(segment, int(VELOCITY_HIGHPASS_S * rate))
            start = None
        velocity[i] = 0.0

    position = np.zeros_like(velocity)
    for i in range(1, len(t)):
        position[i] = position[i - 1] + velocity[i] * dt[i]
        if still[i]:
            position[i] *= math.exp(-dt[i] / RECENTER_S)
    return half_room * np.tanh(position / half_room)


def racket_frame(forward_axis):
    """Body-frame unit vectors: forward (handle to head), width, face normal."""
    index, sign = AXES[forward_axis]
    forward = np.zeros(3)
    forward[index] = sign
    normal = np.array([0.0, 0.0, 1.0])
    return forward, np.cross(normal, forward), normal


def racket_body(frame):
    """Racket outline in body coordinates (metres)."""
    f, s, _ = frame

    def p(u, v):
        return u * f + v * s

    angles = np.linspace(0.0, 2 * math.pi, 49)
    ring = np.array([p(HEAD_CENTER + HEAD_HALF_LENGTH * math.cos(a),
                       HEAD_HALF_WIDTH * math.sin(a)) for a in angles])
    head_base = HEAD_CENTER - HEAD_HALF_LENGTH
    throat = [np.array([p(0.0, -GRIP_HALF_WIDTH), p(head_base, -HEAD_HALF_WIDTH * 0.6)]),
              np.array([p(0.0, GRIP_HALF_WIDTH), p(head_base, HEAD_HALF_WIDTH * 0.6)]),
              np.array([p(THROAT_END, -HEAD_HALF_WIDTH * 0.55),
                        p(THROAT_END, HEAD_HALF_WIDTH * 0.55)])]

    strings = []
    for k in range(1, STRINGS + 1):
        # Mains along the forward axis, crosses along the width.
        v = HEAD_HALF_WIDTH * (2 * k / (STRINGS + 1) - 1)
        du = HEAD_HALF_LENGTH * math.sqrt(1 - (v / HEAD_HALF_WIDTH) ** 2)
        strings.append(np.array([p(HEAD_CENTER - du, v), p(HEAD_CENTER + du, v)]))
        u = HEAD_HALF_LENGTH * (2 * k / (STRINGS + 1) - 1)
        dv = HEAD_HALF_WIDTH * math.sqrt(1 - (u / HEAD_HALF_LENGTH) ** 2)
        strings.append(np.array([p(HEAD_CENTER + u, -dv), p(HEAD_CENTER + u, dv)]))

    return {
        "grip": np.array([p(GRIP[0], 0.0), p(GRIP[1], 0.0)]),
        "ring": ring,
        "throat": throat,
        "strings": strings,
        "tip": p(HEAD_CENTER, 0.0),
    }


def room_edges(half):
    corners = [np.array([x, y, z]) for x in (-half, half) for y in (-half, half)
               for z in (-half, half)]
    return [(a, b) for i, a in enumerate(corners) for b in corners[i + 1:]
            if np.count_nonzero(a != b) == 1]


def set_line(line, points):
    line.set_data_3d(points[:, 0], points[:, 1], points[:, 2])


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("recording", type=pathlib.Path, help="CSV from control_stub.py --record")
    parser.add_argument("--speed", type=float, default=1.0, help="playback speed (default 1.0)")
    parser.add_argument("--room", type=float, default=0.4,
                        help="edge length of the room in metres (default 0.4)")
    parser.add_argument("--forward", choices=sorted(AXES), default="-y",
                        help="sensor axis pointing from the grip to the racket head "
                             "(default -y: towards the ESP32 end of the breadboard; x is the pitch axis)")
    parser.add_argument("--no-translation", action="store_true",
                        help="keep the IMU at the room centre and show rotation only")
    parser.add_argument("--save", type=pathlib.Path,
                        help="write the animation to a .mp4 (needs ffmpeg) or .gif file "
                             "instead of opening a window")
    args = parser.parse_args()
    if args.save:
        matplotlib.use("Agg")

    data = load(args.recording)
    t = np.asarray(data["t"])
    acc = np.column_stack([data["ax_m_s2"], data["ay_m_s2"], data["az_m_s2"]])
    gyr = np.column_stack([data["gx_rad_s"], data["gy_rad_s"], data["gz_rad_s"]])
    half = args.room / 2

    frame = racket_frame(args.forward)
    acc_offset, gyro_bias = calibrate(acc, gyr, t)
    print(f"Accelerometer offset {np.round(acc_offset, 3)} m/s², "
          f"gyro bias {np.round(gyro_bias, 3)} rad/s")
    acc = acc - acc_offset
    gyr = gyr - gyro_bias
    rotations = face_yaw(orientations(acc, gyr, t), frame[0])
    if args.no_translation:
        pos = np.zeros((len(t), 3))
    else:
        pos = positions(acc, gyr, t, rotations, half)
    body = racket_body(frame)
    tips = pos + rotations @ body["tip"]

    fig = plt.figure(figsize=(15, 8))
    fig.suptitle(args.recording.stem, color=TEXT, x=0.01, ha="left")
    view = fig.add_subplot(1, 2, 1, projection="3d")
    acc_ax = fig.add_subplot(3, 2, 2)
    gyr_ax = fig.add_subplot(3, 2, 4, sharex=acc_ax)
    pos_ax = fig.add_subplot(3, 2, 6, sharex=acc_ax)

    # The racket may reach past the room walls; leave room for it in the view.
    lim = half + HEAD_CENTER + HEAD_HALF_LENGTH
    view.set_xlim(-lim, lim)
    view.set_ylim(-lim, lim)
    view.set_zlim(-lim, lim)
    view.set_box_aspect((1, 1, 1))
    view.set_xlabel("x (m)", color=TEXT_2)
    view.set_ylabel("y (m)", color=TEXT_2)
    view.set_zlabel("z up (m)", color=TEXT_2)
    view.tick_params(colors=TEXT_2, labelsize=7)
    view.view_init(elev=18, azim=-60)
    for a, b in room_edges(half):
        view.plot(*zip(a, b), color=TEXT_2, linewidth=0.6, alpha=0.5)

    floor = -half
    face = Poly3DCollection([body["ring"]], facecolor=BLUE, edgecolor="none", alpha=0.12)
    view.add_collection3d(face)
    shadow = view.plot([], [], [], color=TEXT_2, linewidth=1.2, alpha=0.35)[0]
    shadow_grip = view.plot([], [], [], color=TEXT_2, linewidth=3, alpha=0.35)[0]
    trail = view.plot([], [], [], color=ORANGE, linewidth=1.5, alpha=0.8, label="head path")[0]
    strings = [view.plot([], [], [], color=TEXT_2, linewidth=0.5)[0] for _ in body["strings"]]
    throat = [view.plot([], [], [], color=TEXT, linewidth=2)[0] for _ in body["throat"]]
    ring = view.plot([], [], [], color=BLUE, linewidth=3, label="racket")[0]
    grip = view.plot([], [], [], color=TEXT, linewidth=7, solid_capstyle="round")[0]
    imu = view.plot([], [], [], "o", color=ORANGE, markersize=5, label="IMU")[0]
    view.legend(loc="upper left", frameon=False)

    for name, color in zip("xyz", AXIS_COLORS):
        acc_ax.plot(t, data[f"a{name}_m_s2"], color=color, linewidth=0.9, label=name)
        gyr_ax.plot(t, data[f"g{name}_rad_s"], color=color, linewidth=0.9, label=name)
    for k, (name, color) in enumerate(zip("xyz", AXIS_COLORS)):
        pos_ax.plot(t, pos[:, k] * 100, color=color, linewidth=0.9, label=name)
    style(acc_ax, "specific force (m/s²)")
    style(gyr_ax, "angular velocity (rad/s)")
    style(pos_ax, "est. position (cm)")
    acc_ax.set_title("sensor axes", color=TEXT_2, fontsize=9, loc="left")
    pos_ax.set_title("room axes", color=TEXT_2, fontsize=9, loc="left")
    pos_ax.set_xlabel("time since first sample (s)", color=TEXT_2)
    acc_ax.legend(loc="upper right", frameon=False, ncol=3)
    pos_ax.legend(loc="upper right", frameon=False, ncol=3)
    cursors = [ax.axvline(0, color=TEXT, linewidth=1) for ax in (acc_ax, gyr_ax, pos_ax)]
    clock = view.text2D(0.02, 0.02, "", transform=view.transAxes, color=TEXT)

    start = time.monotonic()

    def update(frame):
        if args.save:
            now = frame / SAVE_FPS * args.speed
        else:
            now = (time.monotonic() - start) * args.speed
            if now > t[-1]:
                now = t[-1]
                anim.event_source.stop()
        i = min(bisect.bisect_left(t, now), len(t) - 1)

        def world(points):
            return points @ rotations[i].T + pos[i]

        ring_w = world(body["ring"])
        set_line(ring, ring_w)
        face.set_verts([ring_w])
        set_line(grip, world(body["grip"]))
        for line, segment in zip(throat, body["throat"]):
            set_line(line, world(segment))
        for line, segment in zip(strings, body["strings"]):
            set_line(line, world(segment))
        set_line(imu, pos[i:i + 1])

        flat = ring_w.copy()
        flat[:, 2] = floor
        set_line(shadow, flat)
        flat = world(body["grip"])
        flat[:, 2] = floor
        set_line(shadow_grip, flat)

        first = bisect.bisect_left(t, t[i] - TRAIL_S)
        set_line(trail, tips[first:i + 1])

        for cursor in cursors:
            cursor.set_xdata([t[i], t[i]])
        clock.set_text(f"t = {t[i]:5.2f} s   sample {data['sample_id'][i]}")
        return [face, ring, grip, imu, shadow, shadow_grip, trail, clock,
                *throat, *strings, *cursors]

    fig.tight_layout()
    if args.save:
        frames = int(t[-1] / args.speed * SAVE_FPS) + 1
        anim = FuncAnimation(fig, update, frames=frames, cache_frame_data=False)
        print(f"Rendering {frames} frames to {args.save} ...")
        anim.save(args.save, fps=SAVE_FPS, dpi=100)
        print(f"Wrote {args.save}")
        return
    anim = FuncAnimation(fig, update, interval=33, cache_frame_data=False)
    plt.show()


if __name__ == "__main__":
    main()

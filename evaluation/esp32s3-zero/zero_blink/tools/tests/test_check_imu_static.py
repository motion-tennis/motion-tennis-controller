# SPDX-License-Identifier: MIT
"""Tests for the E01 static check (check_imu_static.py) on synthetic poses."""

import numpy as np
import pytest

import check_imu_static as c

RATE = 200.0
SIX_POSES = {"+x": (1, 0, 0), "-x": (-1, 0, 0), "+y": (0, 1, 0),
             "-y": (0, -1, 0), "+z": (0, 0, 1), "-z": (0, 0, -1)}


def recording(poses, offset=(0, 0, 0), gyro_bias=(0, 0, 0), seconds=3.0, seed=1):
    """Rest periods in the given poses, separated by 0.5 s of shaking."""
    rng = np.random.default_rng(seed)
    acc, gyr = [], []
    for up in poses:
        n = int(seconds * RATE)
        acc.append(np.tile(np.asarray(up, float) * c.GRAVITY + offset, (n, 1)))
        gyr.append(np.tile(gyro_bias, (n, 1)).astype(float))
        k = np.arange(int(0.5 * RATE))
        acc.append(np.column_stack([5 * np.sin(k), 5 * np.cos(k), c.GRAVITY + 3 * np.sin(2 * k)]))
        gyr.append(np.column_stack([2 * np.sin(k), np.cos(k), np.sin(3 * k)]))
    acc = np.vstack(acc) + rng.normal(0, 0.03, (sum(len(a) for a in acc), 3))
    gyr = np.vstack(gyr) + rng.normal(0, 0.005, acc.shape)
    data = {"t": list(np.arange(len(acc)) / RATE), "saturated": [False] * len(acc)}
    for k, name in enumerate("xyz"):
        data[f"a{name}_m_s2"] = list(acc[:, k])
        data[f"g{name}_rad_s"] = list(gyr[:, k])
    return data


def test_six_good_poses_pass():
    results = c.poses(recording(SIX_POSES.values()))
    assert [r["pose"] for r in results] == list(SIX_POSES)
    assert c.verdict(results) == ("PASS", [])


def test_clone_offset_and_gyro_bias_fail():
    # Values measured on the WL-DEV clone: z +0.6 m/s², gyro y 0.07 rad/s.
    results = c.poses(recording(SIX_POSES.values(), offset=(0, 0, 0.6),
                                gyro_bias=(0.03, 0.07, 0.0)))
    by_pose = {r["pose"]: r for r in results}
    assert not by_pose["+z"]["acc_ok"] and not by_pose["-z"]["acc_ok"]
    assert by_pose["+x"]["acc_ok"]
    assert not any(r["gyro_ok"] for r in results)
    assert c.verdict(results)[0] == "FAIL"


def test_missing_poses_are_incomplete():
    results = c.poses(recording([SIX_POSES["+z"], SIX_POSES["-y"]]))
    status, missing = c.verdict(results)
    assert status == "INCOMPLETE"
    assert missing == ["+x", "-x", "+y", "-z"]


def test_tilted_pose_is_not_evaluated():
    tilted = (np.sin(np.radians(30)), 0, np.cos(np.radians(30)))
    results = c.poses(recording([tilted]))
    assert len(results) == 1 and not results[0]["aligned"]
    assert results[0]["tilt_deg"] == pytest.approx(30, abs=1)

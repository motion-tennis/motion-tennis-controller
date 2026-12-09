# SPDX-License-Identifier: MIT
"""Tests for control_stub.py --record: a received controller_input ends up as a
CSV row that plot_imu.load() reads back."""

import argparse

import pytest

pytest.importorskip("grpc_tools", reason="control_stub needs grpcio-tools")

import control_stub  # noqa: E402
import plot_imu  # noqa: E402


@pytest.fixture(scope="module")
def pb():
    return control_stub.load_schema(control_stub.PROTO_DIR)


def make_input(pb, sample_id, t0_us, run_id):
    env = pb.Envelope(major=0, minor=3, sender_id=1, sender_session_id=b"\x01" * 16,
                      message_seq=sample_id, run_id=run_id)
    ci = env.controller_input
    ci.transaction.controller_id = 1
    ci.transaction.session_id = b"\x01" * 16
    ci.transaction.request_seq = sample_id
    ci.sample_id = sample_id
    ci.t0_us = t0_us
    ci.capture.value_us = t0_us + 30
    ci.association_version = 1
    ci.specific_force_m_s2.x, ci.specific_force_m_s2.y, ci.specific_force_m_s2.z = 0.5, -9.75, 1.25
    ci.angular_velocity_rad_s.z = 3.0
    ci.sensor_saturated = sample_id == 2
    return env.SerializeToString(deterministic=True)


def test_record_round_trip(pb, tmp_path):
    path = tmp_path / "recordings" / "imu.csv"
    args = argparse.Namespace(proto_dir=control_stub.PROTO_DIR, record=path,
                              feedback_every=1000, e17_negative=False)
    stub = control_stub.Stub(pb, args)
    for sample_id in (1, 2, 3):
        # feedback_every is larger than any sample_id: no feedback is sent, so
        # no socket is needed.
        stub.on_input(None, make_input(pb, sample_id, 5000 * sample_id, stub.run_id),
                      ("127.0.0.1", 41000))
    stub.record.close()

    assert path.read_text().splitlines()[0] == control_stub.RECORD_HEADER
    data = plot_imu.load(path)
    assert data["sample_id"] == [1, 2, 3]
    assert data["t"] == pytest.approx([0.0, 0.005, 0.010])
    assert data["ay_m_s2"] == pytest.approx([-9.75] * 3)
    assert data["gz_rad_s"] == pytest.approx([3.0] * 3)
    assert data["saturated"] == [False, True, False]
    assert stub.stats["inputs"] == 3


def test_other_bodies_are_not_recorded(pb, tmp_path):
    path = tmp_path / "imu.csv"
    args = argparse.Namespace(proto_dir=control_stub.PROTO_DIR, record=path,
                              feedback_every=1000, e17_negative=False)
    stub = control_stub.Stub(pb, args)
    env = pb.Envelope(major=0, minor=3)
    env.heartbeat.heartbeat_seq = 1
    stub.on_input(None, env.SerializeToString(), ("127.0.0.1", 41000))
    stub.record.close()
    assert path.read_text() == control_stub.RECORD_HEADER + "\n"

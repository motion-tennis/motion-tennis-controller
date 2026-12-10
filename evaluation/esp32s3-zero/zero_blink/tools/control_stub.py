#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Minimal physics-side control stub for the zero_blink controller (E13-E17).

Plays the Pi physics role on one controller:

* TCP control server (default 41040): checks hello (role, schema/profile
  SHA-256, receive_udp_port), answers hello_result, sends a heartbeat every
  250 ms, a Pi-initiated clock_exchange every second (all four timestamps are
  printed), installs an association, resumes, starts a run and stops it.
* UDP (default 41000): receives controller_input and answers every Nth sample
  with a committed feedback_result (HIT/MISS) to the datagram's source port.

Optional checks:
  --repair-at S    pause, install association version 2 and resume after S s,
                   then answer the last v1 sample (re-pairing barrier: it must
                   not actuate)
  --e17-negative   additionally send feedback the controller must reject:
                   wrong writer epoch, wrong game session, duplicate event
                   identity and a commit identity on a failed outcome

Recording:
  --record FILE    write every received controller_input to a CSV file
                   (IMU values and timestamps), for tools/plot_imu.py

This is a happy-path test tool, not the fault-injecting stub of E18 (no delay,
loss or reordering). Requires: protobuf and grpcio-tools (the S0 versions in
documentation/scripts/contract/requirements.txt).
"""

import argparse
import hashlib
import importlib
import os
import random
import select
import socket
import struct
import subprocess
import sys
import tempfile
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
PROTO_DIR = HERE.parent / "proto"

PI_SENDER_ID = 100
PI_CLOCK_ID = 7

# CSV columns written by --record. rx_us is the stub's receive time (its own
# clock); t0_us and capture_us are on the controller's clock.
RECORD_HEADER = ("rx_us,sample_id,t0_us,capture_us,association_version,"
                 "ax_m_s2,ay_m_s2,az_m_s2,gx_rad_s,gy_rad_s,gz_rad_s,saturated")


def load_schema(proto_dir):
    output = Path(tempfile.mkdtemp(prefix="control-stub-"))
    subprocess.run([sys.executable, "-m", "grpc_tools.protoc", f"-I{proto_dir}",
                    f"--python_out={output}", str(proto_dir / "motion.proto")], check=True)
    sys.path.insert(0, str(output))
    return importlib.import_module("motion_pb2")


def now_us():
    # perf_counter has sub-microsecond resolution on Windows (QueryPerformanceCounter);
    # time.monotonic there only advances in about 15.6 ms steps, which made the
    # clock-exchange times A and D unusable.
    return time.perf_counter_ns() // 1000


class Stub:
    def __init__(self, pb, args):
        self.pb = pb
        self.args = args
        self.session = os.urandom(16)
        self.game_session = os.urandom(16)
        self.run_id = os.urandom(16)
        self.writer_epoch = 1
        self.seq = 0
        self.command_id = 1000
        self.batch_id = 0
        self.pending = {}          # command_id -> description
        self.stats = {"inputs": 0, "feedback": 0, "negative": 0, "heartbeats": 0,
                      "clock": 0, "acks": 0, "rejected_commands": 0}
        self.controller = None     # (controller_id, session_id, udp_port)
        self.association_version = 0
        self.inputs_by_version = {}
        self.last_input = {}       # association_version -> (sample, addr)
        self.expected_schema = hashlib.sha256((args.proto_dir / "motion.proto").read_bytes()).digest()
        self.expected_profile = hashlib.sha256(
            (args.proto_dir / "reference-profile.json").read_bytes()).digest()
        self.record = None         # CSV file for --record
        if args.record:
            args.record.parent.mkdir(parents=True, exist_ok=True)
            self.record = open(args.record, "w", newline="")
            self.record.write(RECORD_HEADER + "\n")
            print(f"Recording every controller_input to {args.record}")

    # -- framing -----------------------------------------------------------

    def envelope(self, run_id=b"\0" * 16):
        self.seq += 1
        return self.pb.Envelope(major=0, minor=3, sender_id=PI_SENDER_ID,
                                sender_session_id=self.session, message_seq=self.seq,
                                sent_time_us=now_us(), clock_id=PI_CLOCK_ID, run_id=run_id)

    def send(self, conn, env):
        raw = env.SerializeToString(deterministic=True)
        conn.sendall(struct.pack(">I", len(raw)) + raw)

    # -- control actions ---------------------------------------------------

    def next_command(self, description):
        self.command_id += 1
        self.pending[self.command_id] = description
        return self.command_id

    def send_association(self, conn, version):
        env = self.envelope()
        a = env.association
        controller_id, session, _ = self.controller
        a.controller.controller_id = controller_id
        a.controller.session_id = session
        a.controller.request_seq = 0
        a.tracking_session_id = b"t" * 16
        a.person_id = 3
        a.association_version = version
        a.calibration_id = 11
        a.player_slot = 1
        a.right_hand = True
        a.command_id = self.next_command(f"association v{version}")
        self.send(conn, env)
        print(f"-> association v{version} (command {a.command_id})")

    def send_command(self, conn, operation, run_id=b"\0" * 16):
        env = self.envelope(run_id)
        c = env.control_command
        c.command_id = self.next_command(operation)
        c.operation = operation
        c.game_session_id = self.game_session
        c.writer_epoch = self.writer_epoch
        self.send(conn, env)
        print(f"-> {operation} (command {c.command_id})")

    def send_heartbeat(self, conn, seq):
        env = self.envelope()
        env.heartbeat.heartbeat_seq = seq
        env.heartbeat.state = self.pb.NODE_READY
        self.send(conn, env)

    def send_clock(self, conn, exchange_id, sent):
        env = self.envelope()
        env.clock_exchange.exchange_id = exchange_id
        env.clock_exchange.source_send_us = now_us()
        sent[exchange_id] = env.clock_exchange.source_send_us
        self.send(conn, env)

    # -- received frames ---------------------------------------------------

    def on_frame(self, conn, env, clock_sent):
        body = env.WhichOneof("body")
        if body == "hello":
            h = env.hello
            ok = (h.role == "controller" and h.schema_sha256 == self.expected_schema
                  and h.profile_sha256 == self.expected_profile and h.receive_udp_port != 0)
            reason = "" if ok else "role, hash or receive port mismatch"
            print(f"<- hello role={h.role} udp_port={h.receive_udp_port} "
                  f"schema={h.schema_sha256.hex()[:12]} profile={h.profile_sha256.hex()[:12]}"
                  f" -> {'accepted' if ok else 'REJECTED: ' + reason}")
            self.controller = (env.sender_id, env.sender_session_id, h.receive_udp_port)
            reply = self.envelope()
            reply.hello_result.accepted = ok
            reply.hello_result.reason = reason
            reply.hello_result.game_session_id = self.game_session
            reply.hello_result.writer_epoch = self.writer_epoch
            self.send(conn, reply)
            return "hello_ok" if ok else "hello_rejected"
        if body == "heartbeat":
            hb = env.heartbeat
            self.stats["heartbeats"] += 1
            if self.stats["heartbeats"] % 8 == 1:
                temp = f"{hb.cpu_temperature_centi_c / 100:.2f} C" if hb.temperature_valid else "n/a"
                rssi = f"{hb.wifi_rssi_dbm} dBm" if hb.wifi_valid else "n/a"
                batt = f"{hb.battery_millivolts} mV" if hb.battery_valid else "n/a"
                print(f"<- heartbeat #{hb.heartbeat_seq} state={self.pb.NodeState.Name(hb.state)} "
                      f"assoc=v{hb.association_version} temp={temp} rssi={rssi} battery={batt} "
                      f"dropped={hb.control_frames_dropped}")
            return None
        if body == "clock_exchange":
            c = env.clock_exchange
            d = now_us()
            a = clock_sent.pop(c.exchange_id, None)
            if not c.response or a is None or a != c.source_send_us:
                print(f"<- clock_exchange {c.exchange_id}: NOT a matching response")
                return None
            self.stats["clock"] += 1
            b, cc = c.receiver_receive_us, c.receiver_send_us
            offset = ((b - a) + (cc - d)) / 2
            delay = (d - a) - (cc - b)
            print(f"<- clock_exchange {c.exchange_id}: A={a} B={b} C={cc} D={d} "
                  f"offset={offset:.0f} us delay={delay} us (C-B={cc - b} us)")
            return None
        if body in ("association", "control_command"):
            m = getattr(env, body)
            description = self.pending.pop(m.command_id, "?")
            print(f"<- {body} result command {m.command_id} ({description}): "
                  f"{'accepted' if m.accepted else 'REJECTED: ' + m.reason}")
            if m.accepted:
                self.stats["acks"] += 1
            else:
                self.stats["rejected_commands"] += 1
            return f"{description}:{'ok' if m.accepted else 'rejected'}"
        print(f"<- unexpected {body}")
        return None

    # -- UDP ---------------------------------------------------------------

    def feedback(self, udp, addr, sample, *, committed=True, epoch=None, game=None,
                 batch=None, event_index=0, outcome=None, duration_ms=40):
        env = self.envelope(self.run_id)
        f = env.feedback_result
        f.transaction.CopyFrom(sample.transaction)
        f.game_session_id = self.game_session if game is None else game
        f.writer_epoch = self.writer_epoch if epoch is None else epoch
        if committed:
            if batch is None:
                self.batch_id += 1
                batch = self.batch_id
            # Alternate per answered sample; sample IDs alone are all even with
            # --feedback-every 20, which produced only MISS.
            f.outcome = outcome or (self.pb.HIT if self.stats["feedback"] % 2 else self.pb.MISS)
            f.committed = True
            f.batch_id = batch
            f.event_index = event_index
            f.state_version = batch
            f.simulation_tick = batch
            f.cue.kind = self.pb.CUE_HIT if f.outcome == self.pb.HIT else self.pb.CUE_MISS
            f.cue.cue_id = batch
            f.cue.intensity = 1.0
            f.cue.duration_ms = duration_ms
            f.cue.electrical_eligible = True
        else:
            f.outcome = outcome or self.pb.STALE_INPUT
            f.committed = False
        udp.sendto(env.SerializeToString(deterministic=True), addr)
        return batch

    def on_input(self, udp, raw, addr):
        env = self.pb.Envelope.FromString(raw)
        if env.WhichOneof("body") != "controller_input":
            return
        sample = env.controller_input
        self.stats["inputs"] += 1
        version = sample.association_version
        self.inputs_by_version[version] = self.inputs_by_version.get(version, 0) + 1
        self.last_input[version] = (sample, addr)
        if self.record:
            a, g = sample.specific_force_m_s2, sample.angular_velocity_rad_s
            self.record.write(f"{now_us()},{sample.sample_id},{sample.t0_us},"
                              f"{sample.capture.value_us},{version},"
                              f"{a.x:.5f},{a.y:.5f},{a.z:.5f},{g.x:.5f},{g.y:.5f},{g.z:.5f},"
                              f"{int(sample.sensor_saturated)}\n")
        if env.run_id != self.run_id:
            print(f"   input {sample.sample_id}: run_id {env.run_id.hex()} != run_start")
        if sample.sample_id % self.args.feedback_every:
            return
        batch = self.feedback(udp, addr, sample)
        self.stats["feedback"] += 1
        if self.args.e17_negative and self.stats["feedback"] == 3:
            # Each of these must be rejected by the controller (feedback.c).
            self.feedback(udp, addr, sample, epoch=self.writer_epoch + 1)
            self.feedback(udp, addr, sample, game=os.urandom(16))
            self.feedback(udp, addr, sample, batch=batch, event_index=0)  # duplicate event
            bad = self.envelope(self.run_id)
            bad.feedback_result.transaction.CopyFrom(sample.transaction)
            bad.feedback_result.outcome = self.pb.STALE_INPUT
            bad.feedback_result.game_session_id = self.game_session
            bad.feedback_result.writer_epoch = self.writer_epoch
            bad.feedback_result.batch_id = 99  # commit identity on a failed outcome
            udp.sendto(bad.SerializeToString(deterministic=True), addr)
            self.stats["negative"] += 4
            print("-> sent 4 feedback_result the controller must reject (E17)")

    # -- main loop ---------------------------------------------------------

    def run(self):
        args = self.args
        server = socket.create_server((args.bind, args.control_port), reuse_port=False)
        udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        udp.bind((args.bind, args.udp_port))
        print(f"Control stub: TCP {args.bind}:{args.control_port}, UDP {args.bind}:{args.udp_port}")
        print(f"Expecting schema {self.expected_schema.hex()[:12]}, profile {self.expected_profile.hex()[:12]}")
        conn, peer = server.accept()
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        print(f"Controller connected from {peer[0]}:{peer[1]}")

        buffer = b""
        clock_sent = {}
        hb_seq = 0
        exchange_id = 0
        start = time.monotonic()
        next_hb = start
        next_clock = start + 0.5
        phase = "wait_hello"
        run_started_at = None
        repaired = False
        last_rx = time.monotonic()

        while True:
            t = time.monotonic()
            if phase not in ("wait_hello", "done") and t >= next_hb:
                hb_seq += 1
                self.send_heartbeat(conn, hb_seq)
                next_hb += 0.25
            if phase not in ("wait_hello", "done") and t >= next_clock:
                exchange_id += 1
                self.send_clock(conn, exchange_id, clock_sent)
                next_clock += 1.0
            if t - last_rx > 1.0 and phase != "wait_hello":
                print("!! no control frame from the controller for 1 s")
                break
            if run_started_at is not None:
                elapsed = t - run_started_at
                if args.repair_at and not repaired and elapsed >= args.repair_at:
                    repaired = True
                    self.send_command(conn, "pause")
                    phase = "repair_pause"
                if phase == "running" and elapsed >= args.duration:
                    self.send_command(conn, "run_stop", self.run_id)
                    phase = "stopping"

            readable, _, _ = select.select([conn, udp], [], [], 0.02)
            if udp in readable:
                raw, addr = udp.recvfrom(2048)
                self.on_input(udp, raw, addr)
            if conn not in readable:
                continue
            data = conn.recv(65536)
            if not data:
                print("Controller closed the connection")
                break
            buffer += data
            while len(buffer) >= 4:
                length = struct.unpack(">I", buffer[:4])[0]
                if len(buffer) < 4 + length:
                    break
                env = self.pb.Envelope.FromString(buffer[4:4 + length])
                buffer = buffer[4 + length:]
                last_rx = time.monotonic()
                event = self.on_frame(conn, env, clock_sent)
                if event == "hello_rejected":
                    return 1
                if event == "hello_ok":
                    phase = "pairing"
                    next_hb = time.monotonic()
                    self.association_version = 1
                    self.send_association(conn, 1)
                elif event == "association v1:ok":
                    self.send_command(conn, "resume")
                elif event == "resume:ok" and phase == "pairing":
                    self.send_command(conn, "run_start", self.run_id)
                elif event == "run_start:ok":
                    phase = "running"
                    run_started_at = time.monotonic()
                elif event == "pause:ok" and phase == "repair_pause":
                    self.association_version = 2
                    self.send_association(conn, 2)
                elif event == "association v2:ok":
                    self.send_command(conn, "resume")
                    phase = "repair_resume"
                elif event == "resume:ok" and phase == "repair_resume":
                    phase = "running"
                    if 1 in self.last_input:
                        # A late answer for a sample sent under association v1:
                        # it must not actuate (counted as retired, or as late
                        # if its 50 ms expiry already passed).
                        sample, addr = self.last_input[1]
                        self.feedback(udp, addr, sample)
                        self.stats["negative"] += 1
                        print(f"-> sent feedback for v1 sample {sample.sample_id} after "
                              "re-pairing (must not actuate)")
                elif event == "run_stop:ok":
                    phase = "done"
                    print(f"Run stopped. Stats: {self.stats}; inputs per association "
                          f"version: {self.inputs_by_version}")
                    # Keep the link alive briefly so trailing feedback is processed.
                    end = time.monotonic() + 0.5
                    while time.monotonic() < end:
                        hb_seq += 1
                        self.send_heartbeat(conn, hb_seq)
                        time.sleep(0.25)
                    conn.close()
                    ok = (self.stats["clock"] > 0 and self.stats["inputs"] > 0
                          and self.stats["rejected_commands"] == 0)
                    return 0 if ok else 1
        return 1


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--bind", default="0.0.0.0")
    parser.add_argument("--control-port", type=int, default=41040)
    parser.add_argument("--udp-port", type=int, default=41000)
    parser.add_argument("--duration", type=float, default=10.0, help="run length in seconds")
    parser.add_argument("--feedback-every", type=int, default=20,
                        help="answer every Nth sample (20 = 10 per second at 200 Hz)")
    parser.add_argument("--repair-at", type=float, default=0.0,
                        help="re-pair with association v2 after this many seconds of the run")
    parser.add_argument("--e17-negative", action="store_true",
                        help="send feedback_result the controller must reject")
    parser.add_argument("--proto-dir", type=Path, default=PROTO_DIR,
                        help="directory with motion.proto and reference-profile.json")
    parser.add_argument("--record", type=Path,
                        help="write every received controller_input to this CSV file")
    args = parser.parse_args()
    pb = load_schema(args.proto_dir)
    random.seed()
    stub = Stub(pb, args)
    try:
        sys.exit(stub.run())
    except KeyboardInterrupt:
        # Aborting closes the control connection; the controller must stop the
        # run, drop the association and reconnect.
        print(f"\nAborted. Stats: {stub.stats}; inputs per association version: "
              f"{stub.inputs_by_version}")
        sys.exit(130)
    finally:
        if stub.record:
            stub.record.close()
            print(f"Recorded {stub.stats['inputs']} inputs to {args.record}")


if __name__ == "__main__":
    main()

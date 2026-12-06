#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Silent-peer check for the controller's control-link expiry (E16/E26).

Plays the physics control side until a run is active (hello_result, association
v1, resume, run_start), then stops sending anything while keeping the TCP
connection open. The controller must close the connection when it has received
no control frame for 1 s (APP_CONNECTION_EXPIRY_MS, reference profile
connection_expiry), stop the run and reconnect.

The time is measured from the last frame this script sent to the moment the
controller closes the connection. Expected: 1.0 s plus at most the controller's
50 ms poll period and the network delay. The script keeps receiving the
controller's heartbeats while silent, so they are counted, and drains its
controller_input datagrams on UDP 41000 without answering them.

Usage: python silent_peer.py [--silent-after S] [--bind ADDR]
Requires the same Python environment as control_stub.py.
"""

import argparse
import os
import select
import socket
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from control_stub import PI_CLOCK_ID, PI_SENDER_ID, PROTO_DIR, load_schema  # noqa: E402

EXPIRY_S = 1.0
POLL_MARGIN_S = 0.05


class SilentPeer:
    def __init__(self, pb, args):
        self.pb = pb
        self.args = args
        self.session = os.urandom(16)
        self.seq = 0
        self.command_id = 2000
        self.last_sent = None

    def envelope(self, run_id=b"\0" * 16):
        self.seq += 1
        return self.pb.Envelope(major=0, minor=3, sender_id=PI_SENDER_ID,
                                sender_session_id=self.session, message_seq=self.seq,
                                sent_time_us=time.perf_counter_ns() // 1000,
                                clock_id=PI_CLOCK_ID, run_id=run_id)

    def send(self, conn, env):
        raw = env.SerializeToString(deterministic=True)
        conn.sendall(struct.pack(">I", len(raw)) + raw)
        self.last_sent = time.perf_counter()

    def command(self, conn, operation, run_id=b"\0" * 16):
        self.command_id += 1
        env = self.envelope(run_id)
        env.control_command.command_id = self.command_id
        env.control_command.operation = operation
        self.send(conn, env)
        print(f"-> {operation}")

    def run(self):
        args = self.args
        server = socket.create_server((args.bind, args.control_port))
        udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        udp.bind((args.bind, args.udp_port))
        print(f"Silent peer: TCP {args.bind}:{args.control_port}, UDP {args.bind}:{args.udp_port}")
        conn, peer = server.accept()
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        print(f"Controller connected from {peer[0]}:{peer[1]}")

        run_id = os.urandom(16)
        buffer = b""
        phase = "hello"
        silent_since = None
        run_started = None
        heartbeats_while_silent = 0
        inputs = 0
        hb_seq = 0
        next_hb = time.perf_counter()

        while True:
            now = time.perf_counter()
            # Our own heartbeats only until we go silent.
            if phase not in ("hello", "silent") and now >= next_hb:
                hb_seq += 1
                env = self.envelope()
                env.heartbeat.heartbeat_seq = hb_seq
                env.heartbeat.state = self.pb.NODE_READY
                self.send(conn, env)
                next_hb += 0.25
            if phase == "running" and now - run_started >= args.silent_after:
                phase = "silent"
                silent_since = self.last_sent
                print(f"== silent now (last frame sent {max(0.0, 1000 * (now - self.last_sent)):.0f} ms ago); "
                      "waiting for the controller to close the connection")
            if phase == "silent" and now - silent_since > 5.0:
                print("FAIL: the controller did not close the connection within 5 s")
                return 1

            readable, _, _ = select.select([conn, udp], [], [], 0.005)
            if udp in readable:
                udp.recvfrom(2048)
                inputs += 1
            if conn not in readable:
                continue
            try:
                data = conn.recv(65536)
            except (ConnectionResetError, ConnectionAbortedError):
                data = b""
            if not data:
                closed = time.perf_counter()
                if phase != "silent":
                    print(f"FAIL: connection closed in phase '{phase}', before going silent")
                    return 1
                elapsed = closed - silent_since
                ok = EXPIRY_S <= elapsed <= EXPIRY_S + POLL_MARGIN_S + 0.1
                print(f"Controller closed the connection {elapsed * 1000:.0f} ms after the last "
                      f"frame sent (expected {EXPIRY_S * 1000:.0f}–{(EXPIRY_S + POLL_MARGIN_S) * 1000:.0f} "
                      f"ms plus network delay)")
                print(f"While silent: {heartbeats_while_silent} controller heartbeats received; "
                      f"{inputs} controller_input datagrams in total (none answered)")
                print("PASS" if ok else "FAIL: outside the expected window")
                return 0 if ok else 1
            buffer += data
            while len(buffer) >= 4:
                length = struct.unpack(">I", buffer[:4])[0]
                if len(buffer) < 4 + length:
                    break
                env = self.pb.Envelope.FromString(buffer[4:4 + length])
                buffer = buffer[4 + length:]
                body = env.WhichOneof("body")
                if body == "heartbeat":
                    if phase == "silent":
                        heartbeats_while_silent += 1
                    continue
                if body == "hello" and phase == "hello":
                    reply = self.envelope()
                    reply.hello_result.accepted = True
                    reply.hello_result.game_session_id = os.urandom(16)
                    reply.hello_result.writer_epoch = 1
                    self.send(conn, reply)
                    print(f"<- hello (udp_port={env.hello.receive_udp_port}) -> accepted")
                    a = self.envelope()
                    a.association.controller.controller_id = env.sender_id
                    a.association.controller.session_id = env.sender_session_id
                    a.association.tracking_session_id = b"t" * 16
                    a.association.person_id = 3
                    a.association.association_version = 1
                    a.association.calibration_id = 11
                    a.association.player_slot = 1
                    a.association.right_hand = True
                    a.association.command_id = 1999
                    self.send(conn, a)
                    print("-> association v1")
                    phase = "pairing"
                    next_hb = time.perf_counter()
                elif body == "association":
                    if not env.association.accepted:
                        print(f"FAIL: association rejected: {env.association.reason}")
                        return 1
                    self.command(conn, "resume")
                elif body == "control_command":
                    c = env.control_command
                    if not c.accepted:
                        print(f"FAIL: {c.operation} rejected: {c.reason}")
                        return 1
                    print(f"<- {c.operation} accepted")
                    if c.operation == "resume":
                        self.command(conn, "run_start", run_id)
                    elif c.operation == "run_start":
                        phase = "running"
                        run_started = time.perf_counter()


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--bind", default="0.0.0.0")
    parser.add_argument("--control-port", type=int, default=41040)
    parser.add_argument("--udp-port", type=int, default=41000)
    parser.add_argument("--silent-after", type=float, default=2.0,
                        help="seconds of active run before going silent")
    parser.add_argument("--proto-dir", type=Path, default=PROTO_DIR)
    args = parser.parse_args()
    pb = load_schema(args.proto_dir)
    try:
        sys.exit(SilentPeer(pb, args).run())
    except KeyboardInterrupt:
        sys.exit(130)


if __name__ == "__main__":
    main()

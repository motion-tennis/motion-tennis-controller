#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Trace collector: receives motion.trace.v1.TraceBatch datagrams and writes trace-v1 JSONL.

Implements the proposed live wire encoding (documentation spec/trace.proto,
ADR 0013) and its normalization rules (debug-units docs/trace-format.md,
"Live wire encoding"). The output can be checked with the debug-units auditor:

    python scripts/check_trace.py <output.jsonl>

Collector-side loss (rejected datagrams, batch/event sequence gaps, LOG_DROP
cross-check) is written to <output>.collector.json; records are never filled
in or renumbered.

Requirements: pip install protobuf grpcio-tools
Usage:        python trace_collector.py [--port 41030] [--out FILE] [--check DEBUG_UNITS_DIR]
"""

import argparse
import collections
import datetime
import importlib
import json
import pathlib
import signal
import socket
import subprocess
import sys
import tempfile
import time

PROTO_DIR = pathlib.Path(__file__).resolve().parent.parent / "proto"
MAX_DATAGRAM = 1200
WIRE_MAJOR, WIRE_MINOR = 1, 0
UINT56_MAX = (1 << 56) - 1
STATUS_PERIOD_S = 1.0

# Reference targets of spec/reference-profile.json (timing_us).
RESPONSE_DEADLINE_US = 30000
ELECTRICAL_DEADLINE_US = 40000
TRANSACTION_TIMEOUT_US = 50000

# TraceEvent fields copied to details as decimal strings when nonzero.
NUMERIC_DETAILS = ("cue_id", "message_seq", "batch_id", "query_id", "event_index", "writer_epoch",
                   "state_version", "simulation_tick", "frame_id", "person_id",
                   "association_version", "calibration_id", "clock_mapping_id", "queue_depth",
                   "trigger_config_id", "count")


def load_proto_modules():
    """Generates trace_pb2 and motion_pb2 into a temporary directory and imports them."""
    out_dir = pathlib.Path(tempfile.mkdtemp(prefix="trace_pb2_"))
    for name in ("trace.proto", "motion.proto"):
        args = [f"-I{PROTO_DIR}", f"--python_out={out_dir}", str(PROTO_DIR / name)]
        try:
            from grpc_tools import protoc  # bundled protoc, also works on Windows
            if protoc.main(["protoc"] + args) != 0:
                sys.exit(f"protoc (grpc_tools) failed for {name}")
        except ImportError:
            subprocess.run(["protoc"] + args, check=True)
    sys.path.insert(0, str(out_dir))
    return importlib.import_module("trace_pb2"), importlib.import_module("motion_pb2")


def dec(value):
    """Canonical unsigned decimal string of trace-v1."""
    return str(int(value))


def enum_name(enum_type, value):
    try:
        return enum_type.Name(value).lower()
    except ValueError:
        return f"unknown_{value}"


class Rejected(Exception):
    """A datagram that is not accepted; the reason is counted."""


class Source:
    """Sequence bookkeeping for one (source_id, source_session_id)."""

    def __init__(self):
        self.next_batch_seq = None
        self.batch_gaps = 0
        self.seen_seq = set()
        self.highest_seq = -1
        self.duplicate_events = 0
        self.events = 0
        self.log_drop_sum = 0
        self.dropped_events_total = 0
        self.oldest_retained_event_seq = None


class Collector:
    def __init__(self, tpb, mpb, run_id):
        self.tpb = tpb
        self.mpb = mpb
        self.run_id = run_id
        self.sources = collections.defaultdict(Source)
        self.rejected = collections.Counter()
        self.partial_batches = 0
        self.batches = 0
        self.events = 0
        envelope = mpb.Envelope.DESCRIPTOR
        self.body_names = {f.number: f.name for f in envelope.oneofs_by_name["body"].fields}

    def session_hex(self, batch, ref):
        if ref == 0:
            return batch.source_session_id.hex()
        if ref > len(batch.session_ids):
            raise Rejected("session_ref_out_of_range")
        return batch.session_ids[ref - 1].hex()

    def convert(self, data):
        """Returns the JSONL records of one datagram or raises Rejected."""
        tpb = self.tpb
        if len(data) > MAX_DATAGRAM:
            raise Rejected("oversized")
        batch = tpb.TraceBatch()
        try:
            batch.ParseFromString(data)
        except Exception as exc:  # noqa: BLE001 - any decode error
            raise Rejected("undecodable") from exc
        if batch.major != WIRE_MAJOR:
            raise Rejected("wrong_major_version")
        if batch.minor == WIRE_MINOR and batch.SerializeToString(deterministic=True) != data:
            raise Rejected("not_canonical")
        if batch.minor > WIRE_MINOR:
            self.partial_batches += 1
        if len(batch.source_session_id) != 16 or len(batch.run_id) not in (0, 16):
            raise Rejected("bad_identity_length")
        if any(len(s) != 16 for s in batch.session_ids):
            raise Rejected("bad_identity_length")
        if batch.run_id and batch.run_id.hex() != self.run_id:
            raise Rejected("foreign_run")

        source_key = (dec(batch.source_id), batch.source_session_id.hex())
        records = []
        for index, ev in enumerate(batch.events):
            mono = batch.base_mono_us + ev.mono_us_delta
            if not 0 <= mono <= UINT56_MAX:
                raise Rejected("time_out_of_range")
            records.append(self.event_record(batch, source_key, batch.first_event_seq + index, mono, ev))

        # Accept: sequence bookkeeping (gaps are evidence, never filled).
        src = self.sources[source_key]
        if src.next_batch_seq is not None and batch.batch_seq != src.next_batch_seq:
            src.batch_gaps += max(0, batch.batch_seq - src.next_batch_seq)
        src.next_batch_seq = batch.batch_seq + 1
        src.dropped_events_total = max(src.dropped_events_total, batch.dropped_events_total)
        src.oldest_retained_event_seq = batch.oldest_retained_event_seq
        kept = []
        for record, ev in zip(records, batch.events):
            seq = int(record["event_seq"])
            if seq in src.seen_seq:
                src.duplicate_events += 1  # keep the first copy
                continue
            src.seen_seq.add(seq)
            src.highest_seq = max(src.highest_seq, seq)
            src.events += 1
            if ev.type == tpb.LOG_DROP:
                src.log_drop_sum += ev.count
            kept.append(record)
        self.batches += 1
        self.events += len(kept)
        return kept

    def event_record(self, batch, source_key, seq, mono, ev):
        tpb = self.tpb
        details = {}
        transaction = None
        if ev.HasField("transaction"):
            transaction = {
                "controller_id": dec(ev.transaction.controller_id),
                "session_id": self.session_hex(batch, ev.transaction.session_ref),
                "request_seq": dec(ev.transaction.request_seq),
            }
        if ev.type == tpb.APPLICATION_RESPONSE:
            details["outcome"] = enum_name(self.mpb.Outcome, ev.outcome)
            details["electrical_output"] = None if ev.output == tpb.OUTPUT_NONE else enum_name(tpb.Output, ev.output)
        elif ev.output != tpb.OUTPUT_NONE:
            details["output"] = enum_name(tpb.Output, ev.output)
        elif ev.outcome:
            details["outcome"] = enum_name(self.mpb.Outcome, ev.outcome)
        if ev.reason:
            details["reason"] = enum_name(tpb.Reason, ev.reason)
        if ev.sample_id:
            details["imu_sample_ids"] = [dec(ev.sample_id)]
        for name in NUMERIC_DETAILS:
            value = getattr(ev, name)
            if value:
                details[name] = dec(value)
        if ev.message_type:
            details["message_type"] = self.body_names.get(ev.message_type, f"unknown_{ev.message_type}")
        if ev.game_session_ref:
            details["game_session_id"] = self.session_hex(batch, ev.game_session_ref)
        if ev.HasField("capture_uncertainty_us"):
            details["capture_uncertainty_us"] = dec(ev.capture_uncertainty_us)
        if ev.members:
            details["transactions"] = [
                {"controller_id": dec(m.controller_id), "session_id": self.session_hex(batch, m.session_ref),
                 "request_seq": dec(m.request_seq)} for m in ev.members]
        if ev.HasField("trigger"):
            details["trigger_controller_id"] = dec(ev.trigger.controller_id)
            details["trigger_session_id"] = self.session_hex(batch, ev.trigger.session_ref)
            details["trigger_id"] = dec(ev.trigger.trigger_id)
        for name, enum_type in (("trigger_boundary", tpb.TriggerBoundary), ("link_status", tpb.LinkStatus),
                                ("link_rule", tpb.LinkRule)):
            value = getattr(ev, name)
            if value:
                details[name] = enum_name(enum_type, value)
        return {
            "record_type": "event",
            "run_id": self.run_id,
            "source_id": source_key[0],
            "source_session_id": source_key[1],
            "event_seq": dec(seq),
            "clock_id": dec(batch.clock_id),
            "mono_us": dec(mono),
            "event": enum_name(tpb.EventType, ev.type),
            "transaction": transaction,
            "details": details,
        }

    def summary(self):
        sources = {}
        for (source_id, session), src in self.sources.items():
            seq_gaps = src.highest_seq + 1 - len(src.seen_seq) if src.seen_seq else 0
            first = min(src.seen_seq) if src.seen_seq else None
            sources[f"{source_id}/{session}"] = {
                "events": src.events,
                "first_event_seq": first,
                # Records sent before the collector listened (part of the sequence gaps).
                "missed_before_start": first or 0,
                "event_sequence_gaps": seq_gaps,
                "batch_sequence_gaps": src.batch_gaps,
                "duplicate_events": src.duplicate_events,
                "reported_log_drop_sum": src.log_drop_sum,
                "dropped_events_total": src.dropped_events_total,
                # A difference means a LOG_DROP event itself was lost.
                "unreported_log_drop": max(0, src.dropped_events_total - src.log_drop_sum),
                "oldest_retained_event_seq": src.oldest_retained_event_seq,
            }
        return {"run_id": self.run_id, "batches": self.batches, "events": self.events,
                "partially_understood_batches": self.partial_batches,
                "rejected_datagrams": dict(self.rejected), "sources": sources}

    def status_line(self, rate):
        gaps = sum((s.highest_seq + 1 - len(s.seen_seq)) for s in self.sources.values() if s.seen_seq)
        batch_gaps = sum(s.batch_gaps for s in self.sources.values())
        drops = sum(s.dropped_events_total for s in self.sources.values())
        return (f"sources {len(self.sources)} | batches {self.batches} | events {self.events} "
                f"({rate:.0f}/s) | seq gaps {gaps} | batch gaps {batch_gaps} | ring loss {drops} | "
                f"rejected {sum(self.rejected.values())}")


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--port", type=int, default=41030)
    parser.add_argument("--out", type=pathlib.Path,
                        help="output JSONL (default: traces/run-<timestamp>.jsonl next to this tool)")
    parser.add_argument("--run-id", help="run ID (default: run-<timestamp>)")
    parser.add_argument("--synthetic", action="store_true",
                        help="mark the run as synthetic (generated/replayed, not live hardware)")
    parser.add_argument("--check", type=pathlib.Path, metavar="DEBUG_UNITS_DIR",
                        help="run debug-units scripts/check_trace.py on the output when stopping")
    args = parser.parse_args()

    stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
    run_id = args.run_id or f"run-{stamp}"
    out = args.out or pathlib.Path(__file__).resolve().parent / "traces" / f"{run_id}.jsonl"
    out.parent.mkdir(parents=True, exist_ok=True)

    # Stop on SIGTERM like on Ctrl+C, so the summary is always written.
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))
    tpb, mpb = load_proto_modules()
    collector = Collector(tpb, mpb, run_id)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", args.port))
    sock.settimeout(0.2)

    header = {
        "record_type": "run", "trace_version": "1", "run_id": run_id, "synthetic": args.synthetic,
        "response_deadline_us": dec(RESPONSE_DEADLINE_US),
        "electrical_deadline_us": dec(ELECTRICAL_DEADLINE_US),
        "transaction_timeout_us": dec(TRANSACTION_TIMEOUT_US),
        "run_id_assigned_by_collector": True,
        "collector": {"wire_version": f"{WIRE_MAJOR}.{WIRE_MINOR}", "port": args.port},
    }
    print(f"Collecting trace batches on UDP {args.port} into {out}")
    print("Stop: press BOOT on the controller (pause sampling), wait 1 s, then Ctrl+C.", flush=True)

    last_status, last_events = time.monotonic(), 0
    with out.open("w", encoding="utf-8", newline="\n") as f:
        f.write(json.dumps(header, separators=(",", ":")) + "\n")
        try:
            while True:
                try:
                    data, _addr = sock.recvfrom(2048)
                except socket.timeout:
                    data = None
                if data is not None:
                    try:
                        for record in collector.convert(data):
                            f.write(json.dumps(record, separators=(",", ":")) + "\n")
                    except Rejected as exc:
                        collector.rejected[str(exc)] += 1
                now = time.monotonic()
                if now - last_status >= STATUS_PERIOD_S:
                    rate = (collector.events - last_events) / (now - last_status)
                    print(collector.status_line(rate), flush=True)
                    f.flush()
                    last_status, last_events = now, collector.events
        except KeyboardInterrupt:
            pass

    summary_path = out.with_suffix(".collector.json")
    summary = collector.summary()
    summary_path.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(f"\nWrote {collector.events} events to {out}\nCollector summary: {summary_path}")
    print(json.dumps(summary, indent=2))
    for name, src in summary["sources"].items():
        if src["missed_before_start"]:
            print(f"WARNING {name}: the first {src['missed_before_start']} records were sent before the "
                  "collector started; the trace is incomplete. Start the collector first, then reset the controller.")

    if args.check:
        checker = args.check / "scripts" / "check_trace.py"
        print(f"\nRunning {checker} ...", flush=True)
        result = subprocess.run([sys.executable, str(checker), str(out)], check=False)
        print(f"check_trace.py exit status {result.returncode} (0 = supported local trace checks passed)")


if __name__ == "__main__":
    main()

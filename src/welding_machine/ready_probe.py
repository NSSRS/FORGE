"""Operator-run E02 handshake. Every write keeps E01 and all action bits zero."""

import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import signal
import time

from .client import WelderClient
from .cli import _number
from .feedback import decode_feedback_words


MODE_MASK = 0x001C
READY_MASK = 0x0002


def _inactive_feedback(words):
    feedback = decode_feedback_words(words)
    flags = feedback["signals"]
    if flags["arc_established"] or flags["welding"] or feedback["voltage_v"] or feedback["current_a"]:
        raise ValueError("Device reports arc, welding or nonzero output; do not continue")
    if not flags["communication_ready"]:
        raise ValueError("Communication-ready feedback is not set")
    if flags["setpoint_out_of_range"]:
        raise ValueError("Device reports setpoint out of range")
    if not ((flags["power_source_fault"] and feedback["fault_code"] == 31) or
            (not flags["power_source_fault"] and feedback["fault_code"] == 0)):
        raise ValueError("Unexpected fault or inconsistent fault feedback")
    return feedback


def run_probe(client, *, control_address, feedback_address, seconds=2.0,
              clock=time.monotonic, wait=time.sleep):
    if isinstance(seconds, bool) or not math.isfinite(seconds) or not 0 < seconds <= 5:
        raise ValueError("Duration must be greater than zero and at most 5 seconds")
    report = {"time_utc": datetime.now(timezone.utc).isoformat(),
              "result": "not_started", "control_address": control_address,
              "feedback_address": feedback_address, "requested_seconds": seconds,
              "arc_command_written": False, "physical_arc_off_verified": False,
              "writes_attempted": [], "samples": []}
    base = None
    attempted = False
    status = 2

    def sample(label):
        words = client.read("input-registers", feedback_address, count=4)
        decoded = decode_feedback_words(words)
        report["samples"].append({"phase": label, "monotonic": clock(), "feedback": decoded})
        _inactive_feedback(words)
        return decoded

    def write_control(word):
        # This function has no path to E01, gas, wire, reset, touch, or setpoints.
        if base is None or word not in (base, base | READY_MASK) or word & ~(MODE_MASK | READY_MASK):
            raise ValueError("Refusing a control word outside the E02-only contract")
        report["writes_attempted"].append(word)
        client.write_registers(control_address, [word])

    try:
        initial = client.read("holding-registers", control_address, count=4)
        report["initial_command_words"] = list(initial)
        control = initial[0]
        if control & ~MODE_MASK or ((control & MODE_MASK) >> 2) > 3:
            raise ValueError("Initial control word must contain only a known mode, with E01/E02 and all actions off")
        base = control
        sample("before")
        deadline = clock() + seconds
        attempted = True  # Clear even if the enable acknowledgement is lost.
        write_control(base | READY_MASK)
        report["ready_write_acknowledged"] = True
        last_ready = False
        while clock() < deadline:
            observed = client.read("holding-registers", control_address, count=1)[0]
            if observed != (base | READY_MASK):
                raise ValueError("E02 readback mismatch or another writer changed the control word")
            if clock() >= deadline:
                break
            feedback = sample("ready")
            last_ready = not feedback["signals"]["power_source_fault"] and feedback["fault_code"] == 0
            remaining = deadline - clock()
            if remaining > 0:
                wait(min(0.1, remaining))
        report["result"] = "ready_observed" if last_ready else "ready_not_confirmed"
        status = 0 if last_ready else 2
    except KeyboardInterrupt:
        report["result"] = "interrupted"
        report["error"] = "Operator interruption; attempting E02 clear"
        status = 130
    except Exception as exc:
        report["result"] = "failed" if attempted else "preflight_refused"
        report["error"] = f"{type(exc).__name__}: {exc}"
        status = 2
    finally:
        if attempted:
            previous_handlers = {}
            # A second Ctrl+C/SIGTERM must not skip the bounded clear attempt.
            try:
                for signum in (signal.SIGINT, signal.SIGTERM):
                    previous_handlers[signum] = signal.signal(signum, signal.SIG_IGN)
            except ValueError:
                pass  # Unit tests may call this function outside the main thread.
            try:
                write_control(base)
                report["clear_acknowledged"] = True
                final_words = client.read("holding-registers", control_address, count=4)
                report["final_command_words"] = list(final_words)
                report["e02_clear_readback"] = final_words[0] == base
                report["other_registers_unchanged"] = list(final_words[1:]) == list(initial[1:])
                if not report["e02_clear_readback"] or not report["other_registers_unchanged"]:
                    raise ValueError("Clear readback mismatch or another writer changed the remaining registers")
                sample("after_clear")
            except BaseException as exc:
                report["clear_error"] = f"{type(exc).__name__}: {exc}"
                report["result"] = "clear_unverified"
                report["operator_action"] = "Use the independent welder power disconnect; do not retry readiness"
                status = 2
            finally:
                for signum, handler in previous_handlers.items():
                    signal.signal(signum, handler)
    return report, status


def _interrupt(_signum, _frame):
    raise KeyboardInterrupt


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", required=True)
    parser.add_argument("--tcp-port", type=int, default=502)
    parser.add_argument("--unit", type=_number, required=True)
    parser.add_argument("--control-address", type=_number, required=True)
    parser.add_argument("--feedback-address", type=_number, required=True)
    parser.add_argument("--seconds", type=float, default=2.0)
    parser.add_argument("--timeout", type=float, default=0.3)
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--report", type=Path)
    args = parser.parse_args(argv)
    try:
        if not math.isfinite(args.seconds) or not 0 < args.seconds <= 5:
            raise ValueError("--seconds must be greater than zero and at most 5")
        if not math.isfinite(args.timeout) or not 0 < args.timeout <= 1:
            raise ValueError("--timeout must be greater than zero and at most 1 second")
        if not args.host.strip() or not 1 <= args.tcp_port <= 65535 or not 0 <= args.unit <= 255:
            raise ValueError("Invalid host, TCP port or unit")
        if not 0 <= args.control_address <= 65532 or not 0 <= args.feedback_address <= 65532:
            raise ValueError("Four-register addresses must be in 0..65532")
        # Reserve the report before constructing any transport or sending requests.
        output = None
        if args.report:
            args.report.parent.mkdir(parents=True, exist_ok=True)
            output = args.report.open("x", encoding="utf-8")
    except (ValueError, OSError) as exc:
        print(json.dumps({"result": "rejected", "error": str(exc)}))
        return 2

    report = {"result": "preview", "endpoint": f"{args.host}:{args.tcp_port}", "unit": args.unit,
              "control_address": args.control_address, "feedback_address": args.feedback_address,
              "requested_seconds": args.seconds, "arc_command_written": False,
              "plan": "Require inactive control/feedback, preserve mode, set E02 only, observe, then clear E02 and verify readback",
              "limitation": "Cleanup is best effort; process exit, network loss or power loss may prevent clear"}
    status = 0
    client = None
    previous_term = None
    try:
        if args.execute:
            previous_term = signal.signal(signal.SIGTERM, _interrupt)
            client = WelderClient.tcp(args.host, unit=args.unit, port=args.tcp_port, timeout=args.timeout)
            report, status = run_probe(client, control_address=args.control_address,
                                       feedback_address=args.feedback_address, seconds=args.seconds)
            report.update(endpoint=f"{args.host}:{args.tcp_port}", unit=args.unit)
    except (Exception, KeyboardInterrupt) as exc:
        report.update(result="failed", error=f"{type(exc).__name__}: {exc}")
        status = 2
    finally:
        if client is not None:
            try:
                client.close()
            except Exception as exc:
                report["close_error"] = str(exc)
                status = 2
        if previous_term is not None:
            signal.signal(signal.SIGTERM, previous_term)
        if output is not None:
            try:
                with output:
                    json.dump(report, output, indent=2)
                    output.write("\n")
            except OSError as exc:
                report["report_error"] = str(exc)
                status = 2
    print(json.dumps(report, indent=2))
    return status

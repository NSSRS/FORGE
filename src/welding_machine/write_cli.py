"""Preview or explicitly send the supplied welder command-register map."""

import argparse
import json
import math
from pathlib import Path
import sys
import time

from .client import WelderClient, WelderError
from .cli import _number
from .registers import ControlWord, SendImage, MODES, SIGNAL_BITS, decode_send_words


def _parser():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest="transport", required=True)
    preview = modes.add_parser("preview", help="Build register words without opening a connection")
    rtu = modes.add_parser("rtu", help="Direct Modbus RTU over documented serial wiring")
    rtu.add_argument("--port", required=True)
    rtu.add_argument("--baudrate", type=int, required=True)
    rtu.add_argument("--parity", choices=("N", "E", "O"), required=True)
    rtu.add_argument("--stopbits", choices=(1, 2), type=int, required=True)
    tcp = modes.add_parser("tcp", help="Modbus TCP endpoint or Modbus TCP-to-RTU/CAN gateway")
    tcp.add_argument("--host", required=True)
    tcp.add_argument("--tcp-port", type=int, default=502)
    for mode in (rtu, tcp):
        mode.add_argument("--unit", type=_number, required=True)
        mode.add_argument("--timeout", type=float, default=1.0)
    for mode in (preview, rtu, tcp):
        mode.add_argument("--address", type=_number, required=True,
                          help="Actual zero-based PDU address of send register 0; no assumed base")
        mode.add_argument("--mode", choices=MODES, required=True)
        for name in SIGNAL_BITS:
            mode.add_argument("--" + name.replace("_", "-"), action="store_true")
        mode.add_argument("--job", type=int, help="JOB register 1 low byte, 0..30")
        mode.add_argument("--primary-raw", type=_number, help="Register 2 unsigned word; no assumed A or m/min scaling")
        mode.add_argument("--secondary-raw", type=_number, help="Register 3 unsigned word; no assumed V or percent scaling")
        mode.add_argument("--single-register", action="store_true", help="Use FC06 for control-only writes; default FC16")
        mode.add_argument("--hold-seconds", type=float,
                          help="Required for action bits: wait 0 < seconds <= 60 after acknowledgement, then clear all flags")
        mode.add_argument("--readback", action="store_true", help="Optionally compare FC03 command-register readback")
        mode.add_argument("--execute", action="store_true", help="Perform the displayed write(s); otherwise preview only")
        mode.add_argument("--report", type=Path, help="Save JSON to a new file; existing reports are never overwritten")
    return parser


def _send(client, request):
    if request["function"] == 6:
        client.write_register(request["address"], request["values"][0])
    else:
        client.write_registers(request["address"], request["values"])


def _check_readback(client, request):
    words = client.read("holding-registers", request["address"], count=request["count"])
    result = {"values": list(words), "matches": list(words) == request["values"],
              "decoded_send_registers": decode_send_words(words)}
    return result


def main(argv=None):
    parser = _parser()
    args = parser.parse_args(argv)
    report_file = None
    try:
        control = ControlWord(MODES[args.mode], **{name: getattr(args, name) for name in SIGNAL_BITS})
        image = SendImage(control, job=args.job, primary_raw=args.primary_raw, secondary_raw=args.secondary_raw)
        request = image.request(args.address, single=args.single_register)
        if args.transport == "preview" and args.execute:
            raise ValueError("Preview has no transport; omit --execute")
        if args.hold_seconds is not None and (not math.isfinite(args.hold_seconds) or not 0 < args.hold_seconds <= 60):
            raise ValueError("hold-seconds must be finite and greater than 0, at most 60")
        if control.has_action and args.hold_seconds is None:
            raise ValueError("Action bits require --hold-seconds; the tester clears them on exit")
        if not control.has_action and args.hold_seconds is not None:
            raise ValueError("hold-seconds requires a weld/gas/wire/reset/touch action")
        if control.weld_start and not control.robot_ready:
            raise ValueError("The tester requires --robot-ready together with --weld-start")
        release = SendImage(control.cleared()).request(args.address, single=args.single_register)
        evidence = {"result": "preview", "transport": args.transport, "request": request,
                    "decoded_send_registers": decode_send_words(image.words),
                    "bit_numbering": "E01=bit0 (LSB), to be verified on the installed interface",
                    "setpoint_scaling": "raw; physical scaling unconfirmed",
                    "release_request": release if control.has_action else None,
                    "hold_seconds": args.hold_seconds, "readback_requested": args.readback}
        if args.transport != "preview":
            evidence["unit"] = args.unit
            evidence["endpoint"] = ({"port": args.port, "baudrate": args.baudrate,
                                     "parity": args.parity, "stopbits": args.stopbits}
                                    if args.transport == "rtu" else {"host": args.host, "tcp_port": args.tcp_port})
        if args.report:
            args.report.parent.mkdir(parents=True, exist_ok=True)
            report_file = args.report.open("x", encoding="utf-8")  # Fail before I/O if evidence cannot be saved.
    except (ValueError, OSError) as exc:
        print(f"Welder command rejected: {exc}", file=sys.stderr)
        return 2

    status = 0
    if args.execute:
        attempted = False
        client = None
        try:
            if args.transport == "rtu":
                client = WelderClient.rtu(args.port, unit=args.unit, baudrate=args.baudrate,
                                          parity=args.parity, stopbits=args.stopbits, timeout=args.timeout)
            else:
                client = WelderClient.tcp(args.host, unit=args.unit, port=args.tcp_port, timeout=args.timeout)
            attempted = True
            _send(client, request)
            evidence["result"] = "acknowledged"
            if args.readback:
                evidence["readback"] = _check_readback(client, request)
                if not evidence["readback"]["matches"]:
                    raise WelderError("Command-register readback mismatch (not a physical status reading)")
            if control.has_action:
                time.sleep(args.hold_seconds)
        except KeyboardInterrupt:
            evidence.update(result="interrupted", error="Operator interruption")
            status = 130
        except (ValueError, WelderError, OSError) as exc:
            evidence.update(result="failed", error=str(exc))
            status = 2
        finally:
            if client is not None:
                try:
                    if control.has_action and attempted:
                        # A distinct all-flags-off request, never a replay of an uncertain start.
                        try:
                            _send(client, release)
                            evidence["release_acknowledged"] = True
                            if args.readback:
                                evidence["release_readback"] = _check_readback(client, release)
                                if not evidence["release_readback"]["matches"]:
                                    raise WelderError("Release command-register readback mismatch")
                        except (WelderError, OSError, ValueError, KeyboardInterrupt) as exc:
                            evidence["release_error"] = str(exc) or "Release interrupted"
                            evidence["result"] = "failed"
                            status = 2
                finally:
                    client.close()
    text = json.dumps(evidence, indent=2) + "\n"
    try:
        if report_file is not None:
            report_file.write(text)
            report_file.close()
        print(text, end="")
    except OSError as exc:
        print(f"Welder evidence output failed: {exc}", file=sys.stderr)
        return 2
    return status

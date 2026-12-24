"""Read one documented Modbus address block from a welding machine."""

import argparse
import json
import sys

from .client import READ_TABLES, WelderClient, WelderError
from .feedback import decode_feedback_words


def _number(value):
    """Accept decimal and 0x-prefixed hexadecimal addresses and unit IDs."""
    return int(value, 16 if value.lower().startswith("0x") else 10)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest="transport", required=True)
    rtu = modes.add_parser("rtu", help="Local Modbus RTU serial port")
    rtu.add_argument("--port", required=True, help="Serial device, for example /dev/ttyUSB0")
    rtu.add_argument("--baudrate", required=True, type=int)
    rtu.add_argument("--parity", required=True, choices=("N", "E", "O"))
    rtu.add_argument("--stopbits", required=True, choices=(1, 2), type=int)
    tcp = modes.add_parser("tcp", help="Native Modbus TCP or a Modbus TCP-to-RTU gateway")
    tcp.add_argument("--host", required=True)
    tcp.add_argument("--tcp-port", type=int, default=502)

    for mode in (rtu, tcp):
        mode.add_argument("--unit", required=True, type=_number, help="Vendor-documented unit ID")
        mode.add_argument("--table", required=True, choices=READ_TABLES)
        mode.add_argument("--address", required=True, type=_number, help="Zero-based protocol address")
        mode.add_argument("--count", type=int, default=1)
        mode.add_argument("--timeout", type=float, default=1.0, help="Connection and response timeout in seconds")

        mode.add_argument("--decode-feedback", action="store_true",
                          help="Decode the supplied A01-A64 map; requires four register words")

    args = parser.parse_args(argv)
    try:
        if args.decode_feedback and (args.count != 4 or args.table not in
                                     ("holding-registers", "input-registers")):
            raise ValueError("--decode-feedback requires --count 4 and a register table")
        if args.transport == "rtu":
            client = WelderClient.rtu(
                args.port, unit=args.unit, baudrate=args.baudrate, parity=args.parity,
                stopbits=args.stopbits, timeout=args.timeout,
            )
        else:
            client = WelderClient.tcp(
                args.host, unit=args.unit, port=args.tcp_port, timeout=args.timeout,
            )
        with client:
            values = client.read(args.table, args.address, count=args.count)
    except (ValueError, WelderError) as exc:
        print(f"Welder read failed: {exc}", file=sys.stderr)
        return 2
    result = dict(transport=args.transport, unit=args.unit, table=args.table,
                  address=args.address, count=args.count, values=values)
    if args.decode_feedback:
        result["decoded_feedback"] = decode_feedback_words(values)
    print(json.dumps(result, indent=2 if args.decode_feedback else None))
    return 0

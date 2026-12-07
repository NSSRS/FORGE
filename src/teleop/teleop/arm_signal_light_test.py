"""Finite, ROS-free USB lamp check; no motor commands or radio input handling."""
import argparse
import math
import sys
import time


PERIOD = 0.05  # 20 Hz, comfortably inside the firmware's 300 ms timeout.
SILENCE_SECONDS = 1.0


def write_color(stream, color):
    value = ord(color)
    frame = bytes((0xA5, value, value ^ 0xFF))
    if stream.write(frame) != len(frame):
        raise OSError("Incomplete light frame write")


def send_for(stream, color, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        write_color(stream, color)
        # Discard any radio CSV from a combined sketch; never interpret input.
        stream.reset_input_buffer()
        time.sleep(min(PERIOD, max(0.0, end - time.monotonic())))


def run_sequence(stream, seconds, color=None):
    if color is not None:
        print(f"Sending {color} for {seconds:g} s", flush=True)
        send_for(stream, color, seconds)
        return
    for state, expected in (("R", "steady red"), ("G", "steady green"),
                            ("Y", "yellow blinking at 1 Hz")):
        print(f"Sending {state} for {seconds:g} s: expect {expected}", flush=True)
        send_for(stream, state, seconds)
    print("Sending G for 1 s before the timeout check", flush=True)
    send_for(stream, "G", 1.0)
    print("No frames for 1 s: expect red after 300 ms; keep ESP32 powered", flush=True)
    time.sleep(SILENCE_SECONDS)


def positive_seconds(value):
    seconds = float(value)
    if not math.isfinite(seconds) or not 0 < seconds <= 60:
        raise argparse.ArgumentTypeError("seconds must be finite, greater than 0 and at most 60")
    return seconds


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Check an ESP32 arm light without ROS or motor access. "
                    "Outputs must be enabled in the sketch after verifying lamp wiring.")
    destination = parser.add_mutually_exclusive_group(required=True)
    destination.add_argument("--port", help="Explicit ESP32 USB device; no automatic discovery")
    destination.add_argument("--dry-run", action="store_true", help="Show frames without opening serial")
    parser.add_argument("--seconds", type=positive_seconds, default=3.0, help="Seconds per color (default: 3)")
    parser.add_argument("--color", choices=("R", "Y", "G"), help="Test one color instead of the full sequence")
    args = parser.parse_args(argv)

    if args.dry_run:
        for color in (args.color,) if args.color else ("R", "G", "Y"):
            value = ord(color)
            print(f"{color}: {bytes((0xA5, value, value ^ 0xFF)).hex(' ').upper()}, "
                  f"20 Hz for {args.seconds:g} s")
        if args.color is None:
            print("Then G for 1 s, silence for 1 s (expect red after 300 ms).")
        print("Startup and final command: R. No serial device opened.")
        return 0

    try:
        from serial import Serial
    except ImportError:
        print("pyserial is required: install python3-serial or use the workspace .venv.", file=sys.stderr)
        return 2

    stream = None
    result = 0
    try:
        # Use a separate instance so cleanup also covers a failed open.
        stream = Serial(port=None, baudrate=115200, timeout=0, write_timeout=0.2,
                        exclusive=True)
        stream.dtr = False
        stream.rts = False
        stream.port = args.port
        stream.open()
        print(f"Opened {args.port} at 115200 baud; sending red during 2 s startup", flush=True)
        send_for(stream, "R", 2.0)
        run_sequence(stream, args.seconds, args.color)
    except KeyboardInterrupt:
        print("Interrupted; requesting red", file=sys.stderr)
        result = 130
    except (OSError, ValueError) as error:
        print(f"Light test failed: {error}", file=sys.stderr)
        result = 1
    finally:
        if stream is not None and stream.is_open:
            try:
                write_color(stream, "R")
            except (OSError, ValueError) as error:
                print(f"Final red write failed: {error}; powered firmware should time out to red", file=sys.stderr)
                result = result or 1
            finally:
                stream.close()
    if result == 0:
        print("Frames sent; final command R. Confirm the lamp by eye: this protocol has no acknowledgement.")
    return result

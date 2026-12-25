"""Orderly GUI-owner shutdown; no device I/O here."""
import signal


def run_window(app, window):
    """Keep the owner alive until cleanup, including Ctrl+C and event-loop errors."""
    from PyQt5 import QtCore

    received = None
    previous = {}
    timer = QtCore.QTimer()

    def request_stop(signum, frame):
        nonlocal received
        received = received or signum
        # Only inhibit/cancel here. The owner thread closes its own transports.
        window.worker.cancel.set()
        window.worker.finish.set()

    def poll_stop():
        if received is not None:
            window.close()

    try:
        for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            previous[signum] = signal.signal(signum, request_stop)
        timer.timeout.connect(poll_stop)
        timer.start(30)
        window.show()
        app.exec_()
    finally:
        window.worker.cancel.set()
        window.worker.finish.set()
        try:
            try:
                window.close()
            finally:
                window.worker.wait()
            if window.isVisible():
                window.close()
        finally:
            timer.stop()
            for signum, handler in previous.items():
                signal.signal(signum, handler)
    return received

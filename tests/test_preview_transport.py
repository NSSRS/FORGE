"""Slow renderer IPC cannot block the Qt caller or queue stale poses."""
import source_paths
import threading
import time
import unittest
from unittest.mock import Mock, patch
from simulation.weld_preview import PreviewProcess


class PreviewTransportTests(unittest.TestCase):
    def test_partial_frame_and_stalled_send_leave_poll_nonblocking(self):
        for blocked_operation in ('send', 'recv'):
            with self.subTest(blocked_operation=blocked_operation):
                entered, release = threading.Event(), threading.Event()
                parent, child, process = Mock(), Mock(), Mock()
                process.is_alive.return_value = True
                process.terminate.side_effect = release.set
                parent.recv.return_value = {'token': 7, 'pixels': b'frame'}
                def slow(*args):
                    entered.set()
                    release.wait(2)
                    return {'token': 7, 'pixels': b'frame'}
                getattr(parent, blocked_operation).side_effect = slow
                context = Mock()
                context.Pipe.return_value = parent, child
                context.Process.return_value = process
                with patch('simulation.weld_preview.multiprocessing.get_context', return_value=context):
                    backend = PreviewProcess({})
                try:
                    self.assertTrue(backend.submit({'token': 7}))
                    self.assertTrue(entered.wait(1))
                    began = time.monotonic()
                    for _ in range(100):
                        self.assertIsNone(backend.poll())
                        self.assertFalse(backend.submit({'token': 8}))
                    self.assertLess(time.monotonic()-began, .1)
                    release.set()
                    result = None
                    end = time.monotonic()+1
                    while result is None and time.monotonic()<end:
                        result = backend.poll()
                        time.sleep(.001)
                    self.assertEqual(result, {'token': 7, 'pixels': b'frame'})
                    self.assertFalse(backend.busy)
                finally:
                    release.set()
                    backend.close()
                self.assertFalse(backend.receiver.is_alive())
                self.assertFalse(backend.submit({'token': 9}))

    def test_broken_connection_is_reported_and_shutdown_is_idempotent(self):
        parent, child, process, context = Mock(), Mock(), Mock(), Mock()
        parent.recv.side_effect = EOFError('closed')
        context.Pipe.return_value = parent, child
        context.Process.return_value = process
        with patch('simulation.weld_preview.multiprocessing.get_context', return_value=context):
            backend = PreviewProcess({})
        try:
            backend.submit({'token': 1})
            backend.receiver.join(1)
            with self.assertRaisesRegex(RuntimeError, 'Preview connection failed'):
                backend.poll()
        finally:
            backend.close()
            backend.close()
        process.terminate.assert_called_once()

"""Run with python -S transport.py. Exercise real workers without Tk or pyserial."""
import csv
from pathlib import Path
from queue import Queue
import sys
from tempfile import TemporaryDirectory
from threading import Event
from time import perf_counter
import unittest
from unittest.mock import Mock, patch

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import station_link as link

ATTITUDE = bytes.fromhex("aa ff 03 07 00 00 00 00 00 00 00 b3 97")
DEFAULT_FIELDS = tuple(map(str, link.RATE_DEFAULTS))
DEFAULT_CMD = "fc_rates 00017000170002500000000000000000000000000000000360128221\r\n"
TIMEOUT = 5  # deadlock guard, no timing assumptions about worker execution


class Port:
    """Each read blocks on an explicit test step, so queue fills are reproducible."""
    is_open = True
    in_waiting = 4096

    def __init__(self):
        self.requests, self.replies = Queue(), Queue()
        self.write = Mock(side_effect=len)
        self.close = Mock()

    def read(self, size):
        self.requests.put(size)
        data = self.replies.get(timeout=TIMEOUT)
        if isinstance(data, Exception):
            raise data
        return data

    def step(self, data=b""):
        self.replies.put(data)
        return self.requests.get(timeout=TIMEOUT)


class SerialTests(unittest.TestCase):
    def connect(self):
        port = Port()
        opener = Mock(return_value=port)
        session = link.SerialSession("SIM", 115200, opener)
        with self.assertRaises(OSError):
            session.send("fc_status\r\n")
        session.start()
        self.addCleanup(self.stop_worker, session, port)
        self.assertEqual(port.requests.get(timeout=TIMEOUT), 2048)
        self.assertTrue(session.opened.is_set())
        opener.assert_called_once_with("SIM", 115200, timeout=.012, write_timeout=.2)
        return session, port

    def stop_worker(self, session, port):
        session.close()
        port.replies.put(b"")
        session.worker.join(TIMEOUT)
        self.assertFalse(session.worker.is_alive())
        self.assertTrue(session.closed.is_set())
        port.close.assert_called_once()

    def test_failed_open(self):
        session = link.SerialSession("SIM", 115200, Mock(side_effect=OSError("busy")))
        session.start()
        session.worker.join(TIMEOUT)
        self.assertTrue(session.closed.is_set())
        self.assertFalse(session.opened.is_set())
        self.assertEqual(session.error, "busy")
        with self.assertRaises(OSError):
            session.send(DEFAULT_CMD)

    def test_read_disconnect_and_close_errors(self):
        for problem in ("read", "disconnect", "close"):
            with self.subTest(problem=problem):
                session, port = self.connect()
                if problem == "disconnect":
                    port.is_open = False
                else:
                    port.close.side_effect = OSError("close error")
                if problem == "close":
                    session.close()
                port.replies.put(OSError("read error") if problem == "read" else b"")
                self.assertTrue(session.closed.wait(TIMEOUT))
                self.assertIn({"disconnect": "关闭", "read": "read error",
                               "close": "close error"}[problem], session.error)
                port.close.assert_called_once()

    def test_short_or_failed_write_never_retries(self):
        for result in (0, len(DEFAULT_CMD) - 1, OSError("write failed")):
            with self.subTest(result=result):
                session, port = self.connect()
                port.write.side_effect = [result]
                session.send(DEFAULT_CMD)
                session.send("fc_status\r\n")
                port.replies.put(b"")
                self.assertTrue(session.closed.wait(TIMEOUT))
                port.write.assert_called_once_with(DEFAULT_CMD.encode("ascii"))
                self.assertIn("不完整" if isinstance(result, int) else "write failed", session.error)
                with self.assertRaises(OSError):
                    session.send(DEFAULT_CMD)

    def test_stop_and_reconnect_discard_pending_commands_and_partial_frame(self):
        old, first = self.connect()
        first.step(b"old\n" + ATTITUDE[:5])
        for _ in range(4):
            old.send(DEFAULT_CMD)
        with self.assertRaises(OSError):
            old.send("fc_status\r\n")
        old.close()
        with self.assertRaises(OSError):
            old.send(DEFAULT_CMD)
        self.stop_worker(old, first)
        first.write.assert_not_called()
        new, second = self.connect()
        second.step(b"new\n" + ATTITUDE)
        self.assertFalse(new.error or new.rejected or new.dropped)
        self.assertEqual([item for _, item in new.take()], ["new", ATTITUDE])
        second.write.assert_not_called()
        self.assertEqual([item for _, item in old.take()], ["old"])

    def test_command_pacing_and_expired_partial_input(self):
        with patch.object(link, "time") as clock:
            clock.monotonic.return_value = 100.
            session, port = self.connect()
            session.send(link.rate_packet(DEFAULT_FIELDS)[0])
            session.send("fc_status\r\n")
            port.step(ATTITUDE + ATTITUDE[:5])
            clock.monotonic.return_value = 100.05
            port.step()
            port.write.assert_called_once_with(DEFAULT_CMD.encode("ascii"))
            clock.monotonic.return_value = 101.
            port.in_waiting = 0
            self.assertEqual(port.step(ATTITUDE), 1)
            self.assertEqual(port.write.call_args_list[-1].args, (b"fc_status\r\n",))
            self.assertEqual(port.write.call_count, 2)
            # Keep original timestamps so the GUI can age out old samples.
            self.assertEqual(session.take(), [(100., ATTITUDE), (101., ATTITUDE)])
            self.assertEqual((session.frames, session.rejected), (2, 1))
            self.stop_worker(session, port)

    def test_burst_keeps_newest_events_and_counts_all_drops(self):
        session, port = self.connect()
        # Simulate a blocked GUI while a worker receives 12,800 valid frames.
        block = ATTITUDE * 128
        started = perf_counter()
        for n in range(100):
            port.step(block + f"end-{n}\n".encode("ascii"))
        elapsed = perf_counter() - started
        self.assertEqual(session.frames, 12800)
        self.assertEqual(session.dropped, 12900 - 512)
        events = session.take()
        self.assertEqual(len(events), 96)
        self.assertEqual([item for _, item in events], [ATTITUDE] * 95 + ["end-99"])
        self.assertEqual(session.dropped, 12900 - 96)
        self.assertEqual(session.take(), [])
        self.assertFalse(session.error or session.rejected)
        # Report throughput for comparison, not a machine-dependent pass threshold.
        print(f"\nSerial mock: {session.frames} frames in {elapsed:.4f}s, "
              f"{session.frames / elapsed:.0f} frames/s")


class RecordingTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name) / "test.csv"

    def start(self):
        recorder = link.Recorder(self.path)
        self.addCleanup(self.finish, recorder)
        return recorder

    def finish(self, recorder):
        recorder.close()
        recorder.worker.join(TIMEOUT)
        self.assertFalse(recorder.worker.is_alive())

    def read_log(self):
        with self.path.open(encoding="utf-8", newline="") as data:
            return list(csv.reader(data))

    def test_no_overwrite(self):
        self.path.write_bytes(b"original")
        recorder = self.start()
        self.assertTrue(recorder.stop.wait(TIMEOUT))
        self.assertTrue(recorder.error)
        self.assertEqual(recorder.count, 0)
        self.assertEqual(self.path.read_bytes(), b"original")

    def test_close_drains_tail_once(self):
        recorder = self.start()
        rows = [[str(i)] + [""] * (len(recorder.HEADER) - 2) + ['模拟,"A"\nB'] for i in range(123)]
        for row in rows:
            recorder.put(row)
        recorder.close()
        recorder.put(["after stop"])
        self.finish(recorder)
        self.assertFalse(recorder.error)
        self.assertEqual(recorder.count, len(rows))
        self.assertEqual(self.read_log(), [list(recorder.HEADER)] + rows)

    def test_disk_stall_stops_enqueue_and_drains_accepted_rows(self):
        resume = Event()
        open_file = Path.open

        def paused_open(*args, **kwargs):
            if not resume.wait(TIMEOUT):
                raise OSError("test timeout")
            return open_file(*args, **kwargs)

        with patch.object(Path, "open", paused_open):
            recorder = self.start()
            try:
                for i in range(514):
                    recorder.put([i])
                self.assertTrue(recorder.stop.is_set())
                self.assertIn("滞后", recorder.error)
            finally:
                resume.set()
            self.finish(recorder)
        self.assertEqual(recorder.count, 512)
        self.assertEqual(self.read_log()[1:], [[str(i)] for i in range(512)])

    def test_disk_error_is_reported(self):
        with patch.object(Path, "open") as opener:
            output = opener.return_value.__enter__.return_value
            output.write.side_effect = [1, OSError("disk full")]
            recorder = self.start()
            recorder.put([1])
            self.assertTrue(recorder.stop.wait(TIMEOUT))
            self.finish(recorder)
            self.assertEqual(recorder.error, "disk full")
            self.assertEqual(recorder.count, 0)
            opener.return_value.__exit__.assert_called_once()


class ClockAndTuningTests(unittest.TestCase):
    def test_periodic_retains_phase_without_replaying_backlog(self):
        timer = link.Periodic(.125)
        self.assertTrue(timer.due(1.))
        self.assertFalse(timer.due(1.124))
        self.assertTrue(timer.due(1.125))
        self.assertTrue(timer.due(51.04))
        self.assertEqual(timer.skipped, 398)
        self.assertEqual(timer.deadline, 51.125)
        self.assertFalse(timer.due(51.04))
        self.assertTrue(timer.due(51.125))
        self.assertEqual(timer.skipped, 398)

    def test_fractional_period_at_whole_multiple(self):
        timer = link.Periodic(.01)
        self.assertTrue(timer.due(0))
        self.assertTrue(timer.due(.03))
        self.assertFalse(timer.due(.03))
        self.assertEqual(timer.skipped, 2)
        self.assertAlmostEqual(timer.deadline, .04)

    def test_packet_wire_format_and_fixed_point(self):
        self.assertEqual(link.rate_packet(DEFAULT_FIELDS),
                         (DEFAULT_CMD, (17, 17, 25, 0, 0, 0, 0, 0, 0, 360)))
        fields = ("3.2767", "0", ".0001", ".0999", ".1024", ".9053", ".7089", ".1113", ".5", "2000")
        command, values = link.rate_packet(fields)
        self.assertEqual(values, (32767, 0, 1, 999, 1024, 9053, 7089, 1113, 5000, 2000))
        self.assertEqual(command, "fc_rates 32767000000000100999010240905307089011130500002000210146\r\n")

    def test_packet_rejects_bad_fields_before_writing(self):
        for fields in (DEFAULT_FIELDS[:-1], DEFAULT_FIELDS + ("0",)):
            with self.assertRaises(ValueError):
                link.rate_packet(fields)
        for idx, invalid in [(0, "3.2768"), (2, "NaN"), (4, "-1"), (6, "1e-5"),
                             (7, "1\r\nfc_status"), (8, "1" * 21), (9, "10.5"),
                             (9, "0"), (9, "2001"), (9, "inf")]:
            fields = list(DEFAULT_FIELDS)
            fields[idx] = invalid
            with self.subTest(idx=idx, invalid=invalid), self.assertRaises(ValueError):
                link.rate_packet(fields)


if __name__ == "__main__":
    unittest.main(verbosity=2)

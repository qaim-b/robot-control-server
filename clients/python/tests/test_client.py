"""End-to-end tests of the Python client against the real rcs_api_demo server process.

Run by ctest, which sets RCS_API_DEMO to the demo binary:
    python3 -m unittest discover -s clients/python/tests -t clients/python

Tests marked @timing depend on wall-clock time. ctest runs them as `api_python_client_timing`
(label `timing`, run serially; see docs/testing.md) with RCS_PY_TESTS=timing, and all others as
`api_python_client` with RCS_PY_TESTS=other. Without RCS_PY_TESTS every test runs.
"""
import math
import os
import signal
import socket
import subprocess
import threading
import time
import unittest

import msgpack
import zmq

from rcs_client import ErrorCode, RcsClient, RcsError, RcsTimeout, RobotMode

DEMO = os.environ.get("RCS_API_DEMO")
Q_OK = [0.1, -1.2, 1.4, -0.3, 0.2, 0.0]


def timing(test):
    """Marks a test whose result depends on wall-clock time (a deadline or a time window)."""
    test.rcs_timing = True
    return test


def load_tests(loader, tests, pattern):
    """Keeps the @timing tests (RCS_PY_TESTS=timing) or all the others (RCS_PY_TESTS=other)."""
    select = os.environ.get("RCS_PY_TESTS", "all")
    if select == "all":
        return tests
    if select not in ("timing", "other"):
        raise ValueError(f"RCS_PY_TESTS must be timing, other or all, not {select!r}")
    keep = unittest.TestSuite()

    def walk(suite):
        for t in suite:
            if isinstance(t, unittest.TestSuite):
                walk(t)
            elif getattr(getattr(t, t._testMethodName), "rcs_timing", False) == (select == "timing"):
                keep.addTest(t)  # same order as before, so class fixtures still run once

    walk(tests)
    return keep


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class DemoServer:
    """Runs rcs_api_demo in a subprocess; checks it exits cleanly (code 0) on SIGTERM."""

    def __init__(self, *args, router="tcp://127.0.0.1:*", pub="tcp://127.0.0.1:*"):
        self.cmd = [DEMO, "--router", router, "--pub", pub, *args]
        self.proc = None
        self.router = self.pub = None

    def __enter__(self):
        # Under the tsan preset the demo binary can die before main(): on this kernel
        # (vm.mmap_rnd_bits=32) the TSan runtime must re-exec with ASLR off, which Docker's
        # default seccomp profile refuses. Retry ONLY that start-up failure, like
        # scripts/tsan_launcher.sh does for the C++ tests; anything else fails the test.
        retries = int(os.environ.get("RCS_TSAN_STARTUP_RETRIES", "40"))
        for attempt in range(1, retries + 1):
            self.proc = subprocess.Popen(self.cmd, stdout=subprocess.PIPE,
                                         stderr=subprocess.PIPE, text=True)
            line = self.proc.stdout.readline()
            if line:
                break
            err = self.proc.stderr.read()
            self.proc.wait()
            tsan_startup = ("ThreadSanitizer: CHECK failed: tsan_platform_linux.cpp" in err
                            or (self.proc.returncode == -signal.SIGSEGV and not err))
            if not tsan_startup or attempt == retries:
                raise RuntimeError(f"demo server failed (rc {self.proc.returncode}): {err}")
            self.tsan_startup_retries = attempt
        for i in range(2):
            if i == 1:
                line = self.proc.stdout.readline()
            kind, ep = line.split()
            setattr(self, kind.lower(), ep)
        return self

    def __exit__(self, *exc):
        self.proc.send_signal(signal.SIGTERM)
        out, err = self.proc.communicate(timeout=20)
        self.stats = out
        if self.proc.returncode != 0:
            raise AssertionError(f"demo exited with {self.proc.returncode}: {err}")
        return False


@unittest.skipUnless(DEMO, "RCS_API_DEMO not set (run through ctest)")
class ClientAgainstDemo(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.server = DemoServer("--instant").__enter__()

    @classmethod
    def tearDownClass(cls):
        cls.server.__exit__(None, None, None)

    def setUp(self):
        self.c = RcsClient(self.server.router, self.server.pub, timeout=2.0, retries=0)

    def tearDown(self):
        self.c.close()

    def test_ping_and_state(self):
        self.assertGreater(self.c.ping(), 0)
        s = self.c.get_state()
        self.assertEqual(len(s.q), 6)
        self.assertIsInstance(s.mode, RobotMode)

    def test_motion_commands_return_increasing_job_ids(self):
        a = self.c.move_j(Q_OK, speed_scale=0.3)
        b = self.c.pick_place(4)
        c = self.c.run_job([0, 1, 2])
        d = self.c.move_l([0.4, 0.1, 0.3])
        self.assertEqual([b, c, d], [a + 1, a + 2, a + 3])

    def test_retry_with_the_same_id_is_not_executed_twice(self):
        args = {"q": Q_OK, "speed_scale": 0.5}
        rid = self.c.next_id()
        first = self.c.call("MoveJ", args, request_id=rid)
        again = self.c.call("MoveJ", args, request_id=rid)
        self.assertTrue(first.ok)
        self.assertEqual(first, again)
        # The next new command gets the very next job id: the retry did not create a job.
        self.assertEqual(self.c.move_j(Q_OK), first.result["job_id"] + 1)

    def test_reusing_an_id_for_another_command_is_refused(self):
        rid = self.c.next_id()
        self.assertTrue(self.c.call("PickPlace", {"box_id": 1}, request_id=rid).ok)
        r = self.c.call("PickPlace", {"box_id": 2}, request_id=rid)
        self.assertEqual(r.code, ErrorCode.ID_REUSED)

    def test_validation_errors(self):
        with self.assertRaises(RcsError) as e:
            self.c.move_j([math.nan] + Q_OK[1:])
        self.assertEqual(e.exception.code, ErrorCode.INVALID_ARGUMENT)
        self.assertIn("args.q[0]", e.exception.message)
        with self.assertRaises(RcsError) as e:
            self.c.move_j([0, 0, 3.5, 0, 0, 0])  # elbow limit is +-pi
        self.assertIn("args.q[2]", e.exception.message)
        with self.assertRaises(RcsError) as e:
            self.c.pick_place(12)
        self.assertEqual(e.exception.code, ErrorCode.INVALID_ARGUMENT)

    def test_protocol_errors_and_the_server_survives_garbage(self):
        self.assertEqual(self.c.call("Teleport").code, ErrorCode.UNKNOWN_COMMAND)
        future = msgpack.packb({"schema_version": 99, "id": 5, "cmd": "Ping"})
        self.assertEqual(self.c.call_raw(future, 5).code, ErrorCode.BAD_SCHEMA_VERSION)
        for junk in (b"", b"\xc1", b"\x93\x01", os.urandom(512)):
            r = self.c.call_raw(junk, None)
            self.assertEqual(r.code, ErrorCode.MALFORMED, junk)
            self.assertIsNone(r.id)
        self.assertGreater(self.c.ping(), 0)

    def test_subscribe_state_streams_increasing_sequences(self):
        gen = self.c.subscribe_state(conflate=False, timeout=2.0)
        states = [next(gen) for _ in range(25)]
        gen.close()
        seqs = [s.sequence for s in states]
        self.assertEqual(seqs, sorted(seqs))
        self.assertEqual(len(set(seqs)), len(seqs))
        self.assertTrue(all(len(s.q) == 6 for s in states))

    @timing  # 300 ms after the first sample, the newest one must be > 200 ms newer
    def test_conflated_subscriber_gets_the_latest_state(self):
        gen = self.c.subscribe_state(conflate=True)
        first = next(gen)
        time.sleep(0.3)  # ~75 messages published meanwhile; conflate keeps only the newest
        later = next(gen)
        gen.close()
        self.assertGreater(later.sequence, first.sequence)
        # A sample taken at least 200 ms after the first, not the next message in the queue.
        self.assertGreater(later.timestamp_ns - first.timestamp_ns, 200_000_000)


@unittest.skipUnless(DEMO, "RCS_API_DEMO not set (run through ctest)")
class ClientBehaviour(unittest.TestCase):
    @timing  # the second command must arrive while the 1 s first job still runs
    def test_busy_when_the_queue_is_full(self):
        with DemoServer("--queue", "1") as srv, RcsClient(srv.router, timeout=2.0) as c:
            c.pick_place(0)  # runs for 1 s in the stub
            with self.assertRaises(RcsError) as e:
                c.pick_place(1)
            self.assertEqual(e.exception.code, ErrorCode.BUSY)
            c.stop()
            self.assertGreater(c.pick_place(1), 0)

    def test_estop_latches_until_reset(self):
        with DemoServer() as srv, RcsClient(srv.router, timeout=2.0) as c:
            c.estop()
            self.assertEqual(c.get_state().mode, RobotMode.ESTOP)
            with self.assertRaises(RcsError) as e:
                c.move_j(Q_OK)
            self.assertEqual(e.exception.code, ErrorCode.REJECTED)
            c.reset()
            self.assertGreater(c.move_j(Q_OK), 0)

    def test_timeout_after_all_retries(self):
        c = RcsClient(f"tcp://127.0.0.1:{free_port()}", timeout=0.1, retries=2)
        t0 = time.monotonic()
        with self.assertRaises(RcsTimeout):
            c.ping()
        self.assertGreaterEqual(time.monotonic() - t0, 0.29)
        self.assertEqual(c.attempts_sent, 3)
        c.close()

    def test_retries_queued_before_the_server_starts_execute_once(self):
        """The client times out and resends while the server is down. When the server comes up,
        every queued copy (same id) is delivered; the job must be created exactly once."""
        port = free_port()
        ep = f"tcp://127.0.0.1:{port}"
        c = RcsClient(ep, timeout=0.2, retries=20)
        holder = {}

        def start_later():
            time.sleep(0.7)
            holder["srv"] = DemoServer("--instant", router=ep).__enter__()

        t = threading.Thread(target=start_later)
        t.start()
        try:
            job = c.move_j(Q_OK)
            t.join()
            self.assertGreaterEqual(c.attempts_sent, 3)  # it really did retry
            self.assertEqual(job, 1)                     # first job of the fresh server
            time.sleep(0.2)                              # let the duplicate copies arrive
            self.assertEqual(c.move_j(Q_OK), 2)          # duplicates created no jobs
        finally:
            t.join()
            c.close()
            if "srv" in holder:
                holder["srv"].__exit__(None, None, None)
                self.assertIn("cache_hits", holder["srv"].stats)


if __name__ == "__main__":
    unittest.main()

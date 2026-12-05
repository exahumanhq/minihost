"""The twin's checks, run by the same `pytest` command as the host tests.

Each test runs one of the twin's scripts the way the README does, as its own
process, and fails if the script fails. The two bridge tests start the web
server first (and a fake robot for the second) and stop them afterwards.
They drive the twin in real time, so they take about half a minute each.
"""
import os
import subprocess
import sys
import threading

TWIN = os.path.join(os.path.dirname(__file__), "..", "twin")


def run(script, *args):
    """Run a twin script to the end and return what it printed."""
    r = subprocess.run([sys.executable, os.path.join(TWIN, script), *args],
                       capture_output=True, text=True, timeout=180)
    assert r.returncode == 0, r.stdout + r.stderr
    return r.stdout


class Background:
    """Start a twin script, wait until it prints `ready`, stop it on the way out."""

    def __init__(self, script, *args, ready):
        env = dict(os.environ, PYTHONUNBUFFERED="1")    # so its prints arrive at once
        self.proc = subprocess.Popen([sys.executable, os.path.join(TWIN, script), *args],
                                     stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=env)
        self.lines, self.seen = [], threading.Event()
        threading.Thread(target=self._watch, args=(ready,), daemon=True).start()
        if not self.seen.wait(60):
            self.__exit__()
            raise AssertionError(f"{script} never printed {ready!r}:\n" + "".join(self.lines))

    def _watch(self, ready):
        for line in self.proc.stdout:
            self.lines.append(line)
            if ready in line:
                self.seen.set()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.proc.terminate()
        self.proc.wait(10)


def test_twin_model_drives_lifts_and_stops():
    out = run("tools/check_twin.py")
    assert "MJCF drive checks passed" in out and "URDF ok" in out


def test_leader_arm_reader_decodes_and_never_writes():
    assert "all leader tests passed" in run("tools/test_leader_arms.py")


def test_browser_bridge_drives_the_twin():
    with Background("web/server.py", "--leader-left", "mock", "--leader-right", "mock",
                    "--port", "18080", ready="open http"):
        assert "all bridge checks passed" in run("web/test_bridge.py", "--url", "http://127.0.0.1:18080")


def test_browser_bridge_drives_a_fake_robot():
    ports = ("--cmd-port", "15555", "--obs-port", "15556")
    with Background("web/mock_host.py", *ports, ready="mock AlohaMini Host"), \
         Background("web/server.py", "--robot-ip", "127.0.0.1", *ports, "--port", "18081", ready="open http"):
        assert "all bridge checks passed" in run("web/test_bridge.py", "--url", "http://127.0.0.1:18081")

"""Tests for GestureRunner's safety-monitor wiring (no real subprocess or SDK)."""
import sys
sys.path.insert(0, '.')
import asyncio
import pytest

from gesture_runner import GestureRunner


class _FakeFeedback:
    """Stand-in for FeedbackController — starts safe, can be flipped unsafe.

    Mirrors the real class's behavior: stop() does NOT clear an existing
    fault (matching FeedbackController.stop(), which only sets
    self._running = False) — only clear_fault() does.
    """
    def __init__(self):
        self.started = False
        self.stopped = False
        self._safe = True
        self._fault = ""

    def start(self):
        self.started = True

    def stop(self):
        self.stopped = True

    def is_safe(self):
        return self._safe

    def get_fault(self):
        return self._fault

    def clear_fault(self):
        self._safe = True
        self._fault = ""

    def trip(self, fault: str):
        self._safe = False
        self._fault = fault


@pytest.mark.asyncio
async def test_watch_safety_stops_runner_on_fault():
    runner = GestureRunner()
    fake = _FakeFeedback()
    runner._feedback = fake

    emitted = []
    async def _capture(msg):
        emitted.append(msg)
    runner.set_message_callback(_capture)

    runner._status = "running"
    fake.trip("overheat")

    task = asyncio.create_task(runner._watch_safety())
    await asyncio.sleep(0.6)  # one poll cycle (0.5s) plus margin
    runner._status = "idle"   # allow the watch loop to exit on its own
    await asyncio.wait_for(task, timeout=1.0)

    error_msgs = [m for m in emitted if m.get("type") == "error"]
    assert len(error_msgs) == 1
    assert "overheat" in error_msgs[0]["text"]


@pytest.mark.asyncio
async def test_watch_safety_does_nothing_while_safe():
    runner = GestureRunner()
    fake = _FakeFeedback()
    runner._feedback = fake

    emitted = []
    async def _capture(msg):
        emitted.append(msg)
    runner.set_message_callback(_capture)

    runner._status = "running"
    task = asyncio.create_task(runner._watch_safety())
    await asyncio.sleep(0.6)
    runner._status = "idle"
    await asyncio.wait_for(task, timeout=1.0)

    assert emitted == []


@pytest.mark.asyncio
async def test_run_clears_stale_fault_from_previous_replay(tmp_path, monkeypatch):
    """A fault from a prior run() must not carry over and immediately abort
    the next run() — FeedbackController.stop() only sets _running = False,
    it does not clear self._fault (matches the real class's actual behavior,
    see gesture_joint/feedback_controller.py's stop()/clear_fault())."""
    import gesture_runner as gr

    # Point GESTURE_DIR at a real tmp dir so run()'s path.exists() check passes,
    # and create the gesture file run() looks for.
    monkeypatch.setattr(gr, "GESTURE_DIR", tmp_path)
    (tmp_path / "g.json").write_text("{}")

    class _FakeProc:
        stdin = None
        stdout = None
        returncode = None
        async def wait(self):
            return 0
        def send_signal(self, sig):
            pass

    async def _fake_exec(*args, **kwargs):
        return _FakeProc()
    monkeypatch.setattr(asyncio, "create_subprocess_exec", _fake_exec)

    runner = GestureRunner()
    fake = _FakeFeedback()
    runner._feedback = fake
    fake.trip("overheat")  # simulate a fault left over from a prior replay

    await runner.run("g.json")

    assert fake.is_safe() is True, (
        "run() must clear_fault() before start() so a stale fault from a "
        "previous replay doesn't immediately trip _watch_safety() on a new, "
        "otherwise-healthy run"
    )

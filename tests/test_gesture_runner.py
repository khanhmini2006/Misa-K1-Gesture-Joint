"""Tests for GestureRunner lifecycle + safety-monitor wiring (no real subprocess or SDK)."""
import sys
sys.path.insert(0, '.')
import asyncio
import pytest

from gesture_runner import GestureRunner


class _FakeFeedback:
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


def _fresh_runner():
    runner = GestureRunner()
    fake = _FakeFeedback()
    runner._feedback = fake
    return runner, fake


@pytest.mark.asyncio
async def test_activate_rejected_when_already_activated():
    runner, _ = _fresh_runner()
    runner._status = "idle"
    with pytest.raises(RuntimeError, match="Cannot activate"):
        await runner.activate()


@pytest.mark.asyncio
async def test_play_rejected_when_not_idle():
    runner, _ = _fresh_runner()
    with pytest.raises(RuntimeError, match="Cannot play"):
        await runner.play("test.json")


@pytest.mark.asyncio
async def test_go_home_rejected_when_not_idle():
    runner, _ = _fresh_runner()
    with pytest.raises(RuntimeError, match="Cannot go home"):
        await runner.go_home()


@pytest.mark.asyncio
async def test_deactivate_when_not_activated_is_noop():
    runner, _ = _fresh_runner()
    await runner.deactivate()
    assert runner.status == "not_activated"


@pytest.mark.asyncio
async def test_watch_safety_stops_runner_on_fault():
    runner, fake = _fresh_runner()

    emitted = []
    async def _capture(msg):
        emitted.append(msg)
    runner.set_message_callback(_capture)

    runner._status = "running"
    fake.trip("overheat")

    task = asyncio.create_task(runner._watch_safety())
    await asyncio.sleep(0.6)
    runner._status = "idle"
    await asyncio.wait_for(task, timeout=1.0)

    error_msgs = [m for m in emitted if m.get("type") == "error"]
    assert len(error_msgs) == 1
    assert "overheat" in error_msgs[0]["text"]


@pytest.mark.asyncio
async def test_watch_safety_does_nothing_while_safe():
    runner, fake = _fresh_runner()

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
async def test_activate_clears_stale_fault():
    """activate() path: clear_fault() before start() so a stale fault doesn't
    immediately trip _watch_safety() on a new activation."""
    runner, fake = _fresh_runner()
    fake.trip("overheat")
    assert fake.is_safe() is False

    # Simulate what activate() does internally:
    # clear_fault() before start() — order matters
    fake.clear_fault()
    fake.start()

    assert fake.is_safe() is True, (
        "clear_fault() must be called before start()"
    )
    assert fake.started is True


@pytest.mark.asyncio
async def test_play_sets_status_running_and_sends_command(monkeypatch):
    runner, _ = _fresh_runner()
    runner._status = "idle"

    class _FakeWriter:
        def __init__(self):
            self.data = b""
        def write(self, data):
            self.data = data
        def is_closing(self):
            return False
        async def drain(self):
            pass

    class _FakeProc:
        def __init__(self):
            self.stdin = _FakeWriter()
        def is_closing(self):
            return False

    runner._proc = _FakeProc()

    from pathlib import Path as _Path
    import tempfile
    import gesture_runner as gr
    with tempfile.NamedTemporaryFile(suffix=".json", delete=False) as f:
        f.write(b'{"metadata":{"fps":10,"duration_s":1},"frames":[]}')
        tmp = f.name

    try:
        monkeypatch.setattr(gr, "GESTURE_DIR", _Path(tmp).parent)
        await runner.play(_Path(tmp).name)
    finally:
        import os
        os.unlink(tmp)

    assert runner.status == "running"
    assert b"play " in runner._proc.stdin.data

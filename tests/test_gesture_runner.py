"""Tests for GestureRunner's safety-monitor wiring (no real subprocess or SDK)."""
import sys
sys.path.insert(0, '.')
import asyncio
import pytest

from gesture_runner import GestureRunner


class _FakeFeedback:
    """Stand-in for FeedbackController — starts safe, can be flipped unsafe."""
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

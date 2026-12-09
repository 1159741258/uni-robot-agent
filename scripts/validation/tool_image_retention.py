"""CPU checks for bounded in-memory retention of tool-result images.

Run from a checkout with PYTHONPATH=. python scripts/validation/tool_image_retention.py.
No robot, model or perception services are started.

The runtime has two long-lived stores that see every tool result: the job registry
(background jobs) and the event history. Both must stop pinning image payloads once
the result has been delivered to its caller, while live subscribers and the session
artifact store still receive the bytes.
"""
from __future__ import annotations

import gc
import json
from pathlib import Path
import tempfile
import time
import unittest

from uni_robot_agent.artifacts.store import ArtifactStore
from uni_robot_agent.events import EventBus, ToolResult
from uni_robot_agent.events.subscribers import EventJsonlSubscriber
from uni_robot_agent.execution.parallel import ParallelToolExecutor
from uni_robot_agent.execution.scheduler import ToolExecutionPolicy
from uni_robot_agent.tools.toolkit import ImageAttachment, Toolkit, ToolDef, ToolOutput

PAYLOAD_SIZE = 512 * 1024
JOB_COUNT = 8


def observe_tool(handler) -> ToolDef:
    return ToolDef(
        name="observe",
        spec={
            "name": "observe",
            "description": "Validation fixture returning one camera frame.",
            "input_schema": {"type": "object"},
        },
        handler=handler,
        readonly=True,
    )


def policy() -> ToolExecutionPolicy:
    return ToolExecutionPolicy(resource_key="episode", return_mode="background")


def run_observe(executor: ParallelToolExecutor):
    """Submit one fixture call and return (job_id, completed ExecutionResult)."""
    submitted = executor.submit("observe", {})
    deadline = time.monotonic() + 10.0
    while True:
        result = executor.job_result(submitted.job_id, timeout=0.5)
        if result.status == "completed":
            return submitted.job_id, result
        if time.monotonic() > deadline:
            raise AssertionError(f"job {submitted.job_id} did not complete: {result.status}")


def wait_done(executor: ParallelToolExecutor, job_id: str) -> None:
    """Wait for completion without delivering (and therefore releasing) the result."""
    deadline = time.monotonic() + 10.0
    while True:
        job = executor._registry.wait(job_id, 0.5)
        if job is not None and job.status not in {"queued", "running"}:
            return
        if time.monotonic() > deadline:
            raise AssertionError(f"job {job_id} did not complete")


def retained_image_bytes(executor: ParallelToolExecutor, bus: EventBus) -> dict[int, int]:
    """Map id(data) -> length for every image still reachable from runtime stores."""
    seen: dict[int, int] = {}
    for job in executor._registry._jobs.values():
        output = job.result
        if isinstance(output, ToolOutput):
            for image in output.images:
                seen[id(image.data)] = len(image.data)
    for event in bus.replay():
        if isinstance(event, ToolResult):
            for image in event.images:
                seen[id(image.data)] = len(image.data)
    return seen


class ToolImageRetention(unittest.TestCase):
    def make_runtime(self, handler):
        toolkit = Toolkit()
        toolkit.register_tools([observe_tool(handler)])
        bus = EventBus()
        toolkit.set_event_bus(bus)
        executor = ParallelToolExecutor(
            toolkit, {"observe": policy()}, tool_return_mode="background"
        )
        return toolkit, bus, executor

    def test_live_subscribers_keep_images_history_does_not(self):
        live: list[ToolResult] = []
        toolkit, bus, executor = self.make_runtime(
            lambda: ToolOutput(
                extra={"ok": True},
                images=[ImageAttachment(data=b"\xab" * PAYLOAD_SIZE, name="cam")],
            )
        )
        bus.subscribe(live.append)
        try:
            _, delivered = run_observe(executor)
            self.assertEqual(len(delivered.output.images), 1)
            self.assertIs(live[0].__class__, ToolResult)
            self.assertEqual(len(live[0].images), 1)
            self.assertEqual(live[0].images[0].data, b"\xab" * PAYLOAD_SIZE)

            history = [event for event in bus.replay() if isinstance(event, ToolResult)]
            self.assertEqual(len(history), 1)
            self.assertEqual(history[0].images, ())
            self.assertEqual(history[0].tool_name, "observe")
            self.assertEqual(history[0].success, True)
            self.assertEqual(history[0].output, {"success": True, "ok": True})
            self.assertEqual(history[0].event_seq, live[0].event_seq)
        finally:
            executor.close()

    def test_job_result_delivers_images_once(self):
        toolkit, bus, executor = self.make_runtime(
            lambda: ToolOutput(
                extra={"ok": True},
                images=[ImageAttachment(data=b"\xcd" * PAYLOAD_SIZE, name="cam")],
            )
        )
        bus.subscribe(lambda event: None)
        try:
            job_id, first = run_observe(executor)
            self.assertEqual(first.status, "completed")
            self.assertEqual(len(first.output.images), 1)
            self.assertEqual(len(first.output.images[0].data), PAYLOAD_SIZE)

            second = executor.job_result(job_id)
            self.assertEqual(second.status, "completed")
            self.assertEqual(second.output.images, [])
            self.assertTrue(second.output.success)
            self.assertEqual(second.output.extra, {"ok": True})

            listed = executor.call("list_tool_jobs", {}).output.extra["jobs"]
            self.assertEqual([job["job_id"] for job in listed], [job_id])
        finally:
            executor.close()

    def test_get_tool_result_delivers_images_once(self):
        toolkit, bus, executor = self.make_runtime(
            lambda: ToolOutput(
                extra={"ok": True},
                images=[ImageAttachment(data=b"\xef" * PAYLOAD_SIZE, name="cam")],
            )
        )
        bus.subscribe(lambda event: None)
        try:
            job_id = executor.submit("observe", {}).job_id
            wait_done(executor, job_id)
            first = executor.call("get_tool_result", {"job_id": job_id})
            self.assertEqual(len(first.output.images), 1)
            self.assertEqual(first.output.extra["job_id"], job_id)

            second = executor.call("get_tool_result", {"job_id": job_id})
            self.assertEqual(second.output.images, [])
            self.assertEqual(second.output.extra["job_id"], job_id)
            self.assertTrue(second.output.success)
        finally:
            executor.close()

    def test_jsonl_subscriber_persists_delivered_images(self):
        with tempfile.TemporaryDirectory() as directory:
            artifacts = ArtifactStore(root=directory)
            toolkit = Toolkit()
            toolkit.register_tools([observe_tool(
                lambda: ToolOutput(
                    extra={"ok": True},
                    images=[ImageAttachment(data=b"\x11" * PAYLOAD_SIZE, name="cam")],
                )
            )])
            bus = EventBus()
            toolkit.set_event_bus(bus)
            subscriber = EventJsonlSubscriber(directory, artifacts=artifacts)
            bus.subscribe(subscriber)
            executor = ParallelToolExecutor(
                toolkit, {"observe": policy()}, tool_return_mode="background"
            )
            try:
                job_id, delivered = run_observe(executor)
                payload = delivered.output.images[0].data
                records = [
                    json.loads(line)
                    for line in Path(subscriber.path).read_text(encoding="utf-8").splitlines()
                ]
                results = [record for record in records if record["type"] == "ToolResult"]
                self.assertEqual(len(results), 1)
                image = results[0]["images"][0]
                self.assertEqual(image["name"], "cam")
                self.assertEqual(image["size_bytes"], PAYLOAD_SIZE)
                path = artifacts.local_path(image["artifact_id"])
                self.assertEqual(path.read_bytes(), payload)

                reread = executor.job_result(job_id)
                self.assertEqual(reread.output.images, [])
            finally:
                executor.close()
                subscriber.close()
                artifacts.close()

    def test_delivered_results_release_image_bytes(self):
        toolkit = Toolkit()
        toolkit.register_tools([observe_tool(
            lambda: ToolOutput(
                extra={"ok": True},
                images=[ImageAttachment(data=bytes(PAYLOAD_SIZE), name="cam")],
            )
        )])
        bus = EventBus()
        toolkit.set_event_bus(bus)
        executor = ParallelToolExecutor(
            toolkit, {"observe": policy()}, tool_return_mode="background"
        )
        try:
            for _ in range(JOB_COUNT):
                _, delivered = run_observe(executor)
                self.assertEqual(len(delivered.output.images), 1)
                del delivered
            gc.collect()
            retained = retained_image_bytes(executor, bus)
            self.assertEqual(
                retained, {},
                f"{len(retained)} image payload(s) still retained: {retained}",
            )
        finally:
            executor.close()


if __name__ == "__main__":
    unittest.main(verbosity=2)

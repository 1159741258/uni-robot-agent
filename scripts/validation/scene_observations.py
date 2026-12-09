"""CPU checks for scene-tool overlay ownership in observation_window."""
import base64
import io
import json
import unittest
from types import SimpleNamespace

import numpy as np
from PIL import Image

from uni_robot_agent.context.history import ContextRequest
from uni_robot_agent.context.policies.observation_window import ObservationWindowPolicy
from uni_robot_agent.tools.scene.perception import locate

IMAGE_HEIGHT, IMAGE_WIDTH = 48, 64
INTRINSIC = [[60.0, 0.0, 32.0], [0.0, 60.0, 24.0], [0.0, 0.0, 1.0]]
FRONT_T = np.eye(4).tolist()
WRIST_T = np.array([[1.0, 0.0, 0.0, 0.1],
                    [0.0, 1.0, 0.0, 0.0],
                    [0.0, 0.0, 1.0, 0.0],
                    [0.0, 0.0, 0.0, 1.0]]).tolist()
# World point (0.2, 0.1, 0.5) projects to these [row, col] pairs.
FRONT_PIXEL = [36, 56]
WRIST_PIXEL = [36, 44]


class FakeStore:
    def __init__(self):
        self.blobs = {}

    def put_bytes(self, data, media_type):
        artifact_id = f"artifact-{len(self.blobs) + 1}"
        self.blobs[artifact_id] = bytes(data)
        return {"artifact_id": artifact_id}

    def read_bytes(self, artifact_id):
        return self.blobs[artifact_id]

    def local_path(self, artifact_id):
        return f"memory:/{artifact_id}"

    def relative_path(self, artifact_id):
        return artifact_id


class FakeMirror:
    def __init__(self, store):
        self.store = store

    def mirror_ref(self, reference):
        return reference

    def local_path(self, reference):
        return self.store.local_path(reference["artifact_id"])


def png_bytes():
    buffer = io.BytesIO()
    Image.new("RGB", (IMAGE_WIDTH, IMAGE_HEIGHT), (128, 128, 128)).save(buffer, format="PNG")
    return buffer.getvalue()


class FakeEpisode:
    def __init__(self, *, scene_geometry=False):
        self.store = FakeStore()
        self.artifacts = self.store
        self.artifact_mirror = FakeMirror(self.store)
        self.description = SimpleNamespace(environment=SimpleNamespace(
            cameras=[SimpleNamespace(name="front", has_depth=False, has_calibration=True),
                     SimpleNamespace(name="wrist", has_depth=False, has_calibration=True)],
            metadata={"scene_geometry": scene_geometry},
        ))
        self.env = self

    def snapshot(self, snapshot_id):
        png = png_bytes()
        return {
            "snapshot_id": snapshot_id,
            "state_version": 1,
            "captured_at": "2026-12-09T00:00:00Z",
            "manifest": self.store.put_bytes(b"{}", "application/json"),
            "state": {"kind": "devices", "devices": {}},
            "cameras": {
                "front": {"rgb": self.store.put_bytes(png, "image/png"),
                          "image_size": [IMAGE_HEIGHT, IMAGE_WIDTH],
                          "intrinsic_K": INTRINSIC, "T_world_from_optical": FRONT_T,
                          "calibration": {"status": "valid", "source": "test"}},
                "wrist": {"rgb": self.store.put_bytes(png, "image/png"),
                          "image_size": [IMAGE_HEIGHT, IMAGE_WIDTH],
                          "intrinsic_K": INTRINSIC, "T_world_from_optical": WRIST_T,
                          "calibration": {"status": "valid", "source": "test"}},
            },
        }


def triangulate(episode, snapshot_id="snap-1"):
    return locate(
        episode, perception=None, method="triangulate", snapshot_id=snapshot_id,
        observations=[{"camera": "front", "pixel": FRONT_PIXEL},
                      {"camera": "wrist", "pixel": WRIST_PIXEL}],
    )


def data_url(data):
    return "data:image/png;base64," + base64.b64encode(data).decode()


def tool_items(outputs, start=0):
    items = []
    for offset, output in enumerate(outputs):
        call_id = f"call_{start + offset}"
        items.append({"type": "function_call", "call_id": call_id, "name": "locate", "arguments": "{}"})
        items.append({
            "type": "function_call_output", "call_id": call_id,
            "output": [{"type": "input_text", "text": json.dumps(output.extra)}]
                      + [{"type": "input_image", "image_url": data_url(image.data)}
                         for image in output.images],
        })
    return items


def count_images(body):
    return json.dumps(body, default=str).count('"input_image"')


class SceneObservationTests(unittest.TestCase):
    def test_triangulate_payload_identifies_every_overlay(self):
        output = triangulate(FakeEpisode())
        extra = output.extra
        names = [image.name for image in output.images]
        self.assertEqual(extra["geometry"]["valid"], True)
        self.assertIs(extra.get("derived_observation"), True)
        self.assertEqual(extra.get("image_cameras"), names)
        calibration = extra.get("camera_calibration")
        self.assertIsInstance(calibration, dict)
        self.assertEqual(set(calibration), set(names))
        for name in names:
            self.assertIn("image_path", calibration[name])

    def test_repeated_triangulate_is_bounded_per_snapshot(self):
        episode = FakeEpisode()
        outputs = [triangulate(episode) for _ in range(6)]
        body = {"model": "example", "input": tool_items(outputs)}
        selected = ObservationWindowPolicy(observation_horizon=2, keep_recent_blocks=4,
                                           max_derived_images_per_snapshot=4).select(
            ContextRequest.from_dict(body))
        self.assertEqual(selected.options["evicted_observation_call_ids"], ["call_0", "call_1"])
        self.assertEqual(count_images(selected.request.body), 8)
        self.assertTrue(selected.truncated)

    def test_batch_correspondence_overlays_are_locatable(self):
        episode = FakeEpisode(scene_geometry=True)
        batch = locate(
            episode, perception=None, method="triangulate", snapshot_id="snap-old",
            correspondences=[
                [{"camera": "front", "pixel": FRONT_PIXEL}, {"camera": "wrist", "pixel": WRIST_PIXEL}],
                [{"camera": "front", "pixel": FRONT_PIXEL}, {"camera": "wrist", "pixel": WRIST_PIXEL}],
            ],
        )
        names = [image.name for image in batch.images]
        self.assertEqual(len(names), len(set(names)))
        self.assertEqual(batch.extra.get("image_cameras"), names)
        calibration = batch.extra.get("camera_calibration")
        self.assertIsInstance(calibration, dict)
        self.assertEqual(set(calibration), set(names))
        self.assertIs(batch.extra.get("derived_observation"), True)

        # A newer snapshot outside the horizon evicts the whole old batch group.
        capture = SimpleNamespace(extra={
            "snapshot_id": "snap-new", "state_version": 2,
            "camera_calibration": {"front": {"image_size": [IMAGE_HEIGHT, IMAGE_WIDTH],
                                             "image_path": "memory:/capture"}},
            "image_cameras": ["front"],
        }, images=[SimpleNamespace(data=png_bytes(), name="front")])
        items = tool_items([batch]) + tool_items([capture], start=1)
        items.insert(0, {"type": "message", "role": "user", "content": "Locate the point."})
        selected = ObservationWindowPolicy(observation_horizon=1, keep_recent_blocks=4,
                                           max_derived_images_per_snapshot=4).select(
            ContextRequest.from_dict({"model": "example", "input": items}))
        self.assertEqual(selected.options["evicted_observation_call_ids"], ["call_0"])
        self.assertEqual(count_images(selected.request.body), 1)


if __name__ == "__main__":
    unittest.main()

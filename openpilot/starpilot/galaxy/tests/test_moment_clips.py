import json
import os
from pathlib import Path
import tempfile
import unittest

from openpilot.starpilot.galaxy import moment_clips

ROUTE = "0000002a--3b1c9d2e7f"


class TestMomentClips(unittest.TestCase):
  def setUp(self):
    self.temporary = tempfile.TemporaryDirectory()
    self.root = Path(self.temporary.name)
    self.clips = self.root / "clips"

  def tearDown(self):
    self.temporary.cleanup()

  def record(self, *segments):
    for segment in segments:
      (self.root / f"{ROUTE}--{segment}").mkdir(exist_ok=True)
      (self.root / f"{ROUTE}--{segment}" / "fcamera.hevc").write_bytes(b"x")

  def moment(self, seconds, kind="takeoverBrake"):
    number = int(seconds // 60)
    return {"kind": kind, "segment": f"{ROUTE}--{number}", "segmentNumber": number, "driveSeconds": seconds}

  def queued(self, name):
    return json.loads((self.clips / ".queue" / name).read_text())

  def test_queues_athenad_request_around_moment(self):
    self.record(1)
    names = moment_clips.queue_moment_clips([self.moment(90.4)], end_time=1000, now=1000, directory=self.clips)
    self.assertEqual(names, [f"moment-{ROUTE}-90-takeoverBrake.mp4"])
    request = self.queued(names[0])
    self.assertEqual((request["route"], request["camera"]), (ROUTE, "fcamera.hevc"))
    self.assertEqual((request["source_start_time"], request["source_end_time"]), (80.4, 95.4))
    self.assertEqual(set(request), {"route", "camera", "source_start_time", "source_end_time", "bitrate", "speedup",
                                    "filename", "requested_at"})
    self.assertEqual(moment_clips.statuses([self.moment(90.4)], directory=self.clips)[0]["clipStatus"], "queued")

  def test_window_trimmed_to_recorded_segments(self):
    self.record(2)  # segments 1 and 3 are gone
    start = moment_clips.queue_moment_clips([self.moment(122.0)], now=0, directory=self.clips)
    end = moment_clips.queue_moment_clips([self.moment(178.0, "noLane")], now=0, directory=self.clips)
    self.assertEqual(self.queued(start[0])["source_start_time"], 120.0)
    self.assertEqual(self.queued(end[0])["source_end_time"], 180.0)

  def test_skips_missing_footage_old_drives_and_mismatched_time(self):
    self.assertEqual(moment_clips.queue_moment_clips([self.moment(30)], now=0, directory=self.clips), [])
    self.record(0)
    old = moment_clips.queue_moment_clips([self.moment(30)], end_time=0, now=moment_clips.RECENT_DRIVE_S + 1, directory=self.clips)
    self.assertEqual(old, [])
    wrong = {**self.moment(30), "segment": f"{ROUTE}--5", "segmentNumber": 5}
    self.assertEqual(moment_clips.queue_moment_clips([wrong, {"kind": "../x"}, None], now=0, directory=self.clips), [])
    self.assertFalse((self.clips / ".queue").exists() and any((self.clips / ".queue").iterdir()))

  def test_ready_clip_is_not_requeued_and_streams(self):
    self.record(0)
    name = moment_clips.clip_name(f"{ROUTE}--0", 30, "lateStop")
    self.clips.mkdir()
    (self.clips / name).write_bytes(b"mp4")
    self.assertEqual(moment_clips.queue_moment_clips([self.moment(30, "lateStop")], now=0, directory=self.clips), [name])
    self.assertFalse((self.clips / ".queue" / name).exists())
    self.assertEqual(moment_clips.clip_status(name, directory=self.clips), "ready")
    lease = moment_clips.ClipLease(name, directory=self.clips)
    try:
      self.assertEqual((lease.size, os.pread(lease.video_fd, 3, 0) if hasattr(os, "pread") else b"mp4"), (3, b"mp4"))
      self.assertTrue(lease.source.current())
    finally:
      lease.close()

  def test_lease_refuses_other_files(self):
    for name in ("../rlog.zst", "moment-x.mp4", f"moment-{ROUTE}-1-a/../b.mp4"):
      with self.assertRaises(ValueError):
        moment_clips.ClipLease(name, directory=self.clips)
    self.assertEqual(moment_clips.clip_status("../etc", directory=self.clips), "missing")


if __name__ == "__main__":
  unittest.main()

#!/usr/bin/env python3
"""FlySky bridge with a live video window.

    scripts/fly_video.py [flysky options, e.g. --fly --speed 30]

The window shows the frames the bridge itself receives, so the drone sees only
one client. Closing the window does not stop the bridge.
"""
import subprocess
import sys
import threading
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from m20_sim import flysky  # noqa: E402


class VideoClient(flysky.DroneClient):
    def connect(self):
        super().connect()
        threading.Thread(target=self._show, daemon=True).start()
        return self

    def _show(self):
        # Own session: Ctrl-C in the terminal is for the bridge (land), not the window.
        play = subprocess.Popen(
            ["ffplay", "-v", "error", "-window_title", "M20 live", "-fflags", "nobuffer",
             "-flags", "low_delay", "-framedrop", "-probesize", "32", "-analyzeduration", "0",
             "-f", "mjpeg", "-i", "pipe:0"],
            stdin=subprocess.PIPE, start_new_session=True)
        seen = 0
        try:
            while not self._stop.is_set() and play.poll() is None:
                try:
                    frame = self.wait_frame(after=seen, timeout=1.0)
                except TimeoutError:
                    continue
                seen = frame.number
                play.stdin.write(frame.jpeg)
                play.stdin.flush()
        except (RuntimeError, OSError):
            pass        # the bridge reports link errors itself
        finally:
            play.terminate()


flysky.DroneClient = VideoClient
sys.exit(flysky.main())

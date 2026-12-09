#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
# Copyright (c) 2026 AAEON Technology Inc.
"""
gmsl_view.py - show one GMSL camera in its own window with a live FPS overlay.

The FPS shown is measured from the frames actually delivered by the camera
(counted on the capture source), updated once per second.

Usage:
  gmsl_view.py --device /dev/video16 --label "CAM1  isx031 a-2"

Options:
  --device DEV     V4L2 capture node of the camera (required)
  --label TEXT     Camera name shown in the top-left corner
  --size WxH       Window/video size (default 960x768)
  --sink NAME      GStreamer video sink (default autovideosink)
  --frames N       Stop after N frames (default: run until the window is closed)

Normally started by gmsl_camera.sh, which configures the media pipeline first.
"""

import argparse
import signal
import sys
import time

import gi

gi.require_version("Gst", "1.0")
from gi.repository import GLib, Gst  # noqa: E402

CAM_WIDTH = 1920
CAM_HEIGHT = 1536
# Exit code 3 if the camera delivers no frame within this many seconds.
NO_FRAME_TIMEOUT = 10


def main():
    parser = argparse.ArgumentParser(description="Show one GMSL camera with an FPS overlay.")
    parser.add_argument("--device", required=True, help="V4L2 capture node, e.g. /dev/video16")
    parser.add_argument("--label", default="", help="camera name shown on the video")
    parser.add_argument("--size", default="960x768", help="window size WxH (default 960x768)")
    parser.add_argument("--sink", default="autovideosink", help="GStreamer video sink")
    parser.add_argument("--frames", type=int, default=0, help="stop after N frames (0 = run until closed)")
    args = parser.parse_args()

    width, height = (int(v) for v in args.size.lower().split("x"))

    Gst.init(None)
    num_buffers = f"num-buffers={args.frames}" if args.frames > 0 else ""
    pipeline = Gst.parse_launch(
        f"v4l2src name=src device={args.device} io-mode=mmap {num_buffers} ! "
        f"video/x-raw,format=UYVY,width={CAM_WIDTH},height={CAM_HEIGHT} ! "
        f"videoconvert ! videoscale ! video/x-raw,width={width},height={height} ! "
        f'textoverlay name=label valignment=top halignment=left font-desc="Sans 16" ! '
        f"{args.sink} sync=false"
    )
    label = pipeline.get_by_name("label")
    loop = GLib.MainLoop()

    result = {"rc": 0}

    # Count frames leaving the camera source.
    stats = {"frames": 0, "window": 0, "start": None, "last": time.monotonic()}

    def on_buffer(_pad, _info):
        if stats["start"] is None:
            stats["start"] = time.monotonic()
        stats["frames"] += 1
        stats["window"] += 1
        return Gst.PadProbeReturn.OK

    pipeline.get_by_name("src").get_static_pad("src").add_probe(Gst.PadProbeType.BUFFER, on_buffer)

    def set_text(fps):
        fps_text = "--.- fps" if fps is None else f"{fps:4.1f} fps"
        label.set_property("text", f"{args.label}   {fps_text}".strip())

    def update_fps():
        now = time.monotonic()
        if stats["frames"] == 0 and now - t_open > NO_FRAME_TIMEOUT:
            print(f"ERROR: {args.label or args.device}: no image received in {NO_FRAME_TIMEOUT} s",
                  file=sys.stderr)
            result["rc"] = 3
            loop.quit()
            return False
        elapsed = now - stats["last"]
        set_text(stats["window"] / elapsed if elapsed > 0 and stats["frames"] else None)
        stats["window"] = 0
        stats["last"] = now
        return True

    set_text(None)
    t_open = time.monotonic()
    GLib.timeout_add(1000, update_fps)

    def on_message(_bus, msg):
        if msg.type == Gst.MessageType.EOS:
            loop.quit()
        elif msg.type == Gst.MessageType.ERROR:
            err, debug = msg.parse_error()
            print(f"ERROR: {args.label or args.device}: {err.message}", file=sys.stderr)
            if debug:
                print(f"  {debug}", file=sys.stderr)
            result["rc"] = 1
            loop.quit()

    bus = pipeline.get_bus()
    bus.add_signal_watch()
    bus.connect("message", on_message)

    # Ctrl-C / kill: stop cleanly.
    def on_signal(*_):
        loop.quit()
        return False

    # GLibUnix.signal_add (PyGObject 3.50+) replaces GLib.unix_signal_add, but
    # some builds expose the GLibUnix module without the function, so test for
    # the function itself and keep a plain signal handler as the last resort.
    signal_add = None
    try:
        gi.require_version("GLibUnix", "2.0")
        from gi.repository import GLibUnix

        signal_add = getattr(GLibUnix, "signal_add", None)
    except (ImportError, ValueError):
        pass
    if signal_add is None:
        signal_add = getattr(GLib, "unix_signal_add", None)
    for sig in (signal.SIGINT, signal.SIGTERM):
        if signal_add is not None:
            signal_add(GLib.PRIORITY_DEFAULT, sig, on_signal)
        else:
            signal.signal(sig, lambda *_: GLib.idle_add(on_signal))

    if pipeline.set_state(Gst.State.PLAYING) == Gst.StateChangeReturn.FAILURE:
        print(f"ERROR: {args.label or args.device}: cannot start the pipeline", file=sys.stderr)
        return 1
    try:
        loop.run()
    finally:
        pipeline.set_state(Gst.State.NULL)

    if stats["start"] is not None and stats["frames"] > 1:
        avg = (stats["frames"] - 1) / max(time.monotonic() - stats["start"], 1e-6)
        print(f"{args.label or args.device}: {stats['frames']} frames, average {avg:.1f} fps")
    return result["rc"]


if __name__ == "__main__":
    sys.exit(main())

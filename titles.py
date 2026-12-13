"""Add an opening title, an end title and fades to a video with ffmpeg.

  python titles.py captures/video.mp4 --title "My flight" --end "The end"

Writes <name>_titled.mp4 next to the original, which is left untouched.
The showreel does this automatically when it finishes.
"""
import argparse
import os
import shutil
import subprocess
import sys
import tempfile
import threading

import cv2

FONTS = (r"C:\Windows\Fonts\arialbd.ttf", r"C:\Windows\Fonts\arial.ttf",
         "/System/Library/Fonts/Supplemental/Arial Bold.ttf",
         "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf")
FADE_S = 1.0


def _video_info(path):
    cap = cv2.VideoCapture(path)
    fps = cap.get(cv2.CAP_PROP_FPS)
    frames = cap.get(cv2.CAP_PROP_FRAME_COUNT)
    width, height = cap.get(cv2.CAP_PROP_FRAME_WIDTH), cap.get(cv2.CAP_PROP_FRAME_HEIGHT)
    cap.release()
    if not fps or frames <= 0:
        raise RuntimeError(f"can't read {path}")
    return frames / fps, int(width), int(height)


def _drawtext(name, text, start, stop, width, height):
    size = max(16, min(height // 12, int(width * 1.6 / max(len(text), 1))))
    ramp = min(0.7, (stop - start) / 3)
    alpha = f"max(0,min(1,min((t-{start:.2f})/{ramp:.2f},({stop:.2f}-t)/{ramp:.2f})))"
    return (f"drawtext=fontfile=font.ttf:textfile={name}:expansion=none:fontcolor=white"
            f":fontsize={size}:x=(w-text_w)/2:y=(h-text_h)/2"
            f":shadowcolor=black@0.8:shadowx=3:shadowy=3"
            f":alpha='{alpha}':enable='between(t,{start:.2f},{stop:.2f})'")


def add_titles(video, title="", end="", out=None):
    """Returns the path of the new video. Raises RuntimeError if it can't be made."""
    ffmpeg = shutil.which("ffmpeg")
    if not ffmpeg:
        raise RuntimeError("ffmpeg is not installed (winget install ffmpeg)")
    video = os.path.abspath(video)
    out = os.path.abspath(out or os.path.splitext(video)[0] + "_titled.mp4")
    duration, width, height = _video_info(video)
    fade = min(FADE_S, duration / 4)
    show = min(3.5, duration / 2)

    # ffmpeg runs inside a temp folder with plain file names, so that drive letters,
    # quotes and % signs in paths or titles never need escaping inside the filter.
    with tempfile.TemporaryDirectory() as tmp:
        filters = [f"fade=t=in:st=0:d={fade:.2f}"]
        texts = [("title.txt", title, 0.3, 0.3 + show),
                 ("end.txt", end, max(0.0, duration - show), duration)]
        if title or end:
            font = next((f for f in FONTS if os.path.exists(f)), None)
            if not font:
                raise RuntimeError("no font found for the titles")
            shutil.copy(font, os.path.join(tmp, "font.ttf"))
        for name, text, start, stop in texts:
            if text:
                with open(os.path.join(tmp, name), "w", encoding="utf-8", newline="") as fh:
                    fh.write(text)
                filters.append(_drawtext(name, text, start, stop, width, height))
        filters.append(f"fade=t=out:st={duration - fade:.2f}:d={fade:.2f}")
        # low priority and two threads, so encoding can't starve the flight loop
        flags = getattr(subprocess, "BELOW_NORMAL_PRIORITY_CLASS", 0)
        run = subprocess.run(
            [ffmpeg, "-y", "-loglevel", "error", "-i", video, "-vf", ",".join(filters),
             "-c:v", "libx264", "-preset", "veryfast", "-crf", "20", "-pix_fmt", "yuv420p",
             "-threads", "2", "-an", out],
            cwd=tmp, capture_output=True, text=True, errors="replace", creationflags=flags)
    if run.returncode != 0:
        raise RuntimeError("ffmpeg failed: " + run.stderr.strip()[-400:])
    return out


def add_titles_in_background(video, title, end, log=print):
    """Same, without blocking. Not a daemon thread, so quitting waits for it to finish."""
    def work():
        try:
            log(f"titled video saved: {add_titles(video, title, end)}")
        except (RuntimeError, OSError) as exc:
            log(f"could not add titles ({exc}). The plain recording is still there.")
    log("adding titles and fades in the background...")
    thread = threading.Thread(target=work)
    thread.start()
    return thread


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Add titles and fades to a video.")
    ap.add_argument("video")
    ap.add_argument("--title", default="")
    ap.add_argument("--end", default="")
    args = ap.parse_args()
    try:
        print(add_titles(args.video, args.title, args.end))
    except (RuntimeError, OSError) as exc:
        sys.exit(str(exc))

"""Send only current preview frames to the local panel, independently of pose output."""
from concurrent.futures import ThreadPoolExecutor
import math
import os
import socket
import struct
import time

import cv2
import numpy as np

ADDRESS = f'/run/user/{os.getuid()}/charge-robot-preview.sock'
# Stage, acquisition wall time, valid axes, image coordinates of O/X/Y/Z, JPEG.
HEADER = struct.Struct('!3sd?8f')


def draw_cloud(view, xyz, K):
    # Already-filtered camera measurements in metres. One vectorized RGB-D projection.
    z = xyz[:, 2]
    u = np.rint(xyz[:, 0]*K[0, 0]/z + K[0, 2]).astype(np.int32)
    v = np.rint(xyz[:, 1]*K[1, 1]/z + K[1, 2]).astype(np.int32)
    inside = (u > 0) & (u < view.shape[1]-1) & (v > 0) & (v < view.shape[0]-1)
    u, v = u[inside], v[inside]
    # Blue for farther points, turquoise for nearer points, relative to this surface.
    t = np.clip(.5 + (np.median(z)-z[inside])/.024, 0., 1.)
    colors = np.column_stack((255-60*t, 115+140*t, 120-85*t)).astype(np.uint8)
    for dx, dy in ((-1,0), (1,0), (0,-1), (0,1)):
        view[v+dy, u+dx] = colors
    view[v, u] = (255, 255, 195)


def draw_features(view, pixels):
    for u, v in np.rint(pixels).astype(int):
        center = int(u), int(v)
        cv2.circle(view, center, 7, (20, 23, 24), 4, cv2.LINE_AA)
        cv2.circle(view, center, 7, (33, 217, 255), 2, cv2.LINE_AA)
        cv2.circle(view, center, 2, (225, 255, 255), -1, cv2.LINE_AA)


class CameraFeed:
    def __init__(self, stage):
        self.stage = stage.encode('ascii')
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.encoder = ThreadPoolExecutor(max_workers=1, thread_name_prefix='preview')
        self.pending = None
        self.next_frame = 0.
        self.tone = None
        self.tone_stamp = 0.

    def ready(self):
        return (time.monotonic() >= self.next_frame
                and (self.pending is None or self.pending.done())
                and os.path.exists(ADDRESS))

    def publish(self, image, points, stamp, overlay):
        # Drop work instead of queueing frames behind a slow encoder.
        self.next_frame = time.monotonic() + .06
        self.pending = self.encoder.submit(self._send, image, points, stamp, overlay)

    def _preview(self, image, stamp):
        # A dark socket against a bright wall needs a different lift from a dark room.
        gray = cv2.cvtColor(image[4::8, 4::8], cv2.COLOR_BGR2GRAY)
        cdf = np.bincount(gray.ravel(), minlength=256).cumsum()
        low, mid = cdf.searchsorted([gray.size * .05, gray.size * .65])
        target = np.clip([(56. - low) / 42., (180. - mid) / 120.], 0., 1.)
        elapsed = stamp - self.tone_stamp
        if self.tone is None or not 0. < elapsed < 1.:
            self.tone = target
        else:
            self.tone += (target - self.tone) * (1. - math.exp(-elapsed / .45))
        self.tone_stamp = stamp
        shadow, room = self.tone
        # Preserve black, highlights and the original frame used by both pose estimators.
        knots = [0, 16, 48, 112, 192, 232, 255]
        values = [0, 16+24*shadow, 48+34*shadow, 112+40*room, 192+12*room, 232, 255]
        lut = np.rint(np.interp(np.arange(256), knots, values)).astype(np.uint8)
        return cv2.LUT(image, lut)

    def _send(self, image, points, stamp, overlay):
        coords = np.asarray(points).reshape(-1) if points is not None else ()
        valid = len(coords) == 8 and np.isfinite(coords).all() and abs(coords).max() < 1e5
        header = HEADER.pack(self.stage, stamp, valid, *(coords if valid else (0.,)*8))
        try:
            image = self._preview(image, stamp)
            if valid and overlay is not None:
                if self.stage == b'ICP':
                    draw_cloud(image, *overlay)
                else:
                    draw_features(image, overlay)
            ok, jpg = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 82])
            if ok:
                self.sock.sendmsg([header, jpg], [], 0, ADDRESS)
        except (OSError, cv2.error):
            pass  # Hidden panel or a full socket drops this frame only.

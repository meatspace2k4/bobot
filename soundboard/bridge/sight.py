#!/usr/bin/env python3
"""The camera's pose from its pictures and the depth model (mapper.py POST /depth: Depth Anything 3, metric).

  key picture   a picture the depth model has measured. Every pixel is a point in space. The floor in it (surfaces
                facing up, below the lens: mapper.py's test) is a plane; the lens stands at a known height over it,
                which gives the picture's true scale and the camera's pitch and roll.
  every picture points of the key picture are followed into it (Lucas-Kanade). Where points whose places in space
                are known land in a picture gives the camera's pose for that picture (PnP). All of the room is
                used, not the floor alone, so the pose holds while the head pans or tilts and on a cluttered floor.
  next key      asked for when half of the key picture's points have left the view, or none is held. Standing
                still asks for none.
  lost          too few points followed: no pose for that picture. The next measured picture is matched against
                the key picture (ORB) to find the camera again; until that succeeds there is no pose.

World frame: x forward and y left of where the camera first looked, z up from the floor; yaw counter-clockwise.
Camera frame: right, down, forward. The camera is taken as a pinhole of mapper/camera.json's field of view, as the
mapper takes it.
"""
import math, threading

import cv2
import numpy as np

FLOOR_UP = 0.8        # a surface is floor when its normal is this close to straight up (cosine); as mapper.py
PATCH = 14            # pixels: the depth model's patch size; its outermost patch bends away at the border
MIN_POINTS = 12       # followed points needed for a pose
FEATURES = 600        # points taken from a key picture
HISTORY = 60          # pictures kept while the depth model works on one of them
A = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])   # levelled camera (right, down, forward) -> world


def level(pitch, roll):
    """Camera frame -> gravity-levelled camera frame (mapper.py level()): undo roll, then pitch."""
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    return np.array([[1, 0, 0], [0, cp, -sp], [0, sp, cp]]) @ np.array([[cr, -sr, 0], [sr, cr, 0], [0, 0, 1]])


def tilt_of(down):
    """Straight down as a unit vector in the camera frame -> (pitch + looking up, roll + right side down), rad."""
    return -math.asin(max(-1.0, min(1.0, float(down[2])))), math.atan2(float(down[0]), float(down[1]))


def pose_of(T):
    """world <- camera 4x4 -> x, y, yaw, pitch, roll."""
    fwd = T[:3, 2]
    pitch, roll = tilt_of(T[:3, :3].T @ [0.0, 0.0, -1.0])
    return float(T[0, 3]), float(T[1, 3]), math.atan2(fwd[1], fwd[0]), pitch, roll


def placed(x, y, z, yaw, pitch, roll):
    """world <- camera 4x4 for a camera at x, y, z looking along yaw with this tilt."""
    c, s = math.cos(yaw), math.sin(yaw)
    T = np.eye(4)
    T[:3, :3] = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ A @ level(pitch, roll)
    T[:3, 3] = (x, y, z)
    return T


def floor_plane(P, pitch, roll):
    """P: (h, w, 3) camera-frame points at the model's scale; pitch, roll: the tilt as far as it is known.
    -> (unit normal pointing down in the camera frame, the lens's distance from the plane) or None."""
    n = np.cross(np.gradient(P, axis=1), np.gradient(P, axis=0))
    nn = np.linalg.norm(n, axis=-1)
    inner = np.zeros(P.shape[:2], bool)
    inner[PATCH:-PATCH, PATCH:-PATCH] = True
    for _ in range(3):
        down = level(pitch, roll).T @ [0.0, 1.0, 0.0]
        m = (np.abs(n @ down) > FLOOR_UP * nn) & (P @ down > 1e-3) & inner
        if int(m.sum()) < 200:
            return None
        Q = P[m][:: max(1, int(m.sum()) // 20000)].astype(np.float64)
        # the plane most of these lie on: low things' tops face up too, and lie nearer the lens than the floor
        d = Q @ down
        Q = Q[np.abs(d - np.median(d)) < 0.15 * np.median(d)]
        if len(Q) < 200:
            return None
        c = Q.mean(0)
        nrm = np.linalg.svd(Q - c, full_matrices=False)[2][2]
        if nrm @ down < 0:
            nrm = -nrm
        pitch, roll = tilt_of(nrm)
    return nrm, float(c @ nrm)


class Sight:
    def __init__(self, hfov_deg, cam_h, w, h):
        self.w, self.h, self.cam_h = w, h, cam_h
        self.f = (w / 2) / math.tan(math.radians(hfov_deg / 2))
        self.K = np.array([[self.f, 0, (w - 1) / 2], [0, self.f, (h - 1) / 2], [0, 0, 1]])
        self.orb = cv2.ORB_create(1500)
        self.lock = threading.Lock()
        self.seq = 0
        self.reset()

    def reset(self):
        """Nothing is known: the next measured picture that shows the floor is where the pose starts."""
        with self.lock:
            self.T = None          # world <- camera for the latest picture, or None
            self.key = None        # dict(des, Xw, n): the key picture's ORB descriptors, their points, its point count
            self.pts = None        # (uv in the latest picture, Xw): key points followed so far
            self.gray = None       # the latest picture
            self.hist = []         # (seq, gray, T, pts) of the latest pictures
            self.points = 0        # points the latest pose rests on
            self.lost = 0          # pictures with no pose since the first key picture
            self.keys = 0          # key pictures taken

    # ---- every picture ----
    def see(self, rgb):
        """One picture -> its number. Its pose is then in pose()."""
        gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
        with self.lock:
            self.seq += 1
            T = None
            if self.pts is not None:
                self.pts = self.follow(self.gray, gray, *self.pts)
                T, self.pts, self.points = self.solve(*self.pts, self.T)
                if T is None:
                    self.lost += 1
            elif self.key is not None:
                self.lost += 1
            self.T, self.gray = T, gray
            self.hist.append((self.seq, gray, T, self.pts))
            del self.hist[:-HISTORY]
            return self.seq

    def follow(self, g0, g1, uv, Xw):
        if len(uv) == 0:
            return uv, Xw
        nuv, st, _ = cv2.calcOpticalFlowPyrLK(g0, g1, uv.reshape(-1, 1, 2), None, winSize=(21, 21), maxLevel=3)
        nuv = nuv.reshape(-1, 2)
        ok = (st.ravel() == 1) & (nuv[:, 0] >= 0) & (nuv[:, 0] < self.w) & (nuv[:, 1] >= 0) & (nuv[:, 1] < self.h)
        return nuv[ok], Xw[ok]

    def solve(self, uv, Xw, guess=None):
        """Points whose places are known, and where they are in a picture -> (world <- camera or None, the points
        that agree with it, how many)."""
        if len(uv) < MIN_POINTS:
            return None, (uv, Xw), 0
        kw = {}
        if guess is not None:
            G = np.linalg.inv(guess)
            kw = dict(rvec=cv2.Rodrigues(G[:3, :3])[0], tvec=G[:3, 3].reshape(3, 1).copy(), useExtrinsicGuess=True)
        ok, rvec, tvec, inl = cv2.solvePnPRansac(Xw.astype(np.float64), uv.astype(np.float64), self.K, None,
                                                 iterationsCount=200, reprojectionError=3.0, confidence=0.999, **kw)
        if not ok or inl is None or len(inl) < MIN_POINTS:
            return None, (uv, Xw), 0
        inl = inl.ravel()
        uv, Xw = uv[inl], Xw[inl]
        ok, rvec, tvec = cv2.solvePnP(Xw.astype(np.float64), uv.astype(np.float64), self.K, None, rvec, tvec, True)
        G = np.eye(4)
        G[:3, :3], G[:3, 3] = cv2.Rodrigues(rvec)[0], tvec.ravel()
        return np.linalg.inv(G), (uv, Xw), len(uv)

    def pose(self):
        """The latest picture's (x, y, yaw, pitch, roll), or None."""
        with self.lock:
            return pose_of(self.T) if self.T is not None else None

    def wants_key(self):
        with self.lock:
            return self.key is None or self.pts is None or self.T is None or len(self.pts[0]) < self.key["n"] / 2

    # ---- a measured picture ----
    def keyframe(self, seq, fwd):
        """fwd: the depth model's distance along the camera's forward axis for every pixel of picture seq (its own
        size and scale). -> True when the picture became the key picture."""
        with self.lock:
            at = [e for e in self.hist if e[0] == seq]
            first = self.key is None
            if not at:
                return False
            _, gray, T, pts = at[0]
            key = self.key
        hd, wd = fwd.shape
        fd = (wd / 2) / math.tan(math.atan((self.w / 2) / self.f))
        u, v = np.meshgrid(np.arange(wd, dtype=np.float32), np.arange(hd, dtype=np.float32))
        z = fwd.astype(np.float32)
        P = np.stack([(u - (wd - 1) / 2) / fd * z, (v - (hd - 1) / 2) / fd * z, z], -1)
        kp, des = self.orb.detectAndCompute(gray, None)
        if T is None and not first:
            # lost: find the camera again from the key picture's points
            if des is None or key["des"] is None:
                return False
            mt = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True).match(key["des"], des)
            if len(mt) < MIN_POINTS:
                return False
            uv = np.float32([kp[m.trainIdx].pt for m in mt])
            T, pts, _ = self.solve(uv, key["Xw"][[m.queryIdx for m in mt]])
            if T is None:
                return False
        tilt = pose_of(T)[3:] if T is not None else (0.0, 0.0)
        fl = floor_plane(P, *tilt)
        if fl is not None:
            # the floor: the lens is cam_h above it
            s = self.cam_h / fl[1]
            pitch, roll = tilt_of(fl[0])
            x, y, yaw = pose_of(T)[:3] if T is not None else (0.0, 0.0, 0.0)
            T = placed(x, y, self.cam_h, yaw, pitch, roll)
        elif T is not None and pts is not None and len(pts[0]) >= MIN_POINTS:
            # no floor in view: the scale that puts the followed points where they are known to be
            uv, Xw = pts
            G = np.linalg.inv(T)
            true = (Xw @ G[:3, :3].T + G[:3, 3])[:, 2]
            ud = np.clip(np.rint((uv[:, 0] + 0.5) * wd / self.w - 0.5).astype(int), 0, wd - 1)
            vd = np.clip(np.rint((uv[:, 1] + 0.5) * hd / self.h - 0.5).astype(int), 0, hd - 1)
            ok = (true > 0.05) & (z[vd, ud] > 1e-3)
            if int(ok.sum()) < MIN_POINTS:
                return False
            s = float(np.median(true[ok] / z[vd, ud][ok]))
        else:
            return False
        Pw = (P * s) @ T[:3, :3].T + T[:3, 3]
        c = cv2.goodFeaturesToTrack(gray, FEATURES, 0.01, 12)
        if c is None:
            return False
        uv = c.reshape(-1, 2).astype(np.float32)
        px = lambda q: (np.clip(np.rint((q[:, 1] + 0.5) * hd / self.h - 0.5).astype(int), 0, hd - 1),
                        np.clip(np.rint((q[:, 0] + 0.5) * wd / self.w - 0.5).astype(int), 0, wd - 1))
        Xw = Pw[px(uv)].astype(np.float32)
        kuv = np.float32([k.pt for k in kp]) if kp else np.zeros((0, 2), np.float32)
        new = dict(des=des, Xw=Pw[px(kuv)].astype(np.float32) if len(kuv) else None, n=len(uv))
        with self.lock:
            later = [e for e in self.hist if e[0] > seq]
            g0 = gray
            for e in later:            # bring the key picture's points up to the latest picture
                uv, Xw = self.follow(g0, e[1], uv, Xw)
                g0 = e[1]
            if self.seq != (later[-1][0] if later else seq):
                return False
            self.key, self.pts, self.keys = new, (uv, Xw), self.keys + 1
            if not later:
                self.T, self.points = T, len(uv)
            else:
                self.T, self.pts, self.points = self.solve(uv, Xw, T)
            return True

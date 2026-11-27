"""Minimal fake of the Webots controller module for offline tests.

Just what aruco_eval needs: wheels and encoders, a camera that renders the
markers from the true pose, and getSelf() to move the robot. Turns slip, so
the encoders over-count like TurtleBot3 did in Webots. image_lag_steps delays
the image to test the lag check. noise works like the Webots Camera field:
gaussian noise with sd noise * 255 added to each colour channel. levels(marker)
can give (black, white, wall) grey levels per marker, to copy the lighting in
Webots; otherwise markers are pure black and white on grey 150.
"""
import math

import cv2
import numpy as np


class _Device:
    def __init__(self, name):
        self._name = name

    def getName(self):
        return self._name


class _Motor(_Device):
    def __init__(self, name):
        super().__init__(name)
        self.velocity = 0.0

    def setPosition(self, p):
        pass

    def setVelocity(self, v):
        self.velocity = v


class _Encoder(_Device):
    def __init__(self, name):
        super().__init__(name)
        self.value = 0.0

    def enable(self, period):
        pass

    def getValue(self):
        return self.value


class _Camera(_Device):
    def __init__(self, sim, width, height, fov):
        super().__init__("camera")
        self.sim, self.w, self.h, self.fov = sim, width, height, fov
        self.every = None
        self.since = 0
        self.image = None
        self.history = []

    def enable(self, period):
        self.every = max(1, round(period / self.sim.timestep))
        self.since = 0

    def getWidth(self):
        return self.w

    def getHeight(self):
        return self.h

    def getFov(self):
        return self.fov

    def getImage(self):
        return self.image

    def saveImage(self, path, quality):
        img = np.frombuffer(self.image, np.uint8).reshape(self.h, self.w, 4)
        return 0 if cv2.imwrite(path, img[:, :, :3]) else -1

    def _tick(self):
        if self.every is None:
            return
        self.since += 1
        self.history.append(self.sim.pose)
        self.history = self.history[-50:]
        if self.since % self.every == 0:
            lag = self.sim.image_lag_steps
            pose = self.history[-1 - lag] if lag < len(self.history) else self.history[0]
            bgr = cv2.cvtColor(self.sim.render(pose), cv2.COLOR_GRAY2BGR)
            if self.sim.noise > 0:
                noisy = bgr + self.sim.rng.normal(0.0, self.sim.noise * 255, bgr.shape)
                bgr = np.clip(np.round(noisy), 0, 255).astype(np.uint8)
            self.image = cv2.cvtColor(bgr, cv2.COLOR_BGR2BGRA).tobytes()


class _Field:
    def __init__(self, sim, kind):
        self.sim, self.kind = sim, kind

    def getSFVec3f(self):
        x, y, _ = self.sim.pose
        return [x, y, self.sim.spawn_z]

    def setSFVec3f(self, v):
        self.sim.pose = (v[0], v[1], self.sim.pose[2])

    def setSFRotation(self, r):
        self.sim.pose = (self.sim.pose[0], self.sim.pose[1], r[3] * (1 if r[2] >= 0 else -1))


class _Node:
    def __init__(self, sim):
        self.sim = sim

    def getField(self, name):
        return _Field(self.sim, name)

    def resetPhysics(self):
        pass

    def getPosition(self):
        x, y, _ = self.sim.pose
        return [x, y, self.sim.spawn_z]

    def getOrientation(self):
        th = self.sim.pose[2]
        c, s = math.cos(th), math.sin(th)
        return [c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0]


class Sim:
    """World state shared by the mock devices."""

    def __init__(self, robot, drive, mount, markers, board, texture_for,
                 width=640, height=480, fov=0.7854, timestep=32, slip=0.9, image_lag_steps=0,
                 noise=0.0, seed=0, levels=None):
        self.robot, self.drive, self.mount = robot, drive, mount
        self.levels = levels
        self.noise, self.rng = noise, np.random.default_rng(seed)
        self.markers, self.board, self.texture_for = markers, board, texture_for
        self.timestep, self.slip, self.image_lag_steps = timestep, slip, image_lag_steps
        self.pose = (0.0, 0.0, 0.0)
        self.spawn_z = mount[2] - 0.25 if robot == "pioneer3dx" else 0.0
        self.time = 0.0
        self.paused = False
        self.left = _Motor(drive["left"])
        self.right = _Motor(drive["right"])
        self.enc_l = _Encoder("left wheel sensor")
        self.enc_r = _Encoder("right wheel sensor")
        self.camera = _Camera(self, width, height, fov)
        self.devices = [self.left, self.right, self.enc_l, self.enc_r, self.camera]
        fx = width / (2 * math.tan(fov / 2))
        self.K = np.array([[fx, 0, width / 2], [0, fx, height / 2], [0, 0, 1]])

    def advance(self):
        dt = self.timestep / 1000
        r, axle = self.drive["radius"], self.drive["axle"]
        wl, wr = self.left.velocity, self.right.velocity
        self.enc_l.value += wl * dt
        self.enc_r.value += wr * dt
        v = (wl + wr) / 2 * r
        w = (wr - wl) * r / axle * self.slip
        x, y, th = self.pose
        th2 = th + w * dt
        self.pose = (x + v * dt * math.cos(th + w * dt / 2), y + v * dt * math.sin(th + w * dt / 2),
                     math.atan2(math.sin(th2), math.cos(th2)))
        self.time += dt
        self.camera._tick()

    def render(self, pose):
        x, y, th = pose
        fwd, left, hc = self.mount
        cx = x + math.cos(th) * fwd - math.sin(th) * left
        cy = y + math.sin(th) * fwd + math.cos(th) * left
        zc = np.array([math.cos(th), math.sin(th), 0.0])    # camera forward
        xc = np.array([math.sin(th), -math.cos(th), 0.0])   # camera right
        yc = np.array([0.0, 0.0, -1.0])                     # camera down
        cam = np.array([cx, cy, hc])
        img = np.full((self.camera.h, self.camera.w), 150, np.uint8)
        order = sorted(self.markers, key=lambda m: -math.hypot(m["x"] - cx, m["y"] - cy))
        def project(corners):
            pts = []
            for p in corners:
                d = p - cam
                pc = np.array([d @ xc, d @ yc, d @ zc])
                if pc[2] < 0.1:
                    return None
                q = self.K @ pc
                pts.append(q[:2] / q[2])
            return pts

        for m in order:
            fxn, fyn = m["facing"]
            right = np.array([-fyn, fxn, 0.0])   # viewer's right when facing the board
            up = np.array([0.0, 0.0, 1.0])
            c = np.array([m["x"], m["y"], m["z"]])
            h = self.board / 2
            corners = [c - h * right + h * up, c + h * right + h * up,
                       c + h * right - h * up, c - h * right - h * up]
            pts = project(corners)
            # skip boards seen from behind
            if pts is None or (c - cam) @ np.array([fxn, fyn, 0.0]) > 0:
                continue
            tex = self.texture_for(m["id"])
            border = 150
            if self.levels is not None:
                black, white, wall = self.levels(m)
                tex = (black + (white - black) * (tex.astype(np.float32) / 255)).round().astype(np.uint8)
                # a patch of wall around the board, at the wall's brightness
                patch = project([c + 3 * (p - c) for p in corners])
                if patch is not None:
                    cv2.fillConvexPoly(img, np.round(np.array(patch)).astype(np.int32), int(wall))
                border = int(wall)
            n = tex.shape[0]
            src = np.float32([[0, 0], [n, 0], [n, n], [0, n]])
            hom = cv2.getPerspectiveTransform(src, np.float32(pts))
            # blend edges into the background, a black border breaks the white margin
            warped = cv2.warpPerspective(tex, hom, (self.camera.w, self.camera.h),
                                         flags=cv2.INTER_AREA, borderValue=border)
            mask = cv2.warpPerspective(np.full((n, n), 255, np.uint8), hom,
                                       (self.camera.w, self.camera.h))
            img[mask > 0] = warped[mask > 0]
        return img


def make_module(sim):
    """Build a fake `controller` module bound to sim."""
    class Supervisor:
        SIMULATION_MODE_PAUSE = 0

        def getBasicTimeStep(self):
            return float(sim.timestep)

        def getNumberOfDevices(self):
            return len(sim.devices)

        def getDeviceByIndex(self, i):
            return sim.devices[i]

        def getDevice(self, name):
            return next((d for d in sim.devices if d.getName() == name), None)

        def getSelf(self):
            return _Node(sim)

        def getTime(self):
            return sim.time

        def step(self, ts):
            if sim.paused:
                return -1
            sim.advance()
            return 0

        def simulationSetMode(self, mode):
            sim.paused = True

    import types
    mod = types.ModuleType("controller")
    mod.Supervisor = Supervisor
    return mod

"""Step 2: fly a recorded route with a PID position loop. Copy to agents/<team>_pid.py and fill the TODOs.

    python -m agents.waypoints runs/manual_....jsonl            # writes runs/route.json
    python -m cavesim.run --agent agents.team1_pid --map rescue_easy --drones 1 --lidar lite

The route is a list of positions in the odometry frame (from agents.waypoints). The drone aims at
one waypoint at a time and moves on once within ACCEPT_R of it; after the last one it lands.

What is left to you is the controller: PID.update() turns the position error into a velocity
command. Until it is written the command is zero and the drone just hovers at the start.
Every tick goes to runs/pid_log.csv (time, waypoint, error, command) to plot and tune the gains.
"""
import csv
import json
import os
from pathlib import Path

import numpy as np

from cavesim.api import Agent, Command, body_rotation

ROUTE = Path("runs/route.json")
LOG = Path(os.environ.get("PID_LOG", "runs/pid_log.csv"))   # PID_LOG lets parallel runs keep their own log
ACCEPT_R = 1.0        # m: this close to a waypoint, go on to the next
YAW_RATE_MAX = 0.8    # rad/s
KP, KI, KD = 1.0, 0.05, 0.2
V_CRUISE = 1.3        # m/s cap on the horizontal speed: rock hits under 2 m/s do not break the frame
LAND_R = 0.8          # m from the base (GPS) to touch down; the rule allows 3
STALL_S = 5.0         # s without getting STALL_D closer while moving: the waypoint is out of reach
STALL_D = 0.2         # (odometry drift put it inside the floor or a wall), go on to the next...
MOVING = 0.3          # m/s: ...but only while the drone is moving; blocked, it slides along the rock
BLOCKED_S = 15.0      # s instead -- skipping waypoints while wedged sent the target 100 m ahead once
FLOOR_MIN = 0.8       # m: closer to the floor than this, no descending
RESCUE_R = 2.0        # m: this close to the survivor seen counts as reaching it (the rule is 3 m)...
HOLD_S = 2.0          # s ...after holding there this long
PUSH_R = 1.2          # m: rock this close pushes the drone off (the route was recorded in another run's
PUSH_MAX = 0.8        # m/s   odometry, metres off by now; the walls are where they are)


class PID:
    """Three-axis PID on the position error; returns a velocity command, m/s."""

    def __init__(self, kp, ki, kd, i_limit=2.0):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.i_limit = i_limit          # m*s: cap on the integral, so it cannot wind up while blocked
        self.reset()

    def reset(self):
        self.integral = np.zeros(3)
        self.prev_error = None
        self.vel = None                 # set from obs.vel before each update(), for the D term

    def update(self, error, dt):
        """error: waypoint - position (3,), odom frame. dt: s since the last call."""
        p = self.kp * error
        self.integral = np.clip(self.integral + error * dt, -self.i_limit, self.i_limit)
        i = self.ki * self.integral
        # D on measured velocity rather than on the error: no kick when the waypoint jumps to the next one.
        d = -self.kd * self.vel if self.vel is not None else np.zeros(3)
        self.prev_error = error
        return p + i + d


class PIDFollower(Agent):
    def __init__(self, drone_id, n_drones, info):
        super().__init__(drone_id, n_drones, info)
        route = json.loads(ROUTE.read_text())
        self.wps = np.array(route["waypoints"], dtype=float)
        self.i = 0
        self.pid = PID(KP, KI, KD)
        self.vmax = np.array([info["max_speed_xy"], info["max_speed_xy"], info["max_speed_z"]])
        self.last_t = None
        self.best, self.best_t = np.inf, 0.0      # closest to the current waypoint so far, and when
        self.base = np.array(info["base"], dtype=float)
        self.reached, self.hold_since = False, None   # survivor reached (held next to it HOLD_S)
        LOG.parent.mkdir(parents=True, exist_ok=True)
        self.log = csv.writer(LOG.open("w", newline=""))
        self.log.writerow(["t", "wp", "ex", "ey", "ez", "vx", "vy", "vz"])

    def step(self, obs):
        if obs.landed:
            return Command()
        dt = 0.1 if self.last_t is None else obs.t - self.last_t
        self.last_t = obs.t

        # Survivor in view and not reached yet: leave the route for it. The route was recorded in
        # another run's odometry; flown as recorded it can pass the survivor more than the 3 m off
        # that a rescue needs.
        if not self.reached:
            R = body_rotation(obs.roll, obs.pitch, obs.yaw)
            seen = [obs.pos + R @ np.asarray(d.rel_pos, dtype=float) for d in obs.detections if d.type == "survivor"]
            if seen:
                e = seen[0] - obs.pos
                if np.linalg.norm(e) < RESCUE_R:
                    self.hold_since = self.hold_since if self.hold_since is not None else obs.t
                    if obs.t - self.hold_since > HOLD_S:
                        self.reached = True
                        self.best, self.best_t = np.inf, obs.t     # back on the route
                    return Command(vel=np.zeros(3))
                return self.fly(e - 1.5 * e / np.linalg.norm(e), dt, obs)

        if self.i == len(self.wps) - 1 and obs.gps is not None:
            # Last leg, under open sky: the recorded landing spot is where the odometry *thought* it
            # landed (metres off by then), so aim at the base itself on GPS.
            error = self.base - np.asarray(obs.gps, dtype=float)
            if np.hypot(error[0], error[1]) < LAND_R:
                return Command(land=True)
            return self.fly(error, dt, obs)

        error = self.wps[self.i] - obs.pos
        dist = np.linalg.norm(error)
        if dist < self.best - STALL_D:
            self.best, self.best_t = dist, obs.t
        moving = np.linalg.norm(obs.vel) > MOVING
        stalled = obs.t - self.best_t > (STALL_S if moving else BLOCKED_S)
        if dist < ACCEPT_R or stalled:
            if self.i == len(self.wps) - 1:
                return Command(land=True)
            self.i += 1
            self.pid.reset()
            error = self.wps[self.i] - obs.pos
            self.best, self.best_t = np.linalg.norm(error), obs.t
        return self.fly(error, dt, obs)

    def fly(self, error, dt, obs):
        self.pid.vel = np.asarray(obs.vel, dtype=float)
        v = np.clip(self.pid.update(error, dt), -self.vmax, self.vmax)
        vxy = np.hypot(v[0], v[1])
        if vxy > V_CRUISE:            # scale, not clip per axis, so the drone still heads straight at the waypoint
            v[:2] *= V_CRUISE / vxy
        v = self.avoid(v, obs)
        if np.isfinite(obs.range_down) and obs.range_down < FLOOR_MIN:
            v[2] = max(v[2], 0.0)
        self.log.writerow([round(obs.t, 1), self.i, *np.round(error, 3), *np.round(v, 3)])

        # Nose toward the waypoint, so the LiDAR and the viewer's FPV camera look where we go.
        want = np.arctan2(error[1], error[0])
        turn = (want - obs.yaw + np.pi) % (2 * np.pi) - np.pi
        yaw_rate = np.clip(1.5 * turn, -YAW_RATE_MAX, YAW_RATE_MAX) if np.hypot(error[0], error[1]) > 0.5 else 0.0
        return Command(vel=v, yaw_rate=yaw_rate)

    def avoid(self, v, obs):
        """Rock within PUSH_R (LiDAR, odometry frame without the position): drop the part of v that
        points into it, so the drone slides along instead of pressing on, and push off, harder the
        closer it is."""
        pts = np.asarray(obs.lidar, dtype=float).reshape(-1, 3)
        if not len(pts):
            return v
        rel = pts @ body_rotation(obs.roll, obs.pitch, obs.yaw).T
        d = np.linalg.norm(rel, axis=1)
        close = (d < PUSH_R) & (d > 0.05)
        if not close.any():
            return v
        k = np.argmin(np.where(close, d, np.inf))
        n = rel[k] / d[k]                         # towards the nearest rock
        into = v @ n
        if into > 0:
            v = v - into * n
        push = -(rel[close] / d[close, None] * ((PUSH_R - d[close]) / PUSH_R)[:, None]).sum(0)
        pn = np.linalg.norm(push)
        if pn > PUSH_MAX:
            push *= PUSH_MAX / pn
        return v + push

    def debug(self):
        return {"path": self.wps[self.i:].tolist(), "goal": self.wps[self.i].tolist(), "mode": f"wp {self.i}/{len(self.wps)}"}


Agent = PIDFollower

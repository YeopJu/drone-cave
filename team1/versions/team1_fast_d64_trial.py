"""Team 1, steps 2-6: LiDAR SLAM, planning on the map it builds, and a breadcrumb return.

    python -m cavesim.run --agent agents.team1_slam --map rescue_easy --drones 1 --lidar lite

No recorded route: everything the drone knows of the cave comes from its own LiDAR on this flight.

Mapping. A 0.5 m voxel grid of log-odds (int8). Each sweep adds HIT to the voxels the returns land
in and takes FREE off the voxels the beams passed through, so a one-off return (rotor dust below
1 m, a stray reflection) is cleared again by the beams that see past it. Beams with no return are
carved only below the propeller shadow (ELEV_MAX): up there "no return" means "blocked by the
frame", not "open".

Localisation. obs.pos drifts (~0.2-1 % of the distance flown). pose = obs.pos + corr, and corr is
fitted by matching each sweep against map voxels first seen more than OLD_S ago: on new ground
there are none and the odometry stands; flying back through mapped ground, the sweep is pulled
onto what was mapped there, so the map, the breadcrumbs and the pose stay in one frame.
Translation-only ICP (point to voxel centre), a step taken GAIN at a time; fits with too few
matches or a jump over MAX_JUMP are dropped.

Planning. Every REPLAN_S, in a box around the drone: traversable = seen free and at least CLEAR
from any occupied voxel; Dijkstra (skimage MCP) from the drone over it. Outbound the goal is the
target if reachable, else the frontier (traversable next to unknown) minimising
path length + straight-line distance on to the target. Homebound it is the reachable breadcrumb
closest to the entrance along the (loop-pruned) chain. Outside the cave the last leg flies on GPS.

Flight. A carrot LOOK m along the path, speed limited by the nearest return ahead and pushed off
walls closer than PUSH_R, under 2 m/s (the crash speed) everywhere.
"""
import numpy as np
from scipy.ndimage import binary_dilation, binary_erosion, distance_transform_edt, uniform_filter
from scipy.spatial import cKDTree
from skimage.graph import MCP_Geometric

from cavesim.api import Agent, Command, body_rotation

# map
VOX = 0.5                 # m
HIT, FREE = 2, 1          # log-odds steps
L_MIN, L_MAX = -10, 20
OCC = 3                   # log-odds at or above: occupied (two hits)
CARVE_MAX = 20.0          # m of free space carved along a beam
BEAM_STRIDE = 2           # carve every 2nd beam
MAP_EVERY = 2             # ticks between map updates
GROW = 20.0               # m added to the grid when it has to grow
T_UNIT = 5.0              # s per step of the first-seen time (uint8)

# localisation
REG_EVERY = 5             # ticks between registrations
OLD_S = 45.0              # s: only voxels at least this old anchor the pose
REG_R = 15.0              # m: returns and reference voxels within this range
REG_PTS = 500
GAIN = 0.3
MAX_JUMP = 1.5            # m

# planning
PLAN_XY, PLAN_Z = 25.0, 10.0   # m: half-size of the planning box
CLEAR = 0.7               # m from rock to plan through
WALL_W = 3.0              # extra cost per m inside 1.5 m of rock
REPLAN_S = 0.5
SWITCH_GAIN = 3.0         # m a new frontier must beat the current goal by
INFO_R = 2.0              # m round a frontier where unknown space is counted...
INFO_W = 8.0              # ...and up to this many m taken off its score for it
VISIT_CELL = 5.0          # m squares for the time-spent charge on frontiers...
VISIT_W = 5.0             # ...m per minute spent there...
VISIT_MAX = 30.0          # ...at most
TARGET_W = 4.0            # weight of the straight-line distance from a frontier on to the target
MIN_FRONT = 3.0           # m: frontiers closer than this to the drone are not goals
REACHED_R = 2.5           # m around a frontier goal already reached: no longer a goal
GIVEUP_S = 40.0           # s without getting GIVEUP_GAIN closer to a goal: give it up
GIVEUP_GAIN = 1.0         # m
GIVEUP_R = 6.0            # m around a given-up goal: no longer a goal
GIVEUP_TARGET_S = 60.0    # s the target itself is left out after it was given up
SC_MAX = 24               # path points (0.5 m) a straight cut may skip
SC_CLEAR = 1.0            # m from rock along a straight cut
HOME_BOX = 1.6
WIDE_BOX = 2.0            # x the planning box, when nothing is left to go for in the normal one
CRUMB_STEP = 2.0
CRUMB_LOOP = 2.5          # m: back this close to an older crumb, cut the loop out

# flight
LOOK = 2.0                # m carrot
V_MAX = 2.0               # m/s horizontal, with rock close to the side...
V_FAST = 3.0              # m/s ...up to this with room (crash speed into rock is 2 m/s; the braking on
SLOW_CLEAR = 0.5          # m      rock ahead below still applies)
FAST_CLEAR = 0.9          # m
CLEAR_BAND = 0.8          # m: rock within this of the drone's height counts as "to the side"
TUBE_GAIN = 0.9           # 1/s: speed allowed per m of free tube ahead (0.6 lost ~22 s a run, all outbound;
                          # at up to 4.6 m/s^2 of braking, 3 m/s stops within about 1 m)
TUBE_R = 0.7              # m: radius of the flight tube ahead that braking looks into
VZ_MAX = 1.4              # m/s down
CLIMB_AIR = 2.5           # m of free air mapped straight above: climb at VZ_MAX
VZ_UP_MAX = 0.6           # m/s up: the LiDAR does not see above 33 deg, so a ceiling comes up unseen; climbing
                          # at 1.0 in strong wind, a drone was sucked onto one and beaten against it, twice
PUSH_R = 1.0              # m
SELF_R = 0.45             # m: LiDAR returns this close to the body centre are the drone itself
YAW_RATE_MAX = 0.6
TURN_DEADBAND = np.radians(40.0)
SEARCH_MAX_R = 24.0       # m around the hint (sideways) searched; it may be 20 m off
SEARCH_WIDE_R = 40.0      # m from an off hint (sideways)... 
SEARCH_LATE_S = 90.0      # s ...after first coming within which, start the search anyway
SEARCH_START_R = 15.0     # m from an off hint (sideways) at which the search starts
SEARCH_HINT_W = 1.0       # per m from the hint: search near it first
LOOK_R = 4.0              # m around the drone counted as looked over while searching (detector 6 m)
LOOK_CELL = 1.0           # m squares
LOOK_HALF_FOV = 50.0      # deg round the nose counted as looked at (the detector's is 60)
LOOK_NEAR = 2.0           # m: this close, looked at whichever way the nose points
LOOK_MAX_AGL = 4.5        # m above the floor: higher up, nothing counts as looked at
LOOK_R_EXPLORE = 3.0      # m: with a hint known to be off, the floor passed while still exploring near it
                          # counts as looked over too, within this (less than LOOK_R: flying faster)...
LOOK_EXPLORE_R = 30.0     # m ...within this of the hint sideways. Searched again from the start, two drones
                          # went back down 20 m to the floor of a tall chamber explored minutes before
SEARCH_XY_R = 3.0         # m: an off hint (or the survivor seen) counts as reached this close sideways...
HINT_DZ = 15.0            # m: ...at any height within this of an off hint
SEARCH_FILL_W = 6.0       # m added to a search square by the share of the 5x5 m round it looked over already:
                          # open ground first, slivers left beside a path flown last. Filling the 1-2 m strips
                          # left beside the exploring pass first, a drone went 40 m the wrong way (+70 s)
LOW_W = 2.0               # per m above the lowest reachable voxel there: search near the floor
SEARCH_YAW_RATE = 1.0     # rad/s while searching: sweep the detector's 120 deg around
SEARCH_V = 2.5            # m/s at most while searching: at 3 m/s a drone passed 1.9 m from the survivor with
                          # the detector the other way, and searched on for ten minutes (home with 4 % battery)
RESCUE_R = 2.5            # m: survivor this close and in view counts as reached
HOLD_S = 0.3              # s held within RESCUE_R before turning home (was 2.0; the sim counts the rescue at 3 m)
SURV_VMAX = 2.5            # m/s on the final straight-in approach to a survivor in view (was 0.8)
STUCK_S = 3.0
STUCK_BLOCK_R = 0.75      # m: ball left out of the plan ahead of a drone that is stuck...
STUCK_BLOCK_S = 120.0     # s ...for this long
KEEP_FREE_R = 1.0         # m around the drone never blocked
ESCAPE_VZ = 1.2           # m/s down when stuck (ceiling suction is 35 % of g within 0.8 m)
ESCAPE_S = 2.5            # s
ESCAPE_ROOM = 2.0         # m of floor clearance needed for the hard descent
CEIL_SOFT = 1.5           # m: rock this close straight above makes a voxel dear...
CEIL_W = 6.0              # ...by this much (per voxel step)
CEIL_FLY = 1.0            # m: rock this close above in flight: descend
LAND_XY = 0.5             # m from the base: hold over it and descend...
LAND_APPROACH_R = 5.0     # m from the base: come down to LAND_APPROACH_AGL on the way in...
LAND_APPROACH_AGL = 0.6   # m above the floor
LAND_TOUCH_LOST = 0.4     # m: range_down lost right after a reading under this = on the floor
LAND_HOLD_R = 2.0         # m from the base: inside this (off the hold radius), re-centre at the height held
LAND_APPROACH_VMAX = 2.5  # m/s at most on the final approach (was 2.0)...
LAND_NEAR_R = 4.0         # m: ...but inside this, the old 2.0 m/s (in at 2.4 m/s, a drone overshot, skidded low and landed 3.03 m off)
LAND_NEAR_VMAX = 2.0
LAND_RECENTRE_V = 0.5     # m/s at most sideways re-centring off the hold radius
LAND_RECENTRE_AGL = 0.3   # m: re-centring lower than this, climb at 0.3 m/s first
LAND_APPROACH_GAIN = 1.0  # m/s per m from the base on the final approach (2 m/s at most, 0.4 at least)
LAND_AGL = 0.25           # m: ...and land from this height. From 0.5 m, the sim's own descent took
                          # 4 s in the turbulence by the floor, bouncing (a touch faster than 0.6 m/s is
                          # no landing), and slid a drone 2.8 m: outside the home radius, twice
LAND_SLOW_AGL = 0.5       # m: below this, descend over the base at 0.3 m/s (0.8 m/s above LAND_FAST_AGL, 0.5 between)
LAND_LATE_S = 6.0        # s over the base without landing: land from up to 0.5 m at up to 0.4 m/s
LAND_LAST_S = 30.0        # s: land from up to 0.3 m, whatever the speed
LAND_CALM_XY = 0.2        # m/s sideways at most to hand over on the late rule...
LAND_TOUCH_XY = 0.3       # ...and touching the floor
LAND_TOUCH = 0.16         # m range_down: the drone on (or all but on) the floor
LAND_STILL = 0.25         # m/s: at LAND_AGL this slow, hand over. At 0.3 a drone still sinking was handed
                          # over, touched at over 0.6 m/s with the sim's own 0.5 m/s descent, bounced and slid 3.3 m
LAND_GPS_N = 50           # ticks of GPS - pose averaged while landing...
LAND_GPS_TRUST = 3.0      # m: ...and trusted over the pose when they differ by more (a pose 5 m off in
                          # strong wind landed a drone outside the home radius). Not less: in strong wind
                          # GPS itself was 2 m off, and trusted over a good pose at 2 m, it landed two drones 2 m out
LAND_FAST_AGL = 1.0       # m: above this, descend over the base at 0.8 m/s
FLOOR_SOFT = 2.5          # m: rock this close straight below makes a voxel dear...
FLOOR_W = 2.0             # ...by this much (per voxel step)
ENCL_UP = 27.0            # m of air mapped straight above a voxel...
ENCL_DN = 25.0            # ...or no rock mapped this close below it (within ENCL_DN_XY sideways; within
ENCL_DN_XY = 1.0          # m    ENCL_DN_XY_FAR beyond ENCL_DN_NEAR down): it is dear by ENCL_W per voxel
ENCL_DN_NEAR = 12.0       # m    step and no goal. 1 m sideways all the way down let a frontier just past
ENCL_FAR_ALL = 1.0        # m all round that must have rock within ENCL_DN below, beyond ENCL_DN_NEAR
ENCL_DN_XY_FAR = 0.5      # m    the edge of a ledge 16 m down count (30 m drop beyond: out); 0.5 m all the
                          #      way slowed every run (far floors are mapped sparsely, with holes)
ENCL_W = 10.0             #      30 m straight up or down, the drone is out of the course
ENTRANCE_R = 6.0          # m round the entrance where the staging area still counts as cave
AREA_MOVE = 5.0           # m: searching and no further than this in AREA_STALL_S...
AREA_STALL_S = 90.0       # s ...means the way on from here is blocked: back off along the breadcrumbs
BACKTRACK_D = 25.0        # m back
BACKTRACK_S = 45.0        # s at most for it

NB6 = np.array([[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]])


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


class VoxelMap:
    """Dense log-odds grid that grows when the drone flies off its edge."""

    def __init__(self, center):
        half = np.array([40.0, 40.0, 15.0])
        self.origin = np.floor((np.asarray(center) - half) / VOX).astype(int)   # index of voxel [0, 0, 0]
        shape = tuple((2 * half / VOX).astype(int))
        self.L = np.zeros(shape, np.int8)
        self.t0 = np.full(shape, 255, np.uint8)     # first time occupied, in T_UNIT; 255 = never

    def index(self, pts):
        return np.floor(np.asarray(pts) / VOX).astype(int) - self.origin

    def center(self, idx):
        return (np.asarray(idx) + self.origin + 0.5) * VOX

    def ensure(self, lo, hi):
        ilo, ihi = self.index(lo), self.index(hi)
        shape = np.array(self.L.shape)
        if (ilo >= 0).all() and (ihi < shape).all():
            return
        g = int(GROW / VOX)
        add_lo = np.where(ilo < 0, -ilo + g, 0)
        add_hi = np.where(ihi >= shape, ihi - shape + 1 + g, 0)
        new = tuple(shape + add_lo + add_hi)
        L, t0 = np.zeros(new, np.int8), np.full(new, 255, np.uint8)
        sl = tuple(slice(a, a + s) for a, s in zip(add_lo, shape))
        L[sl], t0[sl] = self.L, self.t0
        self.L, self.t0, self.origin = L, t0, self.origin - add_lo

    def flat(self, pts):
        return np.unique(np.ravel_multi_index(self.index(pts).T, self.L.shape))

    def integrate(self, free_pts, hit_pts, t):
        self.ensure(np.minimum(free_pts.min(0), hit_pts.min(0)), np.maximum(free_pts.max(0), hit_pts.max(0)))
        L = self.L.reshape(-1)
        f = self.flat(free_pts)
        L[f] = np.maximum(L[f].astype(np.int16) - FREE, L_MIN)
        h = self.flat(hit_pts)
        L[h] = np.minimum(L[h].astype(np.int16) + HIT, L_MAX)
        t0 = self.t0.reshape(-1)
        new = h[(L[h] >= OCC) & (t0[h] == 255)]
        t0[new] = min(int(t / T_UNIT), 254)

    def crop(self, c, half):
        lo = np.maximum(self.index(c - half), 0)
        hi = np.minimum(self.index(c + half) + 1, self.L.shape)
        sl = tuple(slice(a, b) for a, b in zip(lo, hi))
        return sl, lo

    def old_occupied(self, c, r, t_before):
        sl, lo = self.crop(c, np.full(3, r))
        ok = (self.L[sl] >= OCC) & (self.t0[sl] < t_before / T_UNIT)
        return self.center(np.argwhere(ok) + lo)

    def occupied_near(self, c, half, n):
        sl, lo = self.crop(c, half)
        idx = np.argwhere(self.L[sl] >= OCC)
        if len(idx) > n:
            idx = idx[:: len(idx) // n + 1]
        return self.center(idx + lo)


class SlamAgent(Agent):
    def __init__(self, drone_id, n_drones, info):
        super().__init__(drone_id, n_drones, info)
        self.base = np.array(info["base"], dtype=float)
        self.target = np.array(info["target"], dtype=float)
        self.hint = self.target.copy()
        self.hint_err = float(info.get("target_error_m") or 0.0)   # how far off the hint may be
        self.search = None                 # True once at the hint with the survivor not in view
        self.seen_now = False              # survivor in view this tick
        self.looked = set()                # LOOK_CELL squares looked over while searching
        r = int(np.ceil(LOOK_R / LOOK_CELL))
        self.look_off = [(i, j) for i in range(-r, r + 1) for j in range(-r, r + 1)
                         if (i * i + j * j) * LOOK_CELL ** 2 <= LOOK_R ** 2]
        self.look_off_explore = [d for d in self.look_off if (d[0] ** 2 + d[1] ** 2) * LOOK_CELL ** 2 <= LOOK_R_EXPLORE ** 2]
        self.heading = None                # nose direction held until the way on swings past TURN_DEADBAND
        self.entrance = np.array(info["entrance"] or self.base, dtype=float)
        sb = info.get("staging_box")
        self.staging = None if sb is None else np.array(sb, dtype=float)   # outdoor area round the base
        self.mount = np.array(info.get("lidar_mount", [0.0, 0.0, 0.0]), dtype=float)
        self.map = VoxelMap(self.base)
        self.corr = np.zeros(3)
        self.mode = "entrance"
        self.over_base_since = None        # t the landing first held over the base
        self.visit = {}                    # s spent searching per VISIT_CELL square
        self.near_hint_since = None        # t first within SEARCH_WIDE_R of an off hint
        self.last_rd = None                # last finite range_down while landing
        self.gps_off = []                  # GPS - pose (xy), last LAND_GPS_N ticks of the landing
        self.tick = 0
        self.path, self.path_i, self.goal, self.goal_score = [], 0, None, np.inf
        self.next_plan = 0.0
        self.crumbs = []
        self.reached = []                  # frontier goals already stood at
        self.given_up = []                 # goals we could not get closer to
        self.goal_track = None             # (goal, closest distance so far, when) for give_up_check
        self.target_blocked_until = -1.0
        self.target_giveups = 0            # times the target itself was given up
        self.blocks = []                   # (centre, until): balls ahead of where the drone got stuck
        self.v_cap = V_MAX                 # last speed_cap(), for the carrot distance
        self.area_ref = None               # (t, pose) for area_check
        self.backtrack, self.backtrack_since = None, 0.0   # breadcrumb flown back to after a stall
        self.hold_since = None
        self.stuck_ref = None              # (t, pose) when the window started
        self.backoff_until, self.backoff_v = -1.0, np.zeros(3)
        self.last_v = np.zeros(3)
        self.map_pts, self.map_pts_t = [], -1.0

    # ------------------------------------------------------------------ SLAM
    def sense(self, obs):
        R = body_rotation(obs.roll, obs.pitch, obs.yaw)
        pose = np.asarray(obs.pos, dtype=float) + self.corr
        # Returns within SELF_R of the body are the drone itself, not rock: the sweep fires its
        # columns from where the drone was over the last 0.1 s, but the rays meet the drone where
        # it is now, so flying fast, the columns fired first see its own hull just ahead. Read as
        # rock 0.25 m ahead, they braked the return to 0.3 m/s for 18 % of the way home.
        body = np.asarray(obs.lidar, dtype=float).reshape(-1, 3)
        body = body[np.linalg.norm(body, axis=1) > SELF_R]
        hits = body @ R.T + pose
        if self.tick % REG_EVERY == 0 and len(hits):
            self.register(hits, pose, obs.t)
            pose = np.asarray(obs.pos, dtype=float) + self.corr
            hits = body @ R.T + pose
        if self.tick % MAP_EVERY == 0 and len(hits):
            dirs = np.asarray(obs.lidar_dirs, dtype=float)[::BEAM_STRIDE]
            rng = np.asarray(obs.lidar_ranges, dtype=float)[::BEAM_STRIDE]
            # Only beams with a return carve free space. Inside a cave nearly every beam meets rock
            # within range; one that does not went out through a gap (in the floor, in a wall) or
            # into the frame, and the "free" space it carved beyond the gap led drones out of the
            # course twice.
            keep = np.isfinite(rng) & (rng > SELF_R)
            dirs, rng = dirs[keep], rng[keep]
            reach = np.minimum(np.where(np.isfinite(rng), rng - 0.4, CARVE_MAX), CARVE_MAX)
            s = np.arange(VOX, CARVE_MAX, VOX)
            m = s[None, :] < reach[:, None]
            origin = pose + R @ self.mount
            free = origin + (dirs @ R.T)[:, None, :] * s[None, :, None]
            free = free[m]
            if len(free):
                self.map.integrate(free, hits, obs.t)
        return pose, hits

    def register(self, hits, pose, t):
        d = np.linalg.norm(hits - pose, axis=1)
        P = hits[(d > 1.0) & (d < REG_R)]
        if len(P) < 150 or t < OLD_S:
            return
        P = P[:: max(1, len(P) // REG_PTS)]
        ref = self.map.old_occupied(pose, REG_R + 2.0, t - OLD_S)
        if len(ref) < 300:
            return
        tree = cKDTree(ref)
        step = np.zeros(3)
        for it in range(6):
            dist, j = tree.query(P + step, distance_upper_bound=1.0 if it < 2 else 0.6)
            ok = np.isfinite(dist)
            if ok.sum() < 120:
                return
            step += np.mean(ref[j[ok]] - (P[ok] + step), axis=0)
        if ok.mean() < 0.3 or np.linalg.norm(step) > MAX_JUMP:
            return
        self.corr += GAIN * step

    # ------------------------------------------------------------------ planning
    def front_score(self, cum, world):
        """Path there plus TARGET_W x straight line on: TARGET_W > 1 favours frontiers further toward the target.
        Plus a charge for time already spent where the frontier is (VISIT_CELL squares, VISIT_W m per
        minute, at most VISIT_MAX m): a hint beside a tall chamber kept a drone exploring the chamber
        -- every new frontier in it looked nearer the hint than the way round -- for twelve minutes."""
        score = cum + TARGET_W * np.linalg.norm(world - self.target, axis=1)
        if self.visit:
            cells = np.floor(np.asarray(world)[:, :2] / VISIT_CELL).astype(int)
            spent = np.array([self.visit.get((int(a), int(b)), 0.0) for a, b in cells])
            score = score + np.minimum(VISIT_W * spent / 60.0, VISIT_MAX)
        return score

    def give_up_check(self, pose, t):
        """Outbound goal not got GIVEUP_GAIN closer to in GIVEUP_S: give it (and its surroundings) up."""
        if self.goal is None:
            self.goal_track = None
            return
        d = np.linalg.norm(self.goal - pose)
        if self.goal_track is None or np.linalg.norm(self.goal_track[0] - self.goal) > 1.0:
            self.goal_track = (self.goal.copy(), d, t)          # a new goal: start its clock
            return
        g, best, since = self.goal_track
        if d < best - GIVEUP_GAIN:
            self.goal_track = (g, d, t)
        elif t - since > GIVEUP_S:
            self.given_up.append(self.goal.copy())
            if np.linalg.norm(self.goal - self.target) < 1.0:
                # The target itself: take the frontiers for a while, longer each time it fails again.
                self.target_blocked_until = t + GIVEUP_TARGET_S * 2 ** self.target_giveups
                self.target_giveups += 1
            self.goal, self.goal_track = None, None

    def plan(self, pose, t):
        self.plan_pose = pose
        if self.goal is not None and self.mode == "search" and np.linalg.norm(self.goal - pose) < MIN_FRONT:
            self.reached.append(self.goal.copy())
        if self.mode == "search" and self.search is None and self.backtrack is None:
            self.give_up_check(pose, t)
        if self.plan_in_box(pose, t, HOME_BOX if self.mode == "home" else 1.0) or self.mode != "search" or self.backtrack is not None:
            return
        # Nothing left to go for in the box (every frontier near here reached or given up): look
        # further out, and failing that forget what was given up -- a goal that failed from one
        # side may be reachable now from another, and hovering here wins nothing.
        if self.plan_in_box(pose, t, WIDE_BOX):
            return
        self.given_up, self.reached, self.target_blocked_until = [], [], -1.0
        self.plan_in_box(pose, t, 1.0)

    def plan_in_box(self, pose, t, scale):
        """Plan in a box of `scale` x the normal size around the drone; False if no goal was found."""
        half = scale * np.array([PLAN_XY, PLAN_XY, PLAN_Z])
        sl, lo = self.map.crop(pose, half)
        L = self.map.L[sl]
        occ = L >= OCC
        clear = distance_transform_edt(~occ) * VOX
        trav = (L < 0) & (clear >= CLEAR)
        # Ceiling: within 0.8 m the drone is sucked up onto it and cannot move. Rock up to CEIL_SOFT
        # straight above makes a voxel dear, so the plan keeps low -- dear, not barred: barred, a
        # drone already up under a ceiling had nowhere left to plan to and hovered there.
        above = np.zeros_like(occ)
        for k in range(1, int(round(CEIL_SOFT / VOX)) + 1):
            above[:, :, :-k] |= occ[:, :, k:]
        # Floor: in a tall shaft the drone counts as out of the course when no rock is within 30 m
        # straight up; skimming its floor at 1.5 m (a faster run cut the corner that low) did that.
        # Rock within FLOOR_SOFT below makes a voxel dear, so the plan keeps some height in open
        # space; in a low tunnel every voxel is as dear and nothing changes.
        below = np.zeros_like(occ)
        for k in range(1, int(round(FLOOR_SOFT / VOX)) + 1):
            below[:, :, k:] |= occ[:, :, :-k]
        self.apply_blocks(trav, lo, pose, t)
        # Enclosure: the course is the tunnels -- with no rock within 30 m straight up, or straight
        # down, the drone is out of it. A chamber 30 m tall took a drone exploring its top 30 m
        # above the floor, twice. Air mapped ENCL_K straight up or down makes a voxel dear and no goal.
        enc = self.enclosed(sl)
        # Outdoors: past the entrance the way on is the cave, never the open hillside round it -- the
        # sky gives no returns, so the air over the slope looked like unexplored ground, and a drone
        # searching from the entrance climbed the slope at 2.2 m/s into it. Searching, the staging
        # area (bar ENTRANCE_R round the entrance) is no goal and dear to cross.
        outdoors = self.outdoors(lo, L.shape) if self.mode == "search" else np.zeros_like(enc)
        cost = np.where(trav, 1.0 + WALL_W * np.clip(1.5 - clear, 0.0, None) + CEIL_W * above + FLOOR_W * below
                        + ENCL_W * ~enc + ENCL_W * outdoors, -1.0)
        start = tuple(np.clip(self.map.index(pose) - lo, 0, np.array(L.shape) - 1))
        cost[start] = 1.0
        mcp = MCP_Geometric(cost, fully_connected=True)
        cum, _ = mcp.find_costs([start])
        cum = cum * VOX

        if self.mode == "home":
            goal = self.pick_crumb(cum, lo)
        elif self.backtrack is not None:
            goal = self.pick_point(cum, lo, trav, self.backtrack)
        else:
            goal = self.pick_frontier(cum, lo, trav & enc & ~outdoors, L, t)
        if goal is None:
            self.path, self.path_i = [], 0
            return False
        self.path = [self.map.center(np.array(p) + lo) for p in mcp.traceback(tuple(goal))][1:]
        if self.mode == "home":
            self.path = self.shortcut(trav & (clear >= SC_CLEAR) & ~above, lo)
        self.path_i = 0
        return True

    def shortcut(self, mask, lo):
        """Pull the planned path straight: from each point jump to the furthest point up to SC_MAX on
        that is in straight view through `mask` (free, SC_CLEAR from rock, no ceiling close above),
        refilled at voxel spacing so the carrot logic sees the same density."""
        pts = self.path
        if len(pts) < 3:
            return pts
        idx = [self.map.index(p) - lo for p in pts]
        out, i = [], 0
        while i < len(pts) - 1:
            j = min(len(pts) - 1, i + SC_MAX)
            while j > i + 1 and not self.in_view(mask, idx[i], idx[j]):
                j -= 1
            a, b = pts[i], pts[j]
            n = max(1, int(np.linalg.norm(b - a) / VOX))
            out.extend(a + (b - a) * (k / n) for k in range(n))
            i = j
        out.append(pts[-1])
        return out

    @staticmethod
    def in_view(mask, a, b):
        n = 2 * int(np.abs(b - a).max()) + 1
        q = np.round(a[None, :] + (b - a)[None, :] * np.linspace(0.0, 1.0, n)[:, None]).astype(int)
        if (q < 0).any() or (q >= np.array(mask.shape)).any():
            return False
        return bool(mask[q[:, 0], q[:, 1], q[:, 2]].all())

    def outdoors(self, lo, shape):
        """Voxels of the box (corner index lo) inside the staging area and over ENTRANCE_R from the entrance."""
        if self.staging is None:
            return np.zeros(shape, bool)
        ax = [self.map.center(np.zeros(3, int) + lo)[k] + VOX * np.arange(shape[k]) for k in range(3)]
        inside = [(a >= self.staging[0][k]) & (a <= self.staging[1][k]) for k, a in enumerate(ax)]
        box = inside[0][:, None, None] & inside[1][None, :, None] & inside[2][None, None, :]
        d2 = ((ax[0] - self.entrance[0]) ** 2)[:, None, None] + ((ax[1] - self.entrance[1]) ** 2)[None, :, None]             + ((ax[2] - self.entrance[2]) ** 2)[None, None, :]
        return box & (d2 > ENTRANCE_R ** 2)

    def enclosed(self, sl):
        """For the voxels of the box `sl` (looked up over the map's whole height; the box is only
        PLAN_Z high): False where an unbroken run of free air at least ENCL_UP long is mapped straight
        above -- unknown breaks the run, the LiDAR does not see up and an unmapped ceiling must not bar
        a shaft -- or where no rock is mapped within ENCL_DN below, within ENCL_DN_XY sideways (the
        floor is seen ahead at down to -45 deg; one not seen is a drop). From 29 m above a chamber's
        floor a frontier at its top took a drone out of the course: the air under it was not mapped
        free (the cone below the drone is blind), so the air-run test alone missed it."""
        occ = self.map.L[sl[0], sl[1], :] >= OCC
        free = self.map.L[sl[0], sl[1], :] < 0
        n = free.shape[2]
        up = np.zeros(free.shape, np.int16)
        for z in range(n - 2, -1, -1):          # free voxels in a row straight above z
            up[:, :, z] = np.where(free[:, :, z + 1], up[:, :, z + 1] + 1, 0)
        z = np.arange(n)

        def rock_within(xy, depth):
            r = int(round(xy / VOX))
            o = binary_dilation(occ, structure=np.ones((2 * r + 1, 2 * r + 1, 1), bool)) if r > 0 else occ
            c = np.concatenate([np.zeros(o.shape[:2] + (1,), np.int32), np.cumsum(o, axis=2, dtype=np.int32)], axis=2)
            k = int(round(depth / VOX))
            return (c[:, :, z] - c[:, :, np.maximum(z - k, 0)]) > 0          # rock in [z-k, z)

        # Far down, rock below has to be there all round within ENCL_FAR_ALL as well: aimed at a voxel
        # just inside a ledge edge 16 m down, a drone sucked up against the ceiling slid 1 m past the
        # edge, 30 m over the floor, and was out of the course.
        r = int(round(ENCL_FAR_ALL / VOX))
        far = binary_erosion(rock_within(ENCL_DN_XY_FAR, ENCL_DN), structure=np.ones((2 * r + 1, 2 * r + 1, 1), bool),
                             border_value=1)
        rock_below = rock_within(ENCL_DN_XY, ENCL_DN_NEAR) | far
        return ((up < int(round(ENCL_UP / VOX))) & rock_below)[:, :, sl[2]]

    def pick_frontier(self, cum, lo, trav, L, t):
        if self.search is not None and not self.seen_now:
            goal = self.pick_search(cum, lo, trav)
            if goal is not None:
                return goal
            # Nothing reachable left unlooked near the hint: explore on toward it (below).
        if self.seen_now or (self.search is None and self.hint_err > 0 and np.allclose(self.target, self.hint)):
            # The survivor in view, or a hint known to be off: it is a place on the map, not a height --
            # the hint can be metres above the passage the survivor lies in. Go to the reachable
            # voxel there that is lowest (the survivor lies on a floor; searched at the hint's
            # height, a run spent five minutes 8 m above it), within HINT_DZ of the hint's height.
            idx = np.argwhere(trav & np.isfinite(cum))
            if len(idx):
                world = self.map.center(idx + lo)
                dxy = np.hypot(world[:, 0] - self.target[0], world[:, 1] - self.target[1])
                near = (dxy < SEARCH_XY_R) & (abs(world[:, 2] - self.target[2]) < HINT_DZ)
                if near.any():
                    z = world[near, 2]
                    k = np.flatnonzero(near)[np.argmin(cum[tuple(idx[near].T)] + LOW_W * (z - z.min()))]
                    self.goal = world[k]
                    return idx[k]
        tgt = self.map.index(self.target) - lo
        if (t >= self.target_blocked_until and (tgt >= 0).all() and (tgt < np.array(L.shape)).all()
                and np.isfinite(cum[tuple(tgt)])):
            self.goal, self.goal_score = self.target.copy(), cum[tuple(tgt)]
            return tgt
        # Frontier: open ground with unknown beside it, sideways only -- straight above and below the
        # LiDAR never sees (frame shadow, the cone under it), and that is not a way on.
        side = np.zeros((3, 3, 3), bool)
        side[1, 1, 1] = side[0, 1, 1] = side[2, 1, 1] = side[1, 0, 1] = side[1, 2, 1] = True
        front = trav & binary_dilation(L == 0, structure=side)
        # The faces of the planning box lead on to ground the box does not hold.
        face = np.zeros_like(trav)
        face[[0, -1], :, :] = face[:, [0, -1], :] = True
        front |= trav & face
        idx = np.argwhere(front & np.isfinite(cum))
        if len(idx):
            world = self.map.center(idx + lo)
            keep = np.linalg.norm(world - self.plan_pose, axis=1) > MIN_FRONT
            if self.reached:
                # A frontier we stood at and that stayed a frontier (unknown behind it the LiDAR cannot
                # reach) is no way on: do not go back for it.
                d, _ = cKDTree(np.array(self.reached)).query(world)
                keep &= d > REACHED_R
            if self.given_up:
                # Goals we could not get closer to (open on the map, blocked in the air): the whole
                # neighbourhood, or the next pick is a frontier a metre beside the one that failed.
                d, _ = cKDTree(np.array(self.given_up)).query(world)
                keep &= d > GIVEUP_R
            idx, world = idx[keep], world[keep]
        if not len(idx):
            return None
        # Favour frontiers that open onto much unknown (a passage on) over small unknown pockets (a
        # crevice, a dead end): unknown voxels within INFO_R, as a fraction, take up to INFO_W m off.
        r = int(round(INFO_R / VOX))
        unk = uniform_filter((L == 0).astype(np.float32), size=2 * r + 1, mode="constant")
        score = self.front_score(cum[tuple(idx.T)], world) - INFO_W * unk[tuple(idx.T)]
        k = int(np.argmin(score))
        if self.goal is not None:
            # Keep the current goal unless the new one is clearly better and the old one is still open ground.
            gi = self.map.index(self.goal) - lo
            if ((gi >= 0).all() and (gi < np.array(L.shape)).all() and front[tuple(gi)] and np.isfinite(cum[tuple(gi)])
                    and np.linalg.norm(self.goal - self.plan_pose) > MIN_FRONT):
                old = self.front_score(cum[tuple(gi)], self.goal[None])[0]
                if old <= score[k] + SWITCH_GAIN:
                    return gi
        self.goal, self.goal_score = world[k], score[k]
        return idx[k]

    def apply_blocks(self, trav, lo, pose, t):
        """Take the balls marked ahead of a stuck drone out of `trav`, except right around the drone
        itself (a plan has to be able to start where it is)."""
        self.blocks = [b for b in self.blocks if b[1] > t]
        if not self.blocks:
            return
        r = int(np.ceil(STUCK_BLOCK_R / VOX))
        g = np.arange(-r, r + 1)
        off = np.stack(np.meshgrid(g, g, g, indexing="ij"), -1).reshape(-1, 3)
        off = off[(off ** 2).sum(1) * VOX * VOX <= STUCK_BLOCK_R ** 2]
        shape = np.array(trav.shape)
        for c, _ in self.blocks:
            idx = self.map.index(c) - lo + off
            idx = idx[((idx >= 0) & (idx < shape)).all(1)]
            if not len(idx):
                continue
            idx = idx[np.linalg.norm(self.map.center(idx + lo) - pose, axis=1) > KEEP_FREE_R]
            trav[tuple(idx.T)] = False

    def pick_point(self, cum, lo, trav, p):
        """The reachable voxel nearest p."""
        idx = np.argwhere(trav & np.isfinite(cum))
        if not len(idx):
            return None
        world = self.map.center(idx + lo)
        k = int(np.argmin(np.linalg.norm(world - p, axis=1)))
        self.goal = world[k]
        return idx[k]

    def backtrack_point(self):
        """The breadcrumb BACKTRACK_D back along the chain from here."""
        run = 0.0
        for i in range(len(self.crumbs) - 1, 0, -1):
            run += np.linalg.norm(self.crumbs[i] - self.crumbs[i - 1])
            if run >= BACKTRACK_D:
                return self.crumbs[i - 1].copy()
        return self.crumbs[0].copy() if self.crumbs else None

    def area_check(self, pose, t):
        """Searching and no further than AREA_MOVE in AREA_STALL_S: everything near here is blocked
        in a way the map does not show. Go back BACKTRACK_D along the breadcrumbs and look again
        from there; the goals given up here stay given up."""
        if self.backtrack is not None:
            if np.linalg.norm(self.backtrack - pose) < 2.5 or t - self.backtrack_since > BACKTRACK_S:
                self.backtrack, self.area_ref, self.next_plan = None, (t, pose.copy()), t
            return
        if self.area_ref is None or np.linalg.norm(pose - self.area_ref[1]) > AREA_MOVE:
            self.area_ref = (t, pose.copy())
        elif t - self.area_ref[0] > AREA_STALL_S:
            if self.goal is not None:
                self.given_up.append(self.goal.copy())
            self.backtrack, self.backtrack_since = self.backtrack_point(), t
            self.goal, self.goal_track, self.next_plan = None, None, t
            self.area_ref = (t, pose.copy())

    def pick_crumb(self, cum, lo):
        shape = np.array(cum.shape)
        for c in self.crumbs:            # oldest first = nearest the entrance along the chain
            i = self.map.index(c) - lo
            if (i >= 0).all() and (i < shape).all() and np.isfinite(cum[tuple(i)]):
                self.goal = c
                return i
        return None

    def add_crumb(self, pose):
        if self.crumbs and np.linalg.norm(pose - self.crumbs[-1]) < CRUMB_STEP:
            return
        if len(self.crumbs) > 5:
            old = np.array(self.crumbs[:-5])
            d = np.linalg.norm(old - pose, axis=1)
            j = int(np.argmin(d))
            if d[j] < CRUMB_LOOP:      # came back to where we were: the excursion in between is a dead end
                del self.crumbs[j + 1:]
        self.crumbs.append(pose.copy())

    # ------------------------------------------------------------------ flight
    def follow(self, pose, hits, obs):
        # The carrot runs further ahead the faster we may go: steered at 1.5 m, the drone never
        # flew faster than 1.5 m/s whatever the limit.
        look = LOOK + max(0.0, self.v_cap - V_MAX)
        while self.path_i < len(self.path) - 1 and np.linalg.norm(self.path[self.path_i] - pose) < look:
            self.path_i += 1
        if not self.path:
            return np.zeros(3)
        carrot = self.path[self.path_i]
        return self.fly_to(carrot, pose, hits, obs)

    def speed_cap(self, rel):
        """Horizontal speed allowed by the room around: V_MAX with rock within SLOW_CLEAR to the
        side, up to V_FAST with SLOW_CLEAR..FAST_CLEAR or more. Rock only at about the drone's own
        height counts -- the floor 1.2 m below is always there."""
        side = np.abs(rel[:, 2]) < CLEAR_BAND
        c = np.hypot(rel[side, 0], rel[side, 1]).min() if side.any() else 35.0
        f = np.clip((c - SLOW_CLEAR) / (FAST_CLEAR - SLOW_CLEAR), 0.0, 1.0)
        return V_MAX + f * (V_FAST - V_MAX)

    def fly_to(self, p, pose, hits, obs, v_max=None):
        e = p - pose
        rel = hits - pose
        d = np.linalg.norm(rel, axis=1)
        if v_max is None:
            v_max = self.v_cap = self.speed_cap(rel) if len(rel) else V_MAX
        if self.mode == "search" and self.search is not None:
            v_max = min(v_max, SEARCH_V)
        dirn = e / (np.linalg.norm(e) + 1e-6)
        # Brake for rock inside the tube the drone is about to fly through, not inside a 45 degree
        # cone: the cone took in the floor and ceiling ahead and braked a clear passage to 1.2 m/s
        # against a limit of 1.9.
        along = rel @ dirn
        off = np.linalg.norm(rel - along[:, None] * dirn, axis=1)
        ahead = (along > 0) & (off < TUBE_R)
        r_ahead = along[ahead].min() if ahead.any() else 35.0
        speed = np.clip(TUBE_GAIN * (r_ahead - 0.6), 0.3, v_max)
        # Full speed towards a carrot more than 1 m off, proportional inside that (the path's end).
        v = e * (speed / max(np.linalg.norm(e), 1.0))
        close = d < PUSH_R
        if close.any():
            push = -(rel[close] / d[close, None]) * (PUSH_R - d[close, None]) / PUSH_R
            push = push.sum(0)
            pn = np.linalg.norm(push)
            if pn > 0.8:
                push *= 0.8 / pn
            v += push
        if self.rock_above(pose):
            v[2] = min(v[2], -0.4)          # out from under the ceiling before it sucks the drone up
        if np.isfinite(obs.range_down) and obs.range_down < 0.9:
            v[2] = max(v[2], 0.4)
        vxy = np.hypot(v[0], v[1])
        if vxy > v_max:
            v[:2] *= v_max / vxy
        v[2] = np.clip(v[2], -VZ_MAX, VZ_MAX if self.air_above(pose) else VZ_UP_MAX)
        return v

    def air_above(self, pose):
        """Free air mapped straight above, CLIMB_AIR high with no unknown in it: a ceiling seen to be
        that far off, so the climb may be quicker (one not seen is why it is slow at all)."""
        i = self.map.index(pose)
        k = int(round(CLIMB_AIR / VOX))
        if (i < 0).any() or i[0] >= self.map.L.shape[0] or i[1] >= self.map.L.shape[1] or i[2] + k >= self.map.L.shape[2]:
            return False
        return bool((self.map.L[i[0], i[1], i[2] + 1:i[2] + k + 1] < 0).all())

    def rock_above(self, pose):
        """Mapped rock within CEIL_FLY straight above (the LiDAR cannot see up there now, but did
        when the drone was further off)."""
        i = self.map.index(pose)
        for k in range(1, int(round(CEIL_FLY / VOX)) + 1):
            j = i + np.array([0, 0, k])
            if (j >= 0).all() and (j < np.array(self.map.L.shape)).all() and self.map.L[tuple(j)] >= OCC:
                return True
        return False

    def check_stuck(self, pose, v, t):
        # Commands near rock are slowed to 0.3 m/s, so "stuck" has to count commands that slow too.
        if self.stuck_ref is None or np.linalg.norm(v) < 0.25:
            self.stuck_ref = (t, pose.copy())
            return
        t0, p0 = self.stuck_ref
        if np.linalg.norm(pose - p0) > 0.4:
            self.stuck_ref = (t, pose.copy())
        elif t - t0 > STUCK_S:
            # Blocked where the map says open (unseen ceiling, ceiling suction, a gap narrower than it
            # looks): mark a ball ahead as rock -- one voxel only, and the next plan slips through
            # the voxel beside it -- and back off.
            # Kept apart from the map and for STUCK_BLOCK_S only: written into the map for good, a few
            # of these sealed the one way down out of a chamber and the drone hovered there to the end.
            ahead = pose + 0.8 * v / np.linalg.norm(v)
            self.blocks.append((ahead, t + STUCK_BLOCK_S))
            # Down hard: the usual reason for "commanded but not moving" up in a passage is ceiling
            # suction, and a weak descent does not break it.
            # Hard down only with room below (rangefinder) -- fired over a floor it drove the drone
            # into it -- or with mapped rock just above.
            room = np.isfinite(self._range_down) and self._range_down > ESCAPE_ROOM
            vz = -ESCAPE_VZ if room or self.rock_above(pose) else -0.2
            self.backoff_v = -0.5 * v / np.linalg.norm(v) + np.array([0.0, 0.0, vz])
            self.backoff_until = t + ESCAPE_S
            self.next_plan = t
            self.stuck_ref = (t, pose.copy())

    def face(self, v, toward=None):
        if toward is not None:
            if np.hypot(toward[0], toward[1]) < 0.3:
                return 0.0
            self.heading = np.arctan2(toward[1], toward[0])
        elif np.hypot(v[0], v[1]) >= 0.3:
            # Every radian turned adds to the heading drift, and the heading drift is most of the
            # position drift: re-aim the nose only when the way on has swung by more than TURN_DEADBAND.
            d = np.arctan2(v[1], v[0])
            if self.heading is None or abs(wrap(d - self.heading)) > TURN_DEADBAND:
                self.heading = d
        if self.heading is None:
            return 0.0
        return float(np.clip(1.0 * wrap(self.heading - self._yaw), -YAW_RATE_MAX, YAW_RATE_MAX))

    def mark_looked(self, pose, offs=None):
        """Mark the LOOK_CELL squares within LOOK_R that the detector faces now (its half FOV round the
        nose), and all within LOOK_NEAR -- not with the drone more than LOOK_MAX_AGL above the floor
        (the survivor lies on it, the detector reaches 6 m). Marked all round regardless, a drone that
        passed 5.4 m from the survivor with its nose the other way took it as searched and looked
        everywhere else for ten minutes: home with 2 % battery at 1050 s."""
        if self._range_down is not None and np.isfinite(self._range_down) and self._range_down > LOOK_MAX_AGL:
            return
        c = np.floor(pose[:2] / LOOK_CELL).astype(int)
        f = (pose[:2] / LOOK_CELL) - c - 0.5          # drone inside its square, in cells
        fwd = np.array([np.cos(self._yaw), np.sin(self._yaw)])
        cos_fov = np.cos(np.radians(LOOK_HALF_FOV))
        for d in (self.look_off if offs is None else offs):
            r = np.array(d, dtype=float) - f
            n = np.hypot(r[0], r[1])
            if n * LOOK_CELL < LOOK_NEAR or (r @ fwd) / n >= cos_fov:
                self.looked.add((int(c[0] + d[0]), int(c[1] + d[1])))

    def pick_search(self, cum, lo, trav):
        """Coverage search around the hint: the reachable voxel, within SEARCH_MAX_R of the hint
        sideways, over a square not looked at yet, that is nearest the hint and nearest by path
        (and lowest: the survivor lies on a floor). It replaces a fixed tour of ring points,
        which flew to places already looked over and spent its time at points it could not reach
        -- the slowest run took 861 s to find the survivor that way."""
        idx = np.argwhere(trav & np.isfinite(cum))
        if not len(idx):
            return None
        world = self.map.center(idx + lo)
        dh = np.hypot(world[:, 0] - self.hint[0], world[:, 1] - self.hint[1])
        cand = (dh < SEARCH_MAX_R) & (abs(world[:, 2] - self.hint[2]) < HINT_DZ)
        if not cand.any():
            return None
        cells = np.floor(world[cand, :2] / LOOK_CELL).astype(int)
        fresh = np.array([(int(a), int(b)) not in self.looked for a, b in cells])
        if not fresh.any():
            return None
        k_c = np.flatnonzero(cand)[fresh]
        z = world[k_c, 2]
        score = cum[tuple(idx[k_c].T)] + SEARCH_HINT_W * dh[k_c] + LOW_W * (z - z.min())
        if self.looked:
            fc = cells[fresh]
            done = {}
            for a, b in {(int(a), int(b)) for a, b in fc}:
                done[(a, b)] = sum((a + i, b + j) in self.looked for i in range(-2, 3) for j in range(-2, 3)) / 25.0
            score = score + SEARCH_FILL_W * np.array([done[(int(a), int(b))] for a, b in fc])
        k = k_c[int(np.argmin(score))]
        self.goal = world[k]
        return idx[k]

    # ------------------------------------------------------------------ main
    def step(self, obs):
        self.tick += 1
        if obs.landed:
            return Command()
        self._yaw = obs.yaw
        self._range_down = obs.range_down
        t = obs.t
        pose, hits = self.sense(obs)
        R = body_rotation(obs.roll, obs.pitch, obs.yaw)

        seen = [pose + R @ np.asarray(d.rel_pos, dtype=float) for d in obs.detections if d.type == "survivor"]
        if seen and self.mode in ("entrance", "search"):
            self.target = seen[0]          # the detector is closer to the truth than the hint

        if self.mode == "entrance":
            v = self.fly_to(self.entrance, pose, hits, obs)
            if np.linalg.norm(self.entrance - pose) < 1.5:
                self.mode, self.next_plan = "search", t
                self.crumbs.append(pose.copy())
            return self.out(v, pose, t)

        if self.mode == "search":
            self.add_crumb(pose)
            c = (int(np.floor(pose[0] / VISIT_CELL)), int(np.floor(pose[1] / VISIT_CELL)))
            self.visit[c] = self.visit.get(c, 0.0) + 0.1
            if seen and np.linalg.norm(seen[0] - pose) < RESCUE_R:
                self.hold_since = self.hold_since or t
                if t - self.hold_since > HOLD_S:
                    self.mode, self.next_plan, self.goal = "home", t, None
                return Command(vel=np.zeros(3), yaw_rate=self.face(None, seen[0] - pose))
            if seen and np.linalg.norm(seen[0] - pose) < 6.0:
                # In sight and close: go straight in, stopping short of it.
                e = seen[0] - pose
                v = self.fly_to(seen[0] - 2.0 * e / np.linalg.norm(e), pose, hits, obs, v_max=SURV_VMAX)
                cmd = self.out(v, pose, t)
                cmd.yaw_rate = self.face(None, e)
                return cmd
            # A hint known to be off: start searching once within SEARCH_START_R of it. Required to
            # reach it within 3 m first, a run circled 8-10 m from the survivor for nine minutes, nose
            # on the hint and the survivor outside the detector's view, never close enough to start.
            # Or, the hint itself given up as unreachable (it can lie inside the rock beside the
            # passage: one was 12 m into the wall), once within SEARCH_MAX_R of it.
            hxy, hdz = np.hypot(*(self.hint - pose)[:2]), abs(self.hint[2] - pose[2])
            at_hint = (hdz < HINT_DZ and (hxy < SEARCH_START_R or (self.target_giveups > 0 and hxy < SEARCH_MAX_R))
                       if self.hint_err > 0 else np.linalg.norm(self.hint - pose) < 1.5)
            # Or, a hint known to be off, kept circling within SEARCH_WIDE_R of it for SEARCH_LATE_S: the hint
            # can lie in the rock past a chamber whose frontiers all look closer to it than the way round
            # does -- a drone explored such a chamber 37 m from the hint for eleven minutes, never nearer.
            if self.hint_err > 0 and hxy < SEARCH_WIDE_R:
                self.near_hint_since = self.near_hint_since or t
                at_hint = at_hint or t - self.near_hint_since > SEARCH_LATE_S
            if not seen and self.search is None and at_hint:
                # At the hint and nothing in view: search around it, turning to sweep the detector.
                self.search = True
                self.target, self.next_plan, self.goal = self.hint.copy(), t, None
            self.seen_now = bool(seen)
            if self.search is not None and not seen:
                self.mark_looked(pose)
            elif self.search is None and not seen and self.hint_err > 0 and hxy < LOOK_EXPLORE_R:
                self.mark_looked(pose, self.look_off_explore)
            if seen:
                self.backtrack, self.area_ref = None, None
            else:
                self.area_check(pose, t)
            near_target = np.linalg.norm(self.target - pose) < 8.0 and self.search is None
        else:
            near_target = False

        if self.mode == "home":
            if obs.gps is not None and np.linalg.norm((pose - self.entrance)[:2]) < 8.0:
                self.mode = "land"
            elif self.crumbs and np.linalg.norm(self.crumbs[0] - pose) < 1.5:
                self.mode = "land"
            else:
                while len(self.crumbs) > 1 and np.linalg.norm(self.crumbs[-1] - pose) < CRUMB_STEP:
                    self.crumbs.pop()

        if self.mode == "land":
            # Land on the SLAM pose, not on GPS: GPS wanders ~1 m and slowly, and a landing aimed
            # within 0.8 m on it once touched down outside the 3 m home radius. Out here the pose is
            # held to the map made right after take-off, when the odometry had not drifted yet.
            # Down under our own control, holding over the base; the land command only for the last
            # half metre. Handed the whole descent from 1.7 m, a drone drifted 2.6 m in the gusts and
            # touched down outside the home radius.
            # A pose gone far off (strong wind, a long run) would land the drone metres from the base:
            # out here GPS is back. Averaged over LAND_GPS_N ticks, its wander (~1 m) is small; where it
            # disagrees with the pose by more than LAND_GPS_TRUST, land on it instead.
            if obs.gps is not None:
                self.gps_off.append((np.asarray(obs.gps, dtype=float) - pose)[:2])
                self.gps_off = self.gps_off[-LAND_GPS_N:]
            if len(self.gps_off) >= LAND_GPS_N // 2:
                off = np.mean(self.gps_off, axis=0)
                if np.hypot(*off) > LAND_GPS_TRUST:
                    pose = pose + np.array([off[0], off[1], 0.0])
            e = self.base - pose
            dxy = np.hypot(e[0], e[1])
            # The rangefinder reads nothing under its 0.1 m minimum: a reading lost right after a low one
            # is the drone on the floor (taken as "high", it was told to come down further, drifted out of
            # the hold radius and was sent back up to the approach height).
            rd_now = obs.range_down
            if not np.isfinite(rd_now) and self.last_rd is not None and self.last_rd < LAND_TOUCH_LOST:
                rd_now = 0.05
            elif np.isfinite(rd_now):
                self.last_rd = rd_now
            low = rd_now < LAND_AGL
            if dxy < LAND_XY:
                self.over_base_since = self.over_base_since or t
            # Fallback: held over the base this long and not down to LAND_AGL (ground effect, a
            # floor reading off): land from up to the old 0.5 m rather than hover there.
            # In strong wind the drone never holds still near the floor: still over the base after
            # LAND_LATE_S, press down to the floor and land touching it (or from up to 0.3 m when
            # calm); after LAND_LAST_S from up to 0.3 m whatever the speed -- hovering on there, three
            # drones were beaten into the floor or ran the clock out (one hovered eight minutes).
            held = t - self.over_base_since if self.over_base_since else 0.0
            rd = rd_now
            vel = np.asarray(obs.vel, dtype=float)
            # Calm enough to hand over: the sim then sinks at 0.5 m/s and lands only on a contact under
            # 0.6 m/s, so the horizontal speed must be small -- handed over at 0.4-0.6 m/s sideways, a
            # drone touched too fast, bounced and slid 5 m off the base.
            vxy = float(np.hypot(vel[0], vel[1]))
            calm = vxy < LAND_CALM_XY and abs(vel[2]) < 0.3
            if dxy < LAND_XY and low and np.linalg.norm(vel) < LAND_STILL:
                return Command(land=True)
            # Handed over at 0.4 m, the sim's own landing bounced a drone off the floor in the gusts and
            # blew it 4.8 m off: hand over only touching the floor, where the first contact lands it.
            # (Waiting on the floor for a still moment was tried: pressed down in the gusts for longer,
            # three of four drones were beaten about and failed. Handing over at once is better.)
            if dxy < 2 * LAND_XY and held > LAND_LATE_S and ((rd < LAND_TOUCH and vxy < LAND_TOUCH_XY) or (rd < 0.3 and calm)):
                return Command(land=True)
            if dxy < 2 * LAND_XY and held > LAND_LAST_S and rd < 0.3:
                return Command(land=True)
            if dxy < LAND_XY or (held > LAND_LATE_S and dxy < 2 * LAND_XY):
                high = np.isfinite(obs.range_down) and obs.range_down > LAND_FAST_AGL
                slow = np.isfinite(obs.range_down) and obs.range_down < LAND_SLOW_AGL
                # Low, press gently on down instead of holding: held at 0 m/s by the floor, the ground effect
                # lifted the drone and it bobbed 0.15-0.56 m for 11 s without ever settling to hand over.
                vz = -0.15 if low else (-0.8 if high else (-0.3 if slow else -0.7))
                if held > LAND_LATE_S:
                    vz = -0.35          # not settling: press on down to the floor
                v = np.array([1.0 * e[0], 1.0 * e[1], vz])
                return Command(vel=v, yaw_rate=0.0)
            # Close by (blown off the hold radius while low), re-centre at the height held, no fly_to: its
            # floor guard (up at 0.4 m/s under 0.9 m) bounced a drone up to 1.4 m and back, and the land
            # command went with it still sinking -- the sim's landing then slid it 4.6 m off.
            if dxy < LAND_HOLD_R:
                # On (or all but on) the floor, a re-centre at the height held dragged a drone along the floor
                # 2.9 m off the base: lift clear first, and re-centre gently.
                h = np.array([1.0 * e[0], 1.0 * e[1]])
                vz = 0.0
                if rd < LAND_RECENTRE_AGL:      # only near the floor; the normal approach is untouched
                    vz = 0.3
                    n = np.hypot(*h)
                    if n > LAND_RECENTRE_V:
                        h = h * (LAND_RECENTRE_V / n)
                return Command(vel=np.array([h[0], h[1], vz]), yaw_rate=0.0)
            # In fast and slowing down on the way, to stop over the base, not to creep the last 3 m; and
            # coming down to LAND_APPROACH_AGL on the way in, so that little descent is left over the base
            # (held at cruise height to the base, the drone spent 10 s there sinking and settling).
            z = pose[2]
            if dxy < LAND_APPROACH_R and np.isfinite(obs.range_down):
                z = pose[2] - max(0.0, obs.range_down - LAND_APPROACH_AGL)   # down only, never back up
            v = self.fly_to(np.array([self.base[0], self.base[1], z]), pose, hits, obs,
                            v_max=float(np.clip(LAND_APPROACH_GAIN * dxy, 0.4, LAND_APPROACH_VMAX if dxy > LAND_NEAR_R else LAND_NEAR_VMAX)))
            return self.out(v, pose, t)

        if t >= self.next_plan:
            self.plan(pose, t)
            self.next_plan = t + REPLAN_S
        if t < self.backoff_until:
            v = self.backoff_v.copy()
            if np.isfinite(obs.range_down) and obs.range_down < 1.0:
                v[2] = max(v[2], 0.0)          # backing off is no reason to hit the floor
            return Command(vel=v, yaw_rate=0.0)
        v = self.follow(pose, hits, obs)
        if not self.path:
            v = np.zeros(3)
            if self.mode == "home" and self.crumbs:
                v = self.fly_to(self.crumbs[-1], pose, hits, obs, v_max=0.8)
            elif self.rock_above(pose):
                v[2] = -0.4                 # nowhere to go: at least not up under the ceiling
        self.check_stuck(pose, v, t)
        cmd = self.out(v, pose, t)
        if near_target:
            cmd.yaw_rate = self.face(None, self.target - pose)
        elif self.mode == "search" and self.search is not None:
            cmd.yaw_rate = SEARCH_YAW_RATE
        return cmd

    def out(self, v, pose, t):
        self.last_v, self._pose = v, pose
        return Command(vel=v, yaw_rate=self.face(v))

    def debug(self):
        pose = getattr(self, "_pose", self.base)
        t = self.tick / 10.0
        if t - self.map_pts_t > 2.0:
            self.map_pts = self.map.occupied_near(pose, np.array([30.0, 30.0, 12.0]), 3000).round(2).tolist()
            self.map_pts_t = t
        return {
            "path": [p.round(2).tolist() for p in self.path[self.path_i:]],
            "goal": None if self.goal is None else np.round(self.goal, 2).tolist(),
            "mode": f"{self.mode}{'-backtrack' if self.backtrack is not None else ''} "
                    f"corr={np.round(self.corr, 1).tolist()} crumbs={len(self.crumbs)}",
            "map": self.map_pts,
        }


Agent = SlamAgent

#!/usr/bin/env python3
# Builds a LiDAR costmap between the cone rows and passes the cone path
# through when it's clear. If an obstacle blocks it, the planner picks a
# smooth detour to one side. If nothing fits, the car brakes, backs up
# and tries again.

import math
from collections import deque

import numpy as np
from matplotlib.path import Path as MplPath
from scipy.ndimage import binary_dilation, distance_transform_edt

import rclpy
from geometry_msgs.msg import Point, Pose, PoseArray
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, ColorRGBA, Float32
from visualization_msgs.msg import Marker, MarkerArray

LETHAL = 100.0

DEFAULTS = {
    'scan_topic': '/scan',
    'waypoint_topic': '/waypoints',
    'left_topic': '/cones/left',
    'right_topic': '/cones/right',
    'safe_waypoint_topic': '/waypoints_safe',
    'safety_stop_topic': '/drive_safety_stop',
    'speed_limit_topic': '/planning/speed_limit',
    'costmap_topic': '/obstacle_planner/costmap',
    'marker_topic': '/obstacle_planner/markers',
    'frame_id': 'base_link',
    'planning_rate': 20.0,
    'input_timeout': 0.5,
    'laser_x': 0.37,

    'resolution': 0.025,
    'grid_x_min': -0.5,
    'grid_x_max': 4.0,
    'grid_y_half': 2.0,

    'vehicle_half_width': 0.16,
    'obstacle_margin': 0.07,
    'boundary_margin': 0.10,
    'inflation_radius': 0.55,
    'edge_inflation': 0.45,
    'cost_decay': 5.0,

    'max_obstacle_range': 3.5,
    'cone_ignore_radius': 0.25,
    'edge_ignore': 0.12,
    'corridor_back': 0.8,
    'track_half_width': 0.675,
    'persistence_scans': 3,
    'persistence_hits': 2,

    'max_offset': 0.9,
    'offset_step': 0.025,
    'sample_step': 0.10,
    'check_from': 0.25,
    'near_field': 0.8,
    'contact_margin': 0.03,
    'cone_radius': 0.05,
    'min_ramp': 0.3,
    'pre_obstacle_gap': 0.4,
    'post_obstacle_gap': 0.5,
    'ramp_out': 1.0,
    'return_ramp': 1.5,
    'max_lateral_slope': 0.7,
    'offset_weight': 20.0,
    'switch_weight': 500.0,
    'detour_speed': 0.7,

    'vehicle_front': 0.45,
    'brake_distance': 0.35,

    'reverse_after': 1.0,
    'reverse_speed': 0.3,
    'reverse_distance': 1.2,
    'reverse_room': 1.5,
    'reverse_attempts': 3,
    'vehicle_rear': 0.10,
    'rear_clearance': 0.30,
}


def smoothstep(t):
    t = np.clip(t, 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def hermite(t, a, slope_a, b, length):
    u = np.clip(t / length, 0.0, 1.0)
    h00 = 2 * u ** 3 - 3 * u ** 2 + 1
    h10 = u ** 3 - 2 * u ** 2 + u
    h01 = -2 * u ** 3 + 3 * u ** 2
    return h00 * a + h10 * slope_a * length + h01 * b


def chain_normals(chain):
    tang = np.gradient(chain, axis=0)
    tang /= np.maximum(np.linalg.norm(tang, axis=1, keepdims=True), 1e-9)
    return np.column_stack([-tang[:, 1], tang[:, 0]])


def complete_rows(left, right, width):
    def mirror(short, long, sign):
        if np.linalg.norm(long[0]) > np.linalg.norm(long[-1]):
            long = long[::-1]
        normal = chain_normals(long)
        if len(short) > 0:
            k0 = int(np.argmin(np.linalg.norm(long - short[0], axis=1)))
            side = float(np.dot(short[0] - long[k0], normal[k0]))
            if abs(side) > 0.2:
                sign = math.copysign(1.0, side)
        if len(short) == 0:
            full = long + sign * width * normal
            keep = [np.min(np.linalg.norm(long - q, axis=1)) >= 0.9 * width for q in full]
            n = int(np.argmin(keep)) if not all(keep) else len(full)
            return full[:n] if n >= 2 else np.zeros((0, 2))
        k = int(np.argmin(np.linalg.norm(long - short[-1], axis=1)))
        if k >= len(long) - 1:
            return short
        extra = []
        for q in long[k + 1:] + sign * width * normal[k + 1:]:
            if np.min(np.linalg.norm(long - q, axis=1)) < 0.9 * width:
                break
            extra.append(q)
        return np.vstack([short] + extra) if extra else short

    if len(left) >= 2 and (len(right) < 2 or len(left) > len(right)):
        right = mirror(right if len(right) >= 1 else np.zeros((0, 2)), left, -1.0)
    elif len(right) >= 2 and (len(left) < 2 or len(right) > len(left)):
        left = mirror(left if len(left) >= 1 else np.zeros((0, 2)), right, 1.0)
    return left, right


class LocalCostmap:

    def __init__(self, p):
        self.p = p
        self.res = float(p['resolution'])
        self.x0 = float(p['grid_x_min'])
        self.y0 = -float(p['grid_y_half'])
        self.nx = int(round((float(p['grid_x_max']) - self.x0) / self.res))
        self.ny = int(round(2.0 * float(p['grid_y_half']) / self.res))
        xs = self.x0 + (np.arange(self.nx) + 0.5) * self.res
        ys = self.y0 + (np.arange(self.ny) + 0.5) * self.res
        gx, gy = np.meshgrid(xs, ys)
        self.centres = np.column_stack([gx.ravel(), gy.ravel()])
        self.history = deque(maxlen=int(p['persistence_scans']))
        self.inside = np.zeros((self.ny, self.nx), bool)
        self.core = np.zeros((self.ny, self.nx), bool)
        self.edge_dist = np.zeros((self.ny, self.nx))
        self.occupied = np.zeros((self.ny, self.nx), bool)
        self.cost = np.full((self.ny, self.nx), LETHAL)
        self.obs_dist = np.full((self.ny, self.nx), np.inf)

    def set_corridor(self, polygon, core=None):
        self.inside = MplPath(polygon).contains_points(self.centres).reshape(self.ny, self.nx)
        self.core = (self.inside if core is None else
                     MplPath(core).contains_points(self.centres).reshape(self.ny, self.nx))
        self.edge_dist = distance_transform_edt(self.inside) * self.res - 0.5 * self.res

    def cells(self, xy):
        i = np.floor((xy[:, 0] - self.x0) / self.res).astype(int)
        j = np.floor((xy[:, 1] - self.y0) / self.res).astype(int)
        ok = (i >= 0) & (i < self.nx) & (j >= 0) & (j < self.ny)
        return i, j, ok

    def add_scan(self, points, cones):
        grid = np.zeros((self.ny, self.nx), bool)
        if len(points):
            if len(cones):
                d = np.min(np.linalg.norm(points[:, None, :] - cones[None, :, :], axis=2), axis=1)
                points = points[d > self.p['cone_ignore_radius']]
            i, j, ok = self.cells(points)
            i, j = i[ok], j[ok]
            keep = self.core[j, i] & (self.edge_dist[j, i] > self.p['edge_ignore'])
            grid[j[keep], i[keep]] = True
        self.history.append(binary_dilation(grid, iterations=1))

    def update_cost(self):
        if self.history:
            hits = np.sum(np.stack(self.history), axis=0)
            self.occupied = hits >= int(self.p['persistence_hits'])
        else:
            self.occupied[:] = False
        if self.occupied.any():
            obs_dist = distance_transform_edt(~self.occupied) * self.res - 0.5 * self.res
        else:
            obs_dist = np.full((self.ny, self.nx), np.inf)

        hw = self.p['vehicle_half_width']
        r_lethal = hw + self.p['obstacle_margin']
        r_infl = max(self.p['inflation_radius'], r_lethal + self.res)
        cost = np.where(obs_dist < r_infl,
                        99.0 * np.exp(-self.p['cost_decay'] * (obs_dist - r_lethal)), 0.0)
        cost = np.minimum(cost, 99.0)
        cost[obs_dist < r_lethal] = LETHAL
        r_edge = hw + self.p['boundary_margin']
        edge_infl = max(self.p['edge_inflation'], r_edge + self.res)
        edge_cost = np.where(self.edge_dist < edge_infl,
                             99.0 * np.exp(-self.p['cost_decay'] * (self.edge_dist - r_edge)), 0.0)
        cost = np.maximum(cost, np.minimum(edge_cost, 99.0))
        cost[~self.inside] = LETHAL
        cost[self.edge_dist < r_edge] = LETHAL
        self.cost = cost
        self.obs_dist = obs_dist

    def lookup(self, xy):
        i, j, ok = self.cells(xy)
        out = np.full(len(xy), LETHAL)
        out[ok] = self.cost[j[ok], i[ok]]
        return out

    def occupied_ahead(self, x_max, half_width):
        c = self.centres.reshape(self.ny, self.nx, 2)
        box = (c[..., 0] > 0.0) & (c[..., 0] < x_max) & (np.abs(c[..., 1]) < half_width)
        return bool(np.any(self.occupied & box))

    def obs_dist_at(self, xy):
        i, j, ok = self.cells(xy)
        out = np.full(len(xy), np.inf)
        out[ok] = self.obs_dist[j[ok], i[ok]]
        return out

    def edge_dist_at(self, xy):
        i, j, ok = self.cells(xy)
        out = np.zeros(len(xy))
        out[ok] = self.edge_dist[j[ok], i[ok]]
        return out

    def to_msg(self, header):
        msg = OccupancyGrid()
        msg.header = header
        msg.info.resolution = self.res
        msg.info.width, msg.info.height = self.nx, self.ny
        msg.info.origin.position.x, msg.info.origin.position.y = self.x0, self.y0
        msg.info.origin.orientation.w = 1.0
        msg.data = np.clip(self.cost, 0, 100).astype(np.int8).ravel().tolist()
        return msg


class DetourPlanner:

    def __init__(self, p):
        self.p = p
        self.side = 0.0

    def resample(self, path):
        pts = np.asarray(path, float)
        seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
        pts = np.vstack([pts[0], pts[1:][seg > 1e-6]])
        if len(pts) < 2:
            return None
        s_raw = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))])
        if s_raw[-1] < 0.05:
            return None
        step = min(self.p['sample_step'], s_raw[-1] / 3.0)
        s = np.arange(0.0, s_raw[-1] + 1e-9, step)
        ref = np.column_stack([np.interp(s, s_raw, pts[:, 0]), np.interp(s, s_raw, pts[:, 1])])
        tang = np.gradient(ref, axis=0)
        tang /= np.maximum(np.linalg.norm(tang, axis=1, keepdims=True), 1e-9)
        normal = np.column_stack([-tang[:, 1], tang[:, 0]])
        k = int(np.argmin(np.linalg.norm(ref, axis=1)))
        d0 = float(np.dot(-ref[k], normal[k]))
        slope0 = float(np.clip(normal[k, 0] / max(tang[k, 0], 0.2), -1.0, 1.0))
        return ref, normal, s - s[k], d0, slope0

    def plan(self, path, costmap):
        rs = self.resample(path)
        if rs is None:
            return None, 'blocked'
        ref, normal, s, d0, slope0 = rs
        p = self.p

        horizon = s >= 0.0
        known = costmap.edge_dist_at(ref) >= p['vehicle_half_width'] + p['boundary_margin']
        end = np.where((s >= p['check_from']) & ~known)[0]
        if len(end):
            horizon &= np.arange(len(s)) < end[0]
        near = horizon & (s < p['near_field'])
        far = horizon & (s >= p['near_field'])

        hw = p['vehicle_half_width']
        obs_limit = np.where(near, hw + p['contact_margin'], hw + p['obstacle_margin'])
        edge_limit = np.where(near, hw + p['cone_radius'], hw + p['boundary_margin'])

        def infeasible(xy, d):
            bad = horizon & (costmap.obs_dist_at(xy) < obs_limit)
            within = (np.sign(d) == np.sign(d0)) & (np.abs(d) <= abs(d0) + 0.02)
            moved = horizon & (np.abs(d) > 0.05) & ~within
            bad |= moved & (costmap.edge_dist_at(xy) < edge_limit)
            return bad

        def shift(d):
            d = d.copy()
            d[s < 0] = d0
            return ref + d[:, None] * normal

        sp = np.maximum(s, 0.0)

        if abs(d0) > 0.10 or abs(slope0) > 0.15:
            d_base = hermite(sp, d0, slope0, 0.0, p['return_ramp'])
            d_base[s < 0] = d0
            base_status = 'return'
        else:
            d_base, base_status = np.zeros(len(s)), 'free'
        base = shift(d_base)
        bad = infeasible(base, d_base)
        if not bad.any():
            self.side = 0.0
            return base, base_status

        idx = np.where(bad)[0]
        s_obs, s_last = s[idx[0]], s[idx[-1]]
        ramp_target = s_obs - p['pre_obstacle_gap']

        best, best_score, best_D = None, math.inf, 0.0
        offsets = np.arange(-p['max_offset'], p['max_offset'] + 1e-9, p['offset_step'])
        slope_limit = max(p['max_lateral_slope'], abs(slope0) + 0.05)
        for D in offsets:
            ramp_end = max(ramp_target, 1.5 * abs(D - d0) / p['max_lateral_slope'], p['min_ramp'])
            hold_end = max(s_last + p['post_obstacle_gap'], ramp_end)
            ramp = sp <= ramp_end
            d = np.where(
                ramp, hermite(sp, d0, slope0, D, ramp_end),
                np.where(sp <= hold_end, D,
                         D * (1.0 - smoothstep((sp - hold_end) / p['ramp_out']))))
            if np.max(np.abs(np.diff(d[ramp]))) / p['sample_step'] > slope_limit:
                continue
            d[s < 0] = d0
            xy = shift(d)
            if infeasible(xy, d).any():
                continue
            c = costmap.lookup(xy)[horizon]
            score = float(np.sum(np.minimum(c, 99.0))) * p['sample_step'] + p['offset_weight'] * abs(D)
            if self.side and abs(D) > 1e-6 and math.copysign(1.0, D) != self.side:
                score += p['switch_weight']
            if score < best_score:
                best, best_score, best_D = xy, score, D

        if best is None:
            return ref, 'blocked'
        if abs(best_D) > 1e-6:
            self.side = math.copysign(1.0, best_D)
        return best, 'detour'


class ObstacleAwarePlannerNode(Node):

    def __init__(self):
        super().__init__('obstacle_aware_planner_node')
        for k, v in DEFAULTS.items():
            self.declare_parameter(k, v)
        self.p = {k: self.get_parameter(k).value for k in DEFAULTS}
        p = self.p

        self.costmap = LocalCostmap(p)
        self.planner = DetourPlanner(p)
        self.waypoints = None
        self.left = np.zeros((0, 2))
        self.right = np.zeros((0, 2))
        self.t = {'scan': None, 'waypoints': None, 'left': None, 'right': None}
        self.status = None
        self.scan_pts = np.zeros((0, 2))
        self.blocked_since = None
        self.reverse_until = None
        self.reverse_count = 0

        self.safe_pub = self.create_publisher(PoseArray, p['safe_waypoint_topic'], 5)
        self.stop_pub = self.create_publisher(Bool, p['safety_stop_topic'], 5)
        self.limit_pub = self.create_publisher(Float32, p['speed_limit_topic'], 5)
        self.grid_pub = self.create_publisher(OccupancyGrid, p['costmap_topic'], 1)
        self.marker_pub = self.create_publisher(MarkerArray, p['marker_topic'], 1)

        self.create_subscription(LaserScan, p['scan_topic'], self._scan_cb, qos_profile_sensor_data)
        self.create_subscription(PoseArray, p['waypoint_topic'], self._wp_cb, 5)
        self.create_subscription(PoseArray, p['left_topic'], self._left_cb, 5)
        self.create_subscription(PoseArray, p['right_topic'], self._right_cb, 5)
        self.create_timer(1.0 / float(p['planning_rate']), self._plan_cb)
        self.get_logger().info('obstacle_aware_planner_node started')

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _fresh(self, key):
        t = self.t[key]
        return t is not None and self._now() - t <= self.p['input_timeout']

    @staticmethod
    def _xy(msg):
        return np.array([[q.position.x, q.position.y] for q in msg.poses], float).reshape(-1, 2)

    def _wp_cb(self, msg):
        self.waypoints = msg
        self.t['waypoints'] = self._now()

    def _left_cb(self, msg):
        self.left = self._xy(msg)
        self.t['left'] = self._now()

    def _right_cb(self, msg):
        self.right = self._xy(msg)
        self.t['right'] = self._now()

    def _scan_cb(self, msg):
        self.t['scan'] = self._now()
        r = np.asarray(msg.ranges, float)
        a = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        ok = np.isfinite(r) & (r > msg.range_min) & (r < min(msg.range_max, self.p['max_obstacle_range']))
        pts = np.column_stack([self.p['laser_x'] + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])])
        self.scan_pts = pts
        self._update_corridor()
        self.costmap.add_scan(pts, self._cones())

    def _cones(self):
        cones = []
        if self._fresh('left'):
            cones.append(self.left)
        if self._fresh('right'):
            cones.append(self.right)
        return np.vstack(cones) if cones else np.zeros((0, 2))

    def _update_corridor(self):
        p = self.p
        back = p['corridor_back']
        left = self.left if self._fresh('left') else np.zeros((0, 2))
        right = self.right if self._fresh('right') else np.zeros((0, 2))

        def extend(chain):
            u = chain[0] - chain[1]
            u /= max(np.linalg.norm(u), 1e-9)
            return np.vstack([chain[0] + back * u, chain])

        if len(left) >= 2 or len(right) >= 2:
            left, right = complete_rows(left, right, 2.0 * p['track_half_width'])
        if len(left) >= 2 and len(right) >= 2:
            poly = np.vstack([extend(left), extend(right)[::-1]])
            core = np.vstack([left, right[::-1]])
        elif self.waypoints is not None and len(self.waypoints.poses) >= 2:
            path = self._xy(self.waypoints)
            rs = self.planner.resample(path)
            if rs is None:
                return
            ref, normal = rs[0], rs[1]
            hw = p['track_half_width']
            l, r = ref + hw * normal, ref - hw * normal
            poly = np.vstack([extend(l), extend(r)[::-1]])
            core = np.vstack([l, r[::-1]])
        else:
            return
        self.costmap.set_corridor(poly, core)

    def _obstacle_ahead(self):
        p, pts = self.p, self.scan_pts
        if not len(pts):
            return False
        cones = self._cones()
        if len(cones):
            d = np.min(np.linalg.norm(pts[:, None, :] - cones[None, :, :], axis=2), axis=1)
            pts = pts[d > p['cone_radius'] + 0.05]
        hw = p['vehicle_half_width'] + p['contact_margin']
        x_max = p['vehicle_front'] + p['brake_distance']
        return bool(np.any((pts[:, 0] > 0.0) & (pts[:, 0] < x_max) & (np.abs(pts[:, 1]) < hw)))

    def _rear_clear(self):
        p, pts = self.p, self.scan_pts
        if not len(pts):
            return True
        hw = p['vehicle_half_width'] + p['contact_margin']
        x_min = -p['vehicle_rear'] - p['rear_clearance']
        return not np.any((pts[:, 0] < 0.0) & (pts[:, 0] > x_min) & (np.abs(pts[:, 1]) < hw))

    def _recovery(self, blocked):
        p, now = self.p, self._now()
        if self.reverse_until is not None:
            room = not self.costmap.occupied_ahead(p['reverse_room'], 0.5)
            if now < self.reverse_until and self._rear_clear() and not room:
                return -p['reverse_speed']
            self.reverse_until = None
            self.blocked_since = now
        if not blocked:
            self.blocked_since = None
            return None
        if self.blocked_since is None:
            self.blocked_since = now
        if (now - self.blocked_since > p['reverse_after']
                and self.reverse_count < p['reverse_attempts'] and self._rear_clear()):
            self.reverse_count += 1
            self.reverse_until = now + p['reverse_distance'] / p['reverse_speed']
            self.get_logger().warn(
                f'planner: reversing ({self.reverse_count}/{p["reverse_attempts"]})')
            return -p['reverse_speed']
        return None

    def _plan_cb(self):
        try:
            self._plan_cycle()
        except Exception as exc:
            self.get_logger().error(f'planner cycle failed: {exc!r}', throttle_duration_sec=1.0)
            self._publish_safety(stop=True, limit=0.0)

    def _plan_cycle(self):
        brake = self._fresh('scan') and self._obstacle_ahead()
        if not self._fresh('waypoints') or self.waypoints is None or len(self.waypoints.poses) < 2:
            reverse = self._recovery(brake)
            if reverse is not None:
                self._publish_safety(stop=True, limit=reverse)
            else:
                self._publish_safety(stop=brake, limit=0.0 if brake else 1e3)
            if brake:
                self._log_status('blocked (obstacle ahead, no waypoints)')
            return
        header = self.waypoints.header
        header.frame_id = self.p['frame_id']
        path = self._xy(self.waypoints)

        if not self._fresh('scan'):
            self._publish(path, header, stop=True, status='blocked (no fresh scan)')
            return

        self.costmap.update_cost()
        xy, status = self.planner.plan(path, self.costmap)
        p = self.p
        brake = self.costmap.occupied_ahead(p['vehicle_front'] + p['brake_distance'],
                                            p['vehicle_half_width'] + p['contact_margin'])
        if brake:
            status = 'blocked (obstacle ahead)'
        if status in ('free', 'return', 'detour'):
            self.reverse_count = 0
        reverse = self._recovery(status.startswith('blocked'))
        self._publish(xy if xy is not None else path, header,
                      stop=status.startswith('blocked') or reverse is not None,
                      status=status, reverse=reverse)
        self.grid_pub.publish(self.costmap.to_msg(header))

    def _publish_safety(self, stop, limit):
        self.stop_pub.publish(Bool(data=bool(stop)))
        self.limit_pub.publish(Float32(data=float(limit)))

    def _log_status(self, status):
        if status != self.status:
            if status.startswith(('detour', 'blocked')):
                self.get_logger().warn(f'planner: {status}')
            else:
                self.get_logger().info(f'planner: {status}')
            self.status = status

    def _publish(self, xy, header, stop, status, reverse=None):
        out = PoseArray()
        out.header = header
        for k, (x, y) in enumerate(xy):
            a, b = xy[max(k - 1, 0)], xy[min(k + 1, len(xy) - 1)]
            yaw = math.atan2(b[1] - a[1], b[0] - a[0])
            q = Pose()
            q.position.x, q.position.y = float(x), float(y)
            q.orientation.z, q.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            out.poses.append(q)
        self.safe_pub.publish(out)
        if reverse is not None:
            limit = reverse
        else:
            limit = 0.0 if stop else (self.p['detour_speed'] if status == 'detour' else 1e3)
        self._publish_safety(stop, limit)
        self._log_status(status)
        self._markers(xy, header, status)

    def _markers(self, xy, header, status):
        colour = {'free': (0.2, 0.9, 0.2), 'return': (0.2, 0.6, 1.0),
                  'detour': (1.0, 0.6, 0.0)}.get(status, (1.0, 0.1, 0.1))
        line = Marker(header=header, ns='safe_path', id=0, type=Marker.LINE_STRIP, action=Marker.ADD)
        line.scale.x = 0.05
        line.color = ColorRGBA(r=colour[0], g=colour[1], b=colour[2], a=1.0)
        line.pose.orientation.w = 1.0
        line.points = [Point(x=float(x), y=float(y), z=0.05) for x, y in xy]
        text = Marker(header=header, ns='safe_path', id=1, type=Marker.TEXT_VIEW_FACING, action=Marker.ADD)
        text.scale.z = 0.2
        text.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
        text.pose.position.z = 0.8
        text.pose.orientation.w = 1.0
        text.text = f'planner: {status}'
        self.marker_pub.publish(MarkerArray(markers=[line, text]))


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAwarePlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

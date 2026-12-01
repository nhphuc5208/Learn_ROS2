"""Cleaning job supervisor for the industrial cleaner.

State machine:

    IDLE --explore--> EXPLORING --no frontier left: save the map--> CLEANING (explore_then_clean)

    IDLE --start--> CLEANING --battery low--> RETURNING --> CHARGING --battery full--+
                      |  ^  |                                                        |
               pause  |  |  +--all lanes done--> RETURNING --> DOCKED                |
                      v  |                                                           |
                    PAUSED                       CLEANING (resumes the same lane) <--+

While CLEANING, each lane (Segment) is two Nav2 actions:
    1. navigate_to_pose  -> drive to the lane start, facing along the lane (planner avoids obstacles)
    2. follow_path       -> drive the straight lane at clean_speed (controller only, no re-planning,
                            so the robot really sweeps the lane instead of cutting corners)
If a lane is blocked half way (an obstacle that is not in the map, seen by the lidar or found
by the bumper), the lane is split: the part already swept is done, the blocked stretch is skipped
and the rest becomes a new lane, reached with navigate_to_pose, i.e. a detour around the obstacle.

EXPLORING (SLAM mode, unknown building): drive to frontiers, the edge between known free floor and
unknown space (see exploration.py), until none is reachable; then the map is saved and, with
explore_then_clean, the cleaning job starts on it. Battery / pause / dock work as for cleaning.

  ros2 service call /cleaner/start   std_srvs/srv/Trigger
  ros2 service call /cleaner/explore std_srvs/srv/Trigger                 # map the building first
  ros2 service call /cleaner/pause std_srvs/srv/SetBool "{data: true}"    # false = resume
  ros2 service call /cleaner/dock  std_srvs/srv/Trigger                   # abort job, go home
  ros2 service call /cleaner/recharge std_srvs/srv/Trigger                # charge, then resume
  ros2 service call /cleaner/stop  std_srvs/srv/Trigger                   # abort job, stop here
  ros2 topic echo /cleaner/status
"""
import json
import math

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point, PoseStamped
from nav2_msgs.action import BackUp, FollowPath, NavigateToPose
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import OccupancyGrid, Path
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from ros_gz_interfaces.msg import Contacts
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, ColorRGBA, Float32, String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from cleaner_bot.coverage import Segment, find_bypass, plan_coverage, point_on, project_on
from cleaner_bot.exploration import find_frontiers, frontier_near, save_map

IDLE, CLEANING, EXPLORING, PAUSED, RETURNING, CHARGING, DOCKED, ERROR = (
    'IDLE', 'CLEANING', 'EXPLORING', 'PAUSED', 'RETURNING', 'CHARGING', 'DOCKED', 'ERROR')
PENDING, DONE, SKIPPED = 0, 1, 2


class CleaningManager(Node):
    def __init__(self):
        super().__init__('cleaning_manager')
        d = self.declare_parameter
        d('clean_width', 0.55)        # scrub deck width [m]
        d('overlap', 0.05)            # overlap between neighbouring lanes [m]
        d('clearance', 0.62)          # lane distance from obstacles (> footprint circumscribed radius)
        d('end_margin', 0.15)         # extra room at lane ends, where the robot turns around
        d('direction', 'auto')        # lane direction: x | y | auto
        d('min_lane', 0.5)            # skip lanes shorter than this [m]
        d('clean_speed', 0.35)        # [m/s] while scrubbing (transit uses the Nav2 max speed)
        d('lane_pose_step', 0.25)     # pose spacing of the lane path sent to the controller [m]
        d('lane_done_tolerance', 0.6) # an aborted lane this close to its end counts as done [m]
        d('low_battery', 20.0)        # [%] go charge
        d('resume_battery', 95.0)     # [%] leave the dock and continue the job
        d('dock_x', 0.0)
        d('dock_y', 0.0)
        d('dock_yaw', 0.0)
        d('return_when_done', True)
        d('max_retries', 1)           # transit retries (after backing up) before a lane is skipped
        d('max_fail_streak', 3)       # this many lanes failing in a row = robot stuck -> ERROR
        # detour around obstacles that block a lane (see coverage.find_bypass)
        d('bypass_clearance', 0.5)    # lane blocked where an obstacle is closer than this [m]
        d('bypass_lookahead', 2.0)    # look for the obstacle this far ahead of the robot [m]
        d('bypass_blind_skip', 1.5)   # lidar sees nothing (bumper hit): skip this much lane [m]
        d('bypass_margin', 1.0)       # resume this far after the obstacle [m]
        d('transit_timeout', 90.0)    # [s] a transit taking longer counts as failed
        d('trim_step', 1.0)           # lane start unreachable: move it forward this much [m] ...
        d('max_trims', 2)             # ... at most this many times, then skip the lane
        # frontier exploration (see exploration.py)
        d('explore_clearance', 0.6)   # goals at least this far from obstacles [m]
        d('explore_min_frontier', 0.5)  # ignore frontiers shorter than this [m]
        d('explore_goal_radius', 2.0) # a goal must exist within this of the frontier [m]
        d('explore_size_weight', 0.5) # rank = distance - weight * frontier length
        d('explore_timeout', 120.0)   # [s] per frontier goal
        d('explore_map_file', '~/cleaner_maps/explored')   # saved as .pgm + .yaml
        d('explore_then_clean', True) # start the cleaning job when the map is complete
        d('map_frame', 'map')
        d('base_frame', 'base_footprint')

        self.state = IDLE
        self.segments = []
        self.seg_state = []
        self.idx = 0
        self.phase = ''               # 'transit' | 'lane' | 'backup' | 'dock'
        self.retries = 0
        self.fail_streak = 0
        self.bumps = 0
        self.map_msg = None
        self.costmap_msg = None
        self.battery = None           # [%]
        self.coverage = 0.0
        self.goal_handle = None
        self.goal_seq = 0             # results of goals older than this are ignored
        self.goal_client = None
        self.goal_result = None
        self.cancelling = None        # (client, result future) of the goal cancelled last
        self.last_bump_t = 0.0
        self.transit_t = 0.0
        self.exploring = False        # exploration job running (also while paused / charging)
        self.target = None            # current Frontier
        self.blacklist = []           # frontier points already visited or unreachable
        self.explore_goals = 0
        self.frontiers_left = 0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, latched)
        self.create_subscription(BatteryState, 'battery_state', self.on_battery, 10)
        self.create_subscription(Float32, 'coverage/percent', self.on_coverage, 10)
        self.create_subscription(Contacts, 'bumper', self.on_bumper, 10)
        self.create_subscription(OccupancyGrid, 'global_costmap/costmap', self.on_costmap, 1)

        self.status_pub = self.create_publisher(String, 'cleaner/status', 10)
        self.tool_pub = self.create_publisher(Bool, 'cleaner/tool_on', latched)
        self.speed_pub = self.create_publisher(SpeedLimit, 'speed_limit', 10)
        self.marker_pub = self.create_publisher(MarkerArray, 'coverage/plan_markers', latched)

        self.create_service(Trigger, 'cleaner/start', self.srv_start)
        self.create_service(Trigger, 'cleaner/explore', self.srv_explore)
        self.create_service(SetBool, 'cleaner/pause', self.srv_pause)
        self.create_service(Trigger, 'cleaner/dock', self.srv_dock)
        self.create_service(Trigger, 'cleaner/recharge', self.srv_recharge)
        self.create_service(Trigger, 'cleaner/stop', self.srv_stop)
        self.reset_coverage = self.create_client(Trigger, 'coverage/reset')

        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.follow = ActionClient(self, FollowPath, 'follow_path')
        self.backup = ActionClient(self, BackUp, 'backup')

        self.set_tool(False)
        self.create_timer(1.0, self.tick)
        self.get_logger().info('Cleaning manager ready: ros2 service call /cleaner/start '
                               'std_srvs/srv/Trigger')

    # ================= inputs =================
    def on_map(self, msg):
        self.map_msg = msg

    def on_costmap(self, msg):
        self.costmap_msg = msg

    def on_battery(self, msg):
        self.battery = msg.percentage * 100.0

    def on_coverage(self, msg):
        self.coverage = msg.data

    def on_bumper(self, msg):
        if (not msg.contacts or self.state not in (CLEANING, EXPLORING)
                or self.phase == 'backup'):
            return
        now = self.now()
        if now - self.last_bump_t < 2.0:
            return
        self.last_bump_t = now
        self.bumps += 1
        if self.state == EXPLORING:
            self.get_logger().warn(f'BUMPER hit (#{self.bumps}) while exploring: backing up')
            self.cancel_goal()
            self.explore_failed()
            self.do_backup(then=self.next_frontier)
            return
        self.get_logger().warn(f'BUMPER hit (#{self.bumps}) on lane {self.idx + 1}: backing up')
        in_lane = self.phase == 'lane'
        self.cancel_goal()
        if in_lane:
            self.do_backup(then=self.bypass)
        else:
            self.mark(SKIPPED)
            self.do_backup()

    # ================= services =================
    def not_ready(self):
        """Why a job cannot start now, or None."""
        if self.state in (CLEANING, EXPLORING, RETURNING):
            return f'busy ({self.state})'
        if self.map_msg is None:
            return 'no /map received yet'
        if not (self.nav.server_is_ready() and self.follow.server_is_ready()):
            return 'Nav2 is not active yet'
        return None

    def srv_start(self, req, res):
        why = self.not_ready()
        if why:
            res.success, res.message = False, why
            return res
        res.success, res.message = self.start_job()
        return res

    def srv_explore(self, req, res):
        why = self.not_ready()
        if why:
            res.success, res.message = False, why
            return res
        self.segments, self.seg_state = [], []
        self.publish_markers()
        self.exploring = True
        self.blacklist = []
        self.explore_goals = 0
        self.fail_streak = 0
        self.set_tool(False)
        self.set_state(EXPLORING)
        self.get_logger().info('Exploration started')
        self.next_frontier()
        res.success, res.message = True, 'exploring'
        return res

    def start_job(self):
        """Plan lanes on the current map and start cleaning. Returns (success, message)."""
        pose = self.robot_pose()
        start = (pose[0], pose[1]) if pose else (0.0, 0.0)
        info = self.map_msg.info
        grid = np.asarray(self.map_msg.data, dtype=np.int8).reshape(info.height, info.width)
        p = self.param
        self.segments = plan_coverage(
            grid, info.resolution, (info.origin.position.x, info.origin.position.y),
            clearance=p('clearance'), spacing=p('clean_width') - p('overlap'),
            direction=p('direction'), min_lane=p('min_lane'), start=start,
            end_margin=p('end_margin'))
        if not self.segments:
            return False, 'no cleanable floor found in the map'
        self.seg_state = [PENDING] * len(self.segments)
        self.idx = 0
        self.bumps = 0
        self.fail_streak = 0
        if self.reset_coverage.service_is_ready():
            self.reset_coverage.call_async(Trigger.Request())
        lane_m = sum(s.length for s in self.segments)
        msg = (f'{len(self.segments)} lanes, {lane_m:.0f} m, '
               f'~{lane_m * (p("clean_width") - p("overlap")):.0f} m2')
        self.get_logger().info('Job started: ' + msg)
        self.publish_markers()
        self.set_state(CLEANING)
        self.next_lane()
        return True, msg

    def srv_pause(self, req, res):
        if req.data and self.state in (CLEANING, EXPLORING):
            self.cancel_goal()
            self.set_tool(False)
            self.set_state(PAUSED)
            res.success, res.message = True, ('paused exploring' if self.exploring
                                              else f'paused at lane {self.idx + 1}')
        elif not req.data and self.state in (PAUSED, ERROR) and self.exploring:
            self.fail_streak = 0
            self.set_state(EXPLORING)
            self.next_frontier()
            res.success, res.message = True, 'exploring again'
        elif not req.data and self.state in (PAUSED, ERROR) and PENDING in self.seg_state:
            self.fail_streak = 0
            self.set_state(CLEANING)
            self.next_lane()
            res.success, res.message = True, f'resumed at lane {self.idx + 1}'
        else:
            res.success, res.message = False, f'nothing to do in state {self.state}'
        return res

    def srv_dock(self, req, res):
        self.exploring = False
        self.segments, self.seg_state = [], []
        self.publish_markers()
        self.go_dock()
        res.success, res.message = True, 'returning to dock'
        return res

    def srv_recharge(self, req, res):
        """Go charge now, keep the job: like a low battery (resumes at resume_battery %)."""
        job_left = self.exploring or PENDING in self.seg_state
        if self.state not in (CLEANING, EXPLORING, PAUSED, ERROR) or not job_left:
            res.success, res.message = False, (f'no job to come back to in state {self.state}: '
                                               'use /cleaner/dock')
            return res
        self.get_logger().info(f'Recharge requested ({self.battery_str()}): returning to dock, '
                               f'the job resumes at {self.param("resume_battery"):.0f}%')
        self.fail_streak = 0
        self.go_dock()
        res.success, res.message = True, (
            f'returning to dock, resumes at {self.param("resume_battery"):.0f}% '
            + ('(exploring)' if self.exploring else f'(lane {self.idx + 1})'))
        return res

    def srv_stop(self, req, res):
        self.cancel_goal()
        self.set_tool(False)
        self.exploring = False
        self.segments, self.seg_state = [], []
        self.publish_markers()
        self.set_state(IDLE)
        res.success, res.message = True, 'stopped'
        return res

    # ================= job flow =================
    def next_lane(self):
        """Skip finished lanes, then drive to the start of the next pending one."""
        while self.idx < len(self.segments) and self.seg_state[self.idx] != PENDING:
            self.idx += 1
        if self.idx >= len(self.segments):
            self.get_logger().info(f'Job finished: coverage {self.coverage:.1f}%, '
                                   f'{self.bumps} bumper hits')
            self.set_tool(False)
            if self.param('return_when_done'):
                self.go_dock(done=True)
            else:
                self.set_state(IDLE)
            return
        self.set_tool(True)
        self.retries = 0
        self.start_transit()

    def start_transit(self):
        seg = self.segments[self.idx]
        self.phase = 'transit'
        self.transit_t = self.now()
        self.set_speed_limit(0.0)
        goal = NavigateToPose.Goal()
        goal.pose = self.pose(seg.x0, seg.y0, seg.yaw)
        self.send(self.nav, goal, self.on_transit_done)

    def on_transit_done(self, status):
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.start_lane()
            return
        self.retries += 1
        seg = self.segments[self.idx]
        step = self.param('trim_step')
        if (self.retries > self.param('max_retries') and seg.trims < self.param('max_trims')
                and seg.length - step >= self.param('min_lane')):
            # the start is probably still inside an obstacle (the lidar only sees its near
            # side): start the lane a bit further along
            self.get_logger().warn(f'Lane {self.idx + 1}: cannot reach its start, starting '
                                   f'{step:.1f} m further along')
            x, y = point_on(seg, step)
            rest = Segment(x, y, seg.x1, seg.y1, seg.cell, seg.trims + 1)
            self.segments[self.idx:self.idx + 1] = [Segment(seg.x0, seg.y0, x, y, seg.cell), rest]
            self.seg_state[self.idx:self.idx + 1] = [SKIPPED, PENDING]
            self.publish_markers()
            self.next_lane()
        elif self.retries > self.param('max_retries'):
            self.get_logger().warn(f'Lane {self.idx + 1}: cannot reach its start, skipping')
            self.lane_failed()
        else:
            # usually the robot is wedged near an obstacle: back off before planning again
            self.get_logger().warn(f'Lane {self.idx + 1}: transit failed, backing up and '
                                   f'retrying ({self.retries}/{self.param("max_retries")})')
            self.do_backup(then=self.start_transit)

    def lane_failed(self):
        """Skip the current lane; several failures in a row mean the robot is stuck."""
        self.mark(SKIPPED)
        self.fail_streak += 1
        if self.fail_streak >= self.param('max_fail_streak'):
            self.get_logger().error(f'{self.fail_streak} lanes failed in a row: robot looks stuck. '
                                    'Job kept; resume with /cleaner/pause false or /cleaner/dock')
            self.cancel_goal()
            self.set_tool(False)
            self.set_speed_limit(0.0)
            self.set_state(ERROR)
            return
        self.next_lane()

    def start_lane(self):
        seg = self.segments[self.idx]
        self.phase = 'lane'
        self.set_speed_limit(self.param('clean_speed'))
        path = Path()
        path.header.frame_id = self.param('map_frame')
        path.header.stamp = self.get_clock().now().to_msg()
        n = max(1, int(math.ceil(seg.length / self.param('lane_pose_step'))))
        for i in range(n + 1):
            f = i / n
            path.poses.append(self.pose(seg.x0 + (seg.x1 - seg.x0) * f,
                                        seg.y0 + (seg.y1 - seg.y0) * f, seg.yaw))
        goal = FollowPath.Goal()
        goal.path = path
        goal.controller_id = 'FollowPath'
        goal.goal_checker_id = 'general_goal_checker'
        self.send(self.follow, goal, self.on_lane_done)

    def on_lane_done(self, status):
        self.set_speed_limit(0.0)
        seg = self.segments[self.idx]
        pose = self.robot_pose()
        left = math.hypot(seg.x1 - pose[0], seg.y1 - pose[1]) if pose else float('inf')
        # stopped just short of the end (slowing down next to a wall trips the progress checker):
        # the deck has covered the lane, count it
        if status == GoalStatus.STATUS_SUCCEEDED or left < self.param('lane_done_tolerance'):
            self.fail_streak = 0
            self.mark(DONE)
            self.next_lane()
        else:
            # blocked mid-lane (e.g. a pallet that is not in the map): detour around it
            self.get_logger().warn(f'Lane {self.idx + 1}: blocked (status {status}, '
                                   f'{left:.1f} m left)')
            self.bypass()

    def bypass(self):
        """Split the blocked current lane into done / skipped / pending parts and go on."""
        if self.state != CLEANING:
            return
        seg = self.segments[self.idx]
        pose = self.robot_pose()
        s0 = project_on(seg, *pose) if pose else 0.0
        msg = self.costmap_msg or self.map_msg
        info = msg.info
        grid = np.asarray(msg.data, dtype=np.int8).reshape(info.height, info.width)
        p = self.param
        block, resume = find_bypass(
            grid, info.resolution, (info.origin.position.x, info.origin.position.y), seg, s0,
            clearance=p('bypass_clearance'), lookahead=p('bypass_lookahead'),
            blind_skip=p('bypass_blind_skip'), margin=p('bypass_margin'), min_rest=p('min_lane'))

        def part(a, b):
            (xa, ya), (xb, yb) = point_on(seg, a), point_on(seg, b)
            return Segment(xa, ya, xb, yb, seg.cell)

        parts = []
        if s0 > 0.05:
            parts.append((part(0.0, s0), DONE))
        parts.append((part(s0, resume if resume is not None else seg.length), SKIPPED))
        if resume is not None:
            parts.append((part(resume, seg.length), PENDING))
        self.segments[self.idx:self.idx + 1] = [x for x, _ in parts]
        self.seg_state[self.idx:self.idx + 1] = [st for _, st in parts]
        self.publish_markers()

        if resume is not None:
            self.get_logger().info(f'Lane {self.idx + 1}: obstacle at {block:.1f} m, detour, '
                                   f'lane resumes at {resume:.1f}/{seg.length:.1f} m')
        else:
            self.get_logger().warn(f'Lane {self.idx + 1}: obstacle at {block:.1f} m blocks the '
                                   f'rest of the lane, {seg.length - s0:.1f} m dropped')
        if s0 < 0.3 and resume is None:
            # nothing swept and nothing left: a failed lane (counts for stuck detection)
            self.idx += len(parts) - 1          # the skipped part
            self.lane_failed()
            return
        self.fail_streak = 0
        self.next_lane()

    # ================= exploration =================
    def map_arrays(self):
        info = self.map_msg.info
        grid = np.asarray(self.map_msg.data, dtype=np.int8).reshape(info.height, info.width)
        return grid, info.resolution, (info.origin.position.x, info.origin.position.y)

    def next_frontier(self):
        if self.state != EXPLORING:
            return
        pose = self.robot_pose()
        if pose is None:
            self.get_logger().warn('Exploring: no robot pose yet, waiting')
            self.target = None
            self.phase = 'wait'
            return
        grid, res, origin = self.map_arrays()
        p = self.param
        frontiers = find_frontiers(
            grid, res, origin, pose, clearance=p('explore_clearance'),
            min_size=p('explore_min_frontier'), goal_radius=p('explore_goal_radius'),
            size_weight=p('explore_size_weight'), blacklist=self.blacklist)
        self.frontiers_left = len(frontiers)
        if not frontiers:
            self.finish_exploration()
            return
        f = self.target = frontiers[0]
        self.explore_goals += 1
        self.get_logger().info(
            f'Exploring: frontier #{self.explore_goals} at ({f.x:.1f}, {f.y:.1f}), '
            f'{f.size:.1f} m long, goal {f.dist:.1f} m away, {len(frontiers)} frontiers left')
        self.phase = 'explore'
        self.transit_t = self.now()
        goal = NavigateToPose.Goal()
        # face the unknown side so the camera looks into it too
        goal.pose = self.pose(f.gx, f.gy, math.atan2(f.y - f.gy, f.x - f.gx))
        self.send(self.nav, goal, self.on_explore_done)

    def on_explore_done(self, status):
        if self.state != EXPLORING:
            return
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.fail_streak = 0
            # standing there and it is still a frontier: the lidar cannot see into it (e.g. a
            # gap lower than the lidar), do not come back
            if self.target is not None:
                self.blacklist.append((self.target.x, self.target.y))
            self.next_frontier()
        else:
            self.get_logger().warn(f'Exploring: frontier #{self.explore_goals} not reached '
                                   f'(status {status}), trying another one')
            self.explore_failed()
            if self.state == EXPLORING:
                self.do_backup(then=self.next_frontier)

    def explore_failed(self):
        if self.target is not None:
            self.blacklist.append((self.target.x, self.target.y))
        self.fail_streak += 1
        if self.fail_streak >= 2 * self.param('max_fail_streak'):
            self.get_logger().error(f'{self.fail_streak} frontiers failed in a row: robot looks '
                                    'stuck. Resume with /cleaner/pause false or /cleaner/dock')
            self.cancel_goal()
            self.set_state(ERROR)

    def finish_exploration(self):
        self.exploring = False
        self.target = None
        grid, res, origin = self.map_arrays()
        try:
            path = save_map(self.param('explore_map_file'), grid, res, origin)
            saved = f'map saved to {path}'
        except OSError as e:
            saved = f'could not save the map: {e}'
        known = np.count_nonzero((grid >= 0) & (grid < 50)) * res * res
        self.get_logger().info(f'Exploration finished after {self.explore_goals} frontiers: '
                               f'{known:.0f} m2 of free floor known, {saved}')
        if self.param('explore_then_clean'):
            self.set_state(IDLE)
            ok, msg = self.start_job()
            if ok:
                return
            self.get_logger().error(f'Cannot start cleaning: {msg}')
        if self.param('return_when_done'):
            self.go_dock(done=True)
        else:
            self.set_state(IDLE)

    def do_backup(self, then=None):
        """Reverse 0.3 m (collision-checked by Nav2), then call `then` (default: next lane)."""
        self.phase = 'backup'
        self.set_speed_limit(0.0)
        goal = BackUp.Goal()
        goal.target = Point(x=0.3)
        goal.speed = 0.1
        goal.time_allowance = Duration(sec=8)
        self.send(self.backup, goal, lambda status: (then or self.next_lane)())

    def go_dock(self, done=False):
        self.cancel_goal()
        self.set_tool(False)
        self.set_speed_limit(0.0)
        self.set_state(RETURNING)
        self.phase = 'dock_done' if done else 'dock'
        goal = NavigateToPose.Goal()
        goal.pose = self.pose(self.param('dock_x'), self.param('dock_y'), self.param('dock_yaw'))
        self.send(self.nav, goal, self.on_dock_done)

    def on_dock_done(self, status):
        if status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().error('Could not reach the dock')
            self.set_state(ERROR)
            return
        job_left = self.exploring or any(s == PENDING for s in self.seg_state)
        if job_left:
            self.get_logger().info(f'Docked to charge ({self.battery_str()}), job resumes '
                                   + ('exploring' if self.exploring else f'at lane {self.idx + 1}'))
            self.set_state(CHARGING)
        else:
            self.get_logger().info('Docked')
            self.set_state(DOCKED)

    # ================= periodic =================
    def tick(self):
        if (self.state == CLEANING and self.phase == 'transit' and self.goal_handle is not None
                and self.now() - self.transit_t > self.param('transit_timeout')):
            # Nav2 recoveries can loop for minutes when the rectangle is wedged next to an
            # obstacle: give up on this goal
            self.get_logger().warn(f'Lane {self.idx + 1}: transit timed out')
            self.cancel_goal()
            self.on_transit_done(GoalStatus.STATUS_ABORTED)
        if self.state == EXPLORING:
            self.tick_explore()
        if self.battery is not None:
            if self.state == CLEANING and self.battery < self.param('low_battery'):
                self.get_logger().warn(f'Battery low ({self.battery_str()}): returning to dock')
                # the current lane will be redone after charging
                self.go_dock()
            elif self.state == EXPLORING and self.battery < self.param('low_battery'):
                self.get_logger().warn(f'Battery low ({self.battery_str()}): returning to dock')
                self.go_dock()
            elif self.state == CHARGING and self.battery >= self.param('resume_battery'):
                self.get_logger().info('Battery charged: resuming the job')
                if self.exploring:
                    self.set_state(EXPLORING)
                    self.next_frontier()
                else:
                    self.set_state(CLEANING)
                    self.next_lane()
        self.status_pub.publish(String(data=json.dumps({
            'state': self.state,
            'phase': self.phase if self.state in (CLEANING, EXPLORING, RETURNING) else '',
            'lane': min(self.idx + 1, len(self.segments)),
            'lanes': len(self.segments),
            'lanes_done': self.seg_state.count(DONE),
            'lanes_skipped': self.seg_state.count(SKIPPED),
            'coverage_pct': round(self.coverage, 1),
            'battery_pct': None if self.battery is None else round(self.battery, 1),
            'bumps': self.bumps,
            'frontiers_left': self.frontiers_left if self.state == EXPLORING else None,
        })))

    def tick_explore(self):
        if self.phase == 'wait':                 # no pose at the start: try again
            self.next_frontier()
            return
        if self.phase != 'explore' or self.goal_handle is None or self.target is None:
            return
        if self.now() - self.transit_t > self.param('explore_timeout'):
            self.get_logger().warn(f'Exploring: frontier #{self.explore_goals} timed out')
            self.cancel_goal()
            self.on_explore_done(GoalStatus.STATUS_ABORTED)
            return
        # the lidar usually sees past the frontier long before the robot gets there:
        # once it is gone, go for the next one straight away
        grid, res, origin = self.map_arrays()
        if not frontier_near(grid, res, origin, self.target.x, self.target.y, 0.5):
            self.get_logger().info(f'Exploring: frontier #{self.explore_goals} is mapped now')
            self.cancel_goal()
            self.fail_streak = 0
            self.next_frontier()

    # ================= helpers =================
    def param(self, name):
        return self.get_parameter(name).value

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def battery_str(self):
        return 'unknown' if self.battery is None else f'{self.battery:.0f}%'

    def set_state(self, state):
        if state != self.state:
            self.get_logger().info(f'State {self.state} -> {state}')
            self.state = state

    def set_tool(self, on):
        self.tool_pub.publish(Bool(data=on))

    def set_speed_limit(self, mps):
        msg = SpeedLimit()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.percentage = False
        msg.speed_limit = float(mps)    # 0 = no limit
        self.speed_pub.publish(msg)

    def mark(self, st):
        if self.idx < len(self.seg_state):
            self.seg_state[self.idx] = st
            self.publish_markers()

    def pose(self, x, y, yaw):
        p = PoseStamped()
        p.header.frame_id = self.param('map_frame')
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x = float(x)
        p.pose.position.y = float(y)
        p.pose.orientation.z = math.sin(yaw / 2.0)
        p.pose.orientation.w = math.cos(yaw / 2.0)
        return p

    def robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.param('map_frame'), self.param('base_frame'),
                                                rclpy.time.Time())
        except TransformException:
            return None
        return t.transform.translation.x, t.transform.translation.y

    # ---------- actions ----------
    def send(self, client, goal, on_done):
        """Send a goal; on_done(status) runs unless the goal was superseded/cancelled by us."""
        self.goal_seq += 1
        seq = self.goal_seq
        pend = self.cancelling
        if pend is not None and pend[0] is client and not pend[1].done():
            # a goal of this server was just cancelled. Sent right away, the new goal can be
            # hit by that cancel inside the server (bt_navigator cancelled the dock goal sent
            # while the lane transit was being cancelled): wait until the old goal is over
            sent = []

            def go(*_):
                if not sent and seq == self.goal_seq:
                    sent.append(True)
                    timer.cancel()
                    self.dispatch(seq, client, goal, on_done)
            timer = self.create_timer(3.0, go)          # in case no result ever comes
            pend[1].add_done_callback(go)
            return
        self.dispatch(seq, client, goal, on_done)

    def dispatch(self, seq, client, goal, on_done):
        if not client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error(f'Action server {client._action_name} not available')
            self.set_state(ERROR)
            return

        def accepted(fut):
            handle = fut.result()
            if seq != self.goal_seq:          # cancelled while waiting for acceptance
                if handle.accepted:
                    handle.cancel_goal_async()
                return
            if not handle.accepted:
                on_done(GoalStatus.STATUS_ABORTED)
                return
            self.goal_handle = handle
            self.goal_client = client
            self.goal_result = handle.get_result_async()
            self.goal_result.add_done_callback(finished)

        def finished(fut):
            if seq != self.goal_seq:
                return
            self.goal_handle = None
            on_done(fut.result().status)

        client.send_goal_async(goal).add_done_callback(accepted)

    def cancel_goal(self):
        self.goal_seq += 1          # makes pending callbacks stale
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.cancelling = (self.goal_client, self.goal_result)
            self.goal_handle = None

    # ---------- RViz ----------
    def publish_markers(self):
        colors = {PENDING: (0.2, 0.5, 1.0, 0.8), DONE: (0.1, 0.8, 0.2, 0.9),
                  SKIPPED: (1.0, 0.2, 0.2, 0.9)}
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        for k, (st, rgba) in enumerate(colors.items()):
            m = Marker()
            m.header.frame_id = self.param('map_frame')
            m.ns, m.id, m.type = 'lanes', k, Marker.LINE_LIST
            m.scale.x = 0.05
            m.color = ColorRGBA(r=rgba[0], g=rgba[1], b=rgba[2], a=rgba[3])
            m.pose.orientation.w = 1.0
            for seg, s in zip(self.segments, self.seg_state):
                if s == st:
                    m.points.append(Point(x=seg.x0, y=seg.y0, z=0.02))
                    m.points.append(Point(x=seg.x1, y=seg.y1, z=0.02))
            if m.points:
                arr.markers.append(m)
        self.marker_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = CleaningManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.cancel_goal()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

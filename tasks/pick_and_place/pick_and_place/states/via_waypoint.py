"""Drive past the safe waypoint (config pick_and_place.waypoint.pose) on the way to the goal without
stopping there: head for the waypoint and, once within pick_and_place.waypoint.switch metres of it
(default 0.3, read every time; 0 = stop there as before), carry on to the final goal. The next state
then drives to the same goal, which the robot is already at. Skipped when
pick_and_place.waypoint.enable is false (read every time)."""
import math
import time

import yasmin
import yasmin_ros

from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion
from std_msgs.msg import Header
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

WAYPOINT = "pick_and_place.waypoint.pose"


class ViaWaypoint(yasmin.State):
    def __init__(self, goal_param=None, goal_key=None, twin=False, at_start=False):
        """goal_param: config pose of the final goal (e.g. pick_and_place.table.pose);
        goal_key: blackboard key holding it instead (e.g. "location").
        twin=True: instead of the configured waypoint, use a stop straight behind the goal
        (pick_and_place.waypoint.twin_distance m, facing the same way as the goal), so the robot
        drives straight onto the goal already facing it. twin_distance 0 = no twin.
        at_start=True: the first drive to the table; skipped unless pick_and_place.waypoint.at_start
        is true (default false: the robot starts near the table and drives straight there)."""
        super().__init__(outcomes=["succeeded", "failed"])
        self._goal_param, self._goal_key, self._twin = goal_param, goal_key, twin
        self._at_start = at_start
        if goal_key:
            self.add_input_key(goal_key)
        self._nav = BasicNavigator()

    @staticmethod
    def _param(name, default):
        try:
            v = yasmin_ros.logger_node.get_parameter(name).value
            return default if v is None else v
        except Exception:
            return default

    @staticmethod
    def _param_pose(name):
        g = lambda k: float(yasmin_ros.logger_node.get_parameter(f"{name}.{k}").value)
        return Pose(position=Point(x=g("position.x"), y=g("position.y"), z=0.0),
                    orientation=Quaternion(x=0.0, y=0.0, z=g("orientation.z"), w=g("orientation.w")))

    @staticmethod
    def _stamped(pose):
        return PoseStamped(pose=pose, header=Header(frame_id="map"))

    def _wait(self):
        while not self._nav.isTaskComplete():
            time.sleep(0.05)
        return self._nav.getResult() == TaskResult.SUCCEEDED

    def _twin_of(self, goal):
        """The goal moved back twin_distance m along the way it faces, facing the same way."""
        d = float(self._param("pick_and_place.waypoint.twin_distance", 0.7))
        if goal is None or d <= 0.0:
            return None
        q = goal.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return Pose(position=Point(x=goal.position.x - d * math.cos(yaw),
                                   y=goal.position.y - d * math.sin(yaw), z=0.0),
                    orientation=Quaternion(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2)))

    def _goal(self, blackboard):
        try:
            if self._goal_key:
                return blackboard[self._goal_key]
            if self._goal_param:
                return self._param_pose(self._goal_param)
        except Exception as e:
            yasmin.YASMIN_LOG_WARN(f"via waypoint: no goal pose ({e})")
        return None

    def execute(self, blackboard) -> str:
        if not bool(self._param("pick_and_place.waypoint.enable", True)):
            yasmin.YASMIN_LOG_INFO("waypoint off: driving straight to the goal")
            return "succeeded"
        if self._at_start and not bool(self._param("pick_and_place.waypoint.at_start", False)):
            yasmin.YASMIN_LOG_INFO("start: straight to the table, no waypoint (waypoint.at_start is false)")
            return "succeeded"
        if self._twin:
            via, goal = self._twin_of(self._goal(blackboard)), None   # then the next state drives on
            if via is None:
                return "succeeded"
            yasmin.YASMIN_LOG_INFO("twin waypoint: lining up straight behind the table spot")
        else:
            try:
                via = self._param_pose(WAYPOINT)
            except Exception as e:
                yasmin.YASMIN_LOG_WARN(f"via waypoint: no waypoint in the config ({e}); driving straight")
                return "succeeded"
            goal = self._goal(blackboard)
        if goal is not None:   # arrive facing the next goal, so it doesn't spin round at the waypoint
            yaw = math.atan2(goal.position.y - via.position.y, goal.position.x - via.position.x)
            via.orientation = Quaternion(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))
        switch = float(self._param("pick_and_place.waypoint.switch", 0.3))
        self._nav.goToPose(self._stamped(via))
        if goal is None or switch <= 0.0:
            yasmin.YASMIN_LOG_INFO("driving to the safe waypoint and stopping there")
            return "succeeded" if self._wait() else "failed"
        yasmin.YASMIN_LOG_INFO(f"heading for the safe waypoint, carrying on {switch:.2f} m before it")
        while not self._nav.isTaskComplete():
            fb = self._nav.getFeedback()
            if fb is not None:
                p = fb.current_pose.pose.position
                if math.hypot(p.x - via.position.x, p.y - via.position.y) < switch:
                    break
            time.sleep(0.05)
        else:   # finished before getting that close: only go on if it got there
            if self._nav.getResult() != TaskResult.SUCCEEDED:
                yasmin.YASMIN_LOG_WARN("could not reach the safe waypoint")
                return "failed"
        yasmin.YASMIN_LOG_INFO("passing the safe waypoint, on to the goal")
        self._nav.goToPose(self._stamped(goal))
        return "succeeded" if self._wait() else "failed"

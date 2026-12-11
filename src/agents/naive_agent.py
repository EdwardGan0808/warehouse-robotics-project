
# @date : 2018-07
# @author : xiaoyu.ge@dorabot.com
# @brief : Implementation of an agent using naive strategy

from agents.agent import *
from agents.agent_state_machine import AgentState

from geometry import Point, Vector, compute_direction
from global_planners.layered_astar_planner import LayeredAStar
from representation.gridmap_a import GridmapWithNeighbors

from random import *
from collections import deque

import pprint
import time


# ============================================================
# Experiment Configuration
# ============================================================

# True  : Dynamic Replanning ON
# False : Dynamic Replanning OFF
#
# When OFF:
# - Normal task assignment planning remains enabled.
# - LayeredAStar remains enabled.
# - RVOPlanner remains enabled.
# - Only observe_path-based dynamic replanning is disabled.

ENABLE_DYNAMIC_REPLANNING = True
# ENABLE_DYNAMIC_REPLANNING = False

class NaiveAgent(Agent):

    def plan(self):
        """
        Planning is already performed inside observe()
        for this NaiveAgent implementation.
        """
        pass

    def act(self):
        pass

    def observe(self, observe):

        # ====================================================
        # 1. Update localization and observations
        # ====================================================

        localization = self.perception_module.localization()

        self.position = Point(
            localization[0],
            localization[1]
        )

        self.angle = localization[2]
        self.pose = localization
        self.ray_length_list = observe

        self.potential_collision = False
        self.server_command = None

        # Reset every simulation step.
        # Prevent stale replanning signals from previous frames.
        self.replan = False

        # ====================================================
        # 2. Dynamic Replanning Detection
        # ====================================================

        if (
            ENABLE_DYNAMIC_REPLANNING
            and len(self.sequence_of_poses) > 0
            and isinstance(self.global_planner, LayeredAStar)
        ):

            # Print once per agent
            if not getattr(
                self,
                "_debug_replan_logged",
                False
            ):

                print(
                    f"[DEBUG] Agent {self.id}: "
                    "entered LayeredAStar observe_path"
                )

                self._debug_replan_logged = True

            # Check whether current path is blocked
            replan_result = self.global_planner.observe_path(
                self.static_environment,
                self.position,
                self.perception_module,
                self.sequence_of_poses
            )

            # Print first trigger per agent
            if replan_result:

                if not getattr(
                    self,
                    "_debug_replan_trigger_logged",
                    False
                ):

                    reason = getattr(
                        self.global_planner,
                        "last_replan_reason",
                        "unknown"
                    )

                    nearby = getattr(
                        self.global_planner,
                        "last_detected_agent_count",
                        -1
                    )

                    print(
                        f"[DEBUG] Agent {self.id}: "
                        f"replanning triggered | "
                        f"reason={reason} | "
                        f"nearby_agents={nearby}"
                    )

                    self._debug_replan_trigger_logged = True

            self.replan = bool(replan_result)

        # ====================================================
        # 3. State Transitions
        # ====================================================

        func = self.state_machine.next_state(self)
        func(self, self.server)

        # ====================================================
        # 4. Task Execution and Path Planning
        # ====================================================

        if self.has_destination():

            if (
                self.state_machine.arrive_at_destination(
                    self.position,
                    self.destination_location
                ) == False
                or self.goal_changed == True
                or self.replan == True
            ):

                goal_pose = self.task.destination_location

                # --------------------------------------------
                # 4.1 New task or dynamic replanning
                # --------------------------------------------

                if (
                    self.goal_changed == True
                    or self.replan == True
                ):

                    self.destination_location = (
                        self.task.destination_location
                    )

                    goal_pose = self.task.destination_location

                    if self.global_planner is not None:

                        # ------------------------------------
                        # 4.2 Initialize dynamic statistics
                        # ------------------------------------

                        if self.replan:

                            if not hasattr(
                                self,
                                "dynamic_replan_stats"
                            ):

                                self.dynamic_replan_stats = {
                                    "total": 0,
                                    "high_density": 0,
                                    "waypoint_blocked": 0,
                                    "unknown": 0,

                                    "successful_calls": 0,
                                    "failed_calls": 0,

                                    "planning_time_ms": 0.0,
                                    "max_planning_time_ms": 0.0
                                }

                            reason = getattr(
                                self.global_planner,
                                "last_replan_reason",
                                "unknown"
                            )

                            stats = self.dynamic_replan_stats

                            stats["total"] += 1

                            if reason in (
                                "high_density",
                                "waypoint_blocked"
                            ):

                                stats[reason] += 1

                            else:

                                stats["unknown"] += 1

                        # ------------------------------------
                        # 4.3 Measure actual planning time
                        # ------------------------------------

                        is_dynamic_replan = bool(self.replan)

                        if is_dynamic_replan:

                            planning_start = time.perf_counter()

                        # Execute global planner
                        temp_sequence_of_poses = (
                            self.global_planner.compute_path(
                                self.position,
                                self.destination_location,
                                self.static_environment,
                                self.perception_module
                            )
                        )

                        # ------------------------------------
                        # 4.4 Record planning statistics
                        # ------------------------------------

                        if is_dynamic_replan:

                            planning_time_ms = (
                                time.perf_counter()
                                - planning_start
                            ) * 1000.0

                            stats = self.dynamic_replan_stats

                            stats["planning_time_ms"] += (
                                planning_time_ms
                            )

                            stats["max_planning_time_ms"] = max(
                                stats["max_planning_time_ms"],
                                planning_time_ms
                            )

                            if temp_sequence_of_poses is None:

                                stats["failed_calls"] += 1

                            else:

                                stats["successful_calls"] += 1

                        # ------------------------------------
                        # 4.5 Update global path
                        # ------------------------------------

                        if temp_sequence_of_poses is not None:

                            self.sequence_of_poses = (
                                temp_sequence_of_poses
                            )

                        else:

                            self.sequence_of_poses = deque(
                                [goal_pose]
                            )

                    else:

                        self.sequence_of_poses = deque(
                            [goal_pose]
                        )

                    self.goal_changed = False

                # --------------------------------------------
                # 4.6 Ensure next waypoint exists
                # --------------------------------------------

                if len(self.sequence_of_poses) == 0:

                    self.sequence_of_poses = deque(
                        [goal_pose]
                    )

                    return

                # --------------------------------------------
                # 4.7 Local Planner
                # --------------------------------------------

                if (
                    self.position.distance(
                        self.destination_location
                    ) < min(self.ray_length_list)
                ):

                    self.current_local_planner = (
                        self.local_planner[0]
                    )

                else:

                    index = randrange(0, 2)

                    self.current_local_planner = (
                        self.local_planner[0]
                    )

                # --------------------------------------------
                # 4.8 Compute local velocity
                # --------------------------------------------

                act = self.current_local_planner.compute_plan(
                    self.position,
                    self.linear_velocity,
                    self.static_environment,
                    self.perception_module,
                    self.sequence_of_poses
                )

                self.linear_velocity = act

            else:

                # --------------------------------------------
                # 4.9 Destination reached
                # --------------------------------------------

                if self.state == AgentState.CRUISE:

                    self.go_internal_stations()

                else:

                    self.internal_stations = []
                    self.stop()

        else:

            # No destination
            self.stop()

    # ========================================================
    # Internal Station Handling
    # ========================================================

    def go_internal_stations(self):

        if len(self.internal_stations) > 0:

            next_goal = self.internal_stations.pop(0)

            self.task.destination_location = next_goal

            self.destination_location = next_goal

            self.goal_changed = True

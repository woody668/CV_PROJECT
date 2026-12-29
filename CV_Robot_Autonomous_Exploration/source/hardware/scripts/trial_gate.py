"""Track trial state and stop feedback. The robot_control node sends motion permits directly to the chassis."""
import math


class Gate:
    def __init__(self):
        self.session = self.mode = self.bound = ""
        self.mode_at = self.feedback_at = None
        self.still_since = None
        self.linear = self.angular = None
        self.failure = ""
        self.planning = False
        self.requested = False
        self.finished = False
        self.started = None
        self.proximity_hold = False
        self.clear_scans = 0
        self.recovering = False
        self.link_lost_at = None
        self.elapsed_before_recovery = 0.0
        self.finish_count = 0
        self.replanning_hold = False
        self.tare_path_valid = False
        self.adev_path_valid = False
        self.bad_path_count = 0

    def session_lost(self, now):
        """Pause safely for a transient chassis link loss."""
        if self.started is not None:
            self.elapsed_before_recovery += max(0.0, now - self.started)
        self.recovering = True
        self.link_lost_at = now
        self.session = ""
        self.bound = ""
        self.requested = False
        self.started = None
        self.replanning_hold = True
        self.tare_path_valid = False
        self.adev_path_valid = False

    def session_restored(self, session):
        """Accept a new chassis session and wait for a fresh resume handshake."""
        self.session = session
        self.bound = ""
        self.requested = False
        self.started = None
        self.recovering = True
        self.replanning_hold = True
        self.tare_path_valid = False
        self.adev_path_valid = False

    def resume_result(self, reply):
        if reply.ok:
            return
        # Retry only an explicit startup refusal in standby after the next valid plan.
        # Never retry interruptions, manual stops or ambiguous responses.
        if (self.started is None and reply.mode == "standby" and reply.error in
                ("odometry_unavailable", "managed_planner_required", "no_fresh_tare_waypoint")):
            self.planning = False
            self.requested = False
        else:
            self.failure = "resume: " + reply.error

    def proximity(self, distance):
        if distance is not None:
            self.proximity_hold = True
            self.clear_scans = 0
        elif self.proximity_hold:
            self.clear_scans += 1
            if self.clear_scans >= 5:
                self.proximity_hold = False

    def has_feedback(self, now):
        return self.feedback_at is not None and now - self.feedback_at < 0.5

    def feedback(self, twist, now):
        if not isinstance(twist, dict) or not all(type(twist.get(k)) in (int, float) for k in ("linear", "angular")):
            self.linear = self.angular = None
            self.still_since = None
            self.failure = "PoseSpeed Missing speed feedback"
            return
        linear, angular = twist["linear"], twist["angular"]
        if not all(math.isfinite(value) for value in (linear, angular)):
            self.linear = self.angular = None
            self.still_since = None
            self.failure = "PoseSpeed Invalid speed feedback"
            return
        self.linear, self.angular = linear, angular
        still = abs(linear) <= 0.02 and abs(angular) <= 0.02
        if not still:
            self.still_since = None
        elif self.still_since is None or not self.has_feedback(now):
            self.still_since = now
        self.feedback_at = now

    def stationary(self, now):
        # Measure standstill between feedback timestamps. Exclude the gap after the last sample.
        return (self.still_since is not None and self.has_feedback(now)
                and self.feedback_at - self.still_since >= 0.4)

    @property
    def braking(self):
        return (self.started is None or self.mode != "auto" or self.finished
                or bool(self.failure) or self.proximity_hold or self.recovering
                or not self.session or self.replanning_hold)

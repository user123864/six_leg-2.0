"""Operator stop latch. Releasing permission never arms a motor or resumes commands."""


def single_motor_allows_reset(seen, status, age):
    if not seen:
        return True
    return isinstance(status, dict) and 0 <= age <= .25 and \
        status.get("backend") == "single_motor_v1" and status.get("active") is False and \
        status.get("disable_confirmed") is True


class SoftwareStopLatch:
    def __init__(self):
        self.stopped = True
        self.reason = "startup_requires_reset"
        self.generation = 0

    def stop(self, reason="operator_stop"):
        if not self.stopped or self.reason != reason:
            self.generation += 1
        self.stopped = True
        self.reason = reason

    def reset(self, exclusive_source, commands_quiet=True):
        if not exclusive_source:
            self.stop("multiple_estop_sources")
            return False
        if not commands_quiet:
            self.stop("stop_motion_session_before_reset")
            return False
        self.stopped = False
        self.reason = "operator_reset_no_automatic_resume"
        self.generation += 1
        return True

    def snapshot(self):
        return {"mode": "software_only", "estop": self.stopped,
                "reason": self.reason, "generation": self.generation,
                "motor_disable_confirmed": None, "automatic_resume": False}

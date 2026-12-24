"""
Signal Logger and Hoot Replay setup.

Signal logging is started as soon as the robot program creates its
objects so the hoot log captures Driver Station, joystick, and
timestamp inputs from the start of the program, not only after the
robot is enabled. The swerve telemetry already writes custom drive
state signals into the same log.

To replay a log in simulation, point the HOOT_REPLAY_FILE
environment variable at a hoot file before starting the robot
program, for example:

    HOOT_REPLAY_FILE=logs/example.hoot

The log must contain a Pro licensed device. During replay the
status signals play back automatically, and the registered
timestamp, Driver Station, and joystick inputs are fetched from
the log instead of the real Driver Station. Turn off the Driver
Station in the simulation GUI so joystick playback is not
overwritten by live input.
"""

import os
from collections.abc import Mapping

REPLAY_LOG_ENV_VAR = "HOOT_REPLAY_FILE"


def replay_log_path(environ: Mapping[str, str] | None = None) -> str | None:
    """Return the hoot log to replay, or None for normal operation."""
    if environ is None:
        environ = os.environ
    path = environ.get(REPLAY_LOG_ENV_VAR, "").strip()
    return path or None


class LoggingReplay:
    """Owns the Hoot Replay objects for the life of the program."""

    def __init__(self, hoot_replay, auto_replay):
        self.hoot_replay = hoot_replay
        self.auto_replay = auto_replay

    def update(self) -> None:
        """
        Log the registered inputs, or fetch them from the log
        during replay. Call this at the start of robot_periodic,
        before any component reads Driver Station or joystick data.
        """
        self.auto_replay.update()


def setup_logging_and_replay(
    environ: Mapping[str, str] | None = None,
) -> LoggingReplay:
    """
    Start Signal Logger and register the inputs Hoot Replay needs.

    This must run before any Phoenix device is constructed so a
    replay log is loaded first. In this robot program that means
    calling it at the top of create_objects, since the drivetrain
    devices are built later in the swerve component setup.
    """
    from phoenix6 import SignalLogger
    from phoenix6.hoot_auto_replay import HootAutoReplay
    from phoenix6.hoot_replay import HootReplay

    hoot_replay = None
    path = replay_log_path(environ)
    if path is not None:
        hoot_replay = HootReplay(path)
        if not hoot_replay.status.is_ok():
            print(f"Hoot Replay log {path} loaded with status {hoot_replay.status}")

    # HootAutoReplay only logs its inputs while Signal Logger is
    # running, and start is ignored during replay where logging
    # always runs, so this is safe in both modes.
    status = SignalLogger.start()
    if not status.is_ok():
        print(f"Signal Logger failed to start: {status}")

    auto_replay = (
        HootAutoReplay()
        .with_timestamp_replay()
        .with_driver_station_replay()
        .with_joystick_replay()
    )

    return LoggingReplay(hoot_replay, auto_replay)

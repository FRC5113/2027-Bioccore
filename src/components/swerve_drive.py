import math

from commands2 import Subsystem
from commands2.sysid import SysIdRoutine
from magicbot import feedback, will_reset_to
from phoenix6 import AlertableCollection, SignalLogger, hardware, swerve, units
from phoenix6.swerve import requests
from wpilib import Field2d, RobotController
from wpilib.sysid import SysIdRoutineLog
from wpimath import ChassisVelocities, Pose2d, Rotation2d

from components.swerve_telemetry import Telemetry
from generated.tuner_constants import TunerConstants
from lemonlib.smart import SmartProfile
from lemonlib.util import Alert, AlertType, MagicSysIdRoutine, is_red


class SwerveDrive:  # (Sendable):
    """
    Swerve drive using the Phoenix 6 Swerve API (SwerveDrivetrain).
    """

    max_speed: units.meters_per_second
    signal_logger: SignalLogger
    translation_profile: SmartProfile
    rotation_profile: SmartProfile

    field: Field2d

    stopped = will_reset_to(True)

    BLUE_ALLIANCE_PERSPECTIVE_ROTATION = Rotation2d.from_degrees(
        0
    )  # Blue alliance sees forward as 0 degrees (toward red alliance wall)
    RED_ALLIANCE_PERSPECTIVE_ROTATION = Rotation2d.from_degrees(
        180
    )  # Red alliance sees forward as 180 degrees (toward blue alliance wall)

    """
    INITIALIZATION
    """

    def setup(self) -> None:
        self.telemetry = Telemetry(self.max_speed, self.signal_logger)

        self.on_red_alliance = is_red()

        # Build the Phoenix 6 SwerveDrivetrain — it creates all hardware internally
        self.phoenix_swerve = swerve.SwerveDrivetrain(
            hardware.TalonFX,
            hardware.TalonFX,
            hardware.CANcoder,
            TunerConstants.drivetrain_constants,
            [
                TunerConstants.front_left,
                TunerConstants.front_right,
                TunerConstants.back_left,
                TunerConstants.back_right,
            ],
        )

        self.pigeon = self.phoenix_swerve.pigeon2

        self.pigeon_alert = Alert(
            "Pigeon heading has been reset.", AlertType.INFO, timeout=3.0
        )

        # Alerts for all the devices on the drivetrain
        self.device_alerts = AlertableCollection("Swerve")

        # Keep track if we've ever applied the operator perspective before or not
        self.has_applied_operator_perspective = False

        self.state = self.phoenix_swerve.get_state_copy()

        self.pending_request = requests.Idle()

        self.phoenix_swerve.register_telemetry(
            lambda state: self.telemetry.telemeterize(state)
        )

        self._register_alerts()

        self._initialise_pose()

    def on_enable(self) -> None:
        self.state = self.phoenix_swerve.get_state_copy()
        self.field.set_robot_pose(self.state.pose)

    def _initialise_pose(self) -> None:
        self.set_pose(Pose2d())
        self.phoenix_swerve.set_operator_forward_direction(
            Rotation2d.from_degrees(180) if self.on_red_alliance else Rotation2d()
        )

    def update_alliance(self) -> None:
        # Check whether our alliance has "changed"
        # If so, it means we have an update from the FMS and need to re-init the odom
        if is_red() != self.on_red_alliance:
            self.on_red_alliance = is_red()
            self._initialise_pose()

    """
    INFORMATIONAL METHODS
    """

    def get_module_states(
        self,
    ) -> swerve.SwerveDrivetrain.SwerveDriveState:
        """
        :returns: A list of `SwerveModuleState` objects for each swerve module.
        `rtype`: SwerveModuleState
        """
        return self.state

    @feedback
    def get_pose(self) -> Pose2d:
        """
        :returns: The estimated drivetrain pose from the swerve state.
        :rtype: Pose2d
        """
        return self.phoenix_swerve.get_state_copy().pose

    @feedback
    def get_velocity(self) -> ChassisVelocities:
        """
        :returns: The applied drivetrain chassis from the swerve state.
        :rtype: ChassisVelocities
        """

        return self.state.velocity

    @feedback
    def get_imu_rotation(self) -> Rotation2d:
        return self.pigeon.get_rotation2d()

    def get_rotation(self) -> Rotation2d:
        """Get the current heading of the robot."""
        return self.get_pose().rotation()

    def _register_alerts(self):
        # register alerts for all the devices in the drivetrain
        for module in self.phoenix_swerve.modules:
            self.device_alerts.with_alertable(module.drive_motor)
            self.device_alerts.with_alertable(module.steer_motor)
            self.device_alerts.with_alertable(module.encoder)
        self.device_alerts.with_alertable(self.pigeon)

    """
    CONTROL METHODS
    """

    def apply_control(self, control: requests.SwerveRequest) -> None:
        """
        Apply a swerve request to the drivetrain. This will be applied on the next call to execute().
        """
        self.stopped = False
        self.pending_request = control

    def add_vision_measurement(
        self,
        pose: Pose2d,
        timestamp: units.second,
        std_devs: tuple[float, float, float],
    ) -> None:
        """
        Adds a vision measurement to the Kalman Filter. This will correct the odometry pose estimate while still accounting for measurement noise.
        """
        self.phoenix_swerve.add_vision_measurement(pose, timestamp, std_devs)

    def set_operator_forward_direction(self, angle: Rotation2d):
        """
        If the robot is facing some other angle relative to the drivers forward direction.
        For example, if the robot is facing left, then pass in an angle of +90 degrees (counter-clockwise).
        """
        self.phoenix_swerve.set_operator_forward_direction(angle)

    def reset_heading_to_blue_origin(self) -> None:
        """
        When using a path planning library such as PathPlanner or Choreo, the paths often operate using the BlueAlliancePerspective
        Vision libraries similarly often operate using a BlueAlliancePerspective heading.
        """
        self.phoenix_swerve.reset_rotation(Rotation2d())

    def set_pose(self, pose: Pose2d) -> None:
        """
        When using a path planning library such as PathPlanner or Choreo, the paths often reset the robot’s pose at the start of the path.
        Vision libraries similarly often operate using a pose.
        """
        self.phoenix_swerve.reset_pose(pose)
        self.field.set_robot_pose(pose)

    def reset_yaw(self) -> None:
        """Sets pose to current pose but with a heading of forwards"""
        cur_pose = self.get_pose()
        self.set_pose(
            Pose2d(
                cur_pose.translation(),
                Rotation2d(math.pi if self.on_red_alliance else 0),
            )
        )

    """
    EXECUTE
    """

    def execute(self) -> None:
        """
        Requests the pending request to the swerve drivetrain every robot iteration.
        """
        self.update_alliance()

        if self.stopped:
            self.phoenix_swerve.set_control(requests.Idle())
            return

        self.phoenix_swerve.set_control(self.pending_request)

        self.state = self.phoenix_swerve.get_state_copy()

        self.device_alerts.report()

    def sim_periodic(self, tm_diff: units.second) -> None:
        self.phoenix_swerve.update_sim_state(
            tm_diff, RobotController.get_battery_voltage()
        )

        self.field.set_robot_pose(
            self.field.get_robot_pose().transform_by(
                self.get_velocity().to_twist2d(tm_diff).exp()
            )
        )


class SysIdSwerveRotation(MagicSysIdRoutine):
    swerve_drive: SwerveDrive
    signal_logger: SignalLogger

    def setup(self):
        _rotation_characterization = swerve.requests.SysIdSwerveRotation()
        self.setup_sysid(
            SysIdRoutine.Config(
                # This is in radians per second², but SysId only supports "volts per second"
                ramp_rate=math.pi / 6,
                # Use dynamic voltage of 7 V
                step_voltage=7.0,
                # Use default timeout (10 s)
                # Log state with SignalLogger class
                record_state=lambda state: (
                    self.signal_logger.write_string(
                        "SysIdSteer_State", SysIdRoutineLog.state_enum_to_string(state)
                    )
                    and None
                ),
            ),
            SysIdRoutine.Mechanism(
                lambda output: (
                    (  # noqa: SIM223 (cause its taken from ctre example so i trust it - RR)
                        # output is actually radians per second, but SysId only supports "volts"
                        self.swerve_drive.apply_control(
                            _rotation_characterization.with_rotational_rate(output)
                        ),
                        # also log the requested output for SysId
                        self.signal_logger.write_double("Rotational_Rate", output),
                    )
                    and None
                ),
                lambda log: None,
                Subsystem(),
            ),
        )


class SysIdSwerveTranslation(MagicSysIdRoutine):
    """SysId routine for characterizing translation. This is used to find PID gains for the drive motors."""

    swerve_drive: SwerveDrive

    signal_logger: SignalLogger

    def setup(self):
        self.setup_sysid(
            SysIdRoutine.Config(
                # Use default ramp rate (1 V/s) and timeout (10 s)
                # Reduce dynamic voltage to 4 V to prevent brownout
                step_voltage=4.0,
                # Log state with SignalLogger class
                record_state=lambda state: (
                    self.signal_logger.write_string(
                        "SysIdTranslation_State",
                        SysIdRoutineLog.state_enum_to_string(state),
                    )
                    and None
                ),
            ),
            SysIdRoutine.Mechanism(
                lambda volts: self.swerve_drive.apply_control(
                    swerve.requests.SysIdSwerveTranslation().with_volts(volts)
                ),
                lambda log: None,
                Subsystem(),
            ),
        )


class SysIdSwerveSteer(MagicSysIdRoutine):
    swerve_drive: SwerveDrive
    signal_logger: SignalLogger

    def setup(self):
        self.setup_sysid(
            SysIdRoutine.Config(
                # This is in radians per second², but SysId only supports "volts per second"
                ramp_rate=math.pi / 6,
                # Use dynamic voltage of 7 V
                step_voltage=7.0,
                # Use default timeout (10 s)
                # Log state with SignalLogger class
                record_state=lambda state: (
                    self.signal_logger.write_string(
                        "SysIdSteer_State", SysIdRoutineLog.state_enum_to_string(state)
                    )
                    and None
                ),
            ),
            SysIdRoutine.Mechanism(
                lambda volts: self.swerve_drive.apply_control(
                    swerve.requests.SysIdSwerveRotation().with_rotational_rate(volts)
                ),
                lambda log: None,
                Subsystem(),
                "Swerve Rotation",
            ),
        )

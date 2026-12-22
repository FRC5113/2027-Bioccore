import math
from typing import TYPE_CHECKING, Self, final

from phoenix6.status_code import StatusCode
from phoenix6.swerve.requests import (
    FieldCentric,
    ForwardPerspectiveValue,
    SwerveRequest,
    TargetDirectionPerspectiveValue,
)
from phoenix6.swerve.swerve_module import SwerveModule
from phoenix6.swerve.utility.geometry import Rotation2d
from phoenix6.swerve.utility.kinematics import Translation2d
from phoenix6.units import meters_per_second, radians_per_second

from lemonlib.smart import SmartProfile

if TYPE_CHECKING:
    from phoenix6.swerve.swerve_drivetrain import SwerveControlParameters


class ProfiledFieldCentricFacingAngle(SwerveRequest):
    """
    Drives the swerve drivetrain in a field-centric manner, maintaining a
    specified heading angle to ensure the robot is facing the desired direction

    When users use this request, they specify the direction the robot should
    travel oriented against the field, and the direction the robot should be facing.

    An example scenario is that the robot is oriented to the east, the VelocityX
    is +5 m/s, VelocityY is 0 m/s, and TargetDirection is 180 degrees.
    In this scenario, the robot would drive northward at 5 m/s and turn clockwise
    to a target of 180 degrees.

    This control request is especially useful for autonomous control, where the
    robot should be facing a changing direction throughout the motion.
    """

    def __init__(self):
        self.feedback_enabled = False
        self.velocity_x: meters_per_second = 0
        """
        The velocity in the X direction, in m/s. X is defined as forward according to
        WPILib convention, so this determines how fast to travel forward.
        """
        self.velocity_y: meters_per_second = 0
        """
        The velocity in the Y direction, in m/s. Y is defined as to the left according
        to WPILib convention, so this determines how fast to travel to the left.
        """
        self.target_direction: Rotation2d = Rotation2d()
        """
        The desired direction to face.
        0 Degrees is defined as in the direction of the X axis.
        As a result, a TargetDirection of 90 degrees will point along
        the Y axis, or to the left.
        """
        self.target_rate_feedforward: radians_per_second = 0
        """
        The rotational rate feedforward to add to the output of the heading
        controller, in radians per second. When using a motion profile for the
        target direction, this can be set to the current velocity reference of
        the profile.
        """
        self.deadband: meters_per_second = 0
        """
        The allowable deadband of the request, in m/s.
        """
        self.rotational_deadband: radians_per_second = 0
        """
        The rotational deadband of the request, in radians per second.
        """
        self.max_abs_rotational_rate: radians_per_second = 0
        """
        The maximum absolute rotational rate to allow, in radians per second.
        Setting this to 0 results in no cap to rotational rate.
        """
        self.center_of_rotation: Translation2d = Translation2d()
        """
        The center of rotation the robot should rotate around. This is (0,0) by default,
        which will rotate around the center of the robot.
        """
        self.drive_request_type: SwerveModule.DriveRequestType = (
            SwerveModule.DriveRequestType.OPEN_LOOP_VOLTAGE
        )
        """
        The type of control request to use for the drive motor.
        """
        self.steer_request_type: SwerveModule.SteerRequestType = (
            SwerveModule.SteerRequestType.POSITION
        )
        """
        The type of control request to use for the drive motor.
        """
        self.desaturate_wheel_velocities: bool = True
        """
        Whether to desaturate wheel velocities before applying. For more information, see
        the documentation of SwerveDriveKinematics.desaturate_wheel_velocities.
        """
        self.forward_perspective: ForwardPerspectiveValue = (
            ForwardPerspectiveValue.OPERATOR_PERSPECTIVE
        )
        """
        The perspective to use when determining which direction is forward.
        """
        self.target_direction_perspective: TargetDirectionPerspectiveValue = (
            TargetDirectionPerspectiveValue.USE_FORWARD_PERSPECTIVE
        )
        """
        The perspective to use when determining which direction is forward for the
        self.target_direction. This allows for the heading control to use a different
        perspective from the translation control.
        """
        self.heading_profile = SmartProfile(
            "Heading Controller",
            {
                "kP": 0.0,
                "kI": 0.0,
                "kD": 0.0,
                "kMaxV": 0.0,
                "kMaxA": 0.0,
                "kMinInput": -math.pi,
                "kMaxInput": math.pi,
            },
            self.feedback_enabled,
        )
        self.heading_controller = self.heading_profile.create_profiled_pid_controller(
            "Heading", self.feedback_enabled
        )
        """
        The PID controller used to maintain the desired heading.
        Users can specify the PID gains to change how aggressively to maintain
        heading.

        This PID controller operates on heading radians and outputs a target
        rotational rate in radians per second. Note that continuous input should
        be enabled on the range [-pi, pi].
        """

        self.__field_centric = FieldCentric()

    def apply(
        self,
        parameters: SwerveControlParameters,
        modules_to_apply: list[SwerveModule],
    ) -> StatusCode:
        angle_to_face = self.target_direction
        if (
            self.target_direction_perspective
            is TargetDirectionPerspectiveValue.USE_FORWARD_PERSPECTIVE
            and self.forward_perspective is ForwardPerspectiveValue.OPERATOR_PERSPECTIVE
        ):
            # If we're operator perspective, rotate the direction we want to face by the angle
            angle_to_face = angle_to_face.rotate_by(
                parameters.operator_forward_direction
            )

        to_apply_omega = (
            self.target_rate_feedforward
            + self.heading_controller.calculate(
                parameters.current_pose.rotation().radians(),
                angle_to_face.radians(),
            )
        )
        if self.max_abs_rotational_rate > 0.0:
            if to_apply_omega > self.max_abs_rotational_rate:
                to_apply_omega = self.max_abs_rotational_rate
            elif to_apply_omega < -self.max_abs_rotational_rate:
                to_apply_omega = -self.max_abs_rotational_rate

        return (
            self.__field_centric.with_velocity_x(self.velocity_x)
            .with_velocity_y(self.velocity_y)
            .with_rotational_rate(to_apply_omega)
            .with_deadband(self.deadband)
            .with_rotational_deadband(self.rotational_deadband)
            .with_center_of_rotation(self.center_of_rotation)
            .with_drive_request_type(self.drive_request_type)
            .with_steer_request_type(self.steer_request_type)
            .with_desaturate_wheel_velocities(self.desaturate_wheel_velocities)
            .with_forward_perspective(self.forward_perspective)
            .apply(parameters, modules_to_apply)
        )

    @final
    def with_heading_profile(self, profile: SmartProfile) -> Self:
        """
        Modifies the PID gains of the heading_controller parameter and returns itself.

        Sets the proportional, integral, and differential coefficients used to maintain
        the desired heading. Users can specify the PID gains to change how aggressively to
        maintain heading.

        This PID controller operates on heading radians and outputs a target
        rotational rate in radians per second.

        :param kp: The proportional coefficient; must be >= 0
        :type kp: float
        :param ki: The integral coefficient; must be >= 0
        :type ki: float
        :param kd: The differential coefficient; must be >= 0
        :type kd: float
        :returns: this object
        :rtype: FieldCentricFacingAngle
        """
        self.heading_profile = profile
        self.heading_controller = self.heading_profile.create_profiled_pid_controller(
            "Heading", self.feedback_enabled
        )
        return self

    @final
    def with_heading_pid(
        self, kp: float, ki: float, kd: float, kmaxv: float, kmaxa: float
    ) -> Self:
        """
        Modifies the PID gains of the heading_controller parameter and returns itself.

        Sets the proportional, integral, and differential coefficients used to maintain
        the desired heading. Users can specify the PID gains to change how aggressively to
        maintain heading.

        This PID controller operates on heading radians and outputs a target
        rotational rate in radians per second.

        :param kp: The proportional coefficient; must be >= 0
        :type kp: float
        :param ki: The integral coefficient; must be >= 0
        :type ki: float
        :param kd: The differential coefficient; must be >= 0
        :type kd: float
        :returns: this object
        :rtype: FieldCentricFacingAngle
        """
        self.heading_profile._set_gain("kP", kp)
        self.heading_profile._set_gain("kI", ki)
        self.heading_profile._set_gain("kD", kd)
        self.heading_profile._set_gain("kMaxV", kmaxv)
        self.heading_profile._set_gain("kMaxA", kmaxa)
        self.heading_controller = self.heading_profile.create_profiled_pid_controller(
            "Heading", self.feedback_enabled
        )
        return self

    @final
    def with_feedback_enabled(self, new_feedback_enabled: bool) -> Self:
        self.feedback_enabled = new_feedback_enabled
        return self

    @final
    def with_velocity_x(self, new_velocity_x: meters_per_second) -> Self:
        """
        Modifies the velocity_x parameter and returns itself.

        The velocity in the X direction, in m/s. X is defined as forward according to
        WPILib convention, so this determines how fast to travel forward.

        :param new_velocity_x: Parameter to modify
        :type new_velocity_x: meters_per_second
        :returns: this object
        :rtype: FieldCentricFacingAngle
        """

        self.velocity_x = new_velocity_x
        return self

    @final
    def with_velocity_y(self, new_velocity_y: meters_per_second) -> Self:
        """
        Modifies the velocity_y parameter and returns itself.

        The velocity in the Y direction, in m/s. Y is defined as to the left according
        to WPILib convention, so this determines how fast to travel to the left.

        :param new_velocity_y: Parameter to modify
        :type new_velocity_y: meters_per_second
        :returns: this object
        :rtype: FieldCentricFacingAngle
        """

        self.velocity_y = new_velocity_y
        return self

    @final
    def with_target_direction(self, new_target_direction: Rotation2d) -> Self:
        """
        Modifies the target_direction parameter and returns itself.

        The desired direction to face.
        0 Degrees is defined as in the direction of the X axis.
        As a result, a TargetDirection of 90 degrees will point along
        the Y axis, or to the left.

        :param new_target_direction: Parameter to modify
        :type new_target_direction: Rotation2d
        :returns: this object
        :rtype: FieldCentricFacingAngle
        """

        self.target_direction = new_target_direction
        return self

    @final
    def with_target_rate_feedforward(
        self, new_target_rate_feedforward: radians_per_second
    ) -> Self:
        """
        Modifies the target_rate_feedforward parameter and returns itself.

        The rotational rate feedforward to add to the output of the heading
        controller, in radians per second. When using a motion profile for the
        target direction, this can be set to the current velocity reference of
        the profile.

        :param new_target_rate_feedforward: Parameter to modify
        :type new_target_rate_feedforward: radians_per_second
        :returns: this object
        :rtype: FieldCentricFacingAngle
        """

        self.target_rate_feedforward = new_target_rate_feedforward
        return self

    @final
    def with_deadband(self, new_deadband: meters_per_second) -> Self:
        """
        Modifies the deadband parameter and returns itself.

        The allowable deadband of the request, in m/s.

        :param new_deadband: Parameter to modify
        :type new_deadband: meters_per_second
        :returns: this object
        :rtype: FieldCentricFacingAngle
        """

        self.deadband = new_deadband
        return self

    @final
    def with_rotational_deadband(
        self, new_rotational_deadband: radians_per_second
    ) -> Self:
        """
        Modifies the rotational_deadband parameter and returns itself.

        The rotational deadband of the request, in radians per second.

        :param new_rotational_deadband: Parameter to modify
        :type new_rotational_deadband: radians_per_second
        :returns: this object
        :rtype: FieldCentricFacingAngle
        """

        self.rotational_deadband = new_rotational_deadband
        return self

    @final
    def with_max_abs_rotational_rate(
        self, new_max_abs_rotational_rate: radians_per_second
    ) -> Self:
        """
        Modifies the max_abs_rotational_rate parameter and returns itself.

        The maximum absolute rotational rate to allow, in radians per second.
        Setting this to 0 results in no cap to rotational rate.

        :param new_max_abs_rotational_rate: Parameter to modify
        :type new_max_abs_rotational_rate: radians_per_second
        :returns: this object
        :rtype: FieldCentricFacingAngle
        """

        self.max_abs_rotational_rate = new_max_abs_rotational_rate
        return self

    @final
    def with_center_of_rotation(self, new_center_of_rotation: Translation2d) -> Self:
        """
        Modifies the center_of_rotation parameter and returns itself.

        The center of rotation the robot should rotate around. This is (0,0) by default,
        which will rotate around the center of the robot.

        :param new_center_of_rotation: Parameter to modify
        :type new_center_of_rotation: Translation2d
        :returns: this object
        :rtype: FieldCentricFacingAngle
        """

        self.center_of_rotation = new_center_of_rotation
        return self

    @final
    def with_drive_request_type(
        self, new_drive_request_type: SwerveModule.DriveRequestType
    ) -> Self:
        """
        Modifies the drive_request_type parameter and returns itself.

        The type of control request to use for the drive motor.

        :param new_drive_request_type: Parameter to modify
        :type new_drive_request_type: SwerveModule.DriveRequestType
        :returns: this object
        :rtype: FieldCentricFacingAngle
        """

        self.drive_request_type = new_drive_request_type
        return self

    @final
    def with_steer_request_type(
        self, new_steer_request_type: SwerveModule.SteerRequestType
    ) -> Self:
        """
        Modifies the steer_request_type parameter and returns itself.

        The type of control request to use for the drive motor.

        :param new_steer_request_type: Parameter to modify
        :type new_steer_request_type: SwerveModule.SteerRequestType
        :returns: this object
        :rtype: FieldCentricFacingAngle
        """

        self.steer_request_type = new_steer_request_type
        return self

    @final
    def with_desaturate_wheel_velocities(
        self, new_desaturate_wheel_velocities: bool
    ) -> Self:
        """
        Modifies the desaturate_wheel_velocities parameter and returns itself.

        Whether to desaturate wheel velocities before applying. For more information, see
        the documentation of SwerveDriveKinematics.desaturate_wheel_velocities.

        :param new_desaturate_wheel_velocities: Parameter to modify
        :type new_desaturate_wheel_velocities: bool
        :returns: this object
        :rtype: FieldCentricFacingAngle
        """

        self.desaturate_wheel_velocities = new_desaturate_wheel_velocities
        return self

    @final
    def with_forward_perspective(
        self, new_forward_perspective: ForwardPerspectiveValue
    ) -> Self:
        """
        Modifies the forward_perspective parameter and returns itself.

        The perspective to use when determining which direction is forward.

        :param new_forward_perspective: Parameter to modify
        :type new_forward_perspective: ForwardPerspectiveValue
        :returns: this object
        :rtype: FieldCentricFacingAngle
        """

        self.forward_perspective = new_forward_perspective
        return self

    @final
    def with_target_direction_perspective(
        self, new_target_direction_perspective: TargetDirectionPerspectiveValue
    ) -> Self:
        """
        Modifies the target_direction_perspective parameter and returns itself.

        The perspective to use when determining which direction is forward for the
        self.target_direction. This allows for the heading control to use a different
        perspective from the translation control.

        :param new_target_direction_perspective: Parameter to modify
        :type new_target_direction_perspective: TargetDirectionPerspectiveValue
        :returns: this object
        :rtype: FieldCentricFacingAngle
        """

        self.target_direction_perspective = new_target_direction_perspective
        return self

from components.swerve_drive import SwerveDrive
from lemonlib.vision import LemonCamera


class Vision:
    swerve_drive: SwerveDrive

    front_left_camera: LemonCamera
    front_right_camera: LemonCamera
    back_left_camera: LemonCamera
    back_right_camera: LemonCamera

    def setup(self):
        self.cameras = [
            self.front_left_camera,
            self.front_right_camera,
            self.back_left_camera,
            self.back_right_camera,
        ]

    def execute(self):
        swerve_state = self.swerve_drive.state

        add_vision_est = self.swerve_drive.add_vision_measurement

        for cam in self.cameras:
            # might not use but needed to update the camera
            latest_results = cam.get_latest_results()

            pose_ests = cam.estimate_multi_tag_pose(swerve_state.pose)

            # use all of the queued up vision estimates not just latest
            for pose, ts, std_devs in zip(
                pose_ests.poses,
                pose_ests.timestamps,
                pose_ests.stdevs,
            ):
                add_vision_est(pose, ts, std_devs)

            # adds heading data for camera to use if only one tag is present to get the best possible estimate
            cam.add_heading_data(swerve_state.timestamp, swerve_state.raw_heading)

import logging
from threading import Event, Thread
import time
from typing import Optional

from .custom_types.index import LegPosition, RobotDogState, MotionCommand, BehaviorState
from .hardware.Motor import Motor
from .LidarController import LidarController
from .LegController import LegController
from .GyroController import GyroController
from .CameraController import CameraController
from .MovementExecutor import MovementExecutor
from .StateManager import StateManager
from .hardware.uwb_360 import UwbReader
import numpy as np

from src.utils.ConfigHelper import ConfigHelper

logger = logging.getLogger(__name__)

class Robotdog:
    robotdog_config = ConfigHelper.get_section("robotdog_parameters")
    movement_config = ConfigHelper.get_section("movement_parameters")
    legs_config = ConfigHelper.get_section("motors_legs")

    def __init__(self) -> None:
        def _uwb_default_device():
            return None

        # UWB reader will be created when requested; device can be supplied later
        self.uwb_reader: UwbReader | None = None
        self.uwb_thread: Thread | None = None
        self.uwb_stop_event: Event = Event()
        self.uwb_last_was_action: bool = False
        self.legs: dict[LegPosition, LegController] = {
            LegPosition.FL: LegController(Motor.FL_SHOULDER, Motor.FL_ELBOW, Motor.FL_HIP,
                FB_is_opposited=self.legs_config.getboolean("FB_FL_is_opposited", fallback=False),
                LR_is_opposited=self.legs_config.getboolean("LR_FL_is_opposited", fallback=False),
            ),
            LegPosition.FR: LegController(Motor.FR_SHOULDER, Motor.FR_ELBOW, Motor.FR_HIP,
                FB_is_opposited=self.legs_config.getboolean("FB_FR_is_opposited", fallback=True),
                LR_is_opposited=self.legs_config.getboolean("LR_FR_is_opposited", fallback=False),
            ),
            LegPosition.BL: LegController(Motor.BL_SHOULDER, Motor.BL_ELBOW, Motor.BL_HIP,
                FB_is_opposited=self.legs_config.getboolean("FB_BL_is_opposited", fallback=False),
                LR_is_opposited=self.legs_config.getboolean("LR_BL_is_opposited", fallback=True),
            ),
            LegPosition.BR: LegController(Motor.BR_SHOULDER, Motor.BR_ELBOW, Motor.BR_HIP,
                FB_is_opposited=self.legs_config.getboolean("FB_BR_is_opposited", fallback=True),
                LR_is_opposited=self.legs_config.getboolean("LR_BR_is_opposited", fallback=True),
            ),
        }
        init_state = RobotDogState()
        init_state.delay_time = self.movement_config.getfloat("delay_time", fallback=0.01)
    
        self.state_manager = StateManager(init_state)
        self.gyro_event = Event()

        self.gyro_controller = None
        self.camera_controller = CameraController()
        print(self.camera_controller)
        self.lidar_controller = LidarController()
        self.movement_executor = MovementExecutor(self.state_manager, self.legs, self.gyro_controller, self.gyro_event)
        self.uwb_device: str | None = None
        self.uwb_baud: int = 115200

        # start background listen thread immediately; it will wait for a configured device
        self.uwb_stop_event.clear()
        self.uwb_thread = Thread(target=self._uwb_listen_loop, name="uwb-listen", daemon=True)
        self.uwb_thread.start()
        logger.info("[Robotdog] UWB listen thread started (waiting for device)")
        
    def run(self, command: Optional[MotionCommand] = None):
        if command is None:
            return
        self.state_manager.update_state_by_motion_command(command)
        self.movement_executor.run()


    def activate_gyroscope(self):
        if not self.gyro_event.is_set():
            self.gyro_event.set()
            logger.info("[Robotdog] Gyroscope activated.")
        else:
            logger.info("[Robotdog] Gyroscope already activated!")

    def deactivate_gyroscope(self):
        if self.gyro_event.is_set():
            self.gyro_event.clear()
            logger.info("[Robotdog] Gyroscope deactivated.")
        else:
            logger.info("[Robotdog] Gyroscope not activated!")

    def start_camera(self):
        """Start the camera."""
        self.camera_controller.start_camera()
        logger.info("[Robotdog] Camera started.")

    def configure_uwb(self, device: str | None, baud: int = 115200) -> None:
        """Configure the UWB reader device path. Call `start_uwb()` to open."""
        self.uwb_device = device
        self.uwb_baud = baud
        logger.info("[Robotdog] UWB configured: %s @ %d", device, baud)

    def start_uwb(self) -> None:
        """Instantiate and open the UWB reader. Device must be configured."""
        if self.uwb_reader and getattr(self.uwb_reader, 'ser', None):
            logger.info("[Robotdog] UWB reader already started.")
            return
        if not self.uwb_device:
            logger.warning("[Robotdog] UWB device not configured; call configure_uwb() first.")
            return
        self.uwb_reader = UwbReader(device=self.uwb_device, baud=self.uwb_baud)
        try:
            self.uwb_reader.open()
            logger.info("[Robotdog] UWB reader started on %s", self.uwb_device)
        except Exception as e:
            logger.exception("[Robotdog] Failed to open UWB device: %s", e)
            return

        # start background listen thread
        if self.uwb_thread and self.uwb_thread.is_alive():
            logger.info("[Robotdog] UWB listen thread already running")
            return
        self.uwb_stop_event.clear()
        self.uwb_thread = Thread(target=self._uwb_listen_loop, name="uwb-listen", daemon=True)
        self.uwb_thread.start()
        logger.info("[Robotdog] UWB listen thread started")

    def stop_uwb(self) -> None:
        # stop listen thread first
        if self.uwb_thread and self.uwb_thread.is_alive():
            self.uwb_stop_event.set()
            self.uwb_thread.join(timeout=2.0)
            self.uwb_thread = None
        # close reader
        if self.uwb_reader:
            try:
                self.uwb_reader.close()
            except Exception:
                pass
            self.uwb_reader = None
            logger.info("[Robotdog] UWB reader stopped.")

    def poll_uwb_move_once(self, speed_level: float = 0.5, timeout: float = 1.0) -> None:
        """Poll UWB for 1s, compute direction, and send a Movement `MotionCommand`.

        - Collects samples for up to `timeout` seconds (default 1.0).
        - Trims extremes and averages per `UwbReader.get_azimuth_once`.
        - Maps averaged azimuth to 'Forward' (|az|<=20), 'Left' (az< -20), 'Right' (az>20).
        - Sends a `MotionCommand` via `self.run()` with horizontal_velocity set accordingly.
        """
        if not self.uwb_reader:
            logger.warning("[Robotdog] UWB reader not started; call start_uwb() first.")
            return

        try:
            az = self.uwb_reader.get_azimuth_once(timeout=timeout)
        except Exception as e:
            logger.exception("[Robotdog] Error reading UWB: %s", e)
            return

        if az is None:
            logger.info("[Robotdog] UWB: no valid azimuth samples within timeout")
            # If the last action was initiated by UWB, stop the robot
            if self.uwb_last_was_action:
                stop_cmd = MotionCommand()
                stop_cmd.behavior_state = BehaviorState.REST
                stop_cmd.horizontal_velocity = np.array([0.0, 0.0])
                self.run(stop_cmd)
                self.uwb_last_was_action = False
            return

        direction = self.uwb_reader.direction_from_azimuth(az, front_tolerance_deg=20.0)
        logger.info("[Robotdog] UWB azimuth=%.2f -> %s", az, direction)

        cmd = MotionCommand()
        cmd.behavior_state = BehaviorState.MOVE
        cmd.yaw_rate = 0.0

        if direction == 'Forward':
            cmd.horizontal_velocity = np.array([float(speed_level), 0.0])
        elif direction == 'Backward':
            cmd.horizontal_velocity = np.array([-float(speed_level), 0.0])
        elif direction == 'Right':
            cmd.horizontal_velocity = np.array([0.0, float(speed_level)])
        elif direction == 'Left':
            cmd.horizontal_velocity = np.array([0.0, -float(speed_level)])
        else:
            # fallback: rest
            cmd.behavior_state = BehaviorState.REST
            cmd.horizontal_velocity = np.array([0.0, 0.0])

        self.run(cmd)
        self.uwb_last_was_action = True

    def _uwb_listen_loop(self, speed_level: float = 0.5, timeout: float = 1.0) -> None:
        """Background loop: poll UWB, act on signal, wait 5s on timeout."""
        logger.info("[Robotdog] UWB listen loop running")
        while not self.uwb_stop_event.is_set():
            try:
                az = None
                if self.uwb_reader:
                    az = self.uwb_reader.get_azimuth_once(timeout=timeout)
                else:
                    # try to start reader if not present
                    try:
                        self.start_uwb()
                    except Exception:
                        pass
                if az is None:
                    # timeout: if last action was UWB-driven, stop movement
                    if self.uwb_last_was_action:
                        stop_cmd = MotionCommand()
                        stop_cmd.behavior_state = BehaviorState.REST
                        stop_cmd.horizontal_velocity = np.array([0.0, 0.0])
                        self.run(stop_cmd)
                        self.uwb_last_was_action = False
                    # wait 5 seconds (interruptible)
                    if self.uwb_stop_event.wait(timeout=5.0):
                        break
                    continue

                # got a valid azimuth
                direction = self.uwb_reader.direction_from_azimuth(az, front_tolerance_deg=20.0)
                logger.info("[Robotdog] UWB azimuth=%.2f -> %s", az, direction)

                cmd = MotionCommand()
                cmd.behavior_state = BehaviorState.MOVE
                cmd.yaw_rate = 0.0
                if direction == 'Forward':
                    cmd.horizontal_velocity = np.array([float(speed_level), 0.0])
                elif direction == 'Backward':
                    cmd.horizontal_velocity = np.array([-float(speed_level), 0.0])
                elif direction == 'Right':
                    cmd.horizontal_velocity = np.array([0.0, float(speed_level)])
                elif direction == 'Left':
                    cmd.horizontal_velocity = np.array([0.0, -float(speed_level)])
                else:
                    cmd.behavior_state = BehaviorState.REST
                    cmd.horizontal_velocity = np.array([0.0, 0.0])

                self.run(cmd)
                self.uwb_last_was_action = True
                # loop immediately to collect next 1s window
            except Exception:
                logger.exception("[Robotdog] Exception in UWB listen loop")
                if self.uwb_stop_event.wait(timeout=1.0):
                    break

    def stop_camera(self):
        """Stop the camera."""
        self.camera_controller.stop_camera()
        logger.info("[Robotdog] Camera stopped.")

    def start_detection(self):
        """Start the object detection feature."""
        self.camera_controller.start_detection()
        logger.info("[Robotdog] Object detection started.")

    def stop_detection(self):
        """Stop the object detection feature."""
        self.camera_controller.stop_detection()
        logger.info("[Robotdog] Object detection stopped.")

    def get_camera_stream(self):
        return self.camera_controller.generate_frames()

    def calibrate(self):
        self.movement_executor.calibrate()

    def start_lidar(self):
        self.lidar_controller.start()
        logger.info("[Robotdog] Lidar started.")

    def stop_lidar(self):
        self.lidar_controller.stop()
        logger.info("[Robotdog] Lidar stopped.")

    def get_latest_scan(self):
        return self.lidar_controller.get_latest_scan()
    
    def get_lidar_stream(self):
        return self.lidar_controller.generate_frames()
    
    def calibrate_for_installation_1(self):
        self.movement_executor.calibrate_for_installation_1()
        logger.info("[Robotdog] Calibrated for installation 1.")

    def calibrate_for_installation_2(self):
        self.movement_executor.calibrate_for_installation_2()
        logger.info("[Robotdog] Calibrated for installation 2.")

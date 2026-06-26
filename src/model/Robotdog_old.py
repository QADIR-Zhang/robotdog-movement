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
from .hardware.uwb_180 import UwbReader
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
        self.speed_level = 1.0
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
        self.camera_controller = None #CameraController()
        self.lidar_controller = LidarController()
        self.movement_executor = MovementExecutor(self.state_manager, self.legs, self.gyro_controller, self.gyro_event)
        self.uwb_device = "/dev/ttyUSB0"
        self.uwb_baud: int = 115200

        # listener thread will be started automatically below
        self.uwb_stop_event.clear()
        self.uwb_thread = None
        # start loop immediately (it will wait internally until a device is set)
        #self.start_uwb_listener()
        
    def run(self, command: Optional[MotionCommand] = None):
        if command is None:
            return
        # Set speed_level based on the maximum absolute value in horizontal_velocity
        if command.horizontal_velocity is not None:
            max_abs = max(abs(command.horizontal_velocity[0]), abs(command.horizontal_velocity[1]))
            if max_abs > 0:  # Only update if not both zero
                self.speed_level = min(max_abs, 3)  # Cap at 3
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

    def start_uwb_listener(self, timeout: float = 1.0) -> None:
        """Launch the background listener thread.

        This method is invoked automatically in the constructor so the loop
        begins immediately, but it can also be called again manually if the
        listener was stopped and you want to restart it.
        """
        if self.uwb_thread and self.uwb_thread.is_alive():
            logger.info("[Robotdog] UWB listener already running")
            return
        self.uwb_stop_event.clear()
        self.uwb_thread = Thread(
            target=self._uwb_listen_loop,
            name="uwb-listen",
            daemon=True,
            args=(timeout,),
        )
        self.uwb_thread.start()
        logger.info("[Robotdog] UWB listener thread started")

    def _uwb_listen_loop(self, timeout: float = 1.0) -> None:
        """Background UWB listener loop.

        This single method handles everything:
        1. If a device path has been configured, try to open the reader.
        2. Read averaged azimuth values every `timeout` seconds.
        3. Convert azimuth to a direction and issue a MotionCommand.
        4. On read timeout, stop the robot if the previous command came from UWB,
           then wait 5 seconds before trying again.
        """
        logger.info("[Robotdog] UWB listen loop running")
        while not self.uwb_stop_event.is_set():
            try:
                # try to open reader if we don't have one yet
                if not self.uwb_reader and self.uwb_device:
                    try:
                        self.uwb_reader = UwbReader(device=self.uwb_device, baud=self.uwb_baud)
                        self.uwb_reader.open()
                        print("[Robotdog] UWB reader opened on %s", self.uwb_device)
                    except Exception:
                        print("[Robotdog] UWB open failed, will retry")
                print(f"[Robotdog] UWB listen loop iteration, reader={'open' if self.uwb_reader and getattr(self.uwb_reader, 'ser', None) else 'none'}")
                az = None
                if self.uwb_reader:
                    print("[Robotdog] Attempting to read UWB azimuth...")
                    try:
                        az = self.uwb_reader.get_azimuth_once(timeout=timeout)
                    except Exception:
                        logger.exception("[Robotdog] UWB read error")
                print(f"[Robotdog] UWB read azimuth: {az}")  # debug print
                # no data received this interval
                if az is None:
                    if self.uwb_last_was_action:
                        stop_cmd = MotionCommand()
                        stop_cmd.behavior_state = BehaviorState.STAND
                        stop_cmd.horizontal_velocity = np.array([0.0, 0.0])
                        self.run(stop_cmd)
                        self.uwb_last_was_action = False
                    if self.uwb_stop_event.wait(timeout=3.0):
                        break
                    continue
                
                # have an azimuth: map and move
                direction = self.uwb_reader.direction_from_azimuth(az, front_tolerance_deg=15.0)
                logger.info("[Robotdog] UWB azimuth=%.2f -> %s", az, direction)
                cmd = MotionCommand()
                cmd.behavior_state = BehaviorState.MOVE
                cmd.yaw_rate = 0.0
                if direction == 'Forward':
                    #cmd.horizontal_velocity = np.array([0.0, -float(speed_level)])
                    cmd.horizontal_velocity = np.array([float(self.speed_level),0.0])
                elif direction == 'Backward':
                    cmd.horizontal_velocity = np.array([-float(self.speed_level), 0.0])
                elif direction == 'Right':
                    #cmd.horizontal_velocity = np.array([0.0, -float(speed_level)])
                    cmd.horizontal_velocity = np.array([float(self.speed_level),0.0])
                    cmd.yaw_rate = 0.7
                elif direction == 'Left':
                    #cmd.horizontal_velocity = np.array([0.0, -float(speed_level)])
                    cmd.horizontal_velocity = np.array([float(self.speed_level),0.0])
                    cmd.yaw_rate = -0.7
                else:
                    cmd.behavior_state = BehaviorState.STAND
                    cmd.horizontal_velocity = np.array([0.0, 0.0])
                print(f"[Robotdog] UWB command: behavior={cmd.behavior_state}, vel={cmd.horizontal_velocity}, yaw_rate={cmd.yaw_rate}")  # debug print
                self.run(cmd)
                self.uwb_last_was_action = True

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

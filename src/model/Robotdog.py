import logging
from threading import Event, Thread
import threading
import threading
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
from src.model.servo_config import LEG_OFFSETS

logger = logging.getLogger(__name__)

class Robotdog:
    robotdog_config = ConfigHelper.get_section("robotdog_parameters")
    movement_config = ConfigHelper.get_section("movement_parameters")
    legs_config = ConfigHelper.get_section("motors_legs")

    def __init__(self) -> None:
        # UWB reader will be created when requested; device can be supplied later
        self.legs: dict[LegPosition, LegController] = {
            LegPosition.FL: LegController(Motor.FL_SHOULDER, Motor.FL_ELBOW, Motor.FL_HIP,
                FB_is_opposited=self.legs_config.getboolean("FB_FL_is_opposited", fallback=False),
                LR_is_opposited=self.legs_config.getboolean("LR_FL_is_opposited", fallback=False),
                offsets=LEG_OFFSETS.get(LegPosition.FL),
            ),
            LegPosition.FR: LegController(Motor.FR_SHOULDER, Motor.FR_ELBOW, Motor.FR_HIP,
                FB_is_opposited=self.legs_config.getboolean("FB_FR_is_opposited", fallback=True),
                LR_is_opposited=self.legs_config.getboolean("LR_FR_is_opposited", fallback=False),
                offsets=LEG_OFFSETS.get(LegPosition.FR),
            ),
            LegPosition.BL: LegController(Motor.BL_SHOULDER, Motor.BL_ELBOW, Motor.BL_HIP,
                FB_is_opposited=self.legs_config.getboolean("FB_BL_is_opposited", fallback=False),
                LR_is_opposited=self.legs_config.getboolean("LR_BL_is_opposited", fallback=True),
                offsets=LEG_OFFSETS.get(LegPosition.BL),
            ),
            LegPosition.BR: LegController(Motor.BR_SHOULDER, Motor.BR_ELBOW, Motor.BR_HIP,
                FB_is_opposited=self.legs_config.getboolean("FB_BR_is_opposited", fallback=True),
                LR_is_opposited=self.legs_config.getboolean("LR_BR_is_opposited", fallback=True),
                offsets=LEG_OFFSETS.get(LegPosition.BR),
            ),
        }
        self.mode = self.robotdog_config.getint("mode", fallback=1)
        self.mode_name = {
            1: "Normal",
            2: "UWB",
            3: "Thermal",
            4: "Thermal_UWB",
        }.get(self.mode, "Unknown")
        init_state = RobotDogState()
        init_state.delay_time = self.movement_config.getfloat("delay_time", fallback=0.01)
    
        self.state_manager = StateManager(init_state)
        self.gyro_event = Event()

        #self.gyro_controller = GyroController()
        self.gyro_controller = None
        self.camera_controller = CameraController(mode=self.mode)
        self.lidar_controller = LidarController()
        self.movement_executor = MovementExecutor(state_manager=self.state_manager, leg_controllers=self.legs, gyro_controller=self.gyro_controller, gyro_event=self.gyro_event)
        self.speed_level = 1.0
        # listener thread will be started automatically below
        if self.mode in {2, 4}:
            self.uwb_reader = None      # 存放 UwbReader 實例
            self.uwb_thread = None      # 存放 Thread 實例
            self.uwb_stop_event = threading.Event()
            self.uwb_baud = 115200      # 根據 UWB 規格設定
            self.uwb_last_was_action = False
            
            # 建議在此處定義好預設埠號，方便 _uwb_listen_loop 讀取
            self.uwb_device_l = "/dev/ttyUSB0"
            self.uwb_device_r = "/dev/ttyUSB1"
            self.start_uwb_listener()
        
    def run(self, command: Optional[MotionCommand] = None):
        if command is None:
            return
        if command.horizontal_velocity is not None:
            max_abs = max(abs(command.horizontal_velocity[0]), abs(command.horizontal_velocity[1]))
            if max_abs > 0:  # Only update if not both zero
                self.speed_level = min(max_abs, 10)  # Cap at 3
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

    def start_uwb_listener(self, speed_level: float = 0.5, timeout: float = 1.0) -> None:
        """Launch the background Dual UWB listener thread.

        修正說明：
        1. 確保啟動前清理舊的 reader 引用。
        2. 檢查 thread 狀態，避免重複啟動導致的 Serial 埠衝突。
        """
        # 1. 檢查是否已經在執行中
        if self.uwb_thread and self.uwb_thread.is_alive():
            logger.info("[Robotdog] Dual UWB listener already running")
            return

        # 2. 重設停止信號
        self.uwb_stop_event.clear()

        # 3. 重要：如果之前有開啟過的 reader 實例，將其設為 None 
        # 這樣在 _uwb_listen_loop 開始時會重新執行 UwbReader 的初始化
        if hasattr(self, 'uwb_reader'):
            self.uwb_reader = None

        # 4. 建立並啟動執行緒
        # 注意：target 指向我們修改後的 _uwb_listen_loop
        self.uwb_thread = threading.Thread(
            target=self._uwb_listen_loop,
            name="dual-uwb-listen",
            daemon=True,
            args=(speed_level, timeout),
        )
        
        self.uwb_thread.start()
        logger.info("[Robotdog] Dual UWB listener thread started (L: /dev/ttyUSB0, R: /dev/ttyUSB1)")

    def _uwb_listen_loop(self, speed_level: float = 0.5, timeout: float = 1.0) -> None:

        while not self.uwb_stop_event.is_set():
            try:
                # 1. 如果 Reader 尚未建立或已關閉，則初始化 UwbReader
                if not self.uwb_reader:
                    try:
                        # 這裡使用我們之前定義的 UwbReader
                        self.uwb_reader = UwbReader()
                    except Exception as e:
                        logger.debug("[Robotdog] UWB open failed, will retry")
                        print(f"[Robotdog] Error occurred: {e}")
                        self.uwb_reader = None
                direction = self.uwb_reader.get_direction(front_tolerance_deg=25.0,timeout=1.0)
                if direction is None:
                    if self.uwb_last_was_action:
                        stop_cmd = MotionCommand()
                        stop_cmd.behavior_state = BehaviorState.STAND
                        stop_cmd.horizontal_velocity = np.array([0.0, 0.0])
                        self.run(stop_cmd)
                        self.uwb_last_was_action = False
                    if self.uwb_stop_event.wait(timeout=3.0):
                        break
                    continue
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

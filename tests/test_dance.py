import time
import numpy as np

from src.model.LegController import LegController
from src.model.hardware.Motor import Motor
from src.model.custom_types.index import LegPosition, FootPositions, Position
from src.model.kinematics import get_angle_from_position
from src.model.MotionGenerator import MotionGenerator
from src.utils.ConfigHelper import ConfigHelper


class RobotDogTester:

    def __init__(self):
        self.legs = self._init_legs()

        self.x_velocity = 2.0
        self.z_velocity = 0.0
        self.y_height = 1.0
        self.yaw_rate = 0.0

        self.delay = 0.01  # 100Hz

        self.default_foot_positions = FootPositions(
            FL=Position(0, -15, 0),
            FR=Position(0, -15, 0),
            BL=Position(0, -15, 0),
            BR=Position(0, -15, 0),
        )

    # =========================
    # init
    # =========================
    def _init_legs(self):
        legs_config = ConfigHelper.get_section("motors_legs")

        return {
            LegPosition.FL: LegController(Motor.FL_SHOULDER, Motor.FL_ELBOW, Motor.FL_HIP,
                FB_is_opposited=legs_config.getboolean("FB_FL_is_opposited", False),
                LR_is_opposited=legs_config.getboolean("LR_FL_is_opposited", False)
            ),
            LegPosition.FR: LegController(Motor.FR_SHOULDER, Motor.FR_ELBOW, Motor.FR_HIP,
                FB_is_opposited=legs_config.getboolean("FB_FR_is_opposited", True),
                LR_is_opposited=legs_config.getboolean("LR_FR_is_opposited", False)
            ),
            LegPosition.BL: LegController(Motor.BL_SHOULDER, Motor.BL_ELBOW, Motor.BL_HIP,
                FB_is_opposited=legs_config.getboolean("FB_BL_is_opposited", False),
                LR_is_opposited=legs_config.getboolean("LR_BL_is_opposited", True)
            ),
            LegPosition.BR: LegController(Motor.BR_SHOULDER, Motor.BR_ELBOW, Motor.BR_HIP,
                FB_is_opposited=legs_config.getboolean("FB_BR_is_opposited", True),
                LR_is_opposited=legs_config.getboolean("LR_BR_is_opposited", True)
            ),
        }

    # =========================
    # basic control
    # =========================
    def set_leg_angle(self, leg, s, e, h):
        self.legs[leg].set_shoulder_angle(s)
        self.legs[leg].set_elbow_angle(e)
        self.legs[leg].set_hip_angle(h)

    def set_motors_by_foot_positions(self, foot):
        for leg in LegPosition:
            pos = getattr(foot, leg.name)
            x, y, z = pos.x, pos.y, pos.z
            s, e, h = get_angle_from_position(x, y, z)
            
            self.set_leg_angle(leg, s, e, h)

    # =========================
    # stand
    # =========================
    def stand(self):
        for leg in self.legs.values():
            leg.set_shoulder_angle(131.4)
            leg.set_elbow_angle(48.6)
            leg.set_hip_angle(90)

    # =========================
    # motion core
    # =========================
    def _build_motions(self):
        return {
            leg: MotionGenerator.generate_motion_from_position(
                getattr(self.default_foot_positions, leg.name)
            ) * np.array([self.x_velocity, self.z_velocity, self.y_height])[:, None]
            for leg in LegPosition
        }

    def _apply(self, motions, phase, tick):

        X, Z, Y = 0, 1, 2
        foot = {}

        # 👉 offset 設定
        offsets = {
            LegPosition.FL: (0, -2.6, 0),
            LegPosition.FR: (-0.5, -2, 0),
            LegPosition.BL: (0, -3, 0),
            LegPosition.BR: (-1, -2.5, 0),
        }

        for leg in LegPosition:
            idx = phase.get(leg)

            if idx is None:
                p = getattr(self.default_foot_positions, leg.name)
                foot[leg] = Position(p.x, p.y, p.z)
            else:
                ox, oy, oz = offsets.get(leg, (0, 0, 0))
                foot[leg] = Position(
                    float(motions[leg][X][idx]) + ox,
                    float(motions[leg][Y][idx]) + oy,
                    float(motions[leg][Z][idx]) + oz,
                )

        self.set_motors_by_foot_positions(FootPositions(**{
            "FL": foot[LegPosition.FL],
            "FR": foot[LegPosition.FR],
            "BL": foot[LegPosition.BL],
            "BR": foot[LegPosition.BR],
        }))

    # =========================
    # gait steps
    # =========================

    def step_trot(self, tick):
        m = self._build_motions()

        i1 = tick % 40
        i2 = (tick + 20) % 40

        self._apply(m, {
            LegPosition.FL: i1,
            LegPosition.BR: i1,
            LegPosition.FR: i2,
            LegPosition.BL: i2,
        }, tick)

    def step_i1(self, tick):
        m = self._build_motions()
        i = tick % 40

        self._apply(m, {
            LegPosition.FL: i,
            LegPosition.BR: i,
            LegPosition.FR: None,
            LegPosition.BL: None,
        }, tick)

    def step_i2(self, tick):
        m = self._build_motions()
        i = tick % 40

        self._apply(m, {
            LegPosition.FR: i,
            LegPosition.BL: i,
            LegPosition.FL: None,
            LegPosition.BR: None,
        }, tick)

    def steps(self, tick):
        m = self._build_motions()
        i = tick % 40

        self._apply(m, {
            LegPosition.FR: i,
            LegPosition.BL: None,
            LegPosition.FL: None,
            LegPosition.BR: None,
        }, tick)

    # =========================
    # run functions
    # =========================

    def run_steps(self, steps=2):
        for t in range(40 * steps):
            self.step_trot(t)
            time.sleep(self.delay)

    def run_i1(self, steps=2):
        for t in range(40 * steps):
            self.step_i1(t)
            time.sleep(self.delay)

    def run_i2(self, steps=2):
        for t in range(40 * steps):
            self.step_i2(t)
            time.sleep(self.delay)

    def run_single_step(self, steps=2):
        for t in range(40 * steps):
            self.steps(t)
            time.sleep(self.delay)

    # =========================
    # timeline
    # =========================
    def run_timeline(self, timeline):

        for action, value in timeline:

            if action == "stand":
                self.stand()

            elif action == "trot":
                self.run_steps(value)

            elif action == "i1":
                self.run_i1(value)

            elif action == "i2":
                self.run_i2(value)

            elif action == "pause":
                time.sleep(value * self.delay)

            elif action == "step":
                self.run_single_step(value)
        
            elif action == "speed":
                self.x_velocity = value  # 直接用 steps 當速度參數

            elif action == "delay":
                if value > 0.005 and value < 0.1:  # 限制 delay 在合理範圍內
                    self.delay = value 

# =========================
# main
# =========================
if __name__ == "__main__":
    robot = RobotDogTester()

    robot.stand()
    starttime = time.time()
    endtime = starttime-time.time()
    print(f"Total time: {endtime:.2f} seconds")
    robot.run_timeline([
        ("delay", 0.0170),
        ("speed", 2),
        ("trot", 2),
        ("speed", -2),
        ("trot", 2),
        ("delay", 0.0055),
        ("speed", 2),
        ("trot", 2),
        ("speed", -2),
        ("trot", 2),
        ("delay", 0.0170),
        ("speed", 2),
        ("trot", 1),
        ("speed", -2),
        ("trot", 1),
        ("speed", 2),
        ("trot", 2),
        ("delay", 0.0055),
        ("speed", -2),
        ("trot", 2),
        ("stand", 1),
        ("pause", 135),
        ("speed", 2),
        ("trot", 1),
        ("speed", -2),
        ("trot", 1),
        ("pause", 70),
        ("delay", 0.0170),
        ("i1", 1),
        ("i2", 1),
        ("pause", 135)
    ])
    # 原本 trot
    #robot.run_steps(4)
    # 拆解測試
    #robot.run_i1(2)
    #robot.run_i2(2)

    # timeline（重點🔥）
    
    # robot.run_timeline([
    #     ("stand", 1),
    #     ("speed", 2), 
    #     ("trot", 2),
    #     ("pause", 130),
    #     ("trot", 4),
    #     ("stand", 1),
    #     ("pause", 150),
    #     ("speed", -2),
    #     ("trot", 1),
    #     ("pause", 100),
    #     ("trot", 1),
    #     ("speed", 2),
    #     ("pause", 40),
    #     ("trot", 2),
    #     ("pause", 120),
    #     ("trot", 4),
    #     ("pause", 100),
    #     ("stand", 1),
    #     ("pause", 250),
    #     ("trot", 1),
    # ])

    # robot.run_timeline([
    #     ("pause", 150),
    #     ("trot", 4),
    #     ("pause", 30),
    #     ("i1", 1),
    #     ("pause", 1),
    #     ("i2", 1),
    #     ("pause", 1),
    #     ("trot", 1),
    # ])
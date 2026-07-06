from src.model.hardware.ServoKitSingleton import ServoKitSingleton
from src.model.hardware.Motor import Motor
from src.model.custom_types.index import LegPart
from src.utils.ConfigHelper import ConfigHelper

class LegController:
    """Handles control for a single leg of the robot."""
    servo_config = ConfigHelper.get_section("servo_parameters")
    limits_config = ConfigHelper.get_section("servo_limits")
    LOGICAL_OFFSET = servo_config.getfloat("logical_offset", fallback=45.0)

    def __init__(self, shoulder: Motor, elbow: Motor, hip: Motor, FB_is_opposited: bool, LR_is_opposited: bool, offsets: dict = None):
        self.shoulder = shoulder
        self.elbow = elbow
        self.hip = hip
        self.motors = {
            LegPart.SHOULDER: shoulder,
            LegPart.ELBOW: elbow,
            LegPart.HIP: hip,
        }
        self.FB_is_opposited = FB_is_opposited
        self.LR_is_opposited = LR_is_opposited

        self.kit = ServoKitSingleton.get_instance()

        if offsets:
            self.servo_offsets = offsets
        else:
            self.servo_offsets = {
                LegPart.SHOULDER: 0.0, 
                LegPart.ELBOW: 0.0,    
                LegPart.HIP: 0.0       
            }

        self.physical_limits = {
            LegPart.SHOULDER: (
                self.limits_config.getfloat("shoulder_min", fallback=25.0),
                self.limits_config.getfloat("shoulder_max", fallback=245.0),
            ),
            LegPart.ELBOW: (
                self.limits_config.getfloat("elbow_min", fallback=25.0),
                self.limits_config.getfloat("elbow_max", fallback=245.0),
            ),
            LegPart.HIP: (
                self.limits_config.getfloat("hip_min", fallback=25.0),
                self.limits_config.getfloat("hip_max", fallback=245.0),
            ),
        }

    def get_angle(self, part: LegPart):
        motor_id = self.motors[part]

        physical = self.kit.servo[motor_id].angle
        if physical is None:
            raise ValueError(f"[LegController] Servo {motor_id.name} angle is disabled")

        adjusted = physical - self.servo_offsets.get(part, 0.0) - self.LOGICAL_OFFSET

        if part == LegPart.HIP:
            angle = adjusted if self.LR_is_opposited else 180.0 - adjusted
        else:
            angle = adjusted if self.FB_is_opposited else 180.0 - adjusted

        return angle

    def set_angle(self, part: LegPart, degrees: float):

        motor_id = self.motors[part]

        if degrees > 180.0:

            degrees = 180.0

            print(f"Setting {motor_id.name} to over 180 degrees -> adjusted to 180")

        elif degrees < 0.0:

            degrees = 0.0

            print(f"Setting {motor_id.name} to under 0 degrees -> adjusted to 0")

        # Adjust the angle based on whether the leg is opposited

        if part == LegPart.HIP:

            adjusted_degrees = degrees if self.LR_is_opposited else 180.0 - degrees

        else:

            adjusted_degrees = degrees if self.FB_is_opposited else 180.0 - degrees

        # Map logical 0~180 into physical 45~225 space for 270-degree servos.
        physical_degrees = adjusted_degrees + self.LOGICAL_OFFSET

        # Installation offset compensation is applied in physical space.
        physical_degrees += self.servo_offsets.get(part, 0.0)

        min_limit, max_limit = self.physical_limits[part]
        physical_degrees = max(min_limit, min(max_limit, physical_degrees))

        # [TODO]: Currently only take `int` using setter, `float` as input is necessary

        self.kit.servo[motor_id].angle = physical_degrees

    def set_shoulder_angle(self, degrees: float):
        """Sets the angle of the shoulder motor."""
        self.set_angle(LegPart.SHOULDER, degrees)

    def set_elbow_angle(self, degrees: float):
        """Sets the angle of the elbow motor."""
        self.set_angle(LegPart.ELBOW, degrees)

    def set_hip_angle(self, degrees: float):
        """Sets the angle of the hip motor."""
        self.set_angle(LegPart.HIP, degrees)

    def pose1(self):
        self.set_shoulder_angle(90)
        self.set_elbow_angle(180)
        self.set_hip_angle(90)

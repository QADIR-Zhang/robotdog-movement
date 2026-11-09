from adafruit_servokit import ServoKit
from src.utils.ConfigHelper import ConfigHelper

class ServoKitSingleton:
    """Singleton manager for ServoKit."""
    _instance = None

    @staticmethod
    def get_instance():
        if ServoKitSingleton._instance is None:
            servo_config = ConfigHelper.get_section("servo_parameters")
            pulse_min = servo_config.getint("pulse_min", fallback=900)
            pulse_max = servo_config.getint("pulse_max", fallback=2100)
            actuation_range = servo_config.getint("actuation_range", fallback=270)

            ServoKitSingleton._instance = ServoKit(channels=16)
            for i in range(1, 13):
                ServoKitSingleton._instance.servo[i].actuation_range = actuation_range
                ServoKitSingleton._instance.servo[i].set_pulse_width_range(pulse_min, pulse_max)
            print(f"ServoKit instance created. (range={actuation_range}, pulse={pulse_min}~{pulse_max})")
        return ServoKitSingleton._instance


# Usage example:
# servo_kit_singleton = ServoKitSingleton()
# kit = servo_kit_singleton.get_instance()
# kit.servo[0].angle = 90

"""
Fake utils.brick for the street-mapping simulator.

The harness sets WORLD (a world.World) before the robot script is imported;
everything here just forwards to it. Same API the script uses on the real robot.
"""

WORLD = None


class Motor:
    def __init__(self, port):
        self.port = port
        self.target_dps = 0.0     # commanded
        self.dps = 0.0            # actual (lags the command a little)
        self.encoder = 0.0        # motor degrees, in the motor's own direction
        self.limit_dps = None
        WORLD.register_motor(self)

    def set_dps(self, dps):
        dps = float(dps)
        if self.limit_dps:
            dps = max(-self.limit_dps, min(self.limit_dps, dps))
        self.target_dps = dps

    def set_limits(self, power=0, dps=0):
        self.limit_dps = abs(dps) if dps else None

    def set_power(self, power):
        # only "stop" is meaningful for the scripts we test
        if power == 0:
            self.target_dps = 0.0

    def get_encoder(self):
        return int(round(self.encoder))

    def reset_encoder(self):
        self.encoder = 0.0


class EV3UltrasonicSensor:
    def __init__(self, port, mode="cm"):
        self.port = port
        WORLD.sensor = self

    def get_cm(self):
        return WORLD.read_us()

    def get_value(self):
        return self.get_cm()


class NXTColorSensor:
    def __init__(self, port, mode=None):
        self.port = port

    def get_value(self):
        return WORLD.light_value(self.port)


class EV3ColorSensor(NXTColorSensor):
    pass


def wait_ready_sensors(debug=False):
    pass


def reset_brick():
    WORLD.stop_all()

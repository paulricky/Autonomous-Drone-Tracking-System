"""Mac pilot input only. Values are normalized receiver commands, never motor outputs."""
import math


class ManualPilotInput:
    BINDINGS = ('S session | A arm | D confirm touchdown/disarm | E recovery | Q safe exit\n'
                'Arrows pitch/roll | Z/X yaw CCW/CW | R/F throttle up/down | Space level (throttle unchanged) | H hand on/off')
    DIRECTION_KEYS = {'up', 'down', 'left', 'right', 'z', 'x'}
    KEYS = DIRECTION_KEYS | {'r', 'f'}

    def __init__(self, sensitivity=.25, throttle_rate=.15):
        if not math.isfinite(sensitivity) or not .02 <= sensitivity <= 1:
            raise ValueError('Sensitivity must be between 0.02 and 1')
        if not math.isfinite(throttle_rate) or not .01 <= throttle_rate <= .5:
            raise ValueError('Throttle rate must be between 0.01 and 0.5 per second')
        self.sensitivity, self.throttle_rate = sensitivity, throttle_rate
        self.keys = set()
        self.throttle = 0.
        self.hand_enabled = False
        self.hand = None
        self.hand_stamp = -1e9
        self.last_tick = None

    def press(self, key):
        if key in self.KEYS:
            if key in self.DIRECTION_KEYS:
                self.hand_enabled = False
                self.hand = None
            self.keys.add(key)
            return True
        return False

    def release(self, key):
        self.keys.discard(key)

    def neutral(self):
        self.keys.clear()
        self.hand_enabled = False
        self.hand = None

    def hand_sample(self, sample, now):
        if not sample or sample[1] is None or not 0 <= now-sample[0] < .2:
            self.hand_enabled = False
            self.hand = None
            return
        direction = sample[1]
        if len(direction) != 3 or not all(math.isfinite(v) for v in direction):
            self.hand_enabled = False
            self.hand = None
            return
        def axis(value):
            dead_zone = .2
            return math.copysign(min(1., max(0., (abs(value)-dead_zone)/(1-dead_zone))), value)
        self.hand = (axis(direction[0]), axis(-direction[1]))
        self.hand_stamp = sample[0]

    def update(self, now):
        dt = 0 if self.last_tick is None else min(.1, max(0., now-self.last_tick))
        self.last_tick = now
        self.throttle = min(1., max(0., self.throttle + dt*self.throttle_rate*(('r' in self.keys)-('f' in self.keys))))
        roll = float(('right' in self.keys)-('left' in self.keys))
        pitch = float(('up' in self.keys)-('down' in self.keys))
        yaw = float(('x' in self.keys)-('z' in self.keys))
        if self.hand_enabled:
            if self.hand is None or not 0 <= now-self.hand_stamp < .2:
                self.hand_enabled = False
                self.hand = None
            else:
                roll, pitch = self.hand
        return [roll*self.sensitivity, pitch*self.sensitivity, yaw*self.sensitivity, self.throttle]

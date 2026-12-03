"""Optional measured Pocket E-stop/reconnect switches; never guess channels."""
from .pocket_input import Switch
from .radio_input import parse_channels


class PocketSafety:
    def __init__(self, mapping, config):
        self.mapping = mapping
        self.estop_switch = self.reconnect_switch = None
        safety = config.get('safety') or {}
        if bool(safety.get('estop')) != bool(safety.get('reconnect')):
            raise ValueError('Measure both safety switches, or leave both null')
        if safety.get('estop'):
            self.estop_switch = Switch(**safety['estop'])
            self.reconnect_switch = Switch(**safety['reconnect'])
            used = [a.channel for a in mapping.axes.values()]
            used += [s.channel for s in mapping.switches.values()]
            used += [self.estop_switch.channel, self.reconnect_switch.channel]
            if len(used) != len(set(used)):
                raise ValueError('Safety switches need distinct, unused channels')
            if any(len(s.values) != 2 for s in (self.estop_switch, self.reconnect_switch)):
                raise ValueError('Safety switch values must be [released, active]')
        self.latched = False
        self.last_reconnect = None
        self.estop_active = None
        self.neutral = False
        self.deadline = 0.

    @property
    def configured(self):
        return self.estop_switch is not None

    def stop(self):
        self.latched = True

    def can_reconnect(self, now):
        # Even keyboard recovery cannot bypass an active or unknown mapped SA.
        return (not self.configured or
                (self.estop_active is False and self.neutral and now < self.deadline))

    def reconnect(self, now):
        if not self.can_reconnect(now):
            return False
        self.latched = False
        return True

    def receive(self, line, now):
        if not self.configured:
            return None
        try:
            age, channels = parse_channels(line)
            if age >= self.mapping.timeout:
                raise ValueError('Stale radio safety sample')
            active = self.estop_switch.position(channels) == 1
            reconnect = self.reconnect_switch.position(channels) == 1
            self.neutral = (all(axis.value(channels) == 0 for axis in self.mapping.axes.values())
                            and self.mapping.switches['se'].position(channels) == 0)
            self.deadline = now + self.mapping.timeout - age
        except ValueError:
            self.estop_active = None
            self.last_reconnect = None
            self.neutral = False
            self.deadline = 0.
            self.stop()
            return 'estop'
        edge = self.last_reconnect is False and reconnect
        self.last_reconnect = reconnect
        self.estop_active = active
        if active:
            self.stop()
            return 'estop'
        if self.latched and edge and self.can_reconnect(now):
            # The owner verifies recovery; this class never enables motors.
            return 'reconnect'
        return None

    def expired(self, now):
        if self.configured and (not self.deadline or now >= self.deadline):
            self.estop_active = None
            self.last_reconnect = None
            self.stop()
            return True
        return False

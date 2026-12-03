"""In-memory stand-ins for a pymavlink connection (no sockets, no SITL)."""
from collections import deque


class FakeMsg:
    def __init__(self, msg_type, src_system=1, src_component=1, **fields):
        self._type = msg_type
        self._src = (src_system, src_component)
        self.__dict__.update(fields)

    def get_type(self):
        return self._type

    def get_srcSystem(self):
        return self._src[0]

    def get_srcComponent(self):
        return self._src[1]


def heartbeat(custom_mode=0, armed=False, system_status=3, mav_type=2, src_system=1, src_component=1):
    return FakeMsg("HEARTBEAT", src_system, src_component, type=mav_type, autopilot=3,
                   base_mode=(128 if armed else 0) | 1, custom_mode=custom_mode, system_status=system_status)


class FakeMav:
    """Records every ``*_send`` call as ``(name, kwargs-like dict)``."""

    FIELDS = {
        "command_long_send": ("target_system", "target_component", "command", "confirmation",
                              "param1", "param2", "param3", "param4", "param5", "param6", "param7"),
        "set_position_target_local_ned_send": ("time_boot_ms", "target_system", "target_component",
                                               "coordinate_frame", "type_mask", "x", "y", "z", "vx", "vy",
                                               "vz", "afx", "afy", "afz", "yaw", "yaw_rate"),
        "heartbeat_send": ("type", "autopilot", "base_mode", "custom_mode", "system_status"),
    }

    def __init__(self, sent):
        self._sent = sent

    def __getattr__(self, name):
        if not name.endswith("_send"):
            raise AttributeError(name)
        fields = self.FIELDS.get(name)

        def send(*args, **kwargs):
            data = dict(zip(fields, args)) if fields else {"args": args}
            data.update(kwargs)
            self._sent.append((name, data))
        return send


class FakeConnection:
    def __init__(self, target_system=1, target_component=1):
        self.target_system = target_system
        self.target_component = target_component
        self.inbox = deque()
        self.sent = []
        self.mav = FakeMav(self.sent)
        self.closed = False

    def push(self, *messages):
        self.inbox.extend(messages)

    def recv_match(self, blocking=False, timeout=None, **_):
        return self.inbox.popleft() if self.inbox else None

    def close(self):
        self.closed = True

    def sent_named(self, name):
        return [data for kind, data in self.sent if kind == name]

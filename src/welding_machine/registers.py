"""Operator-supplied E01..E64 send map (2026-12-24), not a universal Megmeet map.

E01 is interpreted as the least-significant bit of send register 0.
The actual PDU base address and physical setpoint scaling remain installation-specific.
"""

from dataclasses import dataclass
from enum import IntEnum

from .client import _require_int


class WorkMode(IntEnum):
    DC_SYNERGIC = 0
    PULSE_SYNERGIC = 1
    JOB = 2
    INTERMITTENT = 3


MODES = {"dc": WorkMode.DC_SYNERGIC, "pulse": WorkMode.PULSE_SYNERGIC,
         "job": WorkMode.JOB, "intermittent": WorkMode.INTERMITTENT}
SIGNAL_BITS = {"weld_start": 0, "robot_ready": 1, "gas_test": 8,
               "wire_forward": 9, "wire_reverse": 10, "fault_reset": 11,
               "touch_sense": 12}
RESERVED_CONTROL_MASK = 0xE0E0


@dataclass(frozen=True)
class ControlWord:
    mode: WorkMode
    weld_start: bool = False
    robot_ready: bool = False
    gas_test: bool = False
    wire_forward: bool = False
    wire_reverse: bool = False
    fault_reset: bool = False
    touch_sense: bool = False

    def __post_init__(self):
        if not isinstance(self.mode, WorkMode):
            raise ValueError("Mode must be a WorkMode enum value")
        for name in SIGNAL_BITS:
            if type(getattr(self, name)) is not bool:
                raise ValueError(f"{name} must be boolean")
        if self.wire_forward and self.wire_reverse:
            raise ValueError("Wire forward and reverse cannot be requested together")

    @property
    def word(self):
        return (int(self.mode) << 2) | sum(
            int(getattr(self, name)) << bit for name, bit in SIGNAL_BITS.items())

    @property
    def has_action(self):
        return any(getattr(self, name) for name in SIGNAL_BITS if name != "robot_ready")

    def cleared(self):
        """Clear every command/ready flag while retaining the explicitly selected mode."""
        return ControlWord(self.mode)


@dataclass(frozen=True)
class SendImage:
    control: ControlWord
    job: int | None = None
    primary_raw: int | None = None
    secondary_raw: int | None = None

    def __post_init__(self):
        if not isinstance(self.control, ControlWord):
            raise ValueError("control must be a ControlWord")
        if self.control.mode == WorkMode.JOB:
            if self.primary_raw is not None or self.secondary_raw is not None:
                raise ValueError("Registers 2/3 are not defined for JOB mode in the supplied map")
            if self.job is not None:
                _require_int(self.job, "JOB number", 0, 30)
        else:
            if self.job is not None:
                raise ValueError("JOB number is only valid in JOB mode")
            if (self.primary_raw is None) != (self.secondary_raw is None):
                raise ValueError("Supply both primary_raw and secondary_raw, or neither")
            for name in ("primary_raw", "secondary_raw"):
                value = getattr(self, name)
                if value is not None:
                    _require_int(value, name, 0, 65535)

    @property
    def words(self):
        if self.job is not None:
            return (self.control.word, self.job)  # Upper byte of register 1 remains zero.
        if self.primary_raw is not None:
            return (self.control.word, 0, self.primary_raw, self.secondary_raw)
        return (self.control.word,)

    def request(self, base_address, *, single=False):
        _require_int(base_address, "Base PDU address", 0, 65535)
        if base_address + len(self.words) > 65536:
            raise ValueError("Send image extends beyond the Modbus table")
        if single and len(self.words) != 1:
            raise ValueError("FC06 supports only the control word; use FC16 for a block")
        return {"function": 6 if single else 16, "address": base_address,
                "count": len(self.words), "values": list(self.words),
                "hex": [f"0x{word:04X}" for word in self.words]}


def decode_send_words(words):
    """Decode command-register readback only; this is not welder status feedback."""
    if not isinstance(words, (tuple, list)) or not 1 <= len(words) <= 4:
        raise ValueError("Expected 1..4 send-register words")
    for word in words:
        _require_int(word, "Register value", 0, 65535)
    mode = (words[0] >> 2) & 7
    result = {"mode": mode, "mode_name": next((k for k, v in MODES.items() if v == mode), "unknown"),
              "signals": {name: bool(words[0] & (1 << bit)) for name, bit in SIGNAL_BITS.items()},
              "reserved_control_bits": words[0] & RESERVED_CONTROL_MASK,
              "raw_words": list(words)}
    if len(words) > 1:
        result["job"] = words[1] & 0xFF if mode == WorkMode.JOB else None
        result["reserved_register_1_bits"] = words[1] & (0xFF00 if mode == WorkMode.JOB else 0xFFFF)
    if len(words) > 2:
        result["primary_raw"] = words[2]
    if len(words) > 3:
        result["secondary_raw"] = words[3]
    return result

"""Decode the operator-supplied Artsen EVO A01-A64 feedback map.

This reports device data, not verified physical arc isolation or permission to start.
A01/A17 are assumed to be the least-significant bits of registers 0/1.
"""

from .client import _require_int


def decode_feedback_words(words):
    """Require all four words; preserve undocumented bits and raw evidence."""
    if not isinstance(words, (list, tuple)) or len(words) != 4:
        raise ValueError("Feedback requires exactly four register words")
    for word in words:
        _require_int(word, "Feedback word", 0, 65535)
    r0, r1, voltage, current = words
    reserved = {"register_0": r0 & 0x009A, "register_1": r1 & 0x7EFF}
    return {
        "signals": {
            "arc_established": bool(r0 & 0x0001),
            "welding": bool(r0 & 0x0004),
            "power_source_fault": bool(r0 & 0x0020),
            "communication_ready": bool(r0 & 0x0040),
            "touch_success": bool(r1 & 0x0100),
            "setpoint_out_of_range": bool(r1 & 0x8000),
        },
        "fault_code": (r0 >> 8) & 0xFF,
        "voltage_v": voltage / 10.0,
        "current_a": current,
        "reserved_bits": reserved,
        "has_undocumented_bits": any(reserved.values()),
        "raw_words": list(words),
        "bit_numbering": "A01=bit0 of register 0; A17=bit0 of register 1",
        "physical_arc_off_verified": False,
    }

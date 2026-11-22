"""Wire codec for zephyr-native-linux-udp-can's fixed-size UDP datagrams."""

from dataclasses import dataclass
import struct

_HEADER = struct.Struct("<IBB2x")
_DATA_SIZE = 64
PACKET_SIZE = _HEADER.size + _DATA_SIZE
CLASSIC_CAN_MAX_DLC = 8


@dataclass(frozen=True)
class CanFrame:
    can_id: int
    dlc: int
    flags: int
    data: bytes


def encode(frame: CanFrame) -> bytes:
    """Encode a classic-CAN frame in the Zephyr UDP-CAN wire format."""
    if not 0 <= frame.can_id <= 0x1FFFFFFF:
        raise ValueError("CAN identifier must be a 29-bit value")
    if not 0 <= frame.dlc <= CLASSIC_CAN_MAX_DLC:
        raise ValueError("bxCAN supports DLC values from 0 through 8")
    if not 0 <= frame.flags <= 0xFF:
        raise ValueError("flags must fit in one byte")
    if len(frame.data) != frame.dlc:
        raise ValueError("data length must match DLC")

    return _HEADER.pack(frame.can_id, frame.dlc, frame.flags) + \
        frame.data.ljust(_DATA_SIZE, b"\0")


def decode(packet: bytes) -> CanFrame:
    """Decode one full-size native UDP-CAN packet."""
    if len(packet) != PACKET_SIZE:
        raise ValueError(f"expected {PACKET_SIZE}-byte packet, got {len(packet)}")

    can_id, dlc, flags = _HEADER.unpack_from(packet)
    if can_id > 0x1FFFFFFF:
        raise ValueError("CAN identifier contains unsupported flag bits")
    if dlc > CLASSIC_CAN_MAX_DLC:
        raise ValueError("bxCAN does not support CAN FD DLC values")

    return CanFrame(can_id, dlc, flags, packet[_HEADER.size:_HEADER.size + dlc])

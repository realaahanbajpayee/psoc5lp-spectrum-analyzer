
"""
PSoC-5LP Spectrum Analyzer
USB CDC Binary Communication Protocol

Matches the firmware implementation in pc_comm.c.

Telemetry:
    144 bytes
    Sync: AA 55
    CRC: CRC-16/CCITT-FALSE
    Magnitudes: uint16 Q12.4 mV

Configuration:
    38 bytes
    Sync: 55 AA
    Five signed Q2.30 Biquad coefficients
"""

from __future__ import annotations

import struct
import binascii
from dataclasses import dataclass
from typing import Sequence


# ============================================================
# PROTOCOL CONSTANTS
# ============================================================

FFT_SIZE = 128
NUM_BINS = 65

TELEMETRY_SIZE = 144
COMMAND_SIZE = 38

TELEMETRY_SYNC = b"\xAA\x55"
ACK_SYNC = b"\xAA\x56"
DIAGNOSTIC_SYNC = b"\xAA\x57"
DIAGNOSTIC_FIELDS = ('dma_notification_drops', 'dma_overruns', 'transition_drops', 'copy_failures', 'dsp_completed', 'usb_queue_drops', 'usb_sent', 'config_tx_drops', 'reconnect_drops', 'ack_drops', 'copy_cycles', 'lpf_cycles', 'dc_cycles', 'window_cycles', 'fft_cycles', 'magnitude_cycles', 'usb_last_cycles', 'usb_max_cycles', 'dsp_stack_words', 'usb_stack_words', 'dsp_max_us', 'cpu_hz')
ACK_ACCEPTED, ACK_APPLIED, ACK_REJECTED, ACK_FAILED, ACK_BUSY = range(1, 6)
COMMAND_SYNC = b"\x55\xAA"

PROTOCOL_VERSION = 1
CMD_SET_CONFIG = 0x01

SUPPORTED_SAMPLE_RATES = (
    10_000,
    25_000,
    50_000,
    100_000,
)

MIN_CUTOFF_HZ = 100
MAX_CUTOFF_NUM = 45
MAX_CUTOFF_DEN = 100

Q30_SCALE = 1 << 30
Q4_SCALE = 16


# ============================================================
# CRC-16/CCITT-FALSE
# ============================================================

def crc16_ccitt_false(data: bytes) -> int:
    """
    CRC-16/CCITT-FALSE.

    Polynomial : 0x1021
    Initial    : 0xFFFF
    RefIn      : False
    RefOut     : False
    XorOut     : 0x0000

    Known test vector:
        b"123456789" -> 0x29B1
    """

    return binascii.crc_hqx(data, 0xFFFF)


def append_crc(packet: bytearray, crc_offset: int) -> None:
    """Calculate and append a little-endian CRC."""

    crc = crc16_ccitt_false(bytes(packet[:crc_offset]))

    struct.pack_into("<H", packet, crc_offset, crc)


def verify_crc(packet: bytes, crc_offset: int) -> bool:
    """Verify a little-endian CRC at the specified offset."""

    if len(packet) < crc_offset + 2:
        return False

    received_crc = struct.unpack_from("<H", packet, crc_offset)[0]

    calculated_crc = crc16_ccitt_false(
        packet[:crc_offset]
    )

    return received_crc == calculated_crc


# ============================================================
# TELEMETRY DATA STRUCTURE
# ============================================================

@dataclass(frozen=True)
class TelemetryFrame:
    fs_hz: int
    update_rate_hz: int
    dsp_time_us: int

    lpf_active: bool
    sequence: int

    bins_raw_q4: tuple[int, ...]

    @property
    def magnitudes_mV(self) -> tuple[float, ...]:
        """Convert Q12.4 millivolts into floating-point mV."""

        return tuple(
            value / Q4_SCALE
            for value in self.bins_raw_q4
        )

    @property
    def frequencies_hz(self) -> tuple[float, ...]:
        """Calculate the actual frequency of every FFT bin."""

        return tuple(
            k * self.fs_hz / FFT_SIZE
            for k in range(NUM_BINS)
        )

    @property
    def nyquist_hz(self) -> float:
        return self.fs_hz / 2.0


@dataclass(frozen=True)
class DiagnosticFrame:
    values: dict[str, int]


def decode_diagnostic(packet: bytes) -> DiagnosticFrame:
    if len(packet) != TELEMETRY_SIZE or packet[:2] != DIAGNOSTIC_SYNC or not verify_crc(packet, 142):
        raise ValueError("Invalid diagnostic CRC or layout")
    if packet[2] != 1:
        raise ValueError("Unknown diagnostic version")
    values = dict(zip(DIAGNOSTIC_FIELDS, struct.unpack_from("<22I", packet, 4)))
    if packet[92:96] == b"UPB1":
        fields = ('usb_in_callbacks','usb_full_packets','usb_short_packets','usb_zlp_packets',
                  'usb_packet_matches','usb_packet_unmatched','usb_arm_irq_cycles_sum',
                  'usb_irq_service_cycles_sum','usb_rearm_samples','usb_irq_rearm_cycles_sum','usb_diag_cycle')
        values.update(zip(fields, struct.unpack_from('<11I', packet, 96)))
    return DiagnosticFrame(values)


def encode_diagnostic(values: dict[str, int]) -> bytes:
    packet = bytearray(TELEMETRY_SIZE)
    packet[:2] = DIAGNOSTIC_SYNC
    packet[2] = 1
    struct.pack_into("<22I", packet, 4, *(values.get(key, 0) for key in DIAGNOSTIC_FIELDS))
    append_crc(packet, 142)
    return bytes(packet)


@dataclass(frozen=True)
class ConfigAck:
    transaction_id: int
    status: int
    detail: int
    active_lpf: bool
    active_fs_hz: int
    requested_fs_hz: int
    cutoff_hz: int


def encode_config_ack(transaction_id: int, status: int, detail: int = 0,
                      active_lpf: bool = False, active_fs_hz: int = 0,
                      requested_fs_hz: int = 0, cutoff_hz: int = 0) -> bytes:
    packet = bytearray(TELEMETRY_SIZE)
    packet[:2] = ACK_SYNC
    struct.pack_into("<BBBBIII", packet, 2, transaction_id, status, detail,
                     int(active_lpf), active_fs_hz, requested_fs_hz, cutoff_hz)
    append_crc(packet, 142)
    return bytes(packet)


def decode_config_ack(packet: bytes) -> ConfigAck:
    if len(packet) != TELEMETRY_SIZE or packet[:2] != ACK_SYNC or not verify_crc(packet, 142):
        raise ValueError("Invalid ACK length, sync or CRC")
    tid, status, detail, lpf, active_fs, requested_fs, fc = struct.unpack_from("<BBBBIII", packet, 2)
    if status not in range(1, 6) or lpf not in (0, 1):
        raise ValueError("Invalid ACK status")
    return ConfigAck(tid, status, detail, bool(lpf), active_fs, requested_fs, fc)


# ============================================================
# TELEMETRY ENCODING
# Used by the protocol test harness.
# ============================================================

def encode_telemetry_frame(
    fs_hz: int,
    update_rate_hz: int,
    dsp_time_us: int,
    lpf_active: bool,
    sequence: int,
    bins_raw_q4: Sequence[int],
) -> bytes:
    """Construct a telemetry frame for protocol testing."""

    if len(bins_raw_q4) != NUM_BINS:
        raise ValueError("Expected exactly 65 spectrum bins.")

    if not 0 <= fs_hz <= 0xFFFFFFFF:
        raise ValueError("Invalid sampling frequency.")

    if not 0 <= update_rate_hz <= 0xFFFF:
        raise ValueError("Update rate does not fit uint16.")

    if not 0 <= dsp_time_us <= 0xFFFF:
        raise ValueError("DSP time does not fit uint16.")

    if not 0 <= sequence <= 0xFF:
        raise ValueError("Sequence must fit uint8.")

    packet = bytearray(TELEMETRY_SIZE)

    packet[0:2] = TELEMETRY_SYNC

    struct.pack_into(
        "<IHHBB",
        packet,
        2,
        fs_hz,
        update_rate_hz,
        dsp_time_us,
        int(lpf_active),
        sequence,
    )

    struct.pack_into(
        "<65H",
        packet,
        12,
        *bins_raw_q4,
    )

    append_crc(packet, 142)

    return bytes(packet)


# ============================================================
# TELEMETRY DECODING
# ============================================================

def decode_telemetry_frame(packet: bytes) -> TelemetryFrame:
    """Decode one complete 144-byte telemetry frame."""

    if len(packet) != TELEMETRY_SIZE:
        raise ValueError(
            f"Expected {TELEMETRY_SIZE} bytes, got {len(packet)}."
        )

    if packet[:2] != TELEMETRY_SYNC:
        raise ValueError("Invalid telemetry synchronization.")

    if not verify_crc(packet, 142):
        raise ValueError("Telemetry CRC mismatch.")

    fs, update_rate, dsp_time, lpf, sequence = (
        struct.unpack_from("<IHHBB", packet, 2)
    )

    if lpf not in (0, 1):
        raise ValueError("Invalid LPF status.")

    bins = struct.unpack_from("<65H", packet, 12)

    return TelemetryFrame(
        fs_hz=fs,
        update_rate_hz=update_rate,
        dsp_time_us=dsp_time,
        lpf_active=bool(lpf),
        sequence=sequence,
        bins_raw_q4=tuple(bins),
    )


# ============================================================
# CONTINUOUS USB BYTE-STREAM PARSER
# ============================================================

class TelemetryParser:
    """
    Reconstruct 144-byte frames from an arbitrary USB CDC
    byte stream.

    USB packet boundaries are deliberately ignored.

    Handles:
        - Fragmented frames.
        - Multiple frames in one receive operation.
        - Invalid CRC.
        - Lost synchronization.
        - Sequence gaps.
    """

    def __init__(self) -> None:

        self.buffer = bytearray()

        self.valid_frames = 0
        self.crc_errors = 0
        self.format_errors = 0
        self.sequence_gaps = 0

        self.last_sequence: int | None = None

    def reset(self) -> None:
        self.buffer.clear()
        self.last_sequence = None

    def feed(self, data: bytes) -> list[TelemetryFrame | ConfigAck | DiagnosticFrame]:

        if not isinstance(data, (bytes, bytearray)):
            raise TypeError("Expected bytes or bytearray.")

        self.buffer.extend(data)

        frames: list[TelemetryFrame | ConfigAck | DiagnosticFrame] = []

        while True:

            # Search for telemetry synchronization.
            syncs = [i for i in (self.buffer.find(TELEMETRY_SYNC), self.buffer.find(ACK_SYNC), self.buffer.find(DIAGNOSTIC_SYNC)) if i >= 0]
            sync_index = min(syncs, default=-1)

            if sync_index < 0:

                # Preserve a possible first sync byte at
                # the end of a fragmented USB receive.
                if self.buffer.endswith(b"\xAA"):
                    self.buffer[:] = b"\xAA"
                else:
                    self.buffer.clear()

                break

            # Discard noise before the synchronization word.
            if sync_index > 0:
                del self.buffer[:sync_index]

            # Wait until an entire logical frame is available.
            if len(self.buffer) < TELEMETRY_SIZE:
                break

            candidate = bytes(
                self.buffer[:TELEMETRY_SIZE]
            )

            try:
                if candidate[:2] == DIAGNOSTIC_SYNC:
                    frames.append(decode_diagnostic(candidate))
                    del self.buffer[:TELEMETRY_SIZE]
                    continue
                if candidate[:2] == ACK_SYNC:
                    frames.append(decode_config_ack(candidate))
                    del self.buffer[:TELEMETRY_SIZE]
                    continue
                frame = decode_telemetry_frame(candidate)

            except ValueError as exc:

                if "CRC" in str(exc):
                    self.crc_errors += 1
                else:
                    self.format_errors += 1

                # Advance one byte and search for the next
                # synchronization word.
                del self.buffer[0]

                continue

            # Track sequence-number discontinuities.
            if self.last_sequence is not None:

                expected = (self.last_sequence + 1) & 0xFF

                difference = (
                    frame.sequence - expected
                ) & 0xFF

                if difference < 128:
                    self.sequence_gaps += difference

            self.last_sequence = frame.sequence

            frames.append(frame)
            self.valid_frames += 1

            del self.buffer[:TELEMETRY_SIZE]

        return frames


# ============================================================
# COMMAND VALIDATION
# ============================================================

def validate_sampling_rate(fs_hz: int) -> None:

    if fs_hz not in SUPPORTED_SAMPLE_RATES:
        raise ValueError(
            f"Unsupported sampling rate: {fs_hz} Hz"
        )


def validate_cutoff(fc_hz: int, fs_hz: int) -> None:

    if fc_hz < MIN_CUTOFF_HZ:
        raise ValueError("Cutoff must be at least 100 Hz.")

    if fc_hz * MAX_CUTOFF_DEN > fs_hz * MAX_CUTOFF_NUM:
        raise ValueError(
            "Cutoff exceeds 0.45 times the sampling frequency."
        )


def validate_biquad(
    coefficients_q30: Sequence[int],
) -> None:
    """
    Validate second-order denominator stability.

    Denominator:
        1 + a1*z^-1 + a2*z^-2

    Strict Jury conditions.
    """

    if len(coefficients_q30) != 5:
        raise ValueError("Five Biquad coefficients are required.")

    for value in coefficients_q30:

        if not -(1 << 31) <= value < (1 << 31):
            raise ValueError("Coefficient outside int32 range.")

    _, _, _, a1, a2 = coefficients_q30

    one = Q30_SCALE

    if one + a1 + a2 <= 0:
        raise ValueError("Unstable Biquad: Jury condition 1.")

    if one - a1 + a2 <= 0:
        raise ValueError("Unstable Biquad: Jury condition 2.")

    if one - a2 <= 0:
        raise ValueError("Unstable Biquad: Jury condition 3.")


# ============================================================
# HOST-TO-DEVICE CONFIGURATION COMMAND
# ============================================================

def encode_set_config(
    fs_hz: int,
    fc_hz: int,
    lpf_enabled: bool,
    coefficients_q30: Sequence[int],
    transaction_id: int = 0,
) -> bytes:
    """
    Generate the 38-byte SET_CONFIG command.

    Layout:
        0-1   Sync
        2     Protocol version
        3     Command ID
        4     Payload length
        5     Transaction ID
        6-9   Sampling frequency
        10-13 Cutoff frequency
        14    LPF enable
        15    Reserved
        16-35 Five signed Q2.30 coefficients
        36-37 CRC
    """

    validate_sampling_rate(fs_hz)
    validate_cutoff(fc_hz, fs_hz)

    if not isinstance(lpf_enabled, bool):
        raise TypeError("lpf_enabled must be bool.")

    if len(coefficients_q30) != 5:
        raise ValueError("Exactly five coefficients required.")

    validate_biquad(coefficients_q30)
    if not 0 <= transaction_id <= 255:
        raise ValueError("Transaction ID must fit one byte.")

    packet = bytearray(COMMAND_SIZE)

    packet[0:2] = COMMAND_SYNC

    packet[2] = PROTOCOL_VERSION
    packet[3] = CMD_SET_CONFIG
    packet[4] = 30
    packet[5] = transaction_id

    struct.pack_into(
        "<II",
        packet,
        6,
        fs_hz,
        fc_hz,
    )

    packet[14] = int(lpf_enabled)
    packet[15] = 0

    struct.pack_into(
        "<5i",
        packet,
        16,
        *coefficients_q30,
    )

    append_crc(packet, 36)

    return bytes(packet)


# ============================================================
# BASIC SELF-TEST
# ============================================================

def self_test() -> None:

    # Standard CRC test vector.
    assert crc16_ccitt_false(b"123456789") == 0x29B1

    # Test identity-filter configuration.
    identity_q30 = (
        Q30_SCALE,
        0,
        0,
        0,
        0,
    )

    command = encode_set_config(
        fs_hz=100000,
        fc_hz=10000,
        lpf_enabled=False,
        coefficients_q30=identity_q30,
    )

    assert len(command) == COMMAND_SIZE
    assert command[:2] == COMMAND_SYNC
    assert verify_crc(command, 36)

    # Construct synthetic telemetry.
    test_bins = tuple(range(NUM_BINS))

    telemetry = encode_telemetry_frame(
        fs_hz=100000,
        update_rate_hz=781,
        dsp_time_us=250,
        lpf_active=False,
        sequence=10,
        bins_raw_q4=test_bins,
    )

    assert len(telemetry) == TELEMETRY_SIZE
    assert verify_crc(telemetry, 142)

    # Test decoding.
    decoded = decode_telemetry_frame(telemetry)

    assert decoded.fs_hz == 100000
    assert decoded.update_rate_hz == 781
    assert decoded.dsp_time_us == 250
    assert decoded.sequence == 10

    assert decoded.bins_raw_q4 == test_bins

    assert decoded.magnitudes_mV[16] == 1.0

    # Test fragmented CDC stream reconstruction.
    parser = TelemetryParser()

    assert parser.feed(telemetry[:17]) == []

    assert parser.feed(telemetry[17:80]) == []

    frames = parser.feed(telemetry[80:])

    assert len(frames) == 1

    assert frames[0].sequence == 10

    # Test two concatenated logical frames.
    frame2 = encode_telemetry_frame(
        fs_hz=50000,
        update_rate_hz=390,
        dsp_time_us=300,
        lpf_active=True,
        sequence=11,
        bins_raw_q4=test_bins,
    )

    frames = parser.feed(telemetry + frame2)

    assert len(frames) == 2

    assert frames[0].fs_hz == 100000
    assert frames[1].fs_hz == 50000

    # Test CRC error and recovery.
    bad_frame = bytearray(telemetry)
    bad_frame[30] ^= 0x01

    frames = parser.feed(
        bytes(bad_frame) + telemetry
    )

    assert len(frames) == 1
    assert parser.crc_errors == 1

    print("CRC-16 test vector             : PASS")
    print("38-byte configuration packet   : PASS")
    print("144-byte telemetry packet      : PASS")
    print("Q12.4 magnitude decoding       : PASS")
    print("Fragmented USB stream parsing  : PASS")
    print("Multiple-frame parsing         : PASS")
    print("CRC error recovery             : PASS")


if __name__ == "__main__":
    self_test()

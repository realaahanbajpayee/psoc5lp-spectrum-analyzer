
"""
PSoC-5LP Spectrum Analyzer
Configurable Digital Butterworth LPF Design

Filter:
    Second-order digital Butterworth low-pass.

Coefficient convention:
    H(z) = (b0 + b1*z^-1 + b2*z^-2)
           --------------------------------
           (1 + a1*z^-1 + a2*z^-2)

Coefficient order:
    b0, b1, b2, a1, a2

Representation:
    Signed Q2.30 (int32)

The frequency response is calculated from the
actual quantized coefficients sent to the PSoC.
"""

from __future__ import annotations

import math
import struct

from dataclasses import dataclass

import numpy as np
from scipy.signal import butter, freqz

from protocol import (
    Q30_SCALE,
    SUPPORTED_SAMPLE_RATES,
    MIN_CUTOFF_HZ,
    MAX_CUTOFF_NUM,
    MAX_CUTOFF_DEN,
    encode_set_config,
)


# ============================================================
# CONSTANTS
# ============================================================

FILTER_ORDER = 2

INT32_MIN = -(1 << 31)
INT32_MAX = (1 << 31) - 1

DEFAULT_RESPONSE_POINTS = 2049

DB_FLOOR = 1e-12


# ============================================================
# FILTER DATA STRUCTURE
# ============================================================

@dataclass(frozen=True)
class FilterDesign:

    fs_hz: int
    fc_hz: int

    # Floating-point design coefficients
    b_float: tuple[float, float, float]
    a_float: tuple[float, float, float]

    # Quantized coefficients
    coefficients_q30: tuple[int, int, int, int, int]

    @property
    def coefficients_float_q30(self) -> tuple[float, ...]:
        """Floating-point values reconstructed from Q2.30."""

        return tuple(
            value / Q30_SCALE
            for value in self.coefficients_q30
        )

    @property
    def quantized_b(self) -> np.ndarray:

        return np.asarray(
            self.coefficients_q30[:3],
            dtype=np.float64
        ) / Q30_SCALE

    @property
    def quantized_a(self) -> np.ndarray:

        return np.asarray(
            [
                Q30_SCALE,
                self.coefficients_q30[3],
                self.coefficients_q30[4],
            ],
            dtype=np.float64
        ) / Q30_SCALE

    @property
    def quantization_error(self) -> tuple[float, ...]:
        """Coefficient quantization errors."""

        original = (
            *self.b_float,
            self.a_float[1],
            self.a_float[2],
        )

        quantized = self.coefficients_float_q30

        return tuple(
            q - f
            for q, f in zip(quantized, original)
        )


# ============================================================
# PARAMETER VALIDATION
# ============================================================

def validate_filter_parameters(
    fs_hz: int,
    fc_hz: int,
) -> None:

    if fs_hz not in SUPPORTED_SAMPLE_RATES:
        raise ValueError(
            f"Unsupported sampling frequency: {fs_hz} Hz"
        )

    if fc_hz < MIN_CUTOFF_HZ:
        raise ValueError(
            f"Cutoff must be at least {MIN_CUTOFF_HZ} Hz."
        )

    if (
        fc_hz * MAX_CUTOFF_DEN
        > fs_hz * MAX_CUTOFF_NUM
    ):
        raise ValueError(
            "Cutoff cannot exceed 0.45 * sampling frequency."
        )

    if fc_hz >= fs_hz / 2:
        raise ValueError(
            "Cutoff must be below Nyquist frequency."
        )


# ============================================================
# Q2.30 QUANTIZATION
# ============================================================

def quantize_q30(value: float) -> int:
    """
    Convert a floating-point coefficient into signed Q2.30.

    Range:
        -2.0 <= value < 2.0

    Uses rounding to nearest integer.
    """

    if not math.isfinite(value):
        raise ValueError("Coefficient must be finite.")

    quantized = int(round(value * Q30_SCALE))

    if not INT32_MIN <= quantized <= INT32_MAX:
        raise OverflowError(
            f"Coefficient {value} cannot be represented in Q2.30."
        )

    return quantized


def dequantize_q30(value: int) -> float:

    if not INT32_MIN <= value <= INT32_MAX:
        raise ValueError("Invalid signed Q2.30 integer.")

    return value / Q30_SCALE


# ============================================================
# QUANTIZED BIQUAD STABILITY VALIDATION
# ============================================================

def validate_quantized_stability(
    coefficients_q30: tuple[int, int, int, int, int],
) -> None:
    """
    Second-order Jury stability test.

    Denominator:
        1 + a1*z^-1 + a2*z^-2

    Conditions:
        1 + a1 + a2 > 0
        1 - a1 + a2 > 0
        1 - a2 > 0

    All operations are performed using integers,
    matching the PSoC firmware validation.
    """

    if len(coefficients_q30) != 5:
        raise ValueError("Expected five filter coefficients.")

    b0, b1, b2, a1, a2 = coefficients_q30

    one = Q30_SCALE

    condition_1 = one + a1 + a2
    condition_2 = one - a1 + a2
    condition_3 = one - a2

    if condition_1 <= 0:
        raise ValueError(
            "Quantized filter is unstable: Jury condition 1."
        )

    if condition_2 <= 0:
        raise ValueError(
            "Quantized filter is unstable: Jury condition 2."
        )

    if condition_3 <= 0:
        raise ValueError(
            "Quantized filter is unstable: Jury condition 3."
        )


# ============================================================
# BUTTERWORTH FILTER DESIGN
# ============================================================

def design_butterworth_q30(
    fs_hz: int,
    fc_hz: int,
) -> FilterDesign:
    """
    Generate a second-order Butterworth LPF.

    Returns both floating-point and quantized coefficients.

    The quantized coefficients are checked for stability
    before being returned.
    """

    validate_filter_parameters(fs_hz, fc_hz)

    # Design normalized digital Butterworth LPF.
    #
    # Using fs explicitly means fc_hz is specified in Hz.
    b, a = butter(
        FILTER_ORDER,
        fc_hz,
        btype="lowpass",
        analog=False,
        output="ba",
        fs=fs_hz,
    )

    # Normalize denominator a0.
    if abs(a[0]) < 1e-15:
        raise ArithmeticError("Invalid denominator coefficient.")

    b = b / a[0]
    a = a / a[0]

    # Five coefficients in firmware order.
    coefficients_float = (
        float(b[0]),
        float(b[1]),
        float(b[2]),
        float(a[1]),
        float(a[2]),
    )

    # Signed Q2.30 conversion.
    coefficients_q30 = tuple(
        quantize_q30(value)
        for value in coefficients_float
    )

    # Verify stability AFTER quantization.
    validate_quantized_stability(coefficients_q30)

    return FilterDesign(
        fs_hz=fs_hz,
        fc_hz=fc_hz,
        b_float=tuple(float(v) for v in b),
        a_float=tuple(float(v) for v in a),
        coefficients_q30=coefficients_q30,
    )


# ============================================================
# FREQUENCY RESPONSE
# ============================================================

def calculate_frequency_response(
    design: FilterDesign,
    points: int = DEFAULT_RESPONSE_POINTS,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """
    Calculate frequency response using the actual Q2.30
    coefficients.

    Returns:
        frequencies_hz
        magnitude_linear
        magnitude_db

    Includes Nyquist frequency.
    """

    if points < 2:
        raise ValueError("At least two response points required.")

    b = design.quantized_b
    a = design.quantized_a

    frequencies, response = freqz(
        b,
        a,
        worN=points,
        fs=design.fs_hz,
        include_nyquist=True,
    )

    magnitude = np.abs(response)

    magnitude_db = 20.0 * np.log10(
        np.maximum(magnitude, DB_FLOOR)
    )

    return frequencies, magnitude, magnitude_db


# ============================================================
# CUTOFF ATTENUATION VERIFICATION
# ============================================================

def get_cutoff_gain_db(
    design: FilterDesign,
) -> float:
    """
    Evaluate the quantized filter exactly at fc.

    An ideal Butterworth cutoff is approximately -3.0103 dB.
    """

    frequencies, response = freqz(
        design.quantized_b,
        design.quantized_a,
        worN=np.asarray([design.fc_hz], dtype=np.float64),
        fs=design.fs_hz,
    )

    if not np.isfinite(frequencies[0]):
        raise ArithmeticError("Invalid cutoff response.")

    gain = abs(response[0])

    if gain <= 0:
        raise ArithmeticError("Invalid zero filter response.")

    return float(20.0 * np.log10(gain))


# ============================================================
# COEFFICIENT SERIALIZATION
# ============================================================

def pack_coefficients_q30(
    coefficients_q30: tuple[int, int, int, int, int],
) -> bytes:
    """
    Pack coefficients in exact firmware order.

    Output:
        20 bytes, little-endian signed int32.
    """

    if len(coefficients_q30) != 5:
        raise ValueError("Five coefficients are required.")

    validate_quantized_stability(coefficients_q30)

    return struct.pack(
        "<5i",
        *coefficients_q30,
    )


# ============================================================
# COMPLETE CONFIGURATION COMMAND
# ============================================================

def create_filter_command(
    fs_hz: int,
    fc_hz: int,
    enable: bool = True,
) -> tuple[FilterDesign, bytes]:
    """
    Generate filter and complete 38-byte PSoC command.

    The command uses the same protocol encoder as the
    communication module.
    """

    design = design_butterworth_q30(
        fs_hz,
        fc_hz,
    )

    command = encode_set_config(
        fs_hz=fs_hz,
        fc_hz=fc_hz,
        lpf_enabled=enable,
        coefficients_q30=design.coefficients_q30,
    )

    return design, command


# ============================================================
# SELF-TEST
# ============================================================

def self_test() -> None:

    print("=" * 75)
    print("PSoC-5LP Q2.30 BUTTERWORTH DESIGN VERIFICATION")
    print("=" * 75)

    test_cases = [
        (10_000, 100),
        (10_000, 1_000),
        (10_000, 4_500),

        (25_000, 100),
        (25_000, 2_500),
        (25_000, 11_250),

        (50_000, 100),
        (50_000, 5_000),
        (50_000, 22_500),

        (100_000, 100),
        (100_000, 10_000),
        (100_000, 45_000),
    ]

    print(f"\nTesting {len(test_cases)} filter configurations.\n")

    print(
        f"{'fs (Hz)':>10} | "
        f"{'fc (Hz)':>10} | "
        f"{'Cutoff gain':>13} | "
        f"{'Stability':>10} | "
        f"{'Command':>8}"
    )

    print("-" * 75)

    for fs, fc in test_cases:

        design, command = create_filter_command(
            fs,
            fc,
            enable=True,
        )

        cutoff_gain = get_cutoff_gain_db(design)

        stability = "PASS" if True else "FAIL"

        print(
            f"{fs:10d} | "
            f"{fc:10d} | "
            f"{cutoff_gain:12.5f} dB | "
            f"{stability:>10} | "
            f"{len(command):8d} B"
        )

        assert len(command) == 38

        assert (
            abs(cutoff_gain + 3.0103) < 0.01
        ), (
            f"Unexpected cutoff gain at fs={fs}, fc={fc}: "
            f"{cutoff_gain:.5f} dB"
        )

    print("\n" + "=" * 75)
    print("ALL FILTER CONFIGURATION TESTS PASSED")
    print("=" * 75)


if __name__ == "__main__":
    self_test()

"""Cross-language Flower SecAgg+ configuration contract.

The canonical byte layout is intentionally identical to
mycelix-fl-core/src/flower_secagg_plus.rs. Do not change either encoding
without incrementing FLOWER_CONFIG_SCHEMA_VERSION in both implementations.
"""

from __future__ import annotations

from dataclasses import dataclass
import hashlib
import struct
from typing import Final

FLOWER_CONFIG_SCHEMA_VERSION: Final[int] = 1
FLOWER_BACKEND_ID: Final[str] = "flower-secagg-plus"
FLOWER_BACKEND_VERSION: Final[str] = "1.46.0"
FLOWER_PROTOCOL_WIRE_VERSION: Final[int] = 1
FLOWER_DECIMAL_SCALE: Final[int] = 1_000_000
MAX_EXACT_F64_INTEGER: Final[int] = 1 << 53
MAX_U32: Final[int] = (1 << 32) - 1
MAX_U64: Final[int] = (1 << 64) - 1
_DOMAIN: Final[bytes] = b"mycelix.fl.flower-secagg-plus-config.v1\0"


class FlowerConfigError(ValueError):
    """A structurally invalid or non-canonical Flower configuration."""


def _uint(name: str, value: object, maximum: int) -> int:
    # bool is an int subclass in Python; reject it to preserve Rust parity.
    if type(value) is not int or value < 0 or value > maximum:
        raise FlowerConfigError(f"{name} must be an unsigned integer in range")
    return value


@dataclass(frozen=True, slots=True)
class FlowerSecAggPlusConfig:
    """Exact protocol parameters passed to Flower's SecAggPlusWorkflow.

    Integer micro-units avoid JSON float ambiguity. Share counts are absolute
    integers; proportion-based Flower configuration is deliberately excluded.
    """

    num_shares: int
    reconstruction_threshold: int
    max_weight_micros: int
    clipping_range_micros: int
    quantization_range: int
    modulus_range: int
    timeout_ms: int | None

    def validate(self) -> None:
        num_shares = _uint("num_shares", self.num_shares, MAX_U32)
        threshold = _uint(
            "reconstruction_threshold", self.reconstruction_threshold, MAX_U32
        )
        max_weight = _uint("max_weight_micros", self.max_weight_micros, MAX_U64)
        clipping = _uint(
            "clipping_range_micros", self.clipping_range_micros, MAX_U64
        )
        quantization = _uint("quantization_range", self.quantization_range, MAX_U64)
        modulus = _uint("modulus_range", self.modulus_range, MAX_U64)

        if num_shares <= 2:
            raise FlowerConfigError("num_shares must be greater than two")
        if num_shares % 2 == 0:
            raise FlowerConfigError("num_shares must be odd to prevent runtime mutation")
        if threshold < 2:
            raise FlowerConfigError("reconstruction_threshold must be at least two")
        if threshold >= num_shares:
            raise FlowerConfigError(
                "reconstruction_threshold must be less than num_shares"
            )

        for name, value in (
            ("max_weight_micros", max_weight),
            ("clipping_range_micros", clipping),
            ("quantization_range", quantization),
            ("modulus_range", modulus),
        ):
            if value == 0:
                raise FlowerConfigError(f"{name} must be greater than zero")

        if modulus <= quantization:
            raise FlowerConfigError("modulus_range must exceed quantization_range")
        if modulus & (modulus - 1):
            raise FlowerConfigError("modulus_range must be a power of two")
        if num_shares > modulus // quantization:
            raise FlowerConfigError(
                "num_shares exceeds modulus_range / quantization_range"
            )

        for name, value in (
            ("max_weight_micros", max_weight),
            ("clipping_range_micros", clipping),
        ):
            if value > MAX_EXACT_F64_INTEGER:
                raise FlowerConfigError(
                    f"{name} exceeds the exact binary64 integer range"
                )

        if self.timeout_ms is not None:
            timeout = _uint("timeout_ms", self.timeout_ms, MAX_U64)
            if timeout == 0:
                raise FlowerConfigError("timeout_ms must be greater than zero")
            if timeout > MAX_EXACT_F64_INTEGER:
                raise FlowerConfigError(
                    "timeout_ms exceeds the exact binary64 integer range"
                )

    def validate_for_cohort(self, cohort_size: int) -> None:
        self.validate()
        cohort = _uint("cohort_size", cohort_size, MAX_U32)
        if cohort == 0:
            raise FlowerConfigError("cohort_size must be greater than zero")
        if cohort < self.num_shares:
            raise FlowerConfigError(
                "cohort_size must be greater than or equal to num_shares"
            )

    def canonical_bytes(self) -> bytes:
        """Return the Rust-compatible domain-separated binary encoding."""
        self.validate()
        encoded = bytearray(_DOMAIN)
        encoded.extend(
            struct.pack(
                ">HIIQQQQB",
                FLOWER_CONFIG_SCHEMA_VERSION,
                self.num_shares,
                self.reconstruction_threshold,
                self.max_weight_micros,
                self.clipping_range_micros,
                self.quantization_range,
                self.modulus_range,
                1 if self.timeout_ms is not None else 0,
            )
        )
        if self.timeout_ms is not None:
            encoded.extend(struct.pack(">Q", self.timeout_ms))
        return bytes(encoded)

    def canonical_digest(self) -> bytes:
        """Return SHA-256 of canonical bytes; this is not a signature."""
        return hashlib.sha256(self.canonical_bytes()).digest()

    def validate_manifest_binding(
        self,
        *,
        backend_id: str,
        backend_protocol_version: str,
        protocol_wire_version: int,
        backend_config_digest: bytes,
    ) -> None:
        """Require an exact manifest-to-runtime configuration binding."""
        self.validate()
        if backend_id != FLOWER_BACKEND_ID:
            raise FlowerConfigError("manifest backend_id mismatch")
        if backend_protocol_version != FLOWER_BACKEND_VERSION:
            raise FlowerConfigError("manifest backend protocol version mismatch")
        if type(protocol_wire_version) is not int:
            raise FlowerConfigError("manifest wire version must be an integer")
        if protocol_wire_version != FLOWER_PROTOCOL_WIRE_VERSION:
            raise FlowerConfigError("manifest protocol wire version mismatch")
        if type(backend_config_digest) is not bytes or len(backend_config_digest) != 32:
            raise FlowerConfigError("manifest backend_config_digest must be 32 bytes")
        if backend_config_digest != self.canonical_digest():
            raise FlowerConfigError("manifest backend_config_digest mismatch")

    def to_flower_kwargs(self) -> dict[str, int | float | None]:
        """Project validated fixed-point values into Flower 1.46.0 arguments."""
        self.validate()
        return {
            "num_shares": self.num_shares,
            "reconstruction_threshold": self.reconstruction_threshold,
            "max_weight": self.max_weight_micros / FLOWER_DECIMAL_SCALE,
            "clipping_range": self.clipping_range_micros / FLOWER_DECIMAL_SCALE,
            "quantization_range": self.quantization_range,
            "modulus_range": self.modulus_range,
            "timeout": (
                None if self.timeout_ms is None else self.timeout_ms / 1_000.0
            ),
        }

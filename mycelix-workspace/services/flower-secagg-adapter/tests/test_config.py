from __future__ import annotations

from dataclasses import replace
import unittest

from mycelix_flower_secagg.config import (
    FLOWER_BACKEND_ID,
    FLOWER_BACKEND_VERSION,
    FLOWER_PROTOCOL_WIRE_VERSION,
    FlowerConfigError,
    FlowerSecAggPlusConfig,
)


def reference_config() -> FlowerSecAggPlusConfig:
    return FlowerSecAggPlusConfig(
        num_shares=3,
        reconstruction_threshold=2,
        max_weight_micros=9_000_000_000,
        clipping_range_micros=8_000_000,
        quantization_range=4_194_304,
        modulus_range=4_294_967_296,
        timeout_ms=120_000,
    )


class FlowerConfigTests(unittest.TestCase):
    def test_cross_language_golden_digest_matches_rust(self) -> None:
        config = reference_config()
        self.assertEqual(len(config.canonical_bytes()), 91)
        self.assertEqual(
            config.canonical_digest().hex(),
            "a401d3d5c1e62a743eb5e0daf6289b1f2a897d6dbc4428911d4c1888a4f055aa",
        )

    def test_exact_flower_projection(self) -> None:
        self.assertEqual(
            reference_config().to_flower_kwargs(),
            {
                "num_shares": 3,
                "reconstruction_threshold": 2,
                "max_weight": 9000.0,
                "clipping_range": 8.0,
                "quantization_range": 4_194_304,
                "modulus_range": 4_294_967_296,
                "timeout": 120.0,
            },
        )

    def test_manifest_binding_requires_exact_backend_and_digest(self) -> None:
        config = reference_config()
        config.validate_manifest_binding(
            backend_id=FLOWER_BACKEND_ID,
            backend_protocol_version=FLOWER_BACKEND_VERSION,
            protocol_wire_version=FLOWER_PROTOCOL_WIRE_VERSION,
            backend_config_digest=config.canonical_digest(),
        )
        with self.assertRaises(FlowerConfigError):
            config.validate_manifest_binding(
                backend_id=FLOWER_BACKEND_ID,
                backend_protocol_version="1.45.0",
                protocol_wire_version=FLOWER_PROTOCOL_WIRE_VERSION,
                backend_config_digest=config.canonical_digest(),
            )
        with self.assertRaises(FlowerConfigError):
            config.validate_manifest_binding(
                backend_id=FLOWER_BACKEND_ID,
                backend_protocol_version=FLOWER_BACKEND_VERSION,
                protocol_wire_version=FLOWER_PROTOCOL_WIRE_VERSION,
                backend_config_digest=bytes(32),
            )

    def test_each_protocol_parameter_is_committed(self) -> None:
        original = reference_config()
        original_digest = original.canonical_digest()

        changed = replace(original, num_shares=5)
        self.assertNotEqual(changed.canonical_digest(), original_digest)

        changed = replace(original, num_shares=5, reconstruction_threshold=3)
        baseline = replace(original, num_shares=5)
        self.assertNotEqual(changed.canonical_digest(), baseline.canonical_digest())

        for field, value in (
            ("max_weight_micros", original.max_weight_micros + 1),
            ("clipping_range_micros", original.clipping_range_micros + 1),
            ("quantization_range", original.quantization_range + 1),
            ("modulus_range", original.modulus_range * 2),
            ("timeout_ms", None),
        ):
            self.assertNotEqual(
                replace(original, **{field: value}).canonical_digest(),
                original_digest,
            )

    def test_rejects_flower_unsafe_share_and_threshold_values(self) -> None:
        original = reference_config()
        for shares in (0, 1, 2, 4):
            with self.subTest(shares=shares):
                with self.assertRaises(FlowerConfigError):
                    replace(original, num_shares=shares).validate()

        for threshold in (0, 1, 3):
            with self.subTest(threshold=threshold):
                with self.assertRaises(FlowerConfigError):
                    replace(original, reconstruction_threshold=threshold).validate()

    def test_rejects_modulus_mismatch_overflow_and_bool_integer(self) -> None:
        original = reference_config()
        invalid_configs = (
            replace(original, modulus_range=original.quantization_range),
            replace(original, modulus_range=original.quantization_range + 1),
            replace(original, num_shares=1025),
            replace(original, num_shares=True),
        )
        for config in invalid_configs:
            with self.subTest(config=config):
                with self.assertRaises(FlowerConfigError):
                    config.validate()

    def test_rejects_cohort_below_share_requirement(self) -> None:
        config = reference_config()
        config.validate_for_cohort(3)
        with self.assertRaises(FlowerConfigError):
            config.validate_for_cohort(2)
        with self.assertRaises(FlowerConfigError):
            config.validate_for_cohort(0)


if __name__ == "__main__":
    unittest.main()

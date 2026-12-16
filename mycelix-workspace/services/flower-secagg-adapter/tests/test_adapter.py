from __future__ import annotations

from types import SimpleNamespace
import unittest

from mycelix_flower_secagg.adapter import (
    FailClosedSecAggPlusWorkflow,
    _validate_strategy,
    build_client_app,
    build_server_app,
    guard_client_factory,
    make_server_main,
)
from mycelix_flower_secagg.config import FlowerSecAggPlusConfig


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


class AdapterGateTests(unittest.TestCase):
    def test_client_authorization_precedes_client_factory(self) -> None:
        calls: list[str] = []

        def client_factory(context: object) -> object:
            calls.append("client")
            return object()

        guarded = guard_client_factory(
            client_factory,
            lambda context, config: False,
            reference_config(),
        )
        with self.assertRaises(PermissionError):
            guarded(object())
        self.assertEqual(calls, [])

    def test_truthy_non_boolean_is_not_authorization(self) -> None:
        guarded = guard_client_factory(
            lambda context: object(),
            lambda context, config: 1,
            reference_config(),
        )
        with self.assertRaises(PermissionError):
            guarded(object())

    def test_authorized_client_factory_is_called_once(self) -> None:
        expected = object()
        calls: list[object] = []
        guarded = guard_client_factory(
            lambda context: calls.append(context) or expected,
            lambda context, config: True,
            reference_config(),
        )
        context = object()
        self.assertIs(guarded(context), expected)
        self.assertEqual(calls, [context])

    def test_denied_round_never_constructs_strategy(self) -> None:
        calls: list[str] = []

        def strategy_factory(context: object) -> object:
            calls.append("strategy")
            raise AssertionError("strategy must not be built before authorization")

        main = make_server_main(
            reference_config(),
            strategy_factory,
            lambda context, config: False,
        )
        with self.assertRaises(PermissionError):
            main(object(), object())
        self.assertEqual(calls, [])

    def test_authorizer_exception_fails_closed(self) -> None:
        def denied(context: object, config: FlowerSecAggPlusConfig) -> bool:
            raise RuntimeError("simulated authority service failure")

        guarded = guard_client_factory(lambda context: object(), denied, reference_config())
        with self.assertRaises(PermissionError):
            guarded(object())

    def test_strategy_must_disable_client_evaluation_and_metrics(self) -> None:
        config = reference_config()
        good = SimpleNamespace(
            fraction_evaluate=0.0,
            fit_metrics_aggregation_fn=None,
            min_fit_clients=3,
            min_available_clients=3,
        )
        _validate_strategy(good, config)

        bad_evaluation = SimpleNamespace(
            fraction_evaluate=0.1,
            fit_metrics_aggregation_fn=None,
            min_fit_clients=3,
            min_available_clients=3,
        )
        with self.assertRaises(ValueError):
            _validate_strategy(bad_evaluation, config)

        bad_metrics = SimpleNamespace(
            fraction_evaluate=0.0,
            fit_metrics_aggregation_fn=lambda metrics: {},
            min_fit_clients=3,
            min_available_clients=3,
        )
        with self.assertRaises(ValueError):
            _validate_strategy(bad_metrics, config)

    def test_strategy_cohort_minimum_is_checked(self) -> None:
        bad = SimpleNamespace(
            fraction_evaluate=0.0,
            fit_metrics_aggregation_fn=None,
            min_fit_clients=2,
            min_available_clients=2,
        )
        with self.assertRaises(ValueError):
            _validate_strategy(bad, reference_config())

    def test_flower_apps_and_workflow_use_pinned_builtin_secagg_plus(self) -> None:
        config = reference_config()
        client_app = build_client_app(
            config, lambda context: object(), lambda context, cfg: True
        )
        server_app = build_server_app(
            config,
            lambda context: SimpleNamespace(
                fraction_evaluate=0.0,
                fit_metrics_aggregation_fn=None,
                min_fit_clients=3,
                min_available_clients=3,
            ),
            lambda context, cfg: True,
        )
        self.assertIsNotNone(client_app)
        self.assertIsNotNone(server_app)

        workflow = FailClosedSecAggPlusWorkflow(config)
        kwargs = config.to_flower_kwargs()
        self.assertEqual(workflow.num_shares, kwargs["num_shares"])
        self.assertEqual(
            workflow.reconstruction_threshold, kwargs["reconstruction_threshold"]
        )
        self.assertEqual(workflow.modulus_range, kwargs["modulus_range"])


if __name__ == "__main__":
    unittest.main()

from __future__ import annotations

from types import SimpleNamespace
import unittest
from unittest.mock import patch

from flwr.client.mod import secaggplus_mod
from flwr.server import LegacyContext
from flwr.server.workflow import SecAggPlusWorkflow

from mycelix_flower_secagg.adapter import (
    FailClosedSecAggPlusWorkflow,
    _validate_strategy,
    build_client_app,
    build_server_app,
    make_client_authorization_mod,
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


def fake_message() -> SimpleNamespace:
    return SimpleNamespace(
        metadata=SimpleNamespace(message_type="train"),
        content=SimpleNamespace(),
    )


class AdapterGateTests(unittest.TestCase):
    def test_client_authorization_denies_before_next_modifier(self) -> None:
        events: list[str] = []
        mod = make_client_authorization_mod(
            reference_config(),
            lambda message, context, config: events.append("authorize") or False,
        )

        def call_next(message: object, context: object) -> object:
            events.append("next")
            return object()

        with self.assertRaises(PermissionError):
            mod(fake_message(), object(), call_next)
        self.assertEqual(events, ["authorize"])

    def test_truthy_non_boolean_is_not_client_authorization(self) -> None:
        mod = make_client_authorization_mod(
            reference_config(),
            lambda message, context, config: 1,
        )
        with self.assertRaises(PermissionError):
            mod(fake_message(), object(), lambda message, context: object())

    def test_client_authorization_exception_fails_closed(self) -> None:
        def denied(message: object, context: object, config: FlowerSecAggPlusConfig) -> bool:
            raise RuntimeError("simulated authority service failure")

        mod = make_client_authorization_mod(reference_config(), denied)
        with self.assertRaises(PermissionError):
            mod(fake_message(), object(), lambda message, context: object())

    def test_authorized_message_reaches_next_modifier(self) -> None:
        events: list[str] = []
        message = fake_message()
        context = object()
        expected = object()
        mod = make_client_authorization_mod(
            reference_config(),
            lambda received, received_context, config: (
                events.append("authorize")
                or (received is message and received_context is context)
            ),
        )

        def call_next(received: object, received_context: object) -> object:
            events.append("secagg")
            self.assertIs(received, message)
            self.assertIs(received_context, context)
            return expected

        self.assertIs(mod(message, context, call_next), expected)
        self.assertEqual(events, ["authorize", "secagg"])

    def test_client_app_places_authority_gate_outside_flower_secagg_mod(self) -> None:
        client_app = build_client_app(
            reference_config(),
            lambda context: object(),
            lambda message, context, config: True,
        )
        self.assertEqual(len(client_app._mods), 2)
        self.assertIs(client_app._mods[1], secaggplus_mod)
        self.assertIsNot(client_app._mods[0], secaggplus_mod)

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

    def test_authorized_server_round_builds_legacy_context_and_secagg_workflow(self) -> None:
        config = reference_config()
        context = SimpleNamespace(
            run_id=1,
            node_id=0,
            node_config={},
            state=SimpleNamespace(),
            run_config={"num-server-rounds": 2},
            series_id=0,
        )
        strategy = SimpleNamespace(
            fraction_evaluate=0.0,
            fit_metrics_aggregation_fn=None,
            min_fit_clients=3,
            min_available_clients=3,
        )
        observed: dict[str, object] = {}

        class FakeDefaultWorkflow:
            def __init__(self, *, fit_workflow: object) -> None:
                observed["fit_workflow"] = fit_workflow

            def __call__(self, grid: object, legacy_context: object) -> None:
                observed["grid"] = grid
                observed["legacy_context"] = legacy_context

        grid = object()
        main = make_server_main(
            config,
            lambda received_context: strategy,
            lambda received_context, received_config: True,
        )
        with patch("flwr.server.workflow.DefaultWorkflow", FakeDefaultWorkflow):
            main(grid, context)

        legacy_context = observed["legacy_context"]
        self.assertIsInstance(legacy_context, LegacyContext)
        self.assertIs(observed["grid"], grid)
        self.assertIs(legacy_context.strategy, strategy)
        self.assertEqual(legacy_context.config.num_rounds, 2)
        self.assertIsInstance(observed["fit_workflow"], FailClosedSecAggPlusWorkflow)

    def test_aborted_flower_stage_cannot_be_reported_as_completed(self) -> None:
        workflow = FailClosedSecAggPlusWorkflow(reference_config())
        legacy_context = LegacyContext(
            SimpleNamespace(
                run_id=1,
                node_id=0,
                node_config={},
                state=SimpleNamespace(),
                run_config={},
                series_id=0,
            )
        )

        with (
            patch.object(SecAggPlusWorkflow, "setup_stage", return_value=False),
            patch.object(SecAggPlusWorkflow, "share_keys_stage", return_value=True),
            patch.object(
                SecAggPlusWorkflow, "collect_masked_vectors_stage", return_value=True
            ),
            patch.object(SecAggPlusWorkflow, "unmask_stage", return_value=True),
        ):
            with self.assertRaises(RuntimeError):
                workflow(object(), legacy_context)

    def test_flower_stages_must_all_succeed_for_round_acceptance(self) -> None:
        workflow = FailClosedSecAggPlusWorkflow(reference_config())
        legacy_context = LegacyContext(
            SimpleNamespace(
                run_id=1,
                node_id=0,
                node_config={},
                state=SimpleNamespace(),
                run_config={},
                series_id=0,
            )
        )

        with (
            patch.object(SecAggPlusWorkflow, "setup_stage", return_value=True),
            patch.object(SecAggPlusWorkflow, "share_keys_stage", return_value=True),
            patch.object(
                SecAggPlusWorkflow, "collect_masked_vectors_stage", return_value=True
            ),
            patch.object(SecAggPlusWorkflow, "unmask_stage", return_value=True),
        ):
            workflow(object(), legacy_context)
        self.assertEqual(workflow._stage_success, [True, True, True, True])

    def test_authorizer_exception_fails_closed_on_server(self) -> None:
        def denied(context: object, config: FlowerSecAggPlusConfig) -> bool:
            raise RuntimeError("simulated authority service failure")

        main = make_server_main(reference_config(), lambda context: object(), denied)
        with self.assertRaises(PermissionError):
            main(object(), object())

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
            config,
            lambda context: object(),
            lambda message, context, cfg: True,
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

"""Thin, fail-closed adapter for Flower 1.46.0 SecAgg+.

No protocol secrets, masks, shares, ciphertexts, model arrays, or per-client
metrics are logged or persisted here. Mycelix authorization is supplied by
injected callbacks which must independently verify the relevant authority,
consent, round and key-epoch receipts before returning the literal bool True.
"""

from __future__ import annotations

from collections.abc import Callable
from typing import Any

from .config import FlowerSecAggPlusConfig

Authorize = Callable[[Any, FlowerSecAggPlusConfig], bool]
ClientFactory = Callable[[Any], Any]
StrategyFactory = Callable[[Any], Any]


def guard_client_factory(
    client_factory: ClientFactory,
    authorize_client: Authorize,
    config: FlowerSecAggPlusConfig,
) -> ClientFactory:
    """Authorize before invoking user code that may open local training data."""
    config.validate()

    def guarded(context: Any) -> Any:
        try:
            decision = authorize_client(context, config)
        except Exception as exc:
            raise PermissionError("Mycelix client authorization failed") from exc
        if decision is not True:
            raise PermissionError("Mycelix client participation is not authorized")

        client = client_factory(context)
        if client is None:
            raise RuntimeError("authorized Flower client factory returned no client")
        return client

    return guarded


def _validate_strategy(strategy: Any, config: FlowerSecAggPlusConfig) -> None:
    """Reject strategy settings that would expose client-side evaluation/metrics."""
    fraction_evaluate = getattr(strategy, "fraction_evaluate", None)
    if type(fraction_evaluate) not in (int, float) or fraction_evaluate != 0:
        raise ValueError("Flower strategy must disable per-client evaluation")

    metrics_aggregator = getattr(strategy, "fit_metrics_aggregation_fn", None)
    if metrics_aggregator is not None:
        raise ValueError("per-client fit-metric aggregation is disabled by policy")

    min_fit_clients = getattr(strategy, "min_fit_clients", None)
    min_available_clients = getattr(strategy, "min_available_clients", None)
    if type(min_fit_clients) is not int or type(min_available_clients) is not int:
        raise ValueError("strategy must declare integer client-cohort minimums")
    if min_fit_clients < config.num_shares:
        raise ValueError("min_fit_clients is smaller than the SecAgg+ share count")
    if min_available_clients < min_fit_clients:
        raise ValueError("min_available_clients is smaller than min_fit_clients")
    config.validate_for_cohort(min_fit_clients)


def make_server_main(
    config: FlowerSecAggPlusConfig,
    strategy_factory: StrategyFactory,
    authorize_round: Authorize,
) -> Callable[[Any, Any], None]:
    """Build the ServerApp main callback; authorization runs before strategy setup."""
    config.validate()

    def main(grid: Any, context: Any) -> None:
        try:
            decision = authorize_round(context, config)
        except Exception as exc:
            raise PermissionError("Mycelix round authorization failed") from exc
        if decision is not True:
            raise PermissionError("Mycelix round is not authorized")

        run_config = getattr(context, "run_config", None)
        if not isinstance(run_config, dict):
            raise ValueError("Flower Context is missing run_config")
        num_rounds = run_config.get("num-server-rounds")
        if type(num_rounds) is not int or num_rounds <= 0:
            raise ValueError("num-server-rounds must be a positive integer")

        strategy = strategy_factory(context)
        _validate_strategy(strategy, config)

        from flwr.server import LegacyContext, ServerConfig
        from flwr.server.workflow import DefaultWorkflow

        workflow = DefaultWorkflow(
            fit_workflow=FailClosedSecAggPlusWorkflow(config)
        )
        legacy_context = LegacyContext(
            context=context,
            config=ServerConfig(num_rounds=num_rounds),
            strategy=strategy,
        )
        workflow(grid, legacy_context)

    return main


def build_client_app(
    config: FlowerSecAggPlusConfig,
    client_factory: ClientFactory,
    authorize_client: Authorize,
) -> Any:
    """Create a ClientApp guarded before client construction and SecAgg+ wrapping."""
    from flwr.client import ClientApp
    from flwr.client.mod import secaggplus_mod

    guarded_factory = guard_client_factory(client_factory, authorize_client, config)
    return ClientApp(client_fn=guarded_factory, mods=[secaggplus_mod])


def build_server_app(
    config: FlowerSecAggPlusConfig,
    strategy_factory: StrategyFactory,
    authorize_round: Authorize,
) -> Any:
    """Create a ServerApp using only Flower's built-in SecAgg+ workflow."""
    from flwr.server import ServerApp

    app = ServerApp()
    app.main()(make_server_main(config, strategy_factory, authorize_round))
    return app


from flwr.server.workflow import SecAggPlusWorkflow


class FailClosedSecAggPlusWorkflow(SecAggPlusWorkflow):
    """Reject a run unless Flower reports success from all four protocol stages.

    Flower's base workflow returns early (without raising) when a stage returns
    false. This wrapper converts any partial/aborted protocol into an exception,
    preventing the outer DefaultWorkflow from treating it as a completed fit.
    Stage outcomes only; no node IDs, keys, masks, ciphertexts, or vectors are
    inspected or exposed.
    """

    def __init__(self, config: FlowerSecAggPlusConfig) -> None:
        config.validate()
        self._stage_success: list[bool] = []
        super().__init__(**config.to_flower_kwargs())

    def _record(self, outcome: bool) -> bool:
        self._stage_success.append(outcome is True)
        return outcome

    def setup_stage(self, *args: Any, **kwargs: Any) -> bool:
        return self._record(super().setup_stage(*args, **kwargs))

    def share_keys_stage(self, *args: Any, **kwargs: Any) -> bool:
        return self._record(super().share_keys_stage(*args, **kwargs))

    def collect_masked_vectors_stage(self, *args: Any, **kwargs: Any) -> bool:
        return self._record(super().collect_masked_vectors_stage(*args, **kwargs))

    def unmask_stage(self, *args: Any, **kwargs: Any) -> bool:
        return self._record(super().unmask_stage(*args, **kwargs))

    def __call__(self, grid: Any, context: Any) -> None:
        self._stage_success.clear()
        super().__call__(grid, context)
        if self._stage_success != [True, True, True, True]:
            raise RuntimeError(
                "Flower SecAgg+ did not complete all four stages; round is aborted"
            )

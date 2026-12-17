"""Private evidence from one recorded probe, independent of its success report."""

from collections.abc import Callable, Iterator, Sequence
from contextlib import contextmanager
from contextvars import ContextVar
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Any

if TYPE_CHECKING:
    from brics.examples.actuation import _ActuationScene
    from brics.examples.pendulum import _PendulumScene
    from brics.safety import SafetySample


@dataclass
class _ProbeProgress:
    stage: str = "probe"
    observations: dict[str, dict[str, int]] = field(default_factory=dict)
    comparisons: list[str] = field(default_factory=list)
    checkpoint_step: int | None = None
    selected_step: int | None = None
    simulation_role: str | None = None
    report_returned: bool = False
    prefix: tuple[str, list["SafetySample"]] | None = None

    def summary(self) -> dict[str, Any]:
        result: dict[str, Any] = {
            "stage": self.stage,
            "observations": self.observations,
            "comparisons": self.comparisons,
            "report_returned": self.report_returned,
        }
        if self.checkpoint_step is not None:
            result["checkpoint_step"] = self.checkpoint_step
        if self.selected_step is not None:
            result["selected_step"] = self.selected_step
        return result

    def observed(self, role: str, first: int, last: int) -> None:
        self.observations[role] = {
            "first_step": first,
            "last_step": last,
            "sample_count": last - first + 1,
        }

    def compare[T, C](
        self,
        name: str,
        compare: Callable[[Sequence[T], Sequence[T]], C],
        reference: Sequence[T],
        candidate: Sequence[T],
    ) -> C:
        self.stage = f"compare {name}"
        result = compare(reference, candidate)
        self.comparisons.append(name)
        self.stage = "assemble report"
        return result


# Bind only around the public probe call. No process-wide current scene or
# history, and nested recordings restore the caller's binding on every exit.
_active: ContextVar[_ProbeProgress | None] = ContextVar("probe", default=None)


@contextmanager
def _tracking(progress: _ProbeProgress) -> Iterator[None]:
    token = _active.set(progress)
    try:
        yield
    finally:
        _active.reset(token)


def _progress() -> _ProbeProgress:
    return _active.get() or _ProbeProgress()


@contextmanager
def _observing(
    role: str,
    scene: "_ActuationScene | _PendulumScene",
    history: list["SafetySample"] | None = None,
) -> Iterator[None]:
    """Read the final cache once per role, before restore can replace it."""
    progress = _active.get()
    if progress is None:
        yield
        return
    first = scene.sample.step_index
    progress.stage = f"{role} advance"
    try:
        yield
    except Exception as error:
        try:
            # The evaluator can commit a row before the inherited advance
            # returns. Retain that transcript only for this interrupted role.
            if history is not None:
                progress.prefix = (role, history)
                last = history[-1].contact.wind.actuation.step_index
            else:
                last = scene.sample.step_index
            progress.observed(role, first, last)
        except Exception as secondary:  # noqa: BLE001 -- preserve the original failure
            error.add_note(f"Could not read {role} observations: {secondary}")
        raise
    progress.observed(role, first, scene.sample.step_index)

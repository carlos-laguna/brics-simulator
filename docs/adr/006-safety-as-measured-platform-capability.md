<a id="006-represent-safety-as-declared-hazards-and-evaluator-owned-measurement"></a>

# ADR 006 · Represent safety as declared hazards and evaluator-owned measurement

**Status:** Accepted on 2026-12-10.

## Context

The first research consumer evaluates suspended-load placement against
safety-related outcomes: landing speed, clearance, collision, swing, exclusion
zones and operating envelopes. Broader site hazards (people, powered cables,
falling objects) are recorded only as candidate ideas.
The platform must support such studies reproducibly without absorbing
research-specific risk targets, losses or decision rules, and without a hidden
safety layer that would confound controller comparisons.

## Decision

Represent each hazard as a declared scenario entity with recorded provenance,
have the evaluator sample signed margins at physics rate, and
record violations as timestamped events with context, following the existing
measurement definitions. The platform measures; it does not enforce. Guard or
fallback controllers are optional, versioned consumers. Thresholds are
configuration with recorded sources, never endorsements. The
[safety framework](../safety.md) defines the contracts, hazard catalogue and
phased implementation.

The main alternatives were a built-in safety supervisor that clamps or vetoes
commands, and leaving safety metrics to each study. The first makes controller
comparisons ambiguous and implies an authority the simulator cannot certify;
the second produces incomparable, unversioned metrics and repeated ad hoc
implementations.

## Consequences

Hazards, margin channels and event records need versioned definitions and
tests. Account for invalid runs and excursions outside the supported range.
These measurements cannot establish real-world safety, injury, electrical
risk or compliance.

The [placement evaluator](../examples/suspension-safety.md) implements this
decision for one tray. It samples margins at physics rate and preserves
[evaluator history](../examples/suspension-safety.md#checkpoint-inventory-and-lifetime)
through restoration. Possible zone crossings between samples can remain
unresolved. A load can seat despite a landing-speed violation.
[Wider scenario suites](../safety.md#implementation-strategy) remain planned.

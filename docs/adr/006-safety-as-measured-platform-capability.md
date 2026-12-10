# 006: Represent safety as declared hazards and evaluator-owned measurement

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
expose continuous signed margins at physics rate through the evaluator, and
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

Safety measurement becomes a platform contract: hazard entities, margin
channels, event records and scenario suites are versioned and testable, and
every episode outcome is accounted for, including invalid and out-of-envelope
runs. The platform makes no real-world safety, injury, electrical or
compliance claims; those limits are documented with the framework. Follow-up
work is phased in the [safety framework](../safety.md) and starts only with the
suspended-load reference scene, whose records should adopt the margin and
event schema from the outset.

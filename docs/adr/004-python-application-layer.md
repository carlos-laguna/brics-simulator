<a id="004-use-python-for-the-application-layer"></a>

# ADR 004 · Use Python for the application layer

**Status:** Accepted on 2026-12-05, confirming the existing Python package and
[free-fall interface](../examples/free-fall.md#python-interface).

## Context

BRICS needs accessible configuration, experiment control and result handling.
The selected simulation libraries expose Python APIs, and the project already
uses Python for its package, tests and development tools.

## Decision

Use typed Python for application code and delegate physics to the simulation
libraries. Keep engine objects inside the simulation implementation and expose
documented inputs and ordinary result data to callers.

Python fits the current contributor workflow. A C++ or Rust application layer
would add binding and development work without a demonstrated requirement.

## Consequences

Type annotations, input validation and tests remain necessary. Profile representative
workloads before moving a component to native code; data transfers and Python loops
can still limit performance. Optional integrations may use another language where
their APIs require it.

The example follows this boundary. Free-fall configuration, recording and the
installed CLI were added on 2026-12-09; a general task runner remains
[roadmap work](../roadmap.md). Supported Python versions and tool commands belong
in the package metadata and contribution guide.

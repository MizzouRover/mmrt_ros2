# Mission Control

This package contains nodes handling error monitoring and recovery.

## Architecture

Distributed; multiple watchdogs, one coordinator.

Watchdog nodes are bespoken to each subsystem and are responsible for
identifying anomolous behavior in their own telemetry. If a fault is detected,
they notify mission control.

Mission control is a state machine. It addresses messages as they come in
according to the current robot state, updates the state, and attempts recovery
if possible.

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

## Contributing

Backend internals of watchdog nodes are application-specific. Do whatever you
need. To interact with mission control, they need to broadcast error messages to
the right place, and in such a way that mission control knows how to handle.

1. ErrorCode.msg must be updated with an enum value for each new code you're
   adding. Please keep these organized. Moving enums around is fine provided
   everyone uses the enums and doesn't hardcode values. If you do hardcode your
   values anywhere, you're on your own.
2. main.cpp must be updated with a callback for each new error code you have.
   This callback must also be added to the registry in main().
3. Publish to `rover/errors` so mission control sees your messages.

### Additional notes

1. Callback functions should be status-aware and should update status according
   to the severity of the error. `node->getStatus()` and `node->setStatus()` are
   available for this.
2. RoverStatus.msg should be updated sparingly, and should always follow bigger
   number = bigger problem so that status-aware recovery routines can use
   integer comparisons to simplify their logic.
3. I haven't actually tested this, but you should be able to create and use
   publishers in your recovery routines, allowing you to communicate with
   arbitrary parts of the rover system.

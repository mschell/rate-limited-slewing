# Rate-Limited Slewing

- [prototype/](prototype/): Python trajectory producer, plotting tool, JSON example, tests, and calculation notes.
- [realtime_client/](realtime_client/): integer-only C++20 consumer for real-time state evaluation.

The C++ client consumes a fixed 72-byte profile. Position, velocity, and acceleration use Q16 integer units; time uses signed nanoseconds. It uses no floating-point types or operations.
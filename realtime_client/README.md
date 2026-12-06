# Real-Time C++ Client

This client consumes a precomputed trapezoidal profile. It does not solve the trajectory. The profile is nine signed 64-bit integers (72 bytes), in this order:

1. Start position, Q16 units
2. Start velocity, Q16 units per second
3. Target position, Q16 units
4. Maximum velocity, Q16 units per second
5. Maximum acceleration, Q16 units per second squared
6. Signed acceleration for the first phase, Q16 units per second squared
7. Acceleration-end time, nanoseconds
8. Cruise-end time, nanoseconds
9. Duration, nanoseconds

Here Q16 means one integer unit represents $2^{-16}$ of the corresponding physical position, velocity, or acceleration unit. For example, `65536` is 1 position unit, 1 position unit/second, or 1 position unit/second squared according to the field. No additional fractional bits are used for velocity or acceleration.

## Runtime Boundary

The producer quantizes and plans the profile outside the real-time loop. At initialization, the client decodes the 72-byte little-endian payload and calls `prepare()` once. Preparation validates the numeric bounds and switching times, then precomputes the position and velocity at phase boundaries. Each real-time update calls `sample_at(prepared, time_ns)` using integer arithmetic only.

Accepted profiles require $|p_0|,|p_1|\le5000$, $|v_0|\le v_{max}<1000$/s, $0<a_{max}\le500$/s$^2$, and $0\le T<86400$ seconds. Fields use Q16 scaling, so `prepare()` rejects profiles outside those bounds. Under them, the quotient/remainder formulas keep intermediates within `int64_t`; runtime sampling needs no overflow checks. No widened integer type or floating-point arithmetic is used. Divisors are compile-time constants. Remainder terms are combined before a single final rounding to Q16, ties away from zero. `sample_at()` returns a `State` directly without allocation or failure branches.

Example profile fields for a move from 0 to 10 position units, with a 1 unit/second limit and 1 unit/second squared acceleration:

```text
x0 = 0
v0 = 0
x1 = 655360
vmax = 65536
amax = 65536
a = 65536
t1 = 1000000000 ns
t2 = 10000000000 ns
T = 11000000000 ns
```

With CMake 3.20 or newer, run the Release preset commands from `realtime_client`:

```sh
cd realtime_client
cmake --preset release
cmake --build --preset release
ctest --preset release
```

Run the demo or benchmark from `../build/release`. To build with compiler
stack-usage reports enabled, use the matching preset:

```sh
cmake --preset stack-usage
cmake --build --preset stack-usage
ctest --preset stack-usage
```

GCC and Clang write `.su` reports beside the compiled object files under
`../build/stack-usage`. Reports reflect compiler inlining, so an inlined function
may not have its own entry. The project itself still supports the existing
manual CMake workflow and CMake 3.16 or newer.

The benchmark times only per-query sampling, using the same pre-generated nanosecond timestamps for both paths. The floating reference includes conversion of each result back to Q16 integers so outputs can be compared on the same basis. It reports maximum output error and nanoseconds per sample. Pass a repetition count to adjust runtime, for example `trajectory_client_benchmark 10000`. Run it on the target AArch64 hardware for a performance conclusion; QEMU timings are not representative.

The prototype JSON under `prototype/` is for inspection and Python experimentation. Its decimal values must be quantized by the producer before creating this integer wire profile; JSON parsing and any unit conversion belong outside the real-time sampling path.
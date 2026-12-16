# Fuzz regression inputs

Every input that made `rcs_api_fuzz_decode` fail is copied here after the bug is fixed.
`tests/api/test_fuzz_regressions.cpp` replays each file (except this README) through the fuzz
target's checks in the normal test suite, so the fix stays covered under every preset.

| File | Found | Bug | Fix |
|---|---|---|---|
| `state_reply_tau_2pow64.msgpack` | first 150 s libFuzzer run (ASan + UBSan), partway through (crash file dated about 1 min after the start) | A reply carrying a state with `tau[3] = 2^64`. Re-encoding it called msgpack-cxx's `pack_double()`, whose range check `d <= double(UINT64_MAX)` lets `2^64` through to `uint64_t(d)`: undefined behaviour (UBSan: "1.84467e+19 is outside the range of representable values of type 'unsigned long'", `msgpack/v1/pack.hpp:1165`). | `src/api/codec.cpp`: `Packer::pack_f64()` writes every float as msgpack float64 itself and no longer calls the library's `pack_double()`. Unit test `Codec.FloatsAreAlwaysFloat64EvenWhenIntegral`. |

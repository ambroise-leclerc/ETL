# Safety facilities

What ETL offers today against defects which C++ would leave undefined, and what depends on the compiler. The
reference for C++26 is the working draft N5046.

## Hardened library

`ETLSTD_HARDENED=1` checks the hardened preconditions of the ETLStd headers (see the README). It works in C++23
and with every supported compiler.

## Contracts

`pre`, `post` and `contract_assert` need GCC 16 and `-std=c++26`. ETLStd provides `<contracts>` and a replaceable
violation handler (see the README). On AVR, nothing has been run with contracts yet.

## Less undefined behavior in C++26

Most of these changes are in the compiler: ETL cannot provide them to an older one.

| C++26 change | Where it comes from | With ETL |
|---|---|---|
| Reading an uninitialized automatic variable is erroneous behavior, not undefined (P2795) | GCC 16 in C++26 mode | With an older compiler, such as `avr-g++` 14, `-ftrivial-auto-var-init=zero` gives a fixed value. It costs flash and cycles for every automatic variable. Compiled with ETL on AVR, not measured. |
| `[[indeterminate]]` restores the previous behavior for one variable | compiler | not used by ETL |
| Observable checkpoints (P1494) | library and compiler | `std::observable_checkpoint()`. Without the compiler builtin it is only a compiler barrier, which does not give the guarantee, and `__cpp_lib_observable_checkpoint` is not defined. |
| Saturation arithmetic (P0543) | library | `<numeric>`: `saturating_add` and the other functions |
| Hardened preconditions (P3471) | library | `ETLSTD_HARDENED=1` |
| Contracts (P2900) | compiler and library | `<contracts>` |

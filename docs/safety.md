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

## Preparing for profiles

Profiles are not part of C++. They are proposed for a later standard, and no compiler we use implements them. This
section follows the framework as proposed in P3589R3; names, rules and syntax may change. P4415R0 reports two
experimental implementations of the framework, in Clang and GCC branches.

### The framework, as proposed

- `[[profiles::enforce(name)]];` before the first declaration of a translation unit turns the rules of a profile on
  until the end of that unit, included headers too.
- `[[profiles::suppress(name, justification: "...")]]` on a declaration or a statement turns them off there.
- `[[profiles::exempt(name, angle_header: "...")]];` turns them off in one included header.
- With the profile off, the attributes change nothing.

A user who enforces a profile therefore enforces it on the ETL headers: ETL is header-only.

### What this asks of ETL

1. **Few places which need an escape.** Library code may use `reinterpret_cast`, `const_cast` and inline assembler
   only in the files listed in `tools/unsafe_constructs.json`. `tools/check_unsafe_constructs.py` fails when the
   count of a file changes, so each new use is reviewed. These are the places which a type profile would make us
   annotate or rewrite.
2. **Hardware access stays in `include/etl/architecture/`.** A register is reached through a macro of `avr-libc`
   which casts an integer to a `volatile` pointer. The macro is expanded in ETL code, so exempting `<avr/io.h>` is
   unlikely to be enough: the suppression would belong to the port, timer and peripheral classes. The check above
   does not see these hidden casts.
3. **No annotation yet.** Adding `[[profiles::suppress]]` today would only produce unknown-attribute warnings for
   a syntax which can still change.

### Profiles which would matter

| Subject of a profile | What ETL has to offer today |
|---|---|
| Initialization (`std::init`, the most advanced) | uninitialized storage is confined to containers and the free store; not yet audited against the rules |
| Type safety | the list of casts and inline assembler above |
| Bounds | `ETLSTD_HARDENED=1` for the standard library; the ETL classes themselves are not checked |
| Lifetime and invalidation | nothing specific |

### Open

- Whether the classes under `include/etl/` should check their own preconditions when hardened.
- Auditing the library against `std::init` with one of the experimental compilers.

# Networking on AVR: scope of `etl::net`

Scoping (phase 0) of [#153](https://github.com/ambroise-leclerc/ETL/issues/153): an ENC28J60 driver,
a minimal IPv6 stack and an AVR profile of [stdnet](https://github.com/ambroise-leclerc/stdnet).

**Status: specification, phase 1 implemented.** The SPI master and the ENC28J60 driver exist
([section 10](#10-phase-1-spi-master-and-enc28j60-driver)) and are tested on the host against a model
of the controller; they have not run on a controller. Nothing else is implemented. Names and capacities
are proposals. Memory figures are **hypotheses** unless the text says they were measured.

## 1. Starting point

State of this repository when the document was written (2026-12-04):

* No usable network support on AVR. `include/etl/wifi.h` is an uncompiled ESP8266 prototype.
* No SPI driver: `include/etl/spi.h` only models registers (`SpiSpcr`, `SpiSpdr`, ...). Phase 1 added
  `etl::SpiMaster`.
* No time source: no ETL device counts time, so `std::chrono::steady_clock` is declared only when the
  program provides the clock hooks ([platform.md](../libstd/platform.md)).
* `include/etl/interrupts.h` does not compile for AVR with the bundled `libstd`: it includes `<map>`
  unconditionally (checked with avr-g++ 14.3.0). It also defines `MOCK` unconditionally.
* `etl::Interrupt<Vector>` (`include/etl/interrupt.h`, #149) is available for the `INT` line.

stdnet already specifies an embedded profile (`docs/EMBEDDED.md`, read at commit `4d48c68`) and has a
spike: a small sender kernel and a W5500 (hardware IPv4/TCP) echo server. Its published results for an
ATmega328P with two connections, GCC 14.2 (modern-avr), are not reproduced here:

| Version | Flash | SRAM without the 2 x 64 B buffers | Stack (static estimate) |
|---|---|---|---|
| callbacks | 1668 B | 21 B | 70 B |
| senders | 3640 B | 305 B | 81 B |

It was not run on hardware or in a simulator.

## 2. Where the code lives

**Decision: the stack is `etl::net`, in this repository.**

| Part | Location |
|---|---|
| SPI master and its mock | `include/etl/spi.h`, `include/etl/architecture/` |
| ENC28J60 driver | `include/etl/drivers/enc28j60.h` |
| Ethernet, IPv6, ICMPv6, UDP, TCP | `include/etl/net/` |
| Sender subset, `io_context`, sockets, TAPS | `include/etl/net/` (`etl::net::execution` for the senders) |
| AVR `<network>` | `libstd/include/c++/v1/network`, includes `etl/net` and declares `namespace stdnet = etl::net` |
| Host tests, controller model | `test/` (Mock architecture) |

Consequences:

* stdnet stays the hosted implementation and the reference for names and behaviour. Nothing in ETL
  depends on it to build.
* The portability rule of stdnet's profile applies: **the profile removes and restricts; it does not
  rename or change a meaning.** Portable programs write `#include <network>` and `namespace net = stdnet;`.
* `<network>` is not a C++23 header. The sender subset is not declared in `std::execution`: a partial
  `std` namespace would claim a conformance it does not have. Phase 5 must check that
  `tools/check_libstd_conformance.py` and the header lists accept the new header.
* Deviations from stdnet's `EMBEDDED.md`, to report there:
  * it builds on the toolchain's freestanding libstdc++, which the toolchain of the CI does not ship.
    `etl::net` therefore uses only ETL's `libstd` and
    avr-libc;
  * its backends are W5500, lwIP and SDK sockets. `etl::net` adds a software IPv6 stack over an
    Ethernet controller (ENC28J60);
  * its `net::error_code` is an `int` and a category pointer. `etl::net::error_code` is proposed as
    one byte (section 3.2).

## 3. AVR profile of stdnet

### 3.1 Kept and removed

| Area | Profile | Notes |
|---|---|---|
| `io_context` | kept | `run`, `run_one`, `poll`, `stop`, `restart`; capacities are compile-time (`io_context<Sockets, Timers>`); `run_for` / `run_until` busy-poll |
| Work guard, `outstanding_work` | deferred | added if an example needs them |
| Timers | kept | `async_resume_after`, `async_resume_at`, `steady_timer`; need a tick source (phase 4) |
| `ip::address_v6`, endpoints | kept, IPv6 only | `constexpr`, `noexcept` parsing of literals |
| `ip::address_v4` | removed | no IPv4 stack |
| `ip::udp::socket` | kept | `async_receive_from`, `async_send_to`, `async_receive`, `async_send` |
| `ip::tcp::socket`, acceptor | kept, last | `async_accept`, `async_connect`, `async_receive`, `async_send`, `async_read`, `async_write`; 1 connection on a 2 KB part |
| `async_wait` | removed | no third-party protocol engine to integrate |
| Buffers | kept | `mutable_buffer`, `const_buffer`, `buffer()`; storage is always the caller's; no dynamic buffers |
| Completion signatures | kept | `set_value`, `set_error(error_code)`, `set_stopped`; end of stream is `set_value(0)`; `start()` never completes inline |
| Cancellation | kept | single-threaded stop token; `close()` and `cancel()` complete with `operation_canceled` |
| TAPS (`preconnection`, `initiate`, `listen`, `connection`) | reduced | literal addresses only, no candidate racing, no framers beyond what an example needs |
| Security | restricted | `security_parameters::disabled()` is the only working choice; `security_parameters{}` fails with `not_supported`, never falls back to cleartext; no TLS |
| Coroutines, `net::task` | removed | the coroutine frame is allocated on the heap. A frame allocator could be studied later |
| `std::string`, `std::vector` | removed | no allocating API |
| `std::error_code`, `<system_error>` | removed | section 3.2 |
| Resolver | removed | no blocking resolution and no DNS client |
| Socket options | reduced | an option which is not honoured reports `not_supported` |
| Exceptions, RTTI | removed | the profile builds with `-fno-exceptions -fno-rtti` |

Execution model: one thread and interrupts. An interrupt handler only reads device registers and sets a
flag; it never starts or completes an operation. Handlers are short. Opening a socket or a timer beyond
the capacity reports `no_buffer_space`. Nothing allocates, neither in setup nor on the data path.

### 3.2 Errors

`etl::net::errc` is a `uint8_t` enumeration of the conditions the profile reports
(`operation_canceled`, `connection_refused`, `connection_reset`, `timed_out`, `address_in_use`,
`not_connected`, `message_size`, `no_buffer_space`, `not_supported`, `wrong_context`, ...), and
`etl::net::error_code` a one-byte trivially copyable wrapper with `value()`, `operator bool` and
comparisons. It has no category and no `message()`. Code naming `net::error_code` and `net::errc` is
portable only if hosted stdnet provides these two names, which it does not today (it uses
`std::error_code`): to settle with stdnet before phase 5.

### 3.3 Sender subset

Candidates: `sender` / `receiver` concepts, `connect`, `start`, `just`, `then`, `upon_error`,
`let_value`, `when_all`, `schedule`, and a repetition algorithm. Operation states are not movable, live
in the caller's storage and are sized at compile time. stdexec does not build for AVR (stdnet's spike),
so the kernel is ETL's own.

* `when_all` is added only if an example needs it.
* The spike's `repeat_until` is not a C++26 algorithm. Its name and its hosted equivalent must be
  agreed before it is part of portable code.
* Senders are not free: the spike measures about 2 KB of flash and 140 B of state per connection.
  Phase 2 ends with a go / no-go: if one echo connection needs more than 150 B of operation state on
  ATmega328P, the 328P profile offers a callback API over the same buffer and error types.

## 4. Protocol scope

| Layer | In scope | Out of scope |
|---|---|---|
| Ethernet II | ethertype `0x86DD`, unicast, `33:33` multicast, in-place parsing | VLAN, 802.3 length frames |
| IPv6 | fixed header, link-local address from the MAC (EUI-64), MTU 1280, skip Hop-by-Hop options | fragmentation and reassembly, routing, tunnels; other extension headers are dropped |
| ICMPv6 | echo reply (streamed through the controller RAM), Neighbor Solicitation / Advertisement | Redirect; ICMPv6 errors other than the ones TCP/UDP prove necessary |
| Address configuration | link-local with Duplicate Address Detection; Router Advertisement for one prefix and one default router, after link-local works | DHCPv6, privacy addresses, several prefixes |
| UDP | mandatory checksum, caller's buffers | UDP-Lite |
| TCP (after UDP) | one connection (two on larger parts), fixed small window, MSS option, one unacknowledged segment, simple retransmission | window scaling, SACK, timestamps, out-of-order reassembly, simultaneous open |

Delivery order: ping on the link-local address, then UDP echo, then TCP, then the sender and TAPS
layers on top of each.

The controller's 8 KB of RAM is the working memory: headers are read on demand and frames are assembled
in place, no whole packet is held in SRAM.

## 5. Memory budgets

All values are hypotheses to confirm.

| Target | SRAM / flash | Network SRAM | Network flash | Connections |
|---|---|---|---|---|
| ATmega328P | 2 KB / 32 KB | <= 512 B | <= 12 KB | 1 TCP, 2 UDP sockets |
| ATmega644P / 644A | 4 KB / 64 KB | <= 1.5 KB | <= 20 KB | 2 TCP, 4 UDP sockets |
| ATmega32U4 | 2.5 KB / 32 KB | <= 512 B | <= 12 KB | as 328P |
| ATtiny84 | 512 B / 8 KB | out of scope | out of scope | none |

ATtiny84 is out of scope: the whole 512 B of SRAM would be the network budget, 8 KB of flash is less
than the 12 KB hypothesis, and it has no SPI peripheral (USI only).

Working split on the ATmega328P:

| Item | SRAM | Flash |
|---|---|---|
| SPI and ENC28J60 driver | 11 B (measured) | 1.7 KB (measured: frame echo program, below) |
| Ethernet, IPv6, ICMPv6, ND (4 neighbors of about 24 B), addresses, router | 150 B | 3.5 KB |
| UDP | 24 B | 0.7 KB |
| TCP, one connection | 48 B | 3 KB |
| `io_context`, timers, clock | 50 B | 0.8 KB |
| Operation states and sender instantiations | 200 B | 2 KB |
| **Total** | **483 B** | **11.7 KB** |

The SRAM budget is the tight one: the spike's 305 B for two connections, with TCP inside the W5500,
would leave about 200 B for the whole IPv6 stack. Each further pipeline also costs flash and SRAM.

### Measurement

* **Reference programs** in `examples/avr/`: ping responder, UDP echo, TCP echo. Fixed capacities,
  `-Os -fno-exceptions -fno-rtti`, section garbage collection.
* **Flash**: `.text + .data` of the whole program.
* **SRAM**: `.data + .bss`, minus the application payload buffers (read by symbol with `avr-nm`).
  Operation states and the context count: the reference programs must give them static storage, so that
  they appear there (a local one would escape the figure). The CPU stack does not count.
* **Stack**: measured separately, by painting the SRAM in simavr; hypothesis: <= 128 B. A static
  estimate (`-fcallgraph-info=su`) is only a cross-check.
* **No allocation**: the reference programs must not link `malloc`, `operator new` or `FreeStore`.
* **CI**: extend `test/avr/size_budgets.json` and `tools/check_avr_sizes.py`, which today gate flash
  only, with SRAM budgets; run on the CI toolchain.

Measured so far (`-Os`): an empty `main` is 138 B of flash and no static SRAM on an ATmega328P
(avr-g++ 14.3.0). `examples/avr/enc28j60_echo.cpp`, which starts the SPI master and the driver and sends
every received frame back through 16 bytes of stack, is the reference program of phase 1 (C++23,
`-Os -fno-exceptions -fno-rtti`, section garbage collection). The GCC 14.2 and 15.2 columns were measured
before the floor was raised to 16.1 (#216), and are not measured any more:

| Device | GCC 14.2 | GCC 15.2 | GCC 16.1 | Static SRAM | Flash budget in CI |
|---|---|---|---|---|---|
| ATmega328P | 1850 B | 1878 B | 1824 B | 11 B | 2032 B |
| ATmega644P | 1870 B | 1898 B | 1844 B | 11 B | 2048 B |
| ATmega32U4 | 1918 B | 1946 B | 1892 B | 11 B | 2112 B |

* The flash figures are whole programs: vectors, start-up code, the SPI master, the parts of the driver
  which the program calls, its `INT0` handler and the echo loop. About 1.7 KB of the ATmega328P figure
  is above an empty `main`. The program does not call the scratch area, `transmitWriteAt`, `linkUp` or
  the PHY write of an application: unused functions of the driver cost nothing.
* In C++26 the three programs are the same size with GCC 14.2 and 15.2, and 18 B larger with GCC 16.1.
* The static SRAM is the state of the driver: selected bank, flags, two ring pointers, two lengths and
  the interrupt flag. The 8 B hypothesis did not count the lengths of the frames being read and written.
* The programs link no allocation function (`tools/check_avr_symbols.py --no-heap`).
* The `avr-smoke-size` and `avr-smoke-no-heap` tests of the AVR smoke build gate the flash, the static
  SRAM (11 B) and the absence of heap. CI runs them for the ATmega328P, and
  compiles the program for every supported device. The stack is not measured yet.

Nothing of the protocol stack is measured.

## 6. Compiler matrix

| Use | Compilers | Standard |
|---|---|---|
| AVR profile | GCC 16.1 (ZakKemble, the floor) | C++23; no C++26 feature |
| AVR C++26 CI legs | same | must compile unchanged with `-DETL_CXX_STANDARD=26` |
| Mock host tests | GCC 13+, Clang 18+ | C++23, and the C++26 legs |

* Code of `etl::net` is built by the Mock tests too, so its floor is the intersection: a C++23 feature
  missing from GCC 13 or Clang 18 (for example *deducing this* in GCC 13) is not used without a
  feature-test macro.
* C++26 features (pack indexing `__cpp_pack_indexing`, `= delete("reason")` `__cpp_deleted_function`,
  contracts `__cpp_contracts`) are reserved to the host profile, each behind its macro, with an
  equivalent C++23 path. Measured: avr-g++ 16.1.0 defines the three with `-std=c++26` and none with
  `-std=c++23`, so they stay out of the AVR profile, which is C++23.
* Never hard-code `-std=`: use `ETL_CXX_STANDARD`.
* The 16.1 floor is checked by the AVR jobs of the CI, which must build the network examples.
* A toolchain may ship libstdc++: build with `-nostdinc++` so that no header leaks in from it. The CI toolchain
  ships none, so CI does not check this.

## 7. Consistency with `libstd`

Canonical headers are in `libstd/include/c++/v1/`.

| Header | Today | Need and action |
|---|---|---|
| `<bit>` | present, with `byteswap`, `bit_cast`, `endian` | byte order: nothing to add |
| `<array>`, `<concepts>`, `<type_traits>`, `<utility>`, `<new>`, `<atomic>`, `<chrono>` | present | use as is; `steady_clock` needs the clock hooks |
| `<ranges>` | present | only if buffer sequences are kept; measure the cost |
| `<coroutine>` | present | not used by the profile |
| `<cerrno>` (`std::errc`) | present | `etl::net::errc` is separate and one byte |
| `<span>` | **absent** | buffer interoperability; add in phase 2 |
| `<expected>` | **absent** | needed by `as_expected` only; add with it, or defer both |
| `<optional>`, `<variant>` | **absent** | not required; add only if the kernel shows a need |
| `<system_error>` | **absent** | not added |
| `<execution>`, `<stop_token>` | **absent** | not added to `std`; subset in `etl::net::execution` |
| `<network>` | **absent** | phase 5 |

`<span>`, `<expected>`, `<optional>` and `<variant>` are not C++23 freestanding requirements, so the
conformance tickets #136 to #141 should not be assumed to deliver them. A header added for the network
profile follows the `libstd` rules: complete or documented as partial, no feature-test macro for an
incomplete facility, host test and AVR build.

`libstd` and `include/etl` must not include the toolchain's libstdc++.

## 8. Plan

Each phase ends with host tests on the Mock, an AVR build with the CI toolchain and updated size
figures.

| Phase | Content | Exit criterion | Depends on |
|---|---|---|---|
| 1 (done, section 10) | `etl::SpiMaster` (328P, 644P, 32U4) and mock; ENC28J60 driver with timeouts, `PROGMEM` tables, in-place frame access, receive filters; `Enc28j60Simu`; `INT` with polling fallback | frames sent and received on the model; first measured flash and SRAM | none |
| 2 | `<span>`, error types, sender kernel spike | go / no-go on senders (section 3.3) with measured state size | none |
| 3a | Addresses, Ethernet, IPv6, ICMPv6, ND, DAD | reference frames pass; ping on a physical board | 1 |
| 3b | UDP, then Router Advertisement | UDP echo; budgets re-evaluated before TCP | 3a |
| 3c | TCP | one connection within budget, loss and retransmission tested | 3b |
| 4 | Tick source and `steady_clock` hooks, `io_context`, timers, scheduler | timers and cancellation tested; no allocation | 2, 3a |
| 5 | `<network>`, sockets, reduced TAPS, examples | one echo program builds against hosted stdnet and `etl::net` | 3b, 4 (TCP parts: 3c) |
| 6 | CI size gates, network examples in the smoke build, emulated target, documentation, fate of `wifi.h` | acceptance criteria of #153 | all |

Size gates should be set up in phase 1, not left to phase 6. The USI question (phase 1 of #153) is
closed by leaving the ATtiny84 out.

## 9. Risks and open questions

Risks:

* **SRAM on 2 KB parts.** Senders and TCP may not both fit in 512 B. Fallbacks, in order: smaller
  operation states, callback API, UDP only.
* **Flash cost of templates**: one set of instantiations per distinct pipeline.
* **Multicast listener discovery.** Switches with MLD snooping may stop forwarding solicited-node
  multicast to a node which sends no MLD report. MLD is not in scope; to test on real equipment, and to
  add a minimal report if needed.
* **ENC28J60 errata** (SPI clock constraints, receive filters, checksum engine, transmit logic): the
  driver applies the workarounds listed in section 10, written without the errata sheet at hand. Read
  it again before the first test on a board; wiring needs 3.3 V level care.
* **Controller model fidelity**: simavr does not emulate the ENC28J60, and a model written from the
  datasheet does not prove behaviour on a chip. At least one physical board is needed from phase 3a.
* **Timer contention**: the tick source takes a timer the application may want.
* **TCP robustness** with one outstanding segment: low throughput and interaction with delayed
  acknowledgements.
* **Divergence from stdnet**, which evolves independently: pin the commit the profile is compared with.

Open questions:

1. Error type: one byte (proposed) or stdnet's `int` and category layout, and who adds
   `net::error_code` / `net::errc` to hosted stdnet.
2. Name and hosted equivalent of the repetition algorithm.
3. "Same conformance suite as hosted stdnet" (phase 5 of #153): stdnet's tests use hosted facilities;
   a shared subset of programs restricted to the profile is more realistic.
4. Which timer provides ticks, and how an application overrides it.
5. MAC address: compile-time constant only, or also read from EEPROM.
6. Does `interrupts.h` get fixed (separate ticket proposed), or does `etl::net` rely only on the
   `etlstd_critical_enter` / `leave` hooks?
7. Does stdnet's `EMBEDDED.md` adopt the deviations of section 2?

ESP8266 and the modern AVR families ([modern-avr.md](modern-avr.md), #146) are not covered.

## 10. Phase 1: SPI master and ENC28J60 driver

**Nothing of this phase has run on a controller.** The host tests prove that the driver is consistent
with a model of the controller written from the same data sheet by the same author; the AVR builds
prove that it compiles and give its size.

| Part | Files |
|---|---|
| `etl::SpiMaster<ClockDivider, Mode, BitOrder>`, `etl::SpiPins` | `include/etl/spi.h`, `include/etl/architecture/spi_*.h` |
| `etl::MockSpi` (bytes sent, injected responses, device model hook) | `include/etl/architecture/spi_Mock.h` |
| `etl::Enc28j60<ChipSelect, Spi, Mac, Filter>` | `include/etl/drivers/enc28j60.h` |
| `Enc28j60Simu`, the model of the controller | `test/Enc28j60Simu.h` |
| Scenarios | `test/SpiTest.cpp`, `test/Enc28j60Test.cpp` |
| Reference program and its gates | `examples/avr/enc28j60_echo.cpp`, `test/avr/size_budgets.json`, `tools/check_avr_sizes.py`, `tools/check_avr_symbols.py` |

What the next phases build on:

* **Reception**: `nextFrame()` makes the oldest pending frame the current one; `frameLength()`,
  `receive(offset, length, destination)` and `peek(offset)` read any part of it from the controller;
  `releaseFrame()` frees it. Headers are read on demand, a frame is never copied whole.
* **Transmission**: `transmitBegin()`, `transmitWrite(data, length)` as many times as needed,
  `transmitWriteAt(offset, data, length)` for a length or a checksum known after the payload,
  `transmitEnd()`, then `transmitStatus()` (non-blocking) or `transmitWait()` (bounded).
* **Scratch area**: 512 B of controller memory for the application (`scratchWrite`, `scratchRead`,
  `scratchPeek`), for instance a segment kept for retransmission.
* **Events**: `enableInterrupt<Vector>()` and `interruptPending()`, or polling with `pendingFrames()`.
  The interrupt handler only sets a flag, as section 3.1 requires.
* **Failures** are return values: `start()`, `readPhy()`, `writePhy()` and the `transmit` functions
  report a time-out or a refusal; `fault()` reports a receive ring which must be restarted. Every wait
  is bounded: 2 ms then 5 ms for the oscillator, 1.1 ms for a PHY access, 500 ms for a transmission.

Decisions taken in this phase:

* **Receive filter.** Unicast to the station, plus the pattern match filter on `33:33` (destination) and
  `0x86DD` (ethertype), with the CRC check. The multicast filter would also let every broadcast and IPv4
  multicast frame through, each costing a header read over SPI. The hash table filter could select the
  all-nodes and solicited-node groups only, but with one false positive in 64, so that the destination
  must be checked in software anyway, and its bit numbering could not be verified without a controller.
  Phase 3a therefore drops the groups it has not joined after reading the destination address.
  `Enc28j60Filter::AllMulticast` is kept as a fallback if the pattern match filter does not behave on
  silicon as the data sheet describes.
* **Half duplex**, forced in the MAC and in the PHY: the controller does not auto-negotiate.
* **Controller memory**: receive ring `0x0000` to `0x17FF` (6 KiB, four full-size frames), scratch area
  `0x1800` to `0x19FF`, transmit buffer from `0x1A00`. The ring starts at 0 and the read pointer is
  always odd, as the errata sheet requires.
* **MAC address**: a template argument (`etl::MacAddress`), written to the controller from the flash
  table. Open question 5 (EEPROM) stays open.
* **`interrupts.h`** is not used: the driver needs `etl::Interrupt` (`interrupt.h`) only.
* The ATtiny84 is left out, as decided: `<etl/spi.h>` defines `ETL_NO_SPI_MASTER` there.

Left for later, and known limits:

* The frame echo copies through the microcontroller in 16 B pieces. The DMA engine of the controller
  could copy inside its memory (ICMPv6 echo), and compute checksums; it is not used, and the errata
  sheet restricts it: to study in phase 3a.
* A frame lost to a late collision is reported as aborted and is not sent again, although the errata
  sheet advises it for some link partners.
* The link state is polled (`linkUp()`); the PHY interrupt is not routed to `INT`.
* The stack use is not measured (section 5).
* Three points of the driver are marked as to be checked with the documents at hand, in the header of
  `enc28j60.h`: the byte order of the pattern match checksum register, the silicon revisions which need
  an SPI clock of 8 MHz or more, and `MACON2`.
* CI runs the whole AVR smoke build, hence the size gate, for the ATmega328P only (its other device,
  the ATtiny84, has no SPI). The gate also passes locally for the ATmega32U4. For the ATmega644P the
  smoke build stops on `examples/avr/interrupt_smoke.cpp` (no `PinChangeIRQ0` on that device, which
  does not depend on this phase): its figures come from the same compiler command, run outside CMake.

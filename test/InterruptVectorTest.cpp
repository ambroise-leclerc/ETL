#include "libstd_harness/bdd.h"

#include <etl/interrupt.h>

namespace {

using TimerOverflow = etl::InterruptVector<16>;
using PinChange = etl::InterruptVector<3>;

int overflows = 0;
void onOverflow() { ++overflows; }

} // namespace

const auto interrupt_handlers_attached_to_vectors_scenario =
    bdd::scenario("Interrupt handlers attached to vectors", "[interrupt]", [] {
        bdd::given("vectors with no handler", [&] {
            etl::Interrupt<TimerOverflow>::detach();
            etl::Interrupt<PinChange>::detach();
            overflows = 0;

            bdd::then("raising them does nothing", [&] {
                etl::Interrupt<TimerOverflow>::raise();
                bdd::require(overflows == 0);
            });

            bdd::when("a function is attached to one vector and a lambda to another", [&] {
                static int changes = 0;
                changes = 0;
                etl::Interrupt<TimerOverflow>::attach<onOverflow>();
                etl::Interrupt<PinChange>::attach<[] { ++changes; }, etl::IsrKind::NonBlocking>();

                bdd::then("each vector runs its own handler", [&] {
                    etl::Interrupt<TimerOverflow>::raise();
                    etl::Interrupt<TimerOverflow>::raise();
                    etl::Interrupt<PinChange>::raise();
                    bdd::require(overflows == 2);
                    bdd::require(changes == 1);
                });

                bdd::and_when("the handler is detached", [&] {
                    etl::Interrupt<TimerOverflow>::detach();
                    etl::Interrupt<TimerOverflow>::raise();
                    bdd::then("it no longer runs", [&] { bdd::require(overflows == 0); });
                });
            });
        });

        bdd::given("a vector type", [&] {
            bdd::then("it exposes its number at compile time", [&] {
                static_assert(TimerOverflow::number == 16);
                bdd::require(PinChange::number == 3);
            });
        });
    });

#include "libstd_harness/bdd.h"

#define __Mock_Mock__
#include <etl/ioports.h>

#include <iostream>

static std::string testString;

struct TestInterrupt {

    static void work() {
        testString.append("I");
        std::cout << testString << '\n';
    }
};

const auto test_interruptmanager_scenario = bdd::scenario("TEST InterruptManager", [] {
    using namespace etl;

    std::cout << "TEST InterruptManager" << '\n';
    std::function<void(void)> myFunction = TestInterrupt::work;

    PortSimuA::onChange(myFunction, 0b00000001);
    std::cout << "1" << '\n';
    Device::yield();
    bdd::require(testString.length() == 0);
    GPSimuA_IN = 0b00000001;
    std::cout << "2" << '\n';
    Device::yield();
    bdd::require(testString.length() == 1);
    GPSimuA_IN = 0b00000000;
    std::cout << "3" << '\n';
    Device::yield();
    bdd::require(testString.length() == 2);
    std::cout << "4" << '\n';
    Device::yield();
    bdd::require(testString.length() == 2);
});

template <typename Strobe, typename Clk, typename Data> class Client {
public:
    bool currentBit;

    void init() { currentBit = false; }

    void strobeChangedISR() {
        if (Strobe::test()) {
            std::cout << "Strobe interrupt received : RISING EDGE\n";
        } else {
            std::cout << "Strobe interrupt received : FALLING EDGE\n";
        }
    }

    void clockChangedISR() {
        if (Clk::test()) {
            currentBit = Data::test();
            std::cout << "Clock interrupt received : RISING EDGE\n";
        } else {
            std::cout << "Clock interrupt received : FALLING EDGE\n";
        }
    }
};

const auto test_dual_interruptions_on_strobe_and_clock_scenario =
    bdd::scenario("Test dual interruptions on strobe and clock", [] {
        using namespace etl;
        bdd::given("MCU with output pins 0, 1, 2 linked to input pins 3, 4, 5 with "
                   "interrupt enables on change for pins 3, 4, 5",
                   [&] {
                       using Strobe = Pin0;
                       using Clk = Pin1;
                       using Data = Pin2;
                       using ClientStrobe = PinS0;
                       using ClientClk = PinS1;
                       using ClientData = PinS2;

                       Client<ClientStrobe, ClientClk, ClientData> simu;

                       Device::pragma(Pragma("BitLink")
                                          .reg(Strobe::Port::getOutputRegister())
                                          .bit(Strobe::bit())
                                          .reg(ClientStrobe::Port::getInputRegister())
                                          .bit(ClientStrobe::bit()));
                       Device::pragma(Pragma("BitLink")
                                          .reg(Clk::Port::getOutputRegister())
                                          .bit(Clk::bit())
                                          .reg(ClientClk::Port::getInputRegister())
                                          .bit(ClientClk::bit()));
                       Device::pragma(Pragma("BitLink")
                                          .reg(Data::Port::getOutputRegister())
                                          .bit(Data::bit())
                                          .reg(ClientData::Port::getInputRegister())
                                          .bit(ClientData::bit()));

                       ClientClk::onChange([&simu]() -> void { simu.clockChangedISR(); });
                       ClientStrobe::onChange([&simu]() -> void { simu.strobeChangedISR(); });

                       bdd::when("Issueing clock signals", [&] {
                           simu.init();
                           bdd::require(simu.currentBit == false);

                           Data::set();
                           Clk::pulseHigh();
                           bdd::then("client is notified of a new data", [&] { bdd::require(simu.currentBit == true); });

                           Strobe::pulseHigh();
                       });
                   });
    });

const auto interruptsdispatcher_test_scenario = bdd::scenario("InterruptsDispatcher test", [] {
    using namespace etl;

    bdd::given("an interrupt dispatcher", [&] {
        InterruptsDispatcher<uint8_t, uint8_t> dispatcher;

        std::string witness;
        enum registers { A, B, C };
        bdd::require(witness == "");

        dispatcher.addCallback([&witness]() { witness += "A0"; }, A, 1 << 0);
        dispatcher.addCallback([&witness]() { witness += "A1"; }, A, 1 << 1);
        dispatcher.addCallback([&witness]() { witness += "A2"; }, A, 1 << 2);
        dispatcher.addCallback([&witness]() { witness += "B0"; }, B, 1 << 0);

        bdd::when("callbacks are set", [&] {
            bdd::then("pin changes trigger callbacks", [&] {
                dispatcher.signalPortsPinsChange(A, 0b11111111);
                bdd::require(witness == "A0A1A2");

                dispatcher.signalPortsPinsChange(A, 0b11111000);
                bdd::require(witness == "A0A1A2");

                dispatcher.signalPortsPinsChange(A, 0b11111100);
                bdd::require(witness == "A0A1A2A2");

                dispatcher.signalPortsPinsChange(B, 0b11111111);
                bdd::require(witness == "A0A1A2A2B0");

                dispatcher.signalPortsPinsChange(C, 0b11111111);
                bdd::require(witness == "A0A1A2A2B0");
            });
        });

        bdd::when("multiple callbacks are set", [&] {
            dispatcher.addCallback([&witness]() { witness += "A*"; }, A, 0b11111111);
            bdd::then("multiple calls are made on same pins", [&] {
                dispatcher.signalPortsPinsChange(A, 0b11111111);
                bdd::require(witness == "A0A1A2A*");
            });
        });

        bdd::when("callbacks are cleared", [&] {
            dispatcher.removeCallback(A, 1 << 1);
            dispatcher.removeCallback(B, 1 << 0);
            bdd::then("pin changes trigger callbacks except for removed ones", [&] {
                dispatcher.signalPortsPinsChange(A, 0b11111111);
                bdd::require(witness == "A0A2");

                dispatcher.signalPortsPinsChange(B, 0b11111111);
                bdd::require(witness == "A0A2");
            });
        });
    });
});

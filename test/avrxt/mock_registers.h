// A model of the PORTx and VPORTx registers of the AVR devices which have them (tinyAVR 0/1/2, AVR Dx/Ex), for the
// host tests of <etl/architecture/gpio_AVRxt.h>. It follows the register descriptions of the data sheets
// (DS40002204A, DS40002183B), not a device: the tests which use it show which registers the templates read and
// write, and what those accesses do in this model.
//
// Modelled: DIR and OUT with their SET, CLR and TGL registers, IN (a 1 written toggles the output bit), INTFLAGS
// (a 1 written clears the flag), the PINnCTRL registers and the inversion they select.
// Not modelled: interrupts, the pull-up (an input which nothing drives reads what drive() last gave it), the digital
// input buffer which InputSense::InputDisabled switches off, PORTCTRL and the multi-pin configuration of the AVR Dx.
#pragma once

#include <cstdint>
#include <vector>

namespace avrxt_mock {

enum class Register : uint8_t { Dir, DirSet, DirClr, DirTgl, Out, OutSet, OutClr, OutTgl, In, IntFlags };

/// One access of the program to a register of a port, PINnCTRL excepted.
struct Access {
    bool write;
    bool virtualPort; ///< through VPORTx
    Register reg;
    uint8_t value;
    bool operator==(const Access &) const = default;
};

constexpr Access wrote(Register reg, uint8_t value) { return {true, false, reg, value}; }
constexpr Access wroteVirtual(Register reg, uint8_t value) { return {true, true, reg, value}; }
constexpr Access read(Register reg, uint8_t value) { return {false, false, reg, value}; }
constexpr Access readVirtual(Register reg, uint8_t value) { return {false, true, reg, value}; }

/// State of a port and of the pins connected to it.
struct PortModel {
    static constexpr uint8_t inversion = 0x80; // INVEN of PINnCTRL

    uint8_t dir = 0;
    uint8_t out = 0;
    uint8_t flags = 0;
    uint8_t control[8] = {};
    uint8_t driven = 0; ///< levels applied from outside, seen on the pins which are inputs
    std::vector<Access> log;

    /// Applies levels to the pins from outside the device.
    void drive(uint8_t levels) { driven = levels; }

    /// The mask of the pins whose PINnCTRL selects the inversion.
    uint8_t inverted() const {
        uint8_t mask = 0;
        for (unsigned pin = 0; pin < 8; ++pin) {
            if ((control[pin] & inversion) != 0) {
                mask = static_cast<uint8_t>(mask | (1U << pin));
            }
        }
        return mask;
    }

    /// The electrical levels of the pins: an output drives its (possibly inverted) output value.
    uint8_t levels() const { return static_cast<uint8_t>((((out ^ inverted()) & dir)) | (driven & ~dir)); }

    /// The value of the IN register.
    uint8_t input() const { return static_cast<uint8_t>(levels() ^ inverted()); }

    uint8_t load(Register reg, bool virtualPort) {
        uint8_t value = 0;
        switch (reg) {
        case Register::Dir:
        case Register::DirSet:
        case Register::DirClr:
        case Register::DirTgl: value = dir; break;
        case Register::Out:
        case Register::OutSet:
        case Register::OutClr:
        case Register::OutTgl: value = out; break;
        case Register::In: value = input(); break;
        case Register::IntFlags: value = flags; break;
        }
        log.push_back({false, virtualPort, reg, value});
        return value;
    }

    void store(Register reg, bool virtualPort, uint8_t value) {
        log.push_back({true, virtualPort, reg, value});
        switch (reg) {
        case Register::Dir: dir = value; break;
        case Register::DirSet: dir = static_cast<uint8_t>(dir | value); break;
        case Register::DirClr: dir = static_cast<uint8_t>(dir & ~value); break;
        case Register::DirTgl: dir = static_cast<uint8_t>(dir ^ value); break;
        case Register::Out: out = value; break;
        case Register::OutSet: out = static_cast<uint8_t>(out | value); break;
        case Register::OutClr: out = static_cast<uint8_t>(out & ~value); break;
        case Register::OutTgl:
        case Register::In: out = static_cast<uint8_t>(out ^ value); break;
        case Register::IntFlags: flags = static_cast<uint8_t>(flags & ~value); break;
        }
    }
};

/// A register of the model, used as the volatile bytes of avr-libc are.
class Reg {
public:
    Reg(PortModel &model, Register reg, bool virtualPort) : model(model), reg(reg), virtualPort(virtualPort) {}
    Reg(const Reg &) = delete;
    Reg &operator=(const Reg &) = delete;

    Reg &operator=(uint8_t value) {
        model.store(reg, virtualPort, value);
        return *this;
    }
    operator uint8_t() const { return model.load(reg, virtualPort); }
    Reg &operator|=(uint8_t value) { return *this = static_cast<uint8_t>(static_cast<uint8_t>(*this) | value); }
    Reg &operator&=(uint8_t value) { return *this = static_cast<uint8_t>(static_cast<uint8_t>(*this) & value); }
    Reg &operator^=(uint8_t value) { return *this = static_cast<uint8_t>(static_cast<uint8_t>(*this) ^ value); }

private:
    PortModel &model;
    Register reg;
    bool virtualPort;
};

/// The members of PORT_t which ETL uses, with the names of avr-libc.
struct PORT_t {
    explicit PORT_t(PortModel &model)
        : DIR(model, Register::Dir, false), DIRSET(model, Register::DirSet, false), DIRCLR(model, Register::DirClr, false),
          DIRTGL(model, Register::DirTgl, false), OUT(model, Register::Out, false), OUTSET(model, Register::OutSet, false),
          OUTCLR(model, Register::OutClr, false), OUTTGL(model, Register::OutTgl, false), IN(model, Register::In, false),
          INTFLAGS(model, Register::IntFlags, false), PIN0CTRL(model.control[0]), PIN1CTRL(model.control[1]),
          PIN2CTRL(model.control[2]), PIN3CTRL(model.control[3]), PIN4CTRL(model.control[4]), PIN5CTRL(model.control[5]),
          PIN6CTRL(model.control[6]), PIN7CTRL(model.control[7]) {}

    Reg DIR, DIRSET, DIRCLR, DIRTGL, OUT, OUTSET, OUTCLR, OUTTGL, IN, INTFLAGS;
    uint8_t &PIN0CTRL, &PIN1CTRL, &PIN2CTRL, &PIN3CTRL, &PIN4CTRL, &PIN5CTRL, &PIN6CTRL, &PIN7CTRL;
};

struct VPORT_t {
    explicit VPORT_t(PortModel &model)
        : DIR(model, Register::Dir, true), OUT(model, Register::Out, true), IN(model, Register::In, true),
          INTFLAGS(model, Register::IntFlags, true) {}

    Reg DIR, OUT, IN, INTFLAGS;
};

/// The Registers parameter of etl::AvrxtPort: one modelled port per Tag.
template <int Tag> struct Registers {
    static PortModel &model() {
        static PortModel instance;
        return instance;
    }
    static PORT_t &port() {
        static PORT_t registers{model()};
        return registers;
    }
    static VPORT_t &vport() {
        static VPORT_t registers{model()};
        return registers;
    }
    /// The state after a reset: every pin an input, nothing logged.
    static void reset() { model() = PortModel{}; }
};

} // namespace avrxt_mock

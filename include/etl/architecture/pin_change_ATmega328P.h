/// @file pin_change_ATmega328P.h
/// @date 12/05/2014 09:34:16
/// @author Ambroise Leclerc and Cecile Thiebaut
/// @brief ATmega328P pin change interrupts
//
// Copyright (c) 2018, Ambroise Leclerc and Cecile Thiebaut
//   All rights reserved.
//
//   Redistribution and use in source and binary forms, with or without
//   modification, are permitted provided that the following conditions are met:
//
//   * Redistributions of source code must retain the above copyright
//     notice, this list of conditions and the following disclaimer.
//   * Redistributions in binary form must reproduce the above copyright
//     notice, this list of conditions and the following disclaimer in
//     the documentation and/or other materials provided with the
//     distribution.
//   * Neither the name of the copyright holders nor the names of
//     contributors may be used to endorse or promote products derived
//     from this software without specific prior written permission.
//
//  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS 'AS IS'
//  AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
//  IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
//  ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
//  LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
//  CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
//  SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
//  INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
//  CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
//  ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
//  POSSIBILITY OF SUCH DAMAGE.
#pragma once

#include <stdint.h>
#include <avr/io.h>
#include <etl/interrupt.h>

namespace etl {

#ifdef PCICR
struct PinChangeControlRegister {
    static void setBits(uint8_t mask) { PCICR |= mask; }
    static void clearBits(uint8_t mask) { PCICR &= ~mask; }
};
#endif // PCICR

struct PinChangeMask0 {
    static void setBits(uint8_t mask) { PCMSK0 |= mask; }
    static void clearBits(uint8_t mask) { PCMSK0 &= ~mask; }
    static uint8_t Get() { return PCMSK0; }
};

struct PinChangeIRQ0 {
    static void enableSource(uint8_t PCINT) {
        PinChangeControlRegister::setBits(1 << PCIE0);
        PinChangeMask0::setBits(1 << PCINT);
    }

    static void disableSource(uint8_t PCINT) {
        PinChangeMask0::clearBits(1 << PCINT);
        if (0 == PinChangeMask0::Get()) {
            PinChangeControlRegister::clearBits(1 << PCIE0);
        }
    }

    // Interrupt vectors, for etl::Interrupt<...>::attach()
    using Trigger = InterruptVector<PCINT0_vect_num>;
};

struct PinChangeMask1 {
    static void setBits(uint8_t mask) { PCMSK1 |= mask; }
    static void clearBits(uint8_t mask) { PCMSK1 &= ~mask; }
    static uint8_t Get() { return PCMSK1; }
};

struct PinChangeIRQ1 {
    static void enableSource(uint8_t PCINT) {
        PinChangeControlRegister::setBits(1 << PCIE1);
        PinChangeMask1::setBits(1 << PCINT);
    }

    static void disableSource(uint8_t PCINT) {
        PinChangeMask1::clearBits(1 << PCINT);
        if (0 == PinChangeMask1::Get()) {
            PinChangeControlRegister::clearBits(1 << PCIE1);
        }
    }

    // Interrupt vectors, for etl::Interrupt<...>::attach()
    using Trigger = InterruptVector<PCINT1_vect_num>;
};

struct PinChangeMask2 {
    static void setBits(uint8_t mask) { PCMSK2 |= mask; }
    static void clearBits(uint8_t mask) { PCMSK2 &= ~mask; }
    static uint8_t Get() { return PCMSK2; }
};

struct PinChangeIRQ2 {
    static void enableSource(uint8_t PCINT) {
        PinChangeControlRegister::setBits(1 << PCIE2);
        PinChangeMask2::setBits(1 << PCINT);
    }

    static void disableSource(uint8_t PCINT) {
        PinChangeMask2::clearBits(1 << PCINT);
        if (0 == PinChangeMask2::Get()) {
            PinChangeControlRegister::clearBits(1 << PCIE2);
        }
    }

    // Interrupt vectors, for etl::Interrupt<...>::attach()
    using Trigger = InterruptVector<PCINT2_vect_num>;
};

} // namespace etl

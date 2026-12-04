/// @file timers_ATmega328P.h
/// @date 12/05/2014 09:34:16
/// @author Ambroise Leclerc and Cecile Thiebaut
/// @brief ATmega328P timers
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

struct Timer0 {
    using value_type = uint8_t;
    static const uint8_t timer_width = 8;

    enum Prescaler : uint8_t {
        STOP_TIMER = 0,
        NO_PRESCALER = (1 << CS00),
        CLK_DIV_8 = (1 << CS01),
        CLK_DIV_32 = (1 << CS01) | (1 << CS00),
        CLK_DIV_64 = (1 << CS02),
        CLK_DIV_128 = (1 << CS02) | (1 << CS00),
        CLK_DIV_256 = (1 << CS02) | (1 << CS01),
        CLK_DIV_1024 = (1 << CS02) | (1 << CS01) | (1 << CS00),
        BITS = (1 << CS02) | (1 << CS01) | (1 << CS00)
    };

    enum Interrupt : uint8_t { OVERFLOW = (1 << TOIE0), COMPARE_MATCH_A = (1 << OCIE0A), COMPARE_MATCH_B = (1 << OCIE0B) };
    enum Constants : uint8_t { ALL_BITS = 0xFF };
    static value_type getValue() { return TCNT0; }
    static void setValue(value_type value) { TCNT0 = value; }
    static void addValue(value_type value) { TCNT0 += value; }
    static void subValue(value_type value) { TCNT0 -= value; }
    static void setCtrlRegA(uint8_t mask) { TCCR0A |= mask; }
    static void clearCtrlRegA(uint8_t mask) { TCCR0A &= ~mask; }
    static void setCtrlRegB(uint8_t mask) { TCCR0B |= mask; }
    static void clearCtrlRegB(uint8_t mask) { TCCR0B &= ~mask; }
    static void setInterruptMask(uint8_t mask) { TIMSK0 |= mask; }
    static void clearInterruptMask(uint8_t mask) { TIMSK0 &= ~mask; }
    static void setPrescaler(Prescaler val) {
        TCCR0B &= ~Prescaler::BITS;
        TCCR0B |= val;
    }
    static void setOutputCompareValueA(value_type value) { OCR0A = value; }
    static value_type getOutputCompareValueA() { return OCR0A; }
    static void setOutputCompareValueB(value_type value) { OCR0B = value; }
    static value_type getOutputCompareValueB() { return OCR0B; }

    // Interrupt vectors, for etl::Interrupt<...>::attach()
    using Overflow = InterruptVector<TIMER0_OVF_vect_num>;
    using CompareMatchA = InterruptVector<TIMER0_COMPA_vect_num>;
    using CompareMatchB = InterruptVector<TIMER0_COMPB_vect_num>;
};

struct Timer1 {
    using value_type = uint16_t;
    static const uint8_t timer_width = 16;

    enum Prescaler : uint8_t {
        STOP_TIMER = 0,
        NO_PRESCALER = (1 << CS10),
        CLK_DIV_8 = (1 << CS11),
        CLK_DIV_32 = (1 << CS11) | (1 << CS10),
        CLK_DIV_64 = (1 << CS12),
        CLK_DIV_128 = (1 << CS12) | (1 << CS10),
        CLK_DIV_256 = (1 << CS12) | (1 << CS11),
        CLK_DIV_1024 = (1 << CS12) | (1 << CS11) | (1 << CS10),
        BITS = (1 << CS12) | (1 << CS11) | (1 << CS10)
    };

    enum Interrupt : uint8_t {
        OVERFLOW = (1 << TOIE1),
        CAPTURE = (1 << ICIE1),
        COMPARE_MATCH_A = (1 << OCIE1A),
        COMPARE_MATCH_B = (1 << OCIE1B)
    };
    enum Constants : uint8_t { ALL_BITS = 0xFF };
    static value_type getValue() { return TCNT1; }
    static void setValue(value_type value) { TCNT1 = value; }
    static void addValue(value_type value) { TCNT1 += value; }
    static void subValue(value_type value) { TCNT1 -= value; }
    static void setCtrlRegA(uint8_t mask) { TCCR1A |= mask; }
    static void clearCtrlRegA(uint8_t mask) { TCCR1A &= ~mask; }
    static void setCtrlRegB(uint8_t mask) { TCCR1B |= mask; }
    static void clearCtrlRegB(uint8_t mask) { TCCR1B &= ~mask; }
    static void setInterruptMask(uint8_t mask) { TIMSK1 |= mask; }
    static void clearInterruptMask(uint8_t mask) { TIMSK1 &= ~mask; }
    static void setPrescaler(Prescaler val) {
        TCCR1B &= ~Prescaler::BITS;
        TCCR1B |= val;
    }
    static void setOutputCompareValueA(value_type value) { OCR1A = value; }
    static value_type getOutputCompareValueA() { return OCR1A; }
    static void setOutputCompareValueB(value_type value) { OCR1B = value; }
    static value_type getOutputCompareValueB() { return OCR1B; }

    // Interrupt vectors, for etl::Interrupt<...>::attach()
    using Overflow = InterruptVector<TIMER1_OVF_vect_num>;
    using Capture = InterruptVector<TIMER1_CAPT_vect_num>;
    using CompareMatchA = InterruptVector<TIMER1_COMPA_vect_num>;
    using CompareMatchB = InterruptVector<TIMER1_COMPB_vect_num>;
};

struct Timer2 {
    using value_type = uint8_t;
    static const uint8_t timer_width = 8;

    enum Prescaler : uint8_t {
        STOP_TIMER = 0,
        NO_PRESCALER = (1 << CS20),
        CLK_DIV_8 = (1 << CS21),
        CLK_DIV_64 = (1 << CS21) | (1 << CS20),
        CLK_DIV_256 = (1 << CS22),
        CLK_DIV_1024 = (1 << CS22) | (1 << CS20),
        BITS = (1 << CS22) | (1 << CS21) | (1 << CS20)
    };
    enum ClockSource : uint8_t {
        INC_ON_FALLING = (1 << CS22) | (1 << CS21),
        INC_ON_RISING = (1 << CS22) | (1 << CS21) | (1 << CS20)
    };

    enum Interrupt : uint8_t { OVERFLOW = (1 << TOIE2), COMPARE_MATCH_A = (1 << OCIE2A), COMPARE_MATCH_B = (1 << OCIE2B) };
    enum Constants : uint8_t { ALL_BITS = 0xFF };
    static value_type getValue() { return TCNT2; }
    static void setValue(value_type value) { TCNT2 = value; }
    static void addValue(value_type value) { TCNT2 += value; }
    static void subValue(value_type value) { TCNT2 -= value; }
    static void setCtrlRegA(uint8_t mask) { TCCR2A |= mask; }
    static void clearCtrlRegA(uint8_t mask) { TCCR2A &= ~mask; }
    static void setCtrlRegB(uint8_t mask) { TCCR2B |= mask; }
    static void clearCtrlRegB(uint8_t mask) { TCCR2B &= ~mask; }
    static void setInterruptMask(uint8_t mask) { TIMSK2 |= mask; }
    static void clearInterruptMask(uint8_t mask) { TIMSK2 &= ~mask; }
    static void setPrescaler(Prescaler val) {
        TCCR2B &= ~Prescaler::BITS;
        TCCR2B |= val;
    }
    static void setExternalClockSource(ClockSource val) {
        TCCR2B &= ~Prescaler::BITS;
        TCCR2B |= val;
    }
    static void setOutputCompareValueA(value_type value) { OCR2A = value; }
    static value_type getOutputCompareValueA() { return OCR2A; }
    static void setOutputCompareValueB(value_type value) { OCR2B = value; }
    static value_type getOutputCompareValueB() { return OCR2B; }

    // Interrupt vectors, for etl::Interrupt<...>::attach()
    using Overflow = InterruptVector<TIMER2_OVF_vect_num>;
    using CompareMatchA = InterruptVector<TIMER2_COMPA_vect_num>;
    using CompareMatchB = InterruptVector<TIMER2_COMPB_vect_num>;
};

} // namespace etl

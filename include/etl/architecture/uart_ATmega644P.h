/// @file uart_ATmega644P.h
/// @date 18/06/2016 18:17:16
/// @author Ambroise Leclerc and Cecile Thiebaut
/// @brief ATmega644P USART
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
#include <type_traits>
#include <etl/CircularBuffer.h>
#include <etl/interrupt.h>
#include "gpio_ATmega644P.h"

namespace etl {

template<typename> struct is_uart_txd_capable : std::false_type {};
template<typename> struct is_uart_rxd_capable : std::false_type {};
enum FrameFormat {
    _5N1 = 0b00000, _5N2 = 0b000001, _5E1 = 0b00010, _5E2 = 0b00011, _5O1 = 0b00100, _5O2 = 0b00101,       // Encoding 5-N-1 : nbBits - no, even or odd parity - 1 or 2 stop bits : 0b00 - 00 - 0
    _6N1 = 0b01000, _6N2 = 0b010001, _6E1 = 0b01010, _6E2 = 0b01011, _6O1 = 0b01100, _6O2 = 0b01101,
    _7N1 = 0b10000, _7N2 = 0b100001, _7E1 = 0b10010, _7E2 = 0b10011, _7O1 = 0b10100, _7O2 = 0b10101,
    _8N1 = 0b11000, _8N2 = 0b110001, _8E1 = 0b11010, _8E2 = 0b11011, _8O1 = 0b11100, _8O2 = 0b11101,
    NbBitsMask = 0b11000, ParityMask = 0b00110, StopBitMask = 0b00001
};

template<> struct is_uart_rxd_capable<PinD0> : std::true_type {};
template<> struct is_uart_txd_capable<PinD1> : std::true_type {};

class Uart0Driver {
protected:
    static const uint8_t BufferSize = 32; // Read by write() of the derived class

private:
    inline static uint8_t readIndex = 0, writeIndex = 0;
protected:
    static void start(uint32_t BAUD_RATE, FrameFormat FRAME_FORMAT) {
        readIndex = 0;
        writeIndex = 0;
        float speedRate = BAUD_RATE > 57600 ? BAUD_RATE * 8 : BAUD_RATE * 16;
        auto spd = static_cast<uint16_t>(((Device::McuFrequency / speedRate)) - 0.5);
        UBRR0H = spd>>8 &0b1111;
        UBRR0L = spd;
        
        auto nbBits = (FRAME_FORMAT & FrameFormat::NbBitsMask) >> 3;
        auto nbBits1 = (nbBits & 0b10) == 0b10;
        auto nbBits0 = (nbBits & 0b1) == 0b1;
        
        auto parityMode = (FRAME_FORMAT & FrameFormat::ParityMask) >> 1;
        auto parity0 = parityMode == 0b10;
        auto parity1 = parityMode != 0b00;
         
        auto stopBit = (FRAME_FORMAT & FrameFormat::StopBitMask) >> 0;
        
        if (BAUD_RATE > 57600)
            UCSR0A = 1<<U2X0;
        UCSR0C = (nbBits1<<UCSZ01) | (nbBits0<<UCSZ00) | (parity0<<UPM00) | (parity1<<UPM01) | (stopBit<<USBS0);
        UCSR0B = (1<<RXEN0) | (1<<TXEN0) | (1<<RXCIE0);
     }

    using Queue =  etl::CircularBuffer<uint8_t,BufferSize>;
    inline static Queue fifo;
    using ReceiveCallback = void(*)(uint8_t);
    inline static ReceiveCallback receiveCallback = nullptr;

public:
    static void writeAsync(uint8_t datum) {
        if (UCSR0A & (1<<UDRE0)) {
            UDR0 = datum;
        }
        else {
            fifo.push_back(datum);
            UCSR0B |= 1<<UDRIE0;
        }
    }


protected:
    // Interrupt vectors and handlers, installed by Uart0::start()
    using RxComplete = InterruptVector<USART0_RX_vect_num>;
    using DataRegisterEmpty = InterruptVector<USART0_UDRE_vect_num>;

    static void receiveComplete() {
        if (receiveCallback) {
            receiveCallback(UDR0);
        }
    }

    static void fifoEmpty() {
        if (!fifo.empty()) {
            while ((UCSR0A & (1 << UDRE0)) && !fifo.empty()) {
                UDR0 = fifo.pop_front();
            }
        } else {
            UCSR0B &= ~(1 << UDRIE0);
        }
    }
};


template<uint32_t BAUD_RATE, FrameFormat FRAME_FORMAT, typename CharType>
class Uart0 : public Uart0Driver {
public:
    using ReceiveCallback = void(*)(CharType);
    enum class StatusFlags : uint8_t {
        ReceiveComplete = 1<<RXC0,
        TransmitComplete = 1<<TXC0,
        FrameError = 1<<FE0,
        DataOverrun = 1<<DOR0,
        ParityError = 1<<UPE0,
    };
    
    static void start() {
        // Vectors made dependent on BAUD_RATE: the handlers are installed only by a started Uart0
        Interrupt<dependent_t<RxComplete, BAUD_RATE>>::template attach<&Uart0Driver::receiveComplete>();
        Interrupt<dependent_t<DataRegisterEmpty, BAUD_RATE>>::template attach<&Uart0Driver::fifoEmpty>();
        Uart0Driver::start(BAUD_RATE, FRAME_FORMAT);
    }
    static void start(ReceiveCallback func) {
        receiveCallback = static_cast<Uart0Driver::ReceiveCallback>(func);
        start();
    }
    
    static void write(CharType datum) {
        while(fifo.size() >= (BufferSize-1)) {
            Device::delayTicks(Device::McuFrequency/(BAUD_RATE/8));
        }
        writeAsync(datum);
    }
};

template<> struct is_uart_rxd_capable<PinD2> : std::true_type {};
template<> struct is_uart_txd_capable<PinD3> : std::true_type {};

class Uart1Driver {
protected:
    static const uint8_t BufferSize = 32; // Read by write() of the derived class

private:
    inline static uint8_t readIndex = 0, writeIndex = 0;
protected:
    static void start(uint32_t BAUD_RATE, FrameFormat FRAME_FORMAT) {
        readIndex = 0;
        writeIndex = 0;
        float speedRate = BAUD_RATE > 57600 ? BAUD_RATE * 8 : BAUD_RATE * 16;
        auto spd = static_cast<uint16_t>(((Device::McuFrequency / speedRate)) - 0.5);
        UBRR1H = spd>>8 &0b1111;
        UBRR1L = spd;
        
        auto nbBits = (FRAME_FORMAT & FrameFormat::NbBitsMask) >> 3;
        auto nbBits1 = (nbBits & 0b10) == 0b10;
        auto nbBits0 = (nbBits & 0b1) == 0b1;
        
        auto parityMode = (FRAME_FORMAT & FrameFormat::ParityMask) >> 1;
        auto parity0 = parityMode == 0b10;
        auto parity1 = parityMode != 0b00;
         
        auto stopBit = (FRAME_FORMAT & FrameFormat::StopBitMask) >> 0;
        
        if (BAUD_RATE > 57600)
            UCSR1A = 1<<U2X1;
        UCSR1C = (nbBits1<<UCSZ11) | (nbBits0<<UCSZ10) | (parity0<<UPM10) | (parity1<<UPM11) | (stopBit<<USBS1);
        UCSR1B = (1<<RXEN1) | (1<<TXEN1) | (1<<RXCIE1);
     }

    using Queue =  etl::CircularBuffer<uint8_t,BufferSize>;
    inline static Queue fifo;
    using ReceiveCallback = void(*)(uint8_t);
    inline static ReceiveCallback receiveCallback = nullptr;

public:
    static void writeAsync(uint8_t datum) {
        if (UCSR1A & (1<<UDRE1)) {
            UDR1 = datum;
        }
        else {
            fifo.push_back(datum);
            UCSR1B |= 1<<UDRIE1;
        }
    }


protected:
    // Interrupt vectors and handlers, installed by Uart1::start()
    using RxComplete = InterruptVector<USART1_RX_vect_num>;
    using DataRegisterEmpty = InterruptVector<USART1_UDRE_vect_num>;

    static void receiveComplete() {
        if (receiveCallback) {
            receiveCallback(UDR1);
        }
    }

    static void fifoEmpty() {
        if (!fifo.empty()) {
            while ((UCSR1A & (1 << UDRE1)) && !fifo.empty()) {
                UDR1 = fifo.pop_front();
            }
        } else {
            UCSR1B &= ~(1 << UDRIE1);
        }
    }
};


template<uint32_t BAUD_RATE, FrameFormat FRAME_FORMAT, typename CharType>
class Uart1 : public Uart1Driver {
public:
    using ReceiveCallback = void(*)(CharType);
    enum class StatusFlags : uint8_t {
        ReceiveComplete = 1<<RXC1,
        TransmitComplete = 1<<TXC1,
        FrameError = 1<<FE1,
        DataOverrun = 1<<DOR1,
        ParityError = 1<<UPE1,
    };
    
    static void start() {
        // Vectors made dependent on BAUD_RATE: the handlers are installed only by a started Uart1
        Interrupt<dependent_t<RxComplete, BAUD_RATE>>::template attach<&Uart1Driver::receiveComplete>();
        Interrupt<dependent_t<DataRegisterEmpty, BAUD_RATE>>::template attach<&Uart1Driver::fifoEmpty>();
        Uart1Driver::start(BAUD_RATE, FRAME_FORMAT);
    }
    static void start(ReceiveCallback func) {
        receiveCallback = static_cast<Uart1Driver::ReceiveCallback>(func);
        start();
    }
    
    static void write(CharType datum) {
        while(fifo.size() >= (BufferSize-1)) {
            Device::delayTicks(Device::McuFrequency/(BAUD_RATE/8));
        }
        writeAsync(datum);
    }
};

} // namespace etl

/// @file enc28j60.h
/// @date 22/12/2026
/// @author Ambroise Leclerc
/// @brief Driver of the Microchip ENC28J60 10BASE-T Ethernet controller, over an SPI master.
//
// Copyright (c) 2026, Ambroise Leclerc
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

// Written from the ENC28J60 data sheet (Microchip DS39662) and its silicon errata (DS80349). No part of
// it has run on a controller: it is tested against the model of test/Enc28j60Simu.h, which was written
// from the same documents.
//
// Points taken from the errata sheet:
//  * the receive buffer starts at address 0: with another ERXST, the hardware write pointer may not follow it;
//  * ERXRDPT is only given odd values: an even one may corrupt the receive buffer;
//  * ESTAT.CLKRDY stays set through a soft reset: a fixed delay follows the reset command;
//  * EIR.PKTIF is unreliable: pending frames are counted with EPKTCNT;
//  * a transmit abort may stall the transmit logic: it is reset before the next frame.
// Not handled: the retransmission the errata sheet advises after a late collision (the frame is reported
// as aborted), and the DMA engine, whose checksum mode the errata sheet restricts.
//
// To check with the documents at hand and on a controller, before trusting them:
//  * the byte order of EPMCS. The data sheet gives the checksum of its example as one number (0x5BFC);
//    its high byte is written to EPMCSH here, as the DMA engine stores its checksums;
//  * which silicon revisions need an SPI clock of at least 8 MHz to write the MAC registers reliably
//    (remembered as the oldest ones, B1 to B4);
//  * MACON2, which old revisions of the data sheet asked to clear and the later ones reserve: it is
//    left alone.

#include <etl/delay.h>
#include <etl/interrupt.h>

#include <cstdint>

#if defined(__AVR__)
#include <avr/pgmspace.h>
#define ETL_ENC28J60_FLASH PROGMEM
#else
#define ETL_ENC28J60_FLASH
#endif

namespace etl {

/// An Ethernet address, in transmission order. It can be a template argument.
struct MacAddress {
    uint8_t octets[6];
};

/// What the controller accepts besides the frames sent to its own address. Frames with a bad CRC are
/// always dropped.
enum class Enc28j60Filter : uint8_t {
    /// IPv6 multicast: destination 33:33:xx:xx:xx:xx with the ethertype 0x86DD, selected by the
    /// pattern match filter. Broadcasts (ARP) and nearly every other multicast never reach the SPI bus.
    /// The filter compares a 16-bit checksum of these four bytes, not the bytes: a frame whose bytes
    /// give the same sum (33:34 with the ethertype 0x86DC, for instance) is accepted too. The caller
    /// checks the destination and the ethertype of what nextFrame() gives.
    Ipv6Multicast,
    /// Every multicast and broadcast frame (multicast filter). For diagnosis, and for the links where
    /// the pattern match filter would not behave as its description in the data sheet.
    AllMulticast,
};

/// State of the frame handed to the controller by transmitEnd().
enum class Enc28j60Transmit : uint8_t {
    Idle,     ///< No frame was sent since start() or transmitReset().
    Pending,  ///< The controller is still sending it, or waiting for the medium.
    Sent,     ///< Sent.
    Aborted,  ///< Given up by the controller: excessive collisions, late collision or excessive deferral.
    TimedOut, ///< transmitWait() gave up and reset the transmit logic.
};

namespace enc28j60 {

// SPI instruction set: an operation in bits 7:5 and a register address, or a constant, in bits 4:0
inline constexpr uint8_t readControlRegister = 0x00;
inline constexpr uint8_t readBufferMemory = 0x3a;
inline constexpr uint8_t writeControlRegister = 0x40;
inline constexpr uint8_t writeBufferMemory = 0x7a;
inline constexpr uint8_t bitFieldSet = 0x80;   // ETH registers only
inline constexpr uint8_t bitFieldClear = 0xa0; // ETH registers only
inline constexpr uint8_t systemReset = 0xff;

// A register is identified by its address (bits 4:0), its bank (bits 6:5) and, in bit 7, whether it is
// a MAC or MII register: those send a dummy byte before their value and accept no bit field operation.
inline constexpr uint8_t addressMask = 0x1f;
inline constexpr uint8_t bankShift = 5;
inline constexpr uint8_t bankMask = 0x60;
inline constexpr uint8_t bank1 = 0x20;
inline constexpr uint8_t bank2 = 0x40;
inline constexpr uint8_t bank3 = 0x60;
inline constexpr uint8_t macOrMii = 0x80;
/// EIE, EIR, ESTAT, ECON2 and ECON1 are mapped in every bank.
inline constexpr uint8_t firstCommonAddress = 0x1b;

enum Register : uint8_t {
    // Every bank
    EIE = 0x1b,
    EIR = 0x1c,
    ESTAT = 0x1d,
    ECON2 = 0x1e,
    ECON1 = 0x1f,
    // Bank 0
    ERDPTL = 0x00,
    ERDPTH = 0x01,
    EWRPTL = 0x02,
    EWRPTH = 0x03,
    ETXSTL = 0x04,
    ETXSTH = 0x05,
    ETXNDL = 0x06,
    ETXNDH = 0x07,
    ERXSTL = 0x08,
    ERXSTH = 0x09,
    ERXNDL = 0x0a,
    ERXNDH = 0x0b,
    ERXRDPTL = 0x0c,
    ERXRDPTH = 0x0d,
    ERXWRPTL = 0x0e,
    ERXWRPTH = 0x0f,
    EDMASTL = 0x10,
    EDMASTH = 0x11,
    EDMANDL = 0x12,
    EDMANDH = 0x13,
    EDMADSTL = 0x14,
    EDMADSTH = 0x15,
    EDMACSL = 0x16,
    EDMACSH = 0x17,
    // Bank 1
    EHT0 = bank1 | 0x00,
    EPMM0 = bank1 | 0x08,
    EPMM1 = bank1 | 0x09,
    EPMCSL = bank1 | 0x10,
    EPMCSH = bank1 | 0x11,
    EPMOL = bank1 | 0x14,
    EPMOH = bank1 | 0x15,
    ERXFCON = bank1 | 0x18,
    EPKTCNT = bank1 | 0x19,
    // Bank 2
    MACON1 = macOrMii | bank2 | 0x00,
    MACON3 = macOrMii | bank2 | 0x02,
    MACON4 = macOrMii | bank2 | 0x03,
    MABBIPG = macOrMii | bank2 | 0x04,
    MAIPGL = macOrMii | bank2 | 0x06,
    MAIPGH = macOrMii | bank2 | 0x07,
    MACLCON1 = macOrMii | bank2 | 0x08,
    MACLCON2 = macOrMii | bank2 | 0x09,
    MAMXFLL = macOrMii | bank2 | 0x0a,
    MAMXFLH = macOrMii | bank2 | 0x0b,
    MICMD = macOrMii | bank2 | 0x12,
    MIREGADR = macOrMii | bank2 | 0x14,
    MIWRL = macOrMii | bank2 | 0x16,
    MIWRH = macOrMii | bank2 | 0x17,
    MIRDL = macOrMii | bank2 | 0x18,
    MIRDH = macOrMii | bank2 | 0x19,
    // Bank 3. MAADR1 is the first octet of the address on the wire; the pairs are stored high address first.
    MAADR5 = macOrMii | bank3 | 0x00,
    MAADR6 = macOrMii | bank3 | 0x01,
    MAADR3 = macOrMii | bank3 | 0x02,
    MAADR4 = macOrMii | bank3 | 0x03,
    MAADR1 = macOrMii | bank3 | 0x04,
    MAADR2 = macOrMii | bank3 | 0x05,
    MISTAT = macOrMii | bank3 | 0x0a,
    EREVID = bank3 | 0x12,
};

// EIE and EIR
inline constexpr uint8_t INTIE = 0x80; // EIE only
inline constexpr uint8_t PKTIE = 0x40; // PKTIF in EIR
inline constexpr uint8_t TXIF = 0x08;
inline constexpr uint8_t TXERIF = 0x02;
inline constexpr uint8_t RXERIF = 0x01;
// ESTAT
inline constexpr uint8_t TXABRT = 0x02;
inline constexpr uint8_t CLKRDY = 0x01;
// ECON2
inline constexpr uint8_t AUTOINC = 0x80;
inline constexpr uint8_t PKTDEC = 0x40;
// ECON1
inline constexpr uint8_t TXRST = 0x80;
inline constexpr uint8_t RXRST = 0x40;
inline constexpr uint8_t TXRTS = 0x08;
inline constexpr uint8_t RXEN = 0x04;
inline constexpr uint8_t BSEL = 0x03;
// ERXFCON
inline constexpr uint8_t UCEN = 0x80;
inline constexpr uint8_t ANDOR = 0x40;
inline constexpr uint8_t CRCEN = 0x20;
inline constexpr uint8_t PMEN = 0x10;
inline constexpr uint8_t MPEN = 0x08;
inline constexpr uint8_t HTEN = 0x04;
inline constexpr uint8_t MCEN = 0x02;
inline constexpr uint8_t BCEN = 0x01;
// MACON1
inline constexpr uint8_t MARXEN = 0x01;
// MACON3
inline constexpr uint8_t PADCFG0 = 0x20; // PADCFG = 001: short frames are padded to 60 bytes, then the CRC
inline constexpr uint8_t TXCRCEN = 0x10;
inline constexpr uint8_t FRMLNEN = 0x02;
inline constexpr uint8_t FULDPX = 0x01;
// MACON4
inline constexpr uint8_t DEFER = 0x40;
// MICMD
inline constexpr uint8_t MIIRD = 0x01;
// MISTAT
inline constexpr uint8_t BUSY = 0x01;

// PHY registers
inline constexpr uint8_t PHCON1 = 0x00;
inline constexpr uint8_t PHSTAT1 = 0x01;
inline constexpr uint8_t PHID1 = 0x02;
inline constexpr uint8_t PHID2 = 0x03;
inline constexpr uint8_t PHCON2 = 0x10;
inline constexpr uint8_t PHSTAT2 = 0x11;
inline constexpr uint8_t PHIE = 0x12;
inline constexpr uint8_t PHIR = 0x13;
inline constexpr uint8_t PHLCON = 0x14;
inline constexpr uint16_t PDPXMD = 0x0100; // PHCON1
inline constexpr uint16_t HDLDIS = 0x0100; // PHCON2
inline constexpr uint16_t LSTAT = 0x0400;  // PHSTAT2
/// Value of PHID1: the upper bits of Microchip's identifier.
inline constexpr uint16_t phyIdentifier = 0x0083;

/// Checksum that the pattern match filter compares with EPMCS: the ones' complement of the ones'
/// complement sum of the selected bytes, taken as 16-bit big-endian words (the "IP checksum" of the DMA
/// engine). count is even: the selected bytes are whole words at even offsets of the window.
constexpr uint16_t patternChecksum(const uint8_t *selected, uint8_t count) {
    uint32_t sum = 0;
    for (uint8_t index = 0; index < count; index += 2) {
        sum += static_cast<uint16_t>((selected[index] << 8) | selected[index + 1]);
    }
    while ((sum >> 16) != 0) {
        sum = (sum & 0xffff) + (sum >> 16);
    }
    return static_cast<uint16_t>(~sum);
}

namespace detail {
// The example of the data sheet: a filter on the source address 00-04-A3-FF-FF-FF has the checksum 0x5BFC
inline constexpr uint8_t dataSheetPattern[6] = {0x00, 0x04, 0xa3, 0xff, 0xff, 0xff};
static_assert(patternChecksum(dataSheetPattern, 6) == 0x5bfc);
} // namespace detail

struct RegisterValue {
    uint8_t reg;
    uint8_t value;
};

} // namespace enc28j60

/// ENC28J60 Ethernet controller. All its methods are static; it holds 11 bytes of state and no buffer:
/// frames stay in the 8 KiB of the controller and are read and written in place, piece by piece.
///
/// The controller memory is split into a receive ring (receiveStart to receiveEnd), a scratch area left
/// to the application (scratchSize bytes) and the frame being transmitted.
///
/// The link is forced to half duplex, which is what a link partner detects from a controller without
/// auto-negotiation.
///
/// Reception:
/// @code
/// if (Ethernet::nextFrame()) {                 // the oldest pending frame becomes the current one
///     uint8_t header[14];
///     Ethernet::receive(0, sizeof(header), header);
///     ...                                      // Ethernet::frameLength(), Ethernet::peek(offset)
///     Ethernet::releaseFrame();                // its memory returns to the receive ring
/// }
/// @endcode
/// Transmission:
/// @code
/// if (Ethernet::transmitBegin()) {             // false while the previous frame is being sent
///     Ethernet::transmitWrite(header, sizeof(header));
///     Ethernet::transmitWrite(payload, length);
///     Ethernet::transmitEnd();                 // returns at once: transmitStatus() or transmitWait()
/// }
/// @endcode
///
/// @tparam ChipSelect pin wired to the CS input of the controller: set(), clear() and setOutput()
/// @tparam Spi started SPI master, mode 0, most significant bit first, at most 20 MHz: transfer(),
///         write() and read() as etl::SpiMaster
/// @tparam Mac address of the station
/// @tparam Filter frames accepted besides those sent to Mac
template <typename ChipSelect, typename Spi, MacAddress Mac, Enc28j60Filter Filter = Enc28j60Filter::Ipv6Multicast>
class Enc28j60 {
public:
    static constexpr MacAddress macAddress = Mac;

    /// Longest frame, from the destination address to the last byte of the payload. The controller
    /// appends the CRC of the frames it sends, and pads the short ones.
    static constexpr uint16_t maxFrameLength = 1514;

    // Layout of the controller memory. The receive ring starts at 0 and ends on an odd address (errata).
    static constexpr uint16_t receiveStart = 0x0000;
    static constexpr uint16_t receiveEnd = 0x17ff;
    static constexpr uint16_t scratchStart = 0x1800;
    static constexpr uint16_t scratchSize = 0x0200;
    /// Per-packet control byte, frame, then the 7 bytes of status which the controller writes after it.
    static constexpr uint16_t transmitStart = 0x1a00;
    static constexpr uint16_t memoryEnd = 0x1fff;

    static_assert(transmitStart + 1 + maxFrameLength + 7 - 1 <= memoryEnd);
    static_assert((receiveEnd & 1) == 1 && receiveStart == 0);

    /// Resets the controller and configures it; reception is enabled on return. The SPI master must be
    /// started. It can be called again to recover from fault().
    /// @return false when the controller does not answer as an ENC28J60 whose oscillator runs: no clock
    ///         ready flag, or a PHY which does not complete an access or does not give its identifier
    [[nodiscard]] static bool start() {
        ChipSelect::set();
        ChipSelect::setOutput();
        ChipSelect::clear();
        Spi::transfer(enc28j60::systemReset);
        ChipSelect::set();
        bank = 0;
        flags = 0;
        frameBytes = 0;
        transmitBytes = 0;
        packet = receiveStart;
        // Errata: CLKRDY is not cleared by the reset command, so that it cannot tell when the controller
        // is usable again. The errata sheet asks for 1 ms.
        delayMicroseconds<resetDelay>();
        if (!waitClock()) {
            return false;
        }
        constexpr uint8_t settings = sizeof(configuration) / sizeof(configuration[0]);
        for (uint8_t index = 0; index < settings; ++index) {
            write(flashByte(&configuration[index].reg), flashByte(&configuration[index].value));
        }
        uint16_t identifier = 0;
        // Also what tells a controller from an undriven MISO line, which reads as a set CLKRDY
        if (!readPhy(enc28j60::PHID1, identifier) || identifier != enc28j60::phyIdentifier) {
            return false;
        }
        // Half duplex whatever the LED B strap says, and no loopback of the frames sent
        if (!writePhy(enc28j60::PHCON1, 0) || !writePhy(enc28j60::PHCON2, enc28j60::HDLDIS)) {
            return false;
        }
        setBits(enc28j60::ECON1, enc28j60::RXEN);
        return true;
    }

    /// Silicon revision (EREVID): 6 for B7.
    static uint8_t revision() { return read(enc28j60::EREVID); }

    /// @return true when the PHY sees link pulses. false also when the PHY does not answer.
    static bool linkUp() {
        uint16_t status = 0;
        return readPhy(enc28j60::PHSTAT2, status) && (status & enc28j60::LSTAT) != 0;
    }

    /// Reads a PHY register through the MII registers.
    /// @return false if the PHY was still busy after the guard delay; value is then meaningless
    [[nodiscard]] static bool readPhy(uint8_t address, uint16_t &value) {
        write(enc28j60::MIREGADR, address);
        write(enc28j60::MICMD, enc28j60::MIIRD);
        const bool done = waitPhy();
        write(enc28j60::MICMD, 0);
        value = read16(enc28j60::MIRDL);
        return done;
    }

    /// Writes a PHY register through the MII registers.
    /// @return false if the PHY was still busy after the guard delay
    [[nodiscard]] static bool writePhy(uint8_t address, uint16_t value) {
        write(enc28j60::MIREGADR, address);
        write16(enc28j60::MIWRL, value); // the write of the high byte starts the transaction
        return waitPhy();
    }

    // ---- Reception ----

    /// Number of received frames waiting in the controller, the current one included.
    static uint8_t pendingFrames() { return read(enc28j60::EPKTCNT); }

    /// Makes the oldest pending frame the current one, after releasing the current one if any.
    /// @return false when no frame is pending, or after a fault()
    [[nodiscard]] static bool nextFrame() {
        releaseFrame();
        if ((flags & faultFlag) != 0 || pendingFrames() == 0) {
            return false;
        }
        // Next packet pointer, then the receive status vector: byte count and status bits 16 to 31
        uint8_t header[headerLength];
        readMemory(packet, header, headerLength);
        next = static_cast<uint16_t>(header[0] | (header[1] << 8));
        const uint16_t byteCount = static_cast<uint16_t>(header[2] | (header[3] << 8));
        // The controller starts every packet on an even address of the ring
        if (next > receiveEnd || (next & 1) != 0 || byteCount < crcLength || byteCount > maxFrameLength + crcLength) {
            flags |= faultFlag;
            return false;
        }
        frameBytes = byteCount - crcLength;
        flags |= currentFlag;
        if ((header[4] & 0x80) != 0) { // bit 23: received OK
            flags |= receivedOkFlag;
        }
        if ((header[5] & 0x01) != 0) { // bit 24: multicast
            flags |= multicastFlag;
        }
        if ((header[5] & 0x02) != 0) { // bit 25: broadcast
            flags |= broadcastFlag;
        }
        return true;
    }

    /// Length of the current frame, from its destination address, without its CRC. 0 without a frame.
    static uint16_t frameLength() { return frameBytes; }
    /// The controller received the current frame with a valid CRC and no symbol error.
    static bool frameOk() { return (flags & receivedOkFlag) != 0; }
    static bool frameIsMulticast() { return (flags & multicastFlag) != 0; }
    static bool frameIsBroadcast() { return (flags & broadcastFlag) != 0; }

    /// Copies a part of the current frame.
    /// @param offset first byte, from the destination address
    /// @return number of bytes copied: less than length when the frame ends before
    static uint16_t receive(uint16_t offset, uint16_t length, uint8_t *destination) {
        if (offset >= frameBytes) {
            return 0;
        }
        if (length > frameBytes - offset) {
            length = frameBytes - offset;
        }
        readMemory(frameAddress(offset), destination, length);
        return length;
    }

    /// @return the byte of the current frame at offset, 0 beyond its end
    static uint8_t peek(uint16_t offset) {
        uint8_t value = 0;
        receive(offset, 1, &value);
        return value;
    }

    /// Gives the memory of the current frame back to the receive ring. Does nothing without a frame.
    static void releaseFrame() {
        if ((flags & currentFlag) == 0) {
            return;
        }
        // Errata: the read pointer must be odd. Packets start on even addresses, so that the address
        // before the next packet is odd, except when that packet starts the ring.
        const uint16_t readPointer = next == receiveStart ? receiveEnd : static_cast<uint16_t>(next - 1);
        write16(enc28j60::ERXRDPTL, readPointer); // low byte first: the high byte latches both
        setBits(enc28j60::ECON2, enc28j60::PKTDEC);
        packet = next;
        frameBytes = 0;
        flags &= static_cast<uint8_t>(~(currentFlag | receivedOkFlag | multicastFlag | broadcastFlag));
    }

    /// The receive ring gave an impossible packet header: reception is stopped until start() is called again.
    static bool fault() { return (flags & faultFlag) != 0; }

    // ---- Transmission ----

    /// Starts a frame in the controller.
    /// @return false while the controller is sending the previous one
    [[nodiscard]] static bool transmitBegin() {
        if ((read(enc28j60::ECON1) & enc28j60::TXRTS) != 0) {
            // Errata: an aborted transmission may leave TXRTS set for ever. That frame is over: the transmit logic is
            // reset, or no other frame could ever be started.
            if ((read(enc28j60::EIR) & enc28j60::TXERIF) == 0) {
                return false;
            }
            transmitReset();
        }
        write16(enc28j60::EWRPTL, transmitStart);
        const uint8_t control = 0; // per-packet control byte: padding and CRC as set in MACON3
        writeMemory(&control, 1);
        transmitBytes = 0;
        flags |= transmitFlag;
        return true;
    }

    /// Appends bytes to the frame.
    /// @return false, and nothing is written, without a started frame or beyond maxFrameLength
    [[nodiscard]] static bool transmitWrite(const uint8_t *data, uint16_t length) {
        if ((flags & transmitFlag) == 0 || length > maxFrameLength - transmitBytes) {
            return false;
        }
        writeMemory(data, length);
        transmitBytes += length;
        return true;
    }

    /// Overwrites bytes already written to the frame: a length or a checksum known after the payload.
    /// @param offset first byte, from the destination address
    /// @return false, and nothing is written, if the range is not within what was written
    [[nodiscard]] static bool transmitWriteAt(uint16_t offset, const uint8_t *data, uint16_t length) {
        if ((flags & transmitFlag) == 0 || offset > transmitBytes || length > transmitBytes - offset) {
            return false;
        }
        write16(enc28j60::EWRPTL, transmitStart + 1 + offset);
        writeMemory(data, length);
        write16(enc28j60::EWRPTL, transmitStart + 1 + transmitBytes);
        return true;
    }

    /// Number of bytes written to the frame being built.
    static uint16_t transmitLength() { return transmitBytes; }

    /// Hands the frame to the controller, which sends it when the medium is free. Does not wait.
    /// @return false without a started frame, or with an empty one
    [[nodiscard]] static bool transmitEnd() {
        if ((flags & transmitFlag) == 0 || transmitBytes == 0) {
            return false;
        }
        flags &= static_cast<uint8_t>(~transmitFlag);
        write16(enc28j60::ETXNDL, transmitStart + transmitBytes); // last byte of the frame
        // Errata: after a transmit abort the transmit logic may stay stalled, with TXRTS set for ever
        if ((read(enc28j60::EIR) & enc28j60::TXERIF) != 0) {
            resetTransmitLogic();
        }
        clearBits(enc28j60::EIR, enc28j60::TXERIF | enc28j60::TXIF);
        setBits(enc28j60::ECON1, enc28j60::TXRTS);
        return true;
    }

    /// Drops the frame being built.
    static void transmitCancel() { flags &= static_cast<uint8_t>(~transmitFlag); }

    /// State of the frame handed over by the last transmitEnd().
    static Enc28j60Transmit transmitStatus() {
        const bool requested = (read(enc28j60::ECON1) & enc28j60::TXRTS) != 0;
        const uint8_t events = read(enc28j60::EIR);
        // Errata: an abort may leave TXRTS set, so the error is looked at first
        if ((events & enc28j60::TXERIF) != 0) {
            return Enc28j60Transmit::Aborted;
        }
        if (requested) {
            return Enc28j60Transmit::Pending;
        }
        return (events & enc28j60::TXIF) != 0 ? Enc28j60Transmit::Sent : Enc28j60Transmit::Idle;
    }

    /// Waits for the end of the transmission, for at most transmitGuard milliseconds: a full size frame
    /// takes 1.2 ms on a free medium, and the collisions of a legal half duplex attempt can add a few
    /// hundred milliseconds. After the guard delay the transmission is stopped with transmitReset().
    /// @return Sent, Aborted or Idle, or TimedOut
    static Enc28j60Transmit transmitWait() {
        for (uint16_t polls = transmitGuard * 1000UL / transmitPollPeriod; polls != 0; --polls) {
            const Enc28j60Transmit status = transmitStatus();
            if (status != Enc28j60Transmit::Pending) {
                return status;
            }
            delayMicroseconds<transmitPollPeriod>();
        }
        transmitReset();
        return Enc28j60Transmit::TimedOut;
    }

    /// Stops the transmission in progress and resets the transmit logic. The frame is lost.
    static void transmitReset() {
        clearBits(enc28j60::ECON1, enc28j60::TXRTS);
        resetTransmitLogic();
        clearBits(enc28j60::EIR, enc28j60::TXERIF | enc28j60::TXIF);
    }

    /// Guard delay of transmitWait(), in milliseconds.
    static constexpr uint16_t transmitGuard = 500;

    // ---- Scratch area ----

    /// Copies bytes to the scratch area of the controller memory, which is not used by the driver.
    /// @param offset in the area, below scratchSize
    /// @return false, and nothing is written, if the range is not within the area
    [[nodiscard]] static bool scratchWrite(uint16_t offset, const uint8_t *source, uint16_t length) {
        if (offset > scratchSize || length > scratchSize - offset) {
            return false;
        }
        write16(enc28j60::EWRPTL, scratchStart + offset);
        writeMemory(source, length);
        if ((flags & transmitFlag) != 0) {
            write16(enc28j60::EWRPTL, transmitStart + 1 + transmitBytes);
        }
        return true;
    }

    /// Copies bytes from the scratch area.
    /// @return false, and nothing is read, if the range is not within the area
    [[nodiscard]] static bool scratchRead(uint16_t offset, uint8_t *destination, uint16_t length) {
        if (offset > scratchSize || length > scratchSize - offset) {
            return false;
        }
        readMemory(scratchStart + offset, destination, length);
        return true;
    }

    /// @return the byte of the scratch area at offset, 0 beyond its end
    static uint8_t scratchPeek(uint16_t offset) {
        uint8_t value = 0;
        static_cast<void>(scratchRead(offset, &value, 1));
        return value;
    }

    // ---- INT line ----

    /// Makes the controller pull its INT output low while received frames are pending, and attaches to
    /// Vector a handler which only records the event for interruptPending(). To call after start().
    /// The application configures the interrupt source of the pin INT is wired to (falling edge), and
    /// enables interrupts globally.
    ///
    /// The event is a hint: frames are counted with pendingFrames(), which a program should also poll
    /// from time to time (errata: the flag behind the INT output is not reliable).
    template <typename Vector> static void enableInterrupt() {
        Interrupt<Vector>::template attach<&Enc28j60::onInterrupt>();
        write(enc28j60::EIE, enc28j60::INTIE | enc28j60::PKTIE);
    }

    /// The controller no longer drives its INT output.
    static void disableInterrupt() { write(enc28j60::EIE, 0); }

    /// @return true once after each interrupt: process frames until nextFrame() returns false
    [[nodiscard]] static bool interruptPending() {
        if (!interrupted) {
            return false;
        }
        // An interrupt between the test and this write is not lost: the caller polls the frames next
        interrupted = false;
        return true;
    }

private:
    static constexpr uint8_t headerLength = 6; // next packet pointer and receive status vector
    static constexpr uint8_t crcLength = 4;
    static constexpr uint32_t resetDelay = 2000;        // microseconds
    static constexpr uint8_t clockPolls = 50;           // 5 ms: the oscillator start-up timer lasts 300 us
    static constexpr uint8_t phyPolls = 100;            // 1.1 ms: an MII access lasts 10.24 us
    static constexpr uint32_t transmitPollPeriod = 500; // microseconds

    static constexpr uint8_t currentFlag = 0x01; // a received frame is the current one
    static constexpr uint8_t receivedOkFlag = 0x02;
    static constexpr uint8_t multicastFlag = 0x04;
    static constexpr uint8_t broadcastFlag = 0x08;
    static constexpr uint8_t transmitFlag = 0x10; // a frame is being built
    static constexpr uint8_t faultFlag = 0x20;

    inline static uint8_t bank = 0; // bank selected in ECON1
    inline static uint8_t flags = 0;
    inline static uint16_t packet = receiveStart; // address of the oldest packet, released or not
    inline static uint16_t next = receiveStart;   // packet following the current frame
    inline static uint16_t frameBytes = 0;
    inline static uint16_t transmitBytes = 0;
    inline static volatile bool interrupted = false;

    // The pattern match filter looks at the first 64 bytes of the frame: the destination address must
    // start with 33:33 (bytes 0 and 1) and the ethertype must be 0x86DD (bytes 12 and 13).
    //
    // Why this filter: the multicast filter also accepts every broadcast (ARP) and IPv4 multicast frame
    // of the link, which would each cost a header read over SPI. The hash table filter could select the
    // all-nodes and solicited-node groups only, but it keeps one false positive in 64, so that the
    // destination must be checked in software anyway, and its bit numbering could not be checked
    // without a controller. The groups are few on a link: the protocol layer drops the other ones after
    // reading the destination address.
    static constexpr uint8_t ipv6Pattern[4] = {0x33, 0x33, 0x86, 0xdd};
    static constexpr uint16_t ipv6Checksum = enc28j60::patternChecksum(ipv6Pattern, 4);
    static constexpr uint8_t filterBits =
        enc28j60::UCEN | enc28j60::CRCEN | (Filter == Enc28j60Filter::Ipv6Multicast ? enc28j60::PMEN : enc28j60::MCEN);

    // Written in this order after the reset. The values are the half duplex ones of the data sheet.
    static constexpr enc28j60::RegisterValue configuration[] ETL_ENC28J60_FLASH = {
        {enc28j60::ERXSTL, receiveStart & 0xff},
        {enc28j60::ERXSTH, receiveStart >> 8},
        {enc28j60::ERXNDL, receiveEnd & 0xff},
        {enc28j60::ERXNDH, receiveEnd >> 8},
        {enc28j60::ERXRDPTL, receiveEnd & 0xff}, // odd (errata): the whole ring is free
        {enc28j60::ERXRDPTH, receiveEnd >> 8},
        {enc28j60::ETXSTL, transmitStart & 0xff},
        {enc28j60::ETXSTH, transmitStart >> 8},
        {enc28j60::EPMM0, 0x03}, // bytes 0 and 1 of the window, which starts the frame (EPMO = 0 after reset)
        {enc28j60::EPMM1, 0x30}, // bytes 12 and 13
        {enc28j60::EPMCSL, ipv6Checksum & 0xff},
        {enc28j60::EPMCSH, ipv6Checksum >> 8},
        {enc28j60::ERXFCON, filterBits},
        {enc28j60::MACON1, enc28j60::MARXEN},
        {enc28j60::MACON3, enc28j60::PADCFG0 | enc28j60::TXCRCEN | enc28j60::FRMLNEN},
        {enc28j60::MACON4, enc28j60::DEFER},
        {enc28j60::MABBIPG, 0x12},
        {enc28j60::MAIPGL, 0x12},
        {enc28j60::MAIPGH, 0x0c},
        {enc28j60::MAMXFLL, (maxFrameLength + crcLength) & 0xff},
        {enc28j60::MAMXFLH, (maxFrameLength + crcLength) >> 8},
        {enc28j60::MAADR1, Mac.octets[0]},
        {enc28j60::MAADR2, Mac.octets[1]},
        {enc28j60::MAADR3, Mac.octets[2]},
        {enc28j60::MAADR4, Mac.octets[3]},
        {enc28j60::MAADR5, Mac.octets[4]},
        {enc28j60::MAADR6, Mac.octets[5]},
    };

    static uint8_t flashByte(const uint8_t *address) {
#if defined(__AVR__)
        return pgm_read_byte(address);
#else
        return *address;
#endif
    }

    static void onInterrupt() { interrupted = true; }

    /// Address in the receive ring of a byte of the current frame.
    static uint16_t frameAddress(uint16_t offset) {
        uint16_t address = packet + headerLength + offset;
        if (address > receiveEnd) {
            address -= receiveEnd - receiveStart + 1;
        }
        return address;
    }

    /// A two byte instruction: write, bit field set or bit field clear of a register of the selected bank.
    static void instruct(uint8_t operation, uint8_t reg, uint8_t data) {
        ChipSelect::clear();
        Spi::transfer(operation | (reg & enc28j60::addressMask));
        Spi::transfer(data);
        if ((reg & enc28j60::macOrMii) != 0) {
            // CS hold time of the MAC and MII registers: 210 ns, against 10 ns for the other ones
            delayMicroseconds<1>();
        }
        ChipSelect::set();
    }

    /// Selects the bank of a register, unless it is the selected one or the register is in every bank.
    static void selectBank(uint8_t reg) {
        if ((reg & enc28j60::addressMask) >= enc28j60::firstCommonAddress) {
            return;
        }
        const uint8_t wanted = (reg & enc28j60::bankMask) >> enc28j60::bankShift;
        const uint8_t toClear = bank & static_cast<uint8_t>(~wanted);
        const uint8_t toSet = wanted & static_cast<uint8_t>(~bank);
        if (toClear != 0) {
            instruct(enc28j60::bitFieldClear, enc28j60::ECON1, toClear);
        }
        if (toSet != 0) {
            instruct(enc28j60::bitFieldSet, enc28j60::ECON1, toSet);
        }
        bank = wanted;
    }

    static uint8_t read(uint8_t reg) {
        selectBank(reg);
        ChipSelect::clear();
        Spi::transfer(enc28j60::readControlRegister | (reg & enc28j60::addressMask));
        if ((reg & enc28j60::macOrMii) != 0) {
            Spi::transfer(0); // dummy byte
        }
        const uint8_t value = Spi::transfer(0);
        ChipSelect::set();
        return value;
    }

    static void write(uint8_t reg, uint8_t value) {
        selectBank(reg);
        instruct(enc28j60::writeControlRegister, reg, value);
    }

    /// Low byte first, as the pointers whose high byte latches the pair require.
    static void write16(uint8_t lowRegister, uint16_t value) {
        write(lowRegister, static_cast<uint8_t>(value));
        write(lowRegister + 1, static_cast<uint8_t>(value >> 8));
    }

    static uint16_t read16(uint8_t lowRegister) {
        const uint8_t low = read(lowRegister);
        return static_cast<uint16_t>(low | (read(lowRegister + 1) << 8));
    }

    // ETH registers only
    static void setBits(uint8_t reg, uint8_t mask) {
        selectBank(reg);
        instruct(enc28j60::bitFieldSet, reg, mask);
    }

    static void clearBits(uint8_t reg, uint8_t mask) {
        selectBank(reg);
        instruct(enc28j60::bitFieldClear, reg, mask);
    }

    /// Reads the controller memory. In the receive ring the read pointer wraps from its end to its start.
    static void readMemory(uint16_t address, uint8_t *destination, uint16_t length) {
        write16(enc28j60::ERDPTL, address);
        ChipSelect::clear();
        Spi::transfer(enc28j60::readBufferMemory);
        Spi::read(destination, length);
        ChipSelect::set();
    }

    /// Writes the controller memory at the write pointer, which advances.
    static void writeMemory(const uint8_t *source, uint16_t length) {
        ChipSelect::clear();
        Spi::transfer(enc28j60::writeBufferMemory);
        Spi::write(source, length);
        ChipSelect::set();
    }

    static bool waitClock() {
        for (uint8_t polls = clockPolls; polls != 0; --polls) {
            if ((read(enc28j60::ESTAT) & enc28j60::CLKRDY) != 0) {
                return true;
            }
            delayMicroseconds<100>();
        }
        return false;
    }

    static bool waitPhy() {
        for (uint8_t polls = phyPolls; polls != 0; --polls) {
            delayMicroseconds<11>();
            if ((read(enc28j60::MISTAT) & enc28j60::BUSY) == 0) {
                return true;
            }
        }
        return false;
    }

    /// Errata: clearing TXRST may raise TXERIF, which the callers clear afterwards.
    static void resetTransmitLogic() {
        setBits(enc28j60::ECON1, enc28j60::TXRST);
        clearBits(enc28j60::ECON1, enc28j60::TXRST);
    }
};

} // namespace etl

#undef ETL_ENC28J60_FLASH

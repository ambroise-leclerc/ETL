// Enc28j60Simu: a software model of the Microchip ENC28J60 Ethernet controller, seen from its SPI pins.
//
// Limit of what it proves. The model was written from the data sheet (DS39662) and the errata sheet
// (DS80349) by the author of the driver, without a controller to compare it with. It deliberately shares no
// constant with include/etl/drivers/enc28j60.h: the register addresses, bits and reset values below were
// typed again from the register map, so that a slip in one of the two files shows as a failing test. A
// misreading of the documents common to both does not show: the tests prove that the driver is consistent
// with this reading of the data sheet, not that it works on silicon.
//
// Modelled: the seven SPI instructions, the four register banks and the registers common to them, the dummy
// byte of the MAC and MII registers, the 8 KiB buffer with its read and write pointers, the receive ring
// (next packet pointer, status vector, even alignment, wrap-around, free space up to ERXRDPT, EPKTCNT), the
// unicast, multicast, broadcast, pattern match and CRC receive filters, the transmission of the bytes between
// ETXST and ETXND with its status vector, the PHY registers behind MIREGADR / MIWR / MIRD, ESTAT.CLKRDY and
// the reset instruction, the INT output for received packets.
// Not modelled: time (a busy PHY or transmitter ends after a number of register reads), the hash table and
// magic packet filters, the DMA engine, flow control, power saving, collisions, the self test.
//
// The model also counts what a driver must not do (Enc28j60Simu::Violations): they are rules of the data
// sheet or workarounds of the errata sheet which the controller would not report itself.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

class Enc28j60Simu {
public:
    static constexpr std::size_t memorySize = 0x2000;

    /// Behaviours a test chooses before using the model.
    struct Behaviour {
        bool clockReady = true;         ///< false: the oscillator never starts, ESTAT.CLKRDY stays clear
        bool phyStuck = false;          ///< true: MISTAT.BUSY never clears
        unsigned phyBusyReads = 1;      ///< reads of MISTAT which still see BUSY after an MII access
        unsigned transmitBusyReads = 2; ///< reads of ECON1 which still see TXRTS after a transmission starts
        bool transmitAborts = false;    ///< true: transmissions end with TXERIF and TXABRT
        bool transmitStalls = false;    ///< true: TXRTS never clears by itself
        bool linkUp = true;             ///< PHSTAT2.LSTAT
        /// Errata: after an abort, the next transmission stalls unless the transmit logic was reset
        bool stallAfterAbort = true;
        /// Errata: an abort may leave ECON1.TXRTS set
        bool abortKeepsRequest = false;
    };

    /// Misuses of the controller by its driver.
    struct Violations {
        unsigned bitFieldOnMacRegister = 0;    ///< BFS or BFC on a MAC or MII register
        unsigned unknownInstruction = 0;       ///< RBM, WBM or SRC with another argument than theirs
        unsigned evenReadPointer = 0;          ///< errata: ERXRDPT must be odd
        unsigned readPointerOutsideRing = 0;   ///< ERXRDPT not within ERXST..ERXND
        unsigned receiveSetupWhileEnabled = 0; ///< ERXST, ERXND or a filter written with ECON1.RXEN set
        unsigned receiveStartNotZero = 0;      ///< errata: ERXST must be 0
        unsigned accessBeforeResetDelay = 0;   ///< errata: nothing within 1 ms of the reset instruction
        unsigned macAccessWithoutClock = 0;    ///< MAC, MII or PHY access before CLKRDY
        unsigned bufferWriteWhileSending = 0;  ///< WBM while TXRTS is set
        unsigned transmitWithoutSetup = 0;     ///< TXRTS with ETXND before ETXST, or with the MAC not enabled
        unsigned phyAccessWhileBusy = 0;       ///< MII access started while MISTAT.BUSY
        unsigned unsupported = 0;              ///< use of something the model does not implement

        unsigned total() const {
            return bitFieldOnMacRegister + unknownInstruction + evenReadPointer + readPointerOutsideRing +
                   receiveSetupWhileEnabled + receiveStartNotZero + accessBeforeResetDelay + macAccessWithoutClock +
                   bufferWriteWhileSending + transmitWithoutSetup + phyAccessWhileBusy + unsupported;
        }
    };

    /// What the controller put on the wire.
    struct SentFrame {
        uint8_t control = 0;        ///< per-packet control byte
        std::vector<uint8_t> bytes; ///< as written by the driver, before padding and CRC
        bool padded = false;        ///< the MAC pads it to 60 bytes
        bool crcAppended = false;   ///< the MAC appends the CRC
    };

    Behaviour behaviour;
    Violations violations;
    std::vector<SentFrame> sent;
    std::array<uint8_t, memorySize> memory{};
    /// Elapsed time in microseconds, for the delay the errata sheet requires after a reset. Optional.
    std::function<uint64_t()> microseconds;
    /// Called on each falling edge of the INT output.
    std::function<void()> onInterrupt;
    unsigned resets = 0;

    Enc28j60Simu() { powerOn(); }

    // ---- Pins ----

    /// CS driven low: an instruction starts.
    void select() {
        selected = true;
        instructionByte = 0;
        if (microseconds && resetTime != noTime && microseconds() - resetTime < 1000) {
            ++violations.accessBeforeResetDelay;
        }
    }

    /// CS driven high: the instruction ends.
    void deselect() { selected = false; }

    bool isSelected() const { return selected; }

    /// One byte clocked on SCK: returns what the controller shifts out on SO meanwhile.
    uint8_t transfer(uint8_t in) {
        if (!selected) {
            return 0xff; // SO is high impedance
        }
        if (instructionByte++ == 0) {
            operation = in >> 5;
            argument = in & 0x1f;
            begin();
            return 0;
        }
        return next(in);
    }

    /// Level of the INT output: low (false) while an enabled interrupt flag is set.
    bool interruptLine() const {
        const uint8_t enabled = common[eie];
        return !((enabled & 0x80) != 0 && (enabled & flagsOfEir() & 0x7f) != 0);
    }

    // ---- The wire ----

    /// A frame arrives, from its destination address to the end of its payload: the model computes its CRC.
    /// @return true if the controller stored it; false if a filter rejected it, reception is disabled or
    ///         the ring is full
    bool receive(const std::vector<uint8_t> &frame, bool goodCrc = true) {
        if ((common[econ1] & 0x04) == 0 || !accepted(frame, goodCrc)) { // RXEN
            return false;
        }
        const std::size_t byteCount = frame.size() + 4;
        const std::size_t stored = 6 + byteCount + (byteCount & 1);
        if (stored > freeSpace() || packetCount() == 255) {
            common[eir] |= 0x01;   // RXERIF
            common[estat] |= 0x40; // BUFER
            updateInterrupt();
            return false;
        }
        const bool multicast = (frame.at(0) & 1) != 0;
        bool broadcast = true;
        for (std::size_t index = 0; index < 6; ++index) {
            broadcast = broadcast && frame.at(index) == 0xff;
        }
        const uint16_t start = writePointer;
        uint16_t nextPacket = start;
        for (std::size_t count = 0; count < stored; ++count) {
            nextPacket = afterInRing(nextPacket);
        }
        const uint32_t crc = goodCrc ? crc32(frame) : ~crc32(frame);
        std::vector<uint8_t> image{
            static_cast<uint8_t>(nextPacket & 0xff),
            static_cast<uint8_t>(nextPacket >> 8),
            static_cast<uint8_t>(byteCount & 0xff),
            static_cast<uint8_t>(byteCount >> 8),
            // Status bits 23:16: received OK (23) or CRC error (20)
            static_cast<uint8_t>(goodCrc ? 0x80 : 0x10),
            // Status bits 31:24: multicast (24), broadcast (25)
            static_cast<uint8_t>(broadcast   ? 0x02
                                 : multicast ? 0x01
                                             : 0x00),
        };
        image.insert(image.end(), frame.begin(), frame.end());
        for (unsigned shift = 0; shift < 32; shift += 8) {
            image.push_back(static_cast<uint8_t>(crc >> shift));
        }
        if ((image.size() & 1) != 0) {
            image.push_back(0);
        }
        uint16_t address = start;
        for (const uint8_t byte : image) {
            memory[address] = byte;
            address = afterInRing(address);
        }
        writePointer = address;
        setPair(bank0, erxwrpt, writePointer);
        ++banks[bank1][epktcnt];
        updateInterrupt();
        return true;
    }

    // ---- Inspection, for the tests ----

    uint8_t packetCount() const { return banks[bank1][epktcnt]; }
    uint16_t receiveReadPointer() const { return pair(bank0, erxrdpt); }
    uint16_t receiveWritePointer() const { return writePointer; }
    uint16_t receiveStart() const { return pair(bank0, erxst); }
    uint16_t receiveEnd() const { return pair(bank0, erxnd); }
    uint8_t selectedBank() const { return common[econ1] & 0x03; }
    bool receptionEnabled() const { return (common[econ1] & 0x04) != 0; }
    uint8_t receiveFilters() const { return banks[bank1][erxfcon]; }
    uint16_t phyRegister(uint8_t address) const { return phy.at(address); }
    uint8_t interruptEnables() const { return common[eie]; }
    /// A register which is not common to the banks.
    uint8_t controlRegister(uint8_t bank, uint8_t address) const { return banks.at(bank).at(address); }
    /// The station address, in transmission order.
    std::array<uint8_t, 6> macAddress() const {
        const auto &b = banks[bank3];
        return {b[0x04], b[0x05], b[0x02], b[0x03], b[0x00], b[0x01]};
    }
    /// Bytes which the ring can still accept, header and padding included.
    std::size_t freeSpace() const {
        const uint16_t readPointer = receiveReadPointer();
        const std::size_t ring = static_cast<std::size_t>(receiveEnd()) - receiveStart();
        if (writePointer > readPointer) {
            return ring - (writePointer - readPointer);
        }
        if (writePointer == readPointer) {
            return ring;
        }
        return static_cast<std::size_t>(readPointer) - writePointer - 1;
    }

    /// CRC-32 of Ethernet, as transmitted after the payload (least significant byte first).
    static uint32_t crc32(const std::vector<uint8_t> &bytes) {
        uint32_t crc = 0xffffffff;
        for (const uint8_t byte : bytes) {
            crc ^= byte;
            for (int bit = 0; bit < 8; ++bit) {
                crc = (crc >> 1) ^ ((crc & 1) != 0 ? 0xedb88320 : 0);
            }
        }
        return ~crc;
    }

private:
    // Register map, from the data sheet
    enum : uint8_t { bank0, bank1, bank2, bank3 };
    enum : uint8_t { readControl, readBuffer, writeControl, writeBuffer, bitSet, bitClear, reserved, softReset };
    // Common registers, as indexes of `common`
    enum : uint8_t { eie, eir, estat, econ2, econ1 };
    static constexpr uint8_t firstCommon = 0x1b;
    // Bank 0, low bytes
    static constexpr uint8_t erdpt = 0x00, ewrpt = 0x02, etxst = 0x04, etxnd = 0x06, erxst = 0x08, erxnd = 0x0a, erxrdpt = 0x0c,
                             erxwrpt = 0x0e;
    // Bank 1
    static constexpr uint8_t epmm0 = 0x08, epmcs = 0x10, epmo = 0x14, erxfcon = 0x18, epktcnt = 0x19;
    // Bank 2
    static constexpr uint8_t macon1 = 0x00, macon3 = 0x02, micmd = 0x12, miregadr = 0x14, miwrl = 0x16, miwrh = 0x17,
                             mirdl = 0x18, mirdh = 0x19;
    // Bank 3
    static constexpr uint8_t mistat = 0x0a, erevid = 0x12, ecocon = 0x15, epausl = 0x18, epaush = 0x19;
    static constexpr uint64_t noTime = ~uint64_t{0};

    std::array<std::array<uint8_t, 0x1b>, 4> banks{};
    std::array<uint8_t, 5> common{};
    std::array<uint16_t, 32> phy{};
    bool selected = false;
    unsigned instructionByte = 0;
    uint8_t operation = 0;
    uint8_t argument = 0;
    bool dummySent = false;
    uint8_t readPointerLow = 0; // ERXRDPTL is buffered until ERXRDPTH is written
    uint16_t writePointer = 0;  // the hardware receive write pointer
    unsigned phyBusy = 0;
    unsigned transmitBusy = 0;
    bool transmitLogicStalled = false; // errata, after an abort
    uint64_t resetTime = noTime;

    uint16_t pair(uint8_t bank, uint8_t low) const {
        return static_cast<uint16_t>(banks[bank][low] | (banks[bank][low + 1] << 8));
    }

    void setPair(uint8_t bank, uint8_t low, uint16_t value) {
        banks[bank][low] = static_cast<uint8_t>(value & 0xff);
        banks[bank][low + 1] = static_cast<uint8_t>(value >> 8);
    }

    /// MAC and MII registers: bank 2 up to 0x1A, and MAADR and MISTAT in bank 3.
    static bool isMacOrMii(uint8_t bank, uint8_t address) {
        return address < firstCommon && (bank == bank2 || (bank == bank3 && (address <= 0x05 || address == mistat)));
    }

    void powerOn() {
        memory.fill(0);
        reset();
        resetTime = noTime;
        resets = 0;
    }

    /// Reset values of the data sheet. The buffer memory keeps its content.
    void reset() {
        ++resets;
        for (auto &bank : banks) {
            bank.fill(0);
        }
        common.fill(0);
        common[econ2] = 0x80; // AUTOINC
        setPair(bank0, erdpt, 0x05fa);
        setPair(bank0, erxst, 0x05fa);
        setPair(bank0, erxnd, 0x1fff);
        setPair(bank0, erxrdpt, 0x05fa);
        banks[bank1][erxfcon] = 0xa1; // UCEN, CRCEN, BCEN
        banks[bank2][0x08] = 0x0f;    // MACLCON1
        banks[bank2][0x09] = 0x37;    // MACLCON2
        setPair(bank2, 0x0a, 0x0600); // MAMXFL
        banks[bank3][erevid] = 0x06;  // revision B7
        banks[bank3][ecocon] = 0x04;
        banks[bank3][epaush] = 0x10;
        phy.fill(0);
        phy[0x01] = 0x1800; // PHSTAT1: full and half duplex capable
        phy[0x02] = 0x0083; // PHID1
        phy[0x03] = 0x1400; // PHID2
        phy[0x14] = 0x3422; // PHLCON
        writePointer = 0;
        readPointerLow = 0xfa;
        phyBusy = 0;
        transmitBusy = 0;
        transmitLogicStalled = false;
        if (microseconds) {
            resetTime = microseconds();
        }
    }

    uint8_t flagsOfEir() const {
        // PKTIF is not a latch: it follows the packet counter
        return static_cast<uint8_t>((common[eir] & ~0x40) | (packetCount() != 0 ? 0x40 : 0));
    }

    void updateInterrupt() {
        const bool level = interruptLine();
        if (lineWasHigh && !level && onInterrupt) {
            lineWasHigh = level;
            onInterrupt();
        }
        lineWasHigh = level;
    }
    bool lineWasHigh = true;

    uint16_t afterInRing(uint16_t address) const {
        return address == receiveEnd() ? receiveStart() : static_cast<uint16_t>((address + 1) & (memorySize - 1));
    }

    // ---- Receive filters ----

    bool accepted(const std::vector<uint8_t> &frame, bool goodCrc) {
        const uint8_t filters = banks[bank1][erxfcon];
        if ((filters & 0x20) != 0 && !goodCrc) { // CRCEN
            return false;
        }
        if ((filters & 0x4c) != 0) { // ANDOR, MPEN, HTEN
            ++violations.unsupported;
            return false;
        }
        if ((filters & 0x9f) == 0) {
            return true; // no filter: promiscuous
        }
        const auto station = macAddress();
        bool unicast = true;
        bool broadcast = true;
        for (std::size_t index = 0; index < 6; ++index) {
            unicast = unicast && frame.at(index) == station[index];
            broadcast = broadcast && frame[index] == 0xff;
        }
        return ((filters & 0x80) != 0 && unicast) || ((filters & 0x02) != 0 && (frame[0] & 1) != 0) ||
               ((filters & 0x01) != 0 && broadcast) || ((filters & 0x10) != 0 && patternMatches(frame));
    }

    /// Pattern match: the checksum of the bytes of a 64 byte window which the mask selects, an unselected
    /// byte counting as zero, must be EPMCS. The window starts at EPMO and must lie within the frame and
    /// its CRC.
    bool patternMatches(const std::vector<uint8_t> &frame) const {
        const std::size_t offset = pair(bank1, epmo);
        if (offset + 64 > frame.size() + 4) {
            return false;
        }
        const uint32_t crc = crc32(frame);
        uint32_t sum = 0;
        for (std::size_t index = 0; index < 64; ++index) {
            if ((banks[bank1][epmm0 + index / 8] & (1 << (index % 8))) == 0) {
                continue;
            }
            const std::size_t position = offset + index;
            const uint8_t byte =
                position < frame.size() ? frame[position] : static_cast<uint8_t>(crc >> (8 * (position - frame.size())));
            sum += (index % 2) == 0 ? byte << 8 : byte;
        }
        while ((sum >> 16) != 0) {
            sum = (sum & 0xffff) + (sum >> 16);
        }
        return static_cast<uint16_t>(~sum) == pair(bank1, epmcs);
    }

    // ---- Instructions ----

    void begin() {
        dummySent = false;
        const bool constant = argument == (operation == softReset ? 0x1f : 0x1a);
        switch (operation) {
        case readBuffer:
        case writeBuffer:
            if (!constant) {
                ++violations.unknownInstruction;
            }
            break;
        case softReset:
            if (constant) {
                reset();
            } else {
                ++violations.unknownInstruction;
            }
            break;
        case reserved: ++violations.unknownInstruction; break;
        default: break;
        }
    }

    uint8_t next(uint8_t in) {
        const uint8_t bank = selectedBank();
        switch (operation) {
        case readControl:
            if (isMacOrMii(bank, argument) && !dummySent) {
                dummySent = true;
                return 0;
            }
            return readRegister(bank, argument);
        case writeControl:
            if (instructionByte == 2) {
                writeRegister(bank, argument, in);
            }
            return 0;
        case bitSet:
        case bitClear:
            if (instructionByte != 2) {
                return 0;
            }
            if (isMacOrMii(bank, argument)) {
                ++violations.bitFieldOnMacRegister;
                return 0;
            }
            if (operation == bitSet) {
                writeRegister(bank, argument, readStored(bank, argument) | in);
            } else if (argument == firstCommon + eir) {
                common[eir] &= static_cast<uint8_t>(~(in & 0x3b)); // flags are cleared by BFC; PKTIF is read only
                updateInterrupt();
            } else {
                writeRegister(bank, argument, readStored(bank, argument) & static_cast<uint8_t>(~in));
            }
            return 0;
        case readBuffer: {
            uint16_t pointer = pair(bank0, erdpt);
            const uint8_t value = memory[pointer];
            if ((common[econ2] & 0x80) != 0) {
                setPair(bank0, erdpt, afterInRing(pointer));
            }
            return value;
        }
        case writeBuffer: {
            if ((common[econ1] & 0x08) != 0) {
                ++violations.bufferWriteWhileSending;
            }
            const uint16_t pointer = pair(bank0, ewrpt);
            memory[pointer] = in;
            if ((common[econ2] & 0x80) != 0) {
                setPair(bank0, ewrpt, static_cast<uint16_t>((pointer + 1) & (memorySize - 1)));
            }
            return 0;
        }
        default: return 0;
        }
    }

    uint8_t readStored(uint8_t bank, uint8_t address) const {
        return address >= firstCommon ? common[address - firstCommon] : banks[bank][address];
    }

    void requireClock(uint8_t bank, uint8_t address) {
        if (isMacOrMii(bank, address) && !behaviour.clockReady) {
            ++violations.macAccessWithoutClock;
        }
    }

    uint8_t readRegister(uint8_t bank, uint8_t address) {
        requireClock(bank, address);
        if (address >= firstCommon) {
            switch (address - firstCommon) {
            case eir: return flagsOfEir();
            case estat:
                return static_cast<uint8_t>((common[estat] & ~0x81) | (behaviour.clockReady ? 0x01 : 0) |
                                            (interruptLine() ? 0 : 0x80));
            case econ1:
                if ((common[econ1] & 0x08) != 0 && !behaviour.transmitStalls && !transmitLogicStalled) {
                    if (transmitBusy == 0) {
                        finishTransmission();
                    } else {
                        --transmitBusy;
                    }
                }
                return common[econ1];
            default: return common[address - firstCommon];
            }
        }
        if (bank == bank3 && address == mistat) {
            if (behaviour.phyStuck) {
                return 0x01;
            }
            if (phyBusy != 0) {
                --phyBusy;
                return 0x01;
            }
            return 0;
        }
        return banks[bank][address];
    }

    void writeRegister(uint8_t bank, uint8_t address, uint8_t value) {
        requireClock(bank, address);
        if (address >= firstCommon) {
            writeCommon(static_cast<uint8_t>(address - firstCommon), value);
            return;
        }
        const bool receiving = (common[econ1] & 0x04) != 0;
        if (bank == bank0) {
            switch (address) {
            case erxrdpt: readPointerLow = value; return;
            case erxrdpt + 1: {
                const uint16_t pointer = static_cast<uint16_t>(readPointerLow | ((value & 0x1f) << 8));
                setPair(bank0, erxrdpt, pointer);
                if ((pointer & 1) == 0) {
                    ++violations.evenReadPointer;
                }
                if (pointer < receiveStart() || pointer > receiveEnd()) {
                    ++violations.readPointerOutsideRing;
                }
                return;
            }
            case erxwrpt:
            case erxwrpt + 1: return; // read only
            case erxst:
            case erxst + 1:
            case erxnd:
            case erxnd + 1:
                if (receiving) {
                    ++violations.receiveSetupWhileEnabled;
                }
                banks[bank0][address] = address % 2 == 1 ? value & 0x1f : value;
                writePointer = receiveStart(); // the write pointer follows ERXST
                setPair(bank0, erxwrpt, writePointer);
                if (receiveStart() != 0 && address == erxst + 1) {
                    ++violations.receiveStartNotZero;
                }
                return;
            default:
                // The pointers are 13 bits wide
                banks[bank0][address] = address < 0x18 && address % 2 == 1 ? value & 0x1f : value;
                return;
            }
        }
        if (bank == bank1) {
            if (address == epktcnt) {
                return; // read only
            }
            if (receiving && (address <= erxfcon)) {
                ++violations.receiveSetupWhileEnabled;
            }
            banks[bank1][address] = value;
            return;
        }
        if (bank == bank2) {
            banks[bank2][address] = value;
            switch (address) {
            case micmd:
                if ((value & 0x02) != 0) {
                    ++violations.unsupported; // MIISCAN
                }
                if ((value & 0x01) != 0) {
                    startPhyAccess();
                    setPair(bank2, mirdl, phyValue(banks[bank2][miregadr] & 0x1f));
                }
                return;
            case miwrh:
                startPhyAccess();
                writePhy(banks[bank2][miregadr] & 0x1f, pair(bank2, miwrl));
                return;
            default: return;
            }
        }
        // Bank 3
        if (address == mistat || address == erevid) {
            return; // read only
        }
        banks[bank3][address] = value;
    }

    void writeCommon(uint8_t index, uint8_t value) {
        switch (index) {
        case eie:
            common[eie] = value;
            updateInterrupt();
            return;
        case eir:
            // PKTIF is read only
            common[eir] = static_cast<uint8_t>(value & 0x3b);
            updateInterrupt();
            return;
        case estat:
            // INT and CLKRDY are read only, the other ones can only be cleared
            common[estat] &= static_cast<uint8_t>(value | 0x81);
            return;
        case econ2:
            if ((value & 0x40) != 0 && packetCount() != 0) { // PKTDEC, which reads as zero
                --banks[bank1][epktcnt];
            }
            if ((value & 0x28) != 0) {
                ++violations.unsupported; // PWRSV, VRPS
            }
            common[econ2] = value & 0xa8;
            updateInterrupt();
            return;
        default: writeEcon1(value); return;
        }
    }

    void writeEcon1(uint8_t value) {
        const uint8_t before = common[econ1];
        common[econ1] = value;
        if ((value & 0x30) != 0) {
            ++violations.unsupported; // DMAST, CSUMEN
        }
        if ((value & 0x80) != 0) {
            // TXRST: the transmit logic is held in reset, and the transmission in progress is lost
            common[econ1] &= static_cast<uint8_t>(~0x08);
            transmitLogicStalled = false;
            return;
        }
        if ((before & 0x80) != 0) {
            common[eir] |= 0x02; // errata: leaving the reset may raise TXERIF
            updateInterrupt();
        }
        if ((value & 0x08) != 0 && (before & 0x08) == 0) {
            startTransmission();
        }
    }

    // ---- Transmission ----

    void startTransmission() {
        const uint16_t first = pair(bank0, etxst);
        const uint16_t last = pair(bank0, etxnd);
        const bool macReady = behaviour.clockReady && (banks[bank2][macon1] & 0x01) != 0;
        if (last <= first || !macReady) {
            ++violations.transmitWithoutSetup;
            common[econ1] &= static_cast<uint8_t>(~0x08);
            return;
        }
        transmitBusy = behaviour.transmitBusyReads;
    }

    void finishTransmission() {
        const uint16_t first = pair(bank0, etxst);
        const uint16_t last = pair(bank0, etxnd);
        common[econ1] &= static_cast<uint8_t>(~0x08);
        uint16_t status = static_cast<uint16_t>((last + 1) & (memorySize - 1));
        const uint16_t length = static_cast<uint16_t>(last - first);
        if (behaviour.transmitAborts) {
            if (behaviour.abortKeepsRequest) {
                common[econ1] |= 0x08; // TXRTS
            }
            common[eir] |= 0x02;   // TXERIF
            common[estat] |= 0x02; // TXABRT
            transmitLogicStalled = behaviour.stallAfterAbort;
        } else {
            SentFrame frame;
            frame.control = memory[first];
            frame.bytes.assign(memory.begin() + first + 1, memory.begin() + last + 1);
            // Without the override bit of the control byte, MACON3 decides: PADCFG (bits 7:5) and TXCRCEN (bit 4)
            const uint8_t settings = banks[bank2][macon3];
            const bool overridden = (frame.control & 0x01) != 0;
            frame.padded = overridden ? (frame.control & 0x04) != 0 : (settings & 0xe0) != 0;
            frame.crcAppended = overridden ? (frame.control & 0x02) != 0 : (settings & 0x10) != 0 || frame.padded;
            sent.push_back(frame);
            common[eir] |= 0x08; // TXIF
        }
        // Transmit status vector, after the frame: byte count, then bit 23, transmit done
        const std::array<uint8_t, 7> vector{static_cast<uint8_t>(length & 0xff),
                                            static_cast<uint8_t>(length >> 8),
                                            static_cast<uint8_t>(behaviour.transmitAborts ? 0x00 : 0x80),
                                            0,
                                            0,
                                            0,
                                            0};
        for (const uint8_t byte : vector) {
            memory[status] = byte;
            status = static_cast<uint16_t>((status + 1) & (memorySize - 1));
        }
        updateInterrupt();
    }

    // ---- PHY ----

    void startPhyAccess() {
        if (phyBusy != 0 || behaviour.phyStuck) {
            ++violations.phyAccessWhileBusy;
        }
        phyBusy = behaviour.phyBusyReads;
    }

    uint16_t phyValue(uint8_t address) const {
        if (address == 0x11) { // PHSTAT2: LSTAT (bit 10)
            return behaviour.linkUp ? 0x0400 : 0x0000;
        }
        if (address == 0x01) { // PHSTAT1: LLSTAT (bit 2)
            return static_cast<uint16_t>(phy[0x01] | (behaviour.linkUp ? 0x0004 : 0));
        }
        return phy[address];
    }

    void writePhy(uint8_t address, uint16_t value) {
        switch (address) {
        case 0x00: // PHCON1
        case 0x10: // PHCON2
        case 0x12: // PHIE
        case 0x14: // PHLCON
            phy[address] = value;
            break;
        default: break; // read only, or not implemented
        }
    }
};

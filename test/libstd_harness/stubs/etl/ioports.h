// Test-only stand-in for <etl/ioports.h> in the isolated libstd executables.
//
// <string_view> and char_traits only use etl::Device::OffType and etl::Device::flashSize, and <thread> the
// delay members, but the real header pulls in the Mock device, which needs the host C++ library (<map>, ...).
// The values mirror include/etl/architecture/ETLDevice_Mock.h; delayTicks only logs, without sleeping. Removing the dependency of libstd on ETL devices would make this
// stub unnecessary.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace etl {

struct Device {
    static const size_t flashSize = 65535;
    using OffType = uint64_t;

    static const size_t architectureWidth = 16;
    static const size_t defaultBufferSize = 32;
    static const uint32_t McuFrequency = 16000000;

    static void delayTicks(uint32_t ticks) {
        lastDelayTicks_ = ticks;
        totalDelayTicks_ += ticks;
    }
    static void resetDelayTicksLog() {
        lastDelayTicks_ = 0;
        totalDelayTicks_ = 0;
    }
    static uint32_t lastDelayTicks() { return lastDelayTicks_; }
    static uint64_t totalDelayTicks() { return totalDelayTicks_; }

private:
    inline static uint32_t lastDelayTicks_ = 0;
    inline static uint64_t totalDelayTicks_ = 0;
};

} // namespace etl

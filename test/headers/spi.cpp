// spi.h must compile on its own
#include <etl/spi.h>

#include <type_traits>
#if defined(__AVR__) && defined(SPCR) && !defined(__AVR_ATtiny84__)
static_assert(std::is_class_v<etl::SpiSpcr>);
#endif

// A master where the target has an SPI peripheral, and on the Mock architecture
#ifndef ETL_NO_SPI_MASTER
static_assert(std::is_class_v<etl::SpiMaster<>>);
static_assert(std::is_class_v<etl::SpiPins::Ss>);
static_assert(etl::SpiMaster<2>::clockFrequency == etl::Device::McuFrequency / 2);
#elif defined(__AVR__) && defined(SPCR)
#error "this device has an SPI peripheral, but ETL provides no master for it"
#endif

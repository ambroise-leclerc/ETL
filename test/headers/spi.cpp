// spi.h must compile on its own
#include <etl/spi.h>

#include <type_traits>
#if defined(__AVR__) && defined(SPCR) && !defined(__AVR_ATtiny84__)
static_assert(std::is_class_v<etl::SpiSpcr>);
#endif

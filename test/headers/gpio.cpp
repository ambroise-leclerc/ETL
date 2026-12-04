// gpio.h must compile on its own
#include <etl/gpio.h>

#include <type_traits>
#if defined(__AVR__)
static_assert(std::is_class_v<etl::PortB> && std::is_class_v<etl::PinB0>);
#else
static_assert(std::is_class_v<etl::Port0> && std::is_class_v<etl::Pin0>);
#endif

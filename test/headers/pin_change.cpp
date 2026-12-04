// pin_change.h must compile on its own
#include <etl/pin_change.h>

#include <type_traits>
#if defined(__AVR__) && defined(PCICR)
static_assert(std::is_class_v<etl::PinChangeControlRegister>);
#endif

// ioports.h must compile on its own
#include <etl/ioports.h>

#include <type_traits>
#if defined(__AVR__)
static_assert(std::is_class_v<etl::PinB0> && std::is_class_v<etl::Timer0> && std::is_enum_v<etl::FrameFormat>);
#else
static_assert(std::is_class_v<etl::Pin0>);
#endif

// ioports.h must compile on its own
#include <etl/ioports.h>

#include <type_traits>
#if defined(__AVR_XMEGA__) // tinyAVR 0/1/2, AVR Dx/Ex: GPIO only
static_assert(std::is_class_v<etl::PinB0> && std::is_class_v<etl::Device>);
#elif defined(__AVR__)
static_assert(std::is_class_v<etl::PinB0> && std::is_class_v<etl::Timer0> && std::is_enum_v<etl::FrameFormat>);
#else
static_assert(std::is_class_v<etl::Pin0>);
#endif

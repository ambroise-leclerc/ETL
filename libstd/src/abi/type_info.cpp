/// @file libstd/src/abi/type_info.cpp
/// @brief Virtual tables of std::type_info and of the type descriptors

#include "type_info.h"

namespace std {

type_info::~type_info() = default;

} // namespace std

namespace __cxxabiv1 {

__array_type_info::~__array_type_info() = default;
__function_type_info::~__function_type_info() = default;
__enum_type_info::~__enum_type_info() = default;
__class_type_info::~__class_type_info() = default;
__si_class_type_info::~__si_class_type_info() = default;
__vmi_class_type_info::~__vmi_class_type_info() = default;
__pbase_type_info::~__pbase_type_info() = default;
__pointer_type_info::~__pointer_type_info() = default;
__pointer_to_member_type_info::~__pointer_to_member_type_info() = default;

using __etl::abi::Kind;

Kind __etl_type_info::__kind() const { return Kind::other; }
Kind __function_type_info::__kind() const { return Kind::function; }
Kind __class_type_info::__kind() const { return Kind::class_type; }
Kind __pointer_type_info::__kind() const { return Kind::pointer; }
Kind __pointer_to_member_type_info::__kind() const { return Kind::member_pointer; }

bool __class_type_info::__direct_base(unsigned, __base_class_type_info &) const { return false; }

bool __si_class_type_info::__direct_base(unsigned index, __base_class_type_info &base) const {
    if (index != 0) {
        return false;
    }
    base = {__base_type, 0x2}; // public, at offset zero
    return true;
}

bool __vmi_class_type_info::__direct_base(unsigned index, __base_class_type_info &base) const {
    if (index >= __base_count) {
        return false;
    }
    base = __base_info[index];
    return true;
}

} // namespace __cxxabiv1

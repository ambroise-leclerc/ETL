/// @file libstd/src/abi/dynamic_cast.cpp
/// @brief Run-time check of dynamic_cast ([expr.dynamic.cast], Itanium C++ ABI 2.9.5)

#include "type_info.h"

namespace __cxxabiv1 {

/// Converts source, a subobject of type source_type, to target_type: a downcast or a cross cast. The hint on the
/// offset between the two types is not used.
extern "C" void *__dynamic_cast(const void *source, const __class_type_info *source_type, const __class_type_info *target_type,
                                ptrdiff_t) {
    using __etl::abi::Match;
    using __etl::abi::Subobject;
    const char *const address = static_cast<const char *>(source);
    // Before the address point of a virtual table: the offset to the complete object, and its type
    const void *const *const table = *static_cast<const void *const *const *>(source);
    const char *const complete = address + reinterpret_cast<ptrdiff_t>(table[-2]);
    const auto *complete_type = static_cast<const __class_type_info *>(static_cast<const std::type_info *>(table[-1]));

    const auto is_source = [&](const Subobject &subobject) {
        return subobject.address == address && *subobject.type == *source_type;
    };
    Match derived_from_source; // the targets which have the source as a base class
    Match target;              // the targets of the complete object
    bool source_is_public = false;
    const auto visit = [&](const Subobject &subobject) {
        if (is_source(subobject)) {
            source_is_public = source_is_public || subobject.is_public;
        }
        if (*subobject.type != *target_type) {
            return;
        }
        target.add(subobject, subobject.is_public);
        bool contains = false;
        bool publicly = false;
        const auto find_source = [&](const Subobject &base) {
            if (is_source(base)) {
                contains = true;
                publicly = publicly || base.is_public;
            }
        };
        Subobject root = subobject;
        root.is_public = true;
        __etl::abi::walk(root, find_source);
        if (contains) {
            derived_from_source.add(subobject, publicly);
        }
    };
    __etl::abi::walk(Subobject{complete_type, nullptr, 0, complete, true}, visit);

    // A target of which the source is a public base, then a unique public base of the complete object
    if (derived_from_source.unique_public()) {
        return const_cast<char *>(derived_from_source.found.address);
    }
    if (source_is_public && target.unique_public()) {
        return const_cast<char *>(target.found.address);
    }
    return nullptr;
}

} // namespace __cxxabiv1

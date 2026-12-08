/// @file libstd/src/abi/catch_match.cpp
/// @brief Which handlers take an exception ([except.handle])

#include "exception.h"
#include "type_info.h"

namespace {

using __cxxabiv1::__class_type_info;
using __cxxabiv1::__etl_type_info;
using __cxxabiv1::__pbase_type_info;
using __cxxabiv1::__pointer_to_member_type_info;
using __etl::abi::Kind;

Kind kind(const std::type_info &type) { return static_cast<const __etl_type_info &>(type).__kind(); }

// By their mangled names: referring to their descriptors would link those of every fundamental type
bool is_void(const std::type_info &type) { return __builtin_strcmp(type.name(), "v") == 0; }
bool is_nullptr(const std::type_info &type) { return __builtin_strcmp(type.name(), "Dn") == 0; }

/// Converts a class object, or pointer to one, to its unambiguous public base of the handler type.
bool to_base(const std::type_info &base, const std::type_info &derived, void *&object) {
    __etl::abi::Match match;
    const auto visit = [&](const __etl::abi::Subobject &subobject) {
        if (*subobject.type == base) {
            match.add(subobject, subobject.is_public);
        }
    };
    __etl::abi::walk({static_cast<const __class_type_info *>(&derived), nullptr, 0, static_cast<const char *>(object), true},
                     visit);
    if (!match.unique_public()) {
        return false;
    }
    object = const_cast<char *>(match.found.address);
    return true;
}

/// The conversions of one level of pointers, or pointers to members: qualification and function pointer conversions
/// at every level, and conversions to a base class or to void* for the pointer itself.
/// const_above tells that const qualifies every level between the pointer and this one.
bool converts(const __pbase_type_info &to, const __pbase_type_info &from, bool first, bool const_above, void *&value) {
    constexpr unsigned cv =
        __pbase_type_info::__const_mask | __pbase_type_info::__volatile_mask | __pbase_type_info::__restrict_mask;
    constexpr unsigned function = __pbase_type_info::__noexcept_mask | __pbase_type_info::__transaction_safe_mask;
    // A qualifier cannot be removed, and noexcept cannot be added
    if ((from.__flags & ~to.__flags & cv) != 0 || (to.__flags & ~from.__flags & function) != 0) {
        return false;
    }
    if (!first &&
        (((to.__flags ^ from.__flags) & function) != 0 || (!const_above && ((to.__flags ^ from.__flags) & cv) != 0))) {
        return false;
    }
    const std::type_info &target = *to.__pointee;
    const std::type_info &source = *from.__pointee;
    if (target == source) {
        return true;
    }
    const bool is_pointer = kind(to) == Kind::pointer;
    if (first && is_pointer) {
        if (is_void(target)) {
            return kind(source) != Kind::function;
        }
        if (kind(target) == Kind::class_type && kind(source) == Kind::class_type) {
            return to_base(target, source, value);
        }
    }
    if (kind(target) != kind(source) || (kind(target) != Kind::pointer && kind(target) != Kind::member_pointer)) {
        return false;
    }
    if (kind(target) == Kind::member_pointer && *static_cast<const __pointer_to_member_type_info &>(target).__context !=
                                                    *static_cast<const __pointer_to_member_type_info &>(source).__context) {
        return false;
    }
    return converts(static_cast<const __pbase_type_info &>(target), static_cast<const __pbase_type_info &>(source), false,
                    const_above && (to.__flags & __pbase_type_info::__const_mask) != 0, value);
}

// What a handler of pointer to member type receives for a thrown nullptr (Itanium C++ ABI 2.3)
ptrdiff_t null_data_member = -1;
ptrdiff_t null_member_function[2] = {0, 0};

} // namespace

namespace __etl::abi {

bool catches(const std::type_info &handler, const std::type_info &thrown, void *&object) {
    const Kind to = kind(handler);
    if (kind(thrown) == Kind::pointer) {
        // The handler of a pointer receives its value
        void *value = *static_cast<void **>(object);
        if (handler == thrown ||
            (to == Kind::pointer && converts(static_cast<const __pbase_type_info &>(handler),
                                             static_cast<const __pbase_type_info &>(thrown), true, true, value))) {
            object = value;
            return true;
        }
        return false;
    }
    if (handler == thrown) {
        return true;
    }
    if (is_nullptr(thrown)) {
        if (to == Kind::pointer) {
            object = nullptr;
            return true;
        }
        if (to == Kind::member_pointer) {
            const auto &member = static_cast<const __pointer_to_member_type_info &>(handler);
            object = kind(*member.__pointee) == Kind::function ? static_cast<void *>(null_member_function)
                                                               : static_cast<void *>(&null_data_member);
            return true;
        }
        return false;
    }
    if (to == Kind::class_type && kind(thrown) == Kind::class_type) {
        return to_base(handler, thrown, object);
    }
    if (to == Kind::member_pointer && kind(thrown) == Kind::member_pointer) {
        const auto &target = static_cast<const __pointer_to_member_type_info &>(handler);
        const auto &source = static_cast<const __pointer_to_member_type_info &>(thrown);
        void *unused = nullptr;
        return *target.__context == *source.__context && converts(target, source, true, true, unused);
    }
    return false;
}

} // namespace __etl::abi

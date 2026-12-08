/// @file libstd/src/abi/type_info.h
/// @brief The type descriptors of the Itanium C++ ABI (2.9), and the walk through the base classes they describe
// The compiler builds the descriptors: the names and the data members of these classes are those of the ABI. Their
// virtual functions are only called by this runtime.
#pragma once

#include <stddef.h>
#include <typeinfo>

namespace __etl::abi {

/// What the matching of a handler needs to know about a type
enum class Kind : unsigned char { other, class_type, pointer, member_pointer, function };

} // namespace __etl::abi

namespace __cxxabiv1 {

class __class_type_info;

/// The base of every descriptor the compiler builds: it only adds a virtual function to std::type_info.
class __etl_type_info : public std::type_info {
public:
    virtual __etl::abi::Kind __kind() const;
};

struct __base_class_type_info {
    const __class_type_info *__base_type;
    // The offset of the base in the object or, for a virtual base, the offset in the virtual table of that offset
    long __offset_flags;

    bool is_virtual() const { return (__offset_flags & 0x1) != 0; }
    bool is_public() const { return (__offset_flags & 0x2) != 0; }
    ptrdiff_t offset() const { return static_cast<ptrdiff_t>(__offset_flags >> 8); }
};

class __fundamental_type_info : public __etl_type_info {
public:
    ~__fundamental_type_info() override;
};

class __array_type_info : public __etl_type_info {
public:
    ~__array_type_info() override;
};

class __function_type_info : public __etl_type_info {
public:
    ~__function_type_info() override;
    __etl::abi::Kind __kind() const override;
};

class __enum_type_info : public __etl_type_info {
public:
    ~__enum_type_info() override;
};

/// A class without base class
class __class_type_info : public __etl_type_info {
public:
    ~__class_type_info() override;
    __etl::abi::Kind __kind() const override;
    /// Gives the direct base class of this index, if there is one.
    virtual bool __direct_base(unsigned index, __base_class_type_info &base) const;
};

/// A class with one public non-virtual base class, at offset zero
class __si_class_type_info : public __class_type_info {
public:
    const __class_type_info *__base_type;

    ~__si_class_type_info() override;
    bool __direct_base(unsigned index, __base_class_type_info &base) const override;
};

/// Any other class with base classes
class __vmi_class_type_info : public __class_type_info {
public:
    unsigned int __flags;
    unsigned int __base_count;
    __base_class_type_info __base_info[1]; // __base_count of them

    ~__vmi_class_type_info() override;
    bool __direct_base(unsigned index, __base_class_type_info &base) const override;
};

class __pbase_type_info : public __etl_type_info {
public:
    // The qualifiers of the pointee, and whether the function it designates is noexcept
    static constexpr unsigned int __const_mask = 0x1, __volatile_mask = 0x2, __restrict_mask = 0x4,
                                  __transaction_safe_mask = 0x20, __noexcept_mask = 0x40;

    unsigned int __flags;
    const std::type_info *__pointee;

    ~__pbase_type_info() override;
};

class __pointer_type_info : public __pbase_type_info {
public:
    ~__pointer_type_info() override;
    __etl::abi::Kind __kind() const override;
};

class __pointer_to_member_type_info : public __pbase_type_info {
public:
    const __class_type_info *__context;

    ~__pointer_to_member_type_info() override;
    __etl::abi::Kind __kind() const override;
};

} // namespace __cxxabiv1

namespace __etl::abi {

using __cxxabiv1::__class_type_info;

/// A class subobject of a complete object. Its offset from the virtual base which contains it, or from the complete
/// object, identifies it among those of its type: this needs no object, as for the conversion of a null pointer.
struct Subobject {
    const __class_type_info *type;
    const __class_type_info *anchor; // the closest virtual base, nullptr when there is none
    ptrdiff_t offset;                // from the anchor
    const char *address;             // nullptr without an object
    bool is_public;                  // reached through public bases only

    bool same(const Subobject &other) const {
        const bool same_anchor =
            anchor == nullptr || other.anchor == nullptr ? anchor == other.anchor : *anchor == *other.anchor;
        return same_anchor && offset == other.offset;
    }
};

/// The subobjects matching a search: one at most unless the conversion is ambiguous.
struct Match {
    Subobject found{};
    bool any = false;
    bool ambiguous = false;
    bool is_public = false;

    void add(const Subobject &subobject, bool publicly) {
        ambiguous = ambiguous || (any && !found.same(subobject));
        found = subobject;
        any = true;
        is_public = is_public || publicly;
    }
    bool unique_public() const { return any && !ambiguous && is_public; }
};

/// Visits a subobject, then its base classes. A virtual base is visited once for each path which leads to it.
template <typename Visit> void walk(const Subobject &subobject, Visit &visit) {
    visit(subobject);
    __cxxabiv1::__base_class_type_info base;
    for (unsigned index = 0; subobject.type->__direct_base(index, base); ++index) {
        Subobject child = subobject;
        child.type = base.__base_type;
        child.is_public = subobject.is_public && base.is_public();
        ptrdiff_t displacement = base.offset();
        if (base.is_virtual()) {
            child.anchor = base.__base_type;
            child.offset = 0;
            if (subobject.address != nullptr) {
                const char *const table = *reinterpret_cast<const char *const *>(subobject.address);
                displacement = *reinterpret_cast<const ptrdiff_t *>(table + displacement);
            }
        } else {
            child.offset += displacement;
        }
        if (subobject.address != nullptr) {
            child.address = subobject.address + displacement;
        }
        walk(child, visit);
    }
}

} // namespace __etl::abi

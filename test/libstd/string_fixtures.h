// Allocators, pointers, traits, iterators and literals of the <string> suites
#pragma once

#include <compare>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <memory>
#include <new>
#include <string>
#include <string_view>
#include <type_traits>

namespace string_fixtures {

// The literal of the character type C among the five spellings of the same text
template <typename C>
constexpr const C *pick(const char *narrow, const wchar_t *wide, const char8_t *utf8, const char16_t *utf16,
                        const char32_t *utf32) {
    if constexpr (std::is_same_v<C, char>)
        return narrow;
    else if constexpr (std::is_same_v<C, wchar_t>)
        return wide;
    else if constexpr (std::is_same_v<C, char8_t>)
        return utf8;
    else if constexpr (std::is_same_v<C, char16_t>)
        return utf16;
    else
        return utf32;
}
#define ETL_TEXT(C, literal) ::string_fixtures::pick<C>(literal, L##literal, u8##literal, u##literal, U##literal)

// Whether s holds the ASCII text expected, followed by its terminator, within its capacity
template <typename String> constexpr bool holds(const String &s, const char *expected) {
    using C = typename String::value_type;
    typename String::size_type i = 0;
    for (; expected[i] != '\0'; ++i) {
        if (i >= s.size() || !(s.data()[i] == static_cast<C>(expected[i])))
            return false;
    }
    return i == s.size() && s.c_str()[i] == C() && s.data() == s.c_str() && s.size() <= s.capacity() &&
           s.capacity() <= s.max_size() && s.empty() == (i == 0);
}

// --- allocators ---

struct Stats {
    int live = 0;        // blocks outstanding
    int allocations = 0; // successful ones
    int foreign = 0;     // blocks given back to an allocator of another id, or with another size
    int fuse = -1;       // number of allocations which still succeed; negative: all of them
};
inline Stats stats;

struct alignas(std::max_align_t) BlockHeader {
    int id;
    std::size_t count;
};
inline constexpr std::size_t headerSize = sizeof(BlockHeader);

// A stateful allocator with each propagation trait of its own. It has no default constructor, memory must go back to
// an allocator of the same id with the size it was asked with, and the copy of a container selects id + 100.
template <typename T, bool Copy, bool Move, bool Swap> struct Stateful {
    using value_type = T;
    using propagate_on_container_copy_assignment = std::bool_constant<Copy>;
    using propagate_on_container_move_assignment = std::bool_constant<Move>;
    using propagate_on_container_swap = std::bool_constant<Swap>;
    using is_always_equal = std::false_type;
    template <typename U> struct rebind {
        using other = Stateful<U, Copy, Move, Swap>;
    };

    int id;
    explicit Stateful(int i) noexcept : id(i) {}
    template <typename U> Stateful(const Stateful<U, Copy, Move, Swap> &other) noexcept : id(other.id) {}

    T *allocate(std::size_t n) {
#if defined(__cpp_exceptions)
        if (stats.fuse == 0)
            throw std::bad_alloc();
        if (stats.fuse > 0)
            --stats.fuse;
#endif
        auto *raw = static_cast<unsigned char *>(::operator new(headerSize + n * sizeof(T)));
        ::new (static_cast<void *>(raw)) BlockHeader{id, n};
        ++stats.live;
        ++stats.allocations;
        return static_cast<T *>(static_cast<void *>(raw + headerSize));
    }
    void deallocate(T *p, std::size_t n) noexcept {
        auto *raw = static_cast<unsigned char *>(static_cast<void *>(p)) - headerSize;
        const auto *header = static_cast<const BlockHeader *>(static_cast<void *>(raw));
        if (header->id != id || header->count != n)
            ++stats.foreign;
        --stats.live;
        ::operator delete(raw);
    }
    Stateful select_on_container_copy_construction() const noexcept { return Stateful(id % 100 + 100); }
    friend bool operator==(const Stateful &a, const Stateful &b) noexcept { return a.id == b.id; }
};

// Usable in constant evaluation: an identity, and one switch for the three propagation traits
template <typename T, bool Propagate> struct Tagged {
    using value_type = T;
    using propagate_on_container_copy_assignment = std::bool_constant<Propagate>;
    using propagate_on_container_move_assignment = std::bool_constant<Propagate>;
    using propagate_on_container_swap = std::bool_constant<Propagate>;
    template <typename U> struct rebind {
        using other = Tagged<U, Propagate>;
    };
    int id;
    constexpr explicit Tagged(int i) noexcept : id(i) {}
    template <typename U> constexpr Tagged(const Tagged<U, Propagate> &other) noexcept : id(other.id) {}
    constexpr T *allocate(std::size_t n) { return std::allocator<T>().allocate(n); }
    constexpr void deallocate(T *p, std::size_t n) noexcept { std::allocator<T>().deallocate(p, n); }
    friend constexpr bool operator==(const Tagged &a, const Tagged &b) noexcept { return a.id == b.id; }
};

// Sizes of 8 bits: max_size() is 126, so that every length check is reached with short strings
template <typename T> struct Tiny {
    using value_type = T;
    using size_type = std::uint8_t;
    using difference_type = std::int8_t;
    constexpr Tiny() noexcept = default;
    template <typename U> constexpr Tiny(const Tiny<U> &) noexcept {}
    constexpr T *allocate(size_type n) { return std::allocator<T>().allocate(n); }
    constexpr void deallocate(T *p, size_type n) noexcept { std::allocator<T>().deallocate(p, n); }
    // As many elements as size_type counts, of whatever size
    constexpr size_type max_size() const noexcept { return 255; }
    friend constexpr bool operator==(const Tiny &, const Tiny &) noexcept { return true; }
};

// Sizes of the width of unsigned int, which no integral promotion widens: the arithmetic of a length wraps as the one
// of size_t does on AVR. max_size() says how many characters the allocator accepts.
template <typename T> struct Wrapping {
    using value_type = T;
    using size_type = unsigned;
    using difference_type = int;
    size_type limit = 60;
    int *attempts = nullptr;
    constexpr Wrapping() noexcept = default;
    constexpr explicit Wrapping(size_type n, int *counter = nullptr) noexcept : limit(n), attempts(counter) {}
    template <typename U>
    constexpr Wrapping(const Wrapping<U> &other) noexcept : limit(other.limit), attempts(other.attempts) {}
    constexpr T *allocate(size_type n) {
        if (attempts)
            ++*attempts;
        return std::allocator<T>().allocate(n);
    }
    constexpr void deallocate(T *p, size_type n) noexcept { std::allocator<T>().deallocate(p, n); }
    constexpr size_type max_size() const noexcept { return limit; }
    friend constexpr bool operator==(const Wrapping &, const Wrapping &) noexcept { return true; }
};

// --- a fancy pointer ---

// A class type which is a nullable pointer and a contiguous iterator, with no conversion to a raw pointer
template <typename T> class Fancy {
    T *p_ = nullptr;

public:
    using iterator_concept = std::contiguous_iterator_tag;
    using iterator_category = std::random_access_iterator_tag;
    using value_type = std::remove_cv_t<T>;
    using element_type = T;
    using difference_type = std::ptrdiff_t;
    using pointer = T *;
    using reference = std::add_lvalue_reference_t<T>;

    constexpr Fancy() noexcept = default;
    constexpr Fancy(std::nullptr_t) noexcept {}
    constexpr explicit Fancy(T *p) noexcept : p_(p) {}
    template <typename U>
        requires(!std::is_same_v<U, T> && std::is_convertible_v<U *, T *>)
    constexpr Fancy(const Fancy<U> &other) noexcept : p_(other.operator->()) {}

    constexpr explicit operator bool() const noexcept { return p_ != nullptr; }
    constexpr reference operator*() const noexcept { return *p_; }
    constexpr T *operator->() const noexcept { return p_; }
    constexpr reference operator[](difference_type n) const noexcept { return p_[n]; }
    constexpr Fancy &operator++() noexcept {
        ++p_;
        return *this;
    }
    constexpr Fancy operator++(int) noexcept { return Fancy(p_++); }
    constexpr Fancy &operator--() noexcept {
        --p_;
        return *this;
    }
    constexpr Fancy operator--(int) noexcept { return Fancy(p_--); }
    constexpr Fancy &operator+=(difference_type n) noexcept {
        p_ += n;
        return *this;
    }
    constexpr Fancy &operator-=(difference_type n) noexcept {
        p_ -= n;
        return *this;
    }
    friend constexpr Fancy operator+(Fancy a, difference_type n) noexcept { return a += n; }
    friend constexpr Fancy operator+(difference_type n, Fancy a) noexcept { return a += n; }
    friend constexpr Fancy operator-(Fancy a, difference_type n) noexcept { return a -= n; }
    friend constexpr difference_type operator-(const Fancy &a, const Fancy &b) noexcept { return a.p_ - b.p_; }
    friend constexpr bool operator==(const Fancy &a, const Fancy &b) noexcept { return a.p_ == b.p_; }
    friend constexpr std::strong_ordering operator<=>(const Fancy &a, const Fancy &b) noexcept { return a.p_ <=> b.p_; }
    friend constexpr bool operator==(const Fancy &a, std::nullptr_t) noexcept { return a.p_ == nullptr; }
    template <typename U = T> static constexpr Fancy pointer_to(U &r) noexcept { return Fancy(__builtin_addressof(r)); }
};

inline int fancyLive = 0;
template <typename T> struct FancyAllocator {
    using value_type = T;
    using pointer = Fancy<T>;
    int id = 0;
    constexpr FancyAllocator() noexcept = default;
    constexpr explicit FancyAllocator(int i) noexcept : id(i) {}
    template <typename U> constexpr FancyAllocator(const FancyAllocator<U> &other) noexcept : id(other.id) {}
    constexpr pointer allocate(std::size_t n) {
        if !consteval {
            ++fancyLive;
        }
        return pointer(std::allocator<T>().allocate(n));
    }
    constexpr void deallocate(pointer p, std::size_t n) noexcept {
        if !consteval {
            --fancyLive;
        }
        std::allocator<T>().deallocate(p.operator->(), n);
    }
    friend constexpr bool operator==(const FancyAllocator &a, const FancyAllocator &b) noexcept { return a.id == b.id; }
};

// --- traits ---

// ASCII letters compare without their case
struct Caseless : std::char_traits<char> {
    static constexpr char fold(char c) noexcept { return c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c; }
    static constexpr bool eq(char a, char b) noexcept { return fold(a) == fold(b); }
    static constexpr bool lt(char a, char b) noexcept { return fold(a) < fold(b); }
    static constexpr int compare(const char *a, const char *b, std::size_t n) {
        for (std::size_t i = 0; i < n; ++i) {
            if (!eq(a[i], b[i]))
                return lt(a[i], b[i]) ? -1 : 1;
        }
        return 0;
    }
    static constexpr const char *find(const char *s, std::size_t n, const char &c) {
        for (std::size_t i = 0; i < n; ++i) {
            if (eq(s[i], c))
                return s + i;
        }
        return nullptr;
    }
};

// --- iterators and ranges ---

// A single pass iterator of the legacy input category
template <typename C> struct InputChars {
    using iterator_category = std::input_iterator_tag;
    using value_type = C;
    using difference_type = std::ptrdiff_t;
    using pointer = const C *;
    using reference = const C &;
    const C *p = nullptr;
    constexpr const C &operator*() const { return *p; }
    constexpr InputChars &operator++() {
        ++p;
        return *this;
    }
    constexpr InputChars operator++(int) {
        auto old = *this;
        ++p;
        return old;
    }
    friend constexpr bool operator==(InputChars, InputChars) = default;
};

// An input range which is neither sized nor common: it ends at the first null character
template <typename C> struct UntilNull {
    const C *text;
    struct sentinel {};
    struct iterator {
        using value_type = C;
        using difference_type = std::ptrdiff_t;
        const C *p = nullptr;
        constexpr const C &operator*() const { return *p; }
        constexpr iterator &operator++() {
            ++p;
            return *this;
        }
        constexpr void operator++(int) { ++p; }
        friend constexpr bool operator==(const iterator &i, sentinel) { return *i.p == C(); }
    };
    constexpr iterator begin() const { return iterator{text}; }
    constexpr sentinel end() const { return {}; }
};

// Converts to a view, and to nothing else
template <typename C, typename Tr = std::char_traits<C>> struct ViewLike {
    const C *text;
    constexpr operator std::basic_string_view<C, Tr>() const noexcept { return text; }
};
// Its conversion to a view may throw
struct ThrowingViewLike {
    operator std::string_view() const { return "throwing"; }
};
// Converts to a view and to a pointer: the string takes it for a pointer
struct PointerLike {
    const char *text;
    constexpr operator std::string_view() const noexcept { return "view"; }
    constexpr operator const char *() const noexcept { return text; }
};

} // namespace string_fixtures

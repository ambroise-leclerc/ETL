#pragma once

// ranges::begin, end and size, with the range concepts they define ([range.access], [range.range])

// <iterator> needs them for ranges::distance and insert_iterator; <ranges> completes the library.

#include "../cstddef"
#include "../type_traits"
#include "initializer_list.h"
#include "iterator_concepts.h"

namespace std {

namespace ranges {
template <typename R> inline constexpr bool enable_borrowed_range = false;
template <typename R> inline constexpr bool disable_sized_range = false;
} // namespace ranges

namespace __etl {
template <typename T>
concept maybe_borrowed = is_lvalue_reference_v<T> || ranges::enable_borrowed_range<remove_cvref_t<T>>;
template <typename T> constexpr decay_t<T> decay_copy(T &&t) noexcept(is_nothrow_convertible_v<T, decay_t<T>>) {
    return static_cast<T &&>(t);
}
} // namespace __etl

namespace __etl::begin_cpo {
void begin() = delete;

template <typename T>
concept member = requires(T &t) {
    { __etl::decay_copy(t.begin()) } -> input_or_output_iterator;
};
template <typename T>
concept adl = class_or_enumeration<T> && requires(T &t) {
    { __etl::decay_copy(begin(t)) } -> input_or_output_iterator;
};

struct function {
    template <maybe_borrowed T>
        requires is_array_v<remove_reference_t<T>> || member<remove_reference_t<T>> || adl<remove_reference_t<T>>
    [[nodiscard]] constexpr auto operator()(T &&t) const noexcept(nothrow<remove_reference_t<T>>()) {
        if constexpr (is_array_v<remove_reference_t<T>>) {
            static_assert(sizeof(remove_all_extents_t<remove_reference_t<T>>) > 0, "incomplete array element type");
            return t + 0;
        } else if constexpr (member<remove_reference_t<T>>) {
            return __etl::decay_copy(t.begin());
        } else {
            return __etl::decay_copy(begin(t));
        }
    }

private:
    template <typename T> static consteval bool nothrow() {
        if constexpr (is_array_v<T>) {
            return true;
        } else if constexpr (member<T>) {
            return noexcept(__etl::decay_copy(std::declval<T &>().begin()));
        } else {
            return noexcept(__etl::decay_copy(begin(std::declval<T &>())));
        }
    }
};
} // namespace __etl::begin_cpo

namespace ranges {
inline namespace __cpo {
inline constexpr __etl::begin_cpo::function begin{};
} // namespace __cpo
template <typename T> using iterator_t = decltype(ranges::begin(std::declval<T &>()));
} // namespace ranges

namespace __etl::end_cpo {
void end() = delete;

template <typename T>
concept member = requires(T &t) {
    typename ranges::iterator_t<T>;
    { __etl::decay_copy(t.end()) } -> sentinel_for<ranges::iterator_t<T>>;
};
template <typename T>
concept adl = class_or_enumeration<T> && requires(T &t) {
    typename ranges::iterator_t<T>;
    { __etl::decay_copy(end(t)) } -> sentinel_for<ranges::iterator_t<T>>;
};

struct function {
    template <maybe_borrowed T>
        requires is_bounded_array_v<remove_reference_t<T>> || member<remove_reference_t<T>> || adl<remove_reference_t<T>>
    [[nodiscard]] constexpr auto operator()(T &&t) const noexcept(nothrow<remove_reference_t<T>>()) {
        if constexpr (is_bounded_array_v<remove_reference_t<T>>) {
            return t + extent_v<remove_reference_t<T>>;
        } else if constexpr (member<remove_reference_t<T>>) {
            return __etl::decay_copy(t.end());
        } else {
            return __etl::decay_copy(end(t));
        }
    }

private:
    template <typename T> static consteval bool nothrow() {
        if constexpr (is_bounded_array_v<T>) {
            return true;
        } else if constexpr (member<T>) {
            return noexcept(__etl::decay_copy(std::declval<T &>().end()));
        } else {
            return noexcept(__etl::decay_copy(end(std::declval<T &>())));
        }
    }
};
} // namespace __etl::end_cpo

namespace ranges {
inline namespace __cpo {
inline constexpr __etl::end_cpo::function end{};
} // namespace __cpo
} // namespace ranges

namespace __etl::size_cpo {
void size() = delete;

template <typename T>
concept sizable = !ranges::disable_sized_range<remove_cv_t<T>>;
template <typename T>
concept member = sizable<T> && requires(T &t) {
    { __etl::decay_copy(t.size()) } -> integer_like;
};
template <typename T>
concept adl = sizable<T> && class_or_enumeration<T> && requires(T &t) {
    { __etl::decay_copy(size(t)) } -> integer_like;
};
template <typename T>
concept difference = requires(T &t) {
    { ranges::begin(t) } -> forward_iterator;
    { ranges::end(t) } -> sized_sentinel_for<decltype(ranges::begin(t))>;
};

struct function {
    template <typename T>
        requires is_bounded_array_v<remove_reference_t<T>> || member<remove_reference_t<T>> || adl<remove_reference_t<T>> ||
                 difference<remove_reference_t<T>>
    [[nodiscard]] constexpr auto operator()(T &&t) const noexcept(nothrow<remove_reference_t<T>>()) {
        if constexpr (is_bounded_array_v<remove_reference_t<T>>) {
            return static_cast<size_t>(extent_v<remove_reference_t<T>>);
        } else if constexpr (member<remove_reference_t<T>>) {
            return __etl::decay_copy(t.size());
        } else if constexpr (adl<remove_reference_t<T>>) {
            return __etl::decay_copy(size(t));
        } else {
            const auto distance = ranges::end(t) - ranges::begin(t);
            return static_cast<make_unsigned_t<remove_const_t<decltype(distance)>>>(distance);
        }
    }

private:
    template <typename T> static consteval bool nothrow() {
        if constexpr (is_bounded_array_v<T>) {
            return true;
        } else if constexpr (member<T>) {
            return noexcept(__etl::decay_copy(std::declval<T &>().size()));
        } else if constexpr (adl<T>) {
            return noexcept(__etl::decay_copy(size(std::declval<T &>())));
        } else {
            return noexcept(ranges::end(std::declval<T &>()) - ranges::begin(std::declval<T &>()));
        }
    }
};
} // namespace __etl::size_cpo

namespace ranges {
inline namespace __cpo {
inline constexpr __etl::size_cpo::function size{};
} // namespace __cpo

template <typename T>
concept range = requires(T &t) {
    ranges::begin(t);
    ranges::end(t);
};
template <typename R>
concept borrowed_range = range<R> && __etl::maybe_borrowed<R>;
template <typename T>
concept sized_range = range<T> && requires(T &t) { ranges::size(t); };
template <range R> using sentinel_t = decltype(ranges::end(std::declval<R &>()));
template <range R> using range_difference_t = iter_difference_t<iterator_t<R>>;
} // namespace ranges

} // namespace std

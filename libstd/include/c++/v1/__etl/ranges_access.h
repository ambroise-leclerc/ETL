#pragma once

// The range access objects and range concepts ([range.access], [range.range], [range.sized], [range.refinements])

// <iterator> needs ranges::begin, end and size for ranges::distance and insert_iterator, so they live apart from <ranges>.

#include "../cstddef"
#include "../type_traits"
#include "initializer_list.h"
#include "iterator_concepts.h"
#include "iterator_const.h"
#include "iterator_move.h"
#include "iterator_reverse.h"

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
template <sized_range R> using range_size_t = decltype(ranges::size(std::declval<R &>()));
template <range R> using range_value_t = iter_value_t<iterator_t<R>>;
template <range R> using range_reference_t = iter_reference_t<iterator_t<R>>;
template <range R> using range_rvalue_reference_t = iter_rvalue_reference_t<iterator_t<R>>;
template <range R> using range_common_reference_t = iter_common_reference_t<iterator_t<R>>;

// [range.refinements]
template <typename R, typename T>
concept output_range = range<R> && output_iterator<iterator_t<R>, T>;
template <typename T>
concept input_range = range<T> && input_iterator<iterator_t<T>>;
template <typename T>
concept forward_range = input_range<T> && forward_iterator<iterator_t<T>>;
template <typename T>
concept bidirectional_range = forward_range<T> && bidirectional_iterator<iterator_t<T>>;
template <typename T>
concept random_access_range = bidirectional_range<T> && random_access_iterator<iterator_t<T>>;
template <typename T>
concept common_range = range<T> && same_as<iterator_t<T>, sentinel_t<T>>;
template <typename T>
concept constant_range = input_range<T> && __etl::constant_iterator<iterator_t<T>>;
} // namespace ranges

// [range.access.ssize], [range.prim.empty], [range.prim.data]
namespace __etl {
struct ranges_ssize {
    template <typename T>
        requires requires(T &t) { ranges::size(t); }
    [[nodiscard]] constexpr auto operator()(T &&t) const noexcept(noexcept(ranges::size(t))) {
        using size_type = decltype(ranges::size(t));
        using signed_type = make_signed_t<size_type>;
        using result = conditional_t<(sizeof(signed_type) > sizeof(ptrdiff_t)), signed_type, ptrdiff_t>;
        return static_cast<result>(ranges::size(t));
    }
};

template <typename T>
concept empty_member = requires(T &t) { bool(t.empty()); };
template <typename T>
concept empty_size = requires(T &t) { ranges::size(t); };
template <typename T>
concept empty_iterators = requires(T &t) {
    { ranges::begin(t) } -> forward_iterator;
    bool(ranges::begin(t) == ranges::end(t));
};

struct ranges_empty {
    template <typename T>
        requires(!is_unbounded_array_v<remove_reference_t<T>>) &&
                (empty_member<remove_reference_t<T>> || empty_size<remove_reference_t<T>> ||
                 empty_iterators<remove_reference_t<T>>)
    [[nodiscard]] constexpr bool operator()(T &&t) const noexcept(nothrow<remove_reference_t<T>>()) {
        if constexpr (empty_member<remove_reference_t<T>>) {
            return bool(t.empty());
        } else if constexpr (empty_size<remove_reference_t<T>>) {
            return ranges::size(t) == 0;
        } else {
            return bool(ranges::begin(t) == ranges::end(t));
        }
    }

private:
    template <typename T> static consteval bool nothrow() {
        if constexpr (empty_member<T>) {
            return noexcept(bool(std::declval<T &>().empty()));
        } else if constexpr (empty_size<T>) {
            return noexcept(ranges::size(std::declval<T &>()) == 0);
        } else {
            return noexcept(bool(ranges::begin(std::declval<T &>()) == ranges::end(std::declval<T &>())));
        }
    }
};

template <typename P>
concept object_pointer = is_pointer_v<P> && is_object_v<remove_pointer_t<P>>;
template <typename T>
concept data_member = requires(T &t) {
    { __etl::decay_copy(t.data()) } -> object_pointer;
};
template <typename T>
concept data_contiguous = requires(T &t) {
    { ranges::begin(t) } -> contiguous_iterator;
};

struct ranges_data {
    template <maybe_borrowed T>
        requires data_member<remove_reference_t<T>> || data_contiguous<remove_reference_t<T>>
    [[nodiscard]] constexpr auto operator()(T &&t) const noexcept(nothrow<remove_reference_t<T>>()) {
        if constexpr (data_member<remove_reference_t<T>>) {
            return __etl::decay_copy(t.data());
        } else {
            return std::to_address(ranges::begin(t));
        }
    }

private:
    template <typename T> static consteval bool nothrow() {
        if constexpr (data_member<T>) {
            return noexcept(__etl::decay_copy(std::declval<T &>().data()));
        } else {
            return noexcept(std::to_address(ranges::begin(std::declval<T &>())));
        }
    }
};
} // namespace __etl

// [range.access.rbegin], [range.access.rend]
namespace __etl::rbegin_cpo {
void rbegin() = delete;

template <typename T>
concept member = requires(T &t) {
    { __etl::decay_copy(t.rbegin()) } -> input_or_output_iterator;
};
template <typename T>
concept adl = class_or_enumeration<T> && requires(T &t) {
    { __etl::decay_copy(rbegin(t)) } -> input_or_output_iterator;
};
template <typename T>
concept reversible = requires(T &t) {
    { ranges::begin(t) } -> bidirectional_iterator;
    { ranges::end(t) } -> same_as<decltype(ranges::begin(t))>;
};

struct function {
    template <maybe_borrowed T>
        requires member<remove_reference_t<T>> || adl<remove_reference_t<T>> || reversible<remove_reference_t<T>>
    [[nodiscard]] constexpr auto operator()(T &&t) const noexcept(nothrow<remove_reference_t<T>>()) {
        if constexpr (member<remove_reference_t<T>>) {
            return __etl::decay_copy(t.rbegin());
        } else if constexpr (adl<remove_reference_t<T>>) {
            return __etl::decay_copy(rbegin(t));
        } else {
            return std::make_reverse_iterator(ranges::end(t));
        }
    }

private:
    template <typename T> static consteval bool nothrow() {
        if constexpr (member<T>) {
            return noexcept(__etl::decay_copy(std::declval<T &>().rbegin()));
        } else if constexpr (adl<T>) {
            return noexcept(__etl::decay_copy(rbegin(std::declval<T &>())));
        } else {
            return noexcept(std::make_reverse_iterator(ranges::end(std::declval<T &>())));
        }
    }
};
} // namespace __etl::rbegin_cpo

namespace ranges {
inline namespace __cpo {
inline constexpr __etl::ranges_ssize ssize{};
inline constexpr __etl::ranges_empty empty{};
inline constexpr __etl::ranges_data data{};
inline constexpr __etl::rbegin_cpo::function rbegin{};
} // namespace __cpo
} // namespace ranges

namespace __etl::rend_cpo {
void rend() = delete;

template <typename T>
concept member = requires(T &t) {
    ranges::rbegin(t);
    { __etl::decay_copy(t.rend()) } -> sentinel_for<decltype(ranges::rbegin(t))>;
};
template <typename T>
concept adl = class_or_enumeration<T> && requires(T &t) {
    ranges::rbegin(t);
    { __etl::decay_copy(rend(t)) } -> sentinel_for<decltype(ranges::rbegin(t))>;
};

struct function {
    template <maybe_borrowed T>
        requires member<remove_reference_t<T>> || adl<remove_reference_t<T>> || rbegin_cpo::reversible<remove_reference_t<T>>
    [[nodiscard]] constexpr auto operator()(T &&t) const noexcept(nothrow<remove_reference_t<T>>()) {
        if constexpr (member<remove_reference_t<T>>) {
            return __etl::decay_copy(t.rend());
        } else if constexpr (adl<remove_reference_t<T>>) {
            return __etl::decay_copy(rend(t));
        } else {
            return std::make_reverse_iterator(ranges::begin(t));
        }
    }

private:
    template <typename T> static consteval bool nothrow() {
        if constexpr (member<T>) {
            return noexcept(__etl::decay_copy(std::declval<T &>().rend()));
        } else if constexpr (adl<T>) {
            return noexcept(__etl::decay_copy(rend(std::declval<T &>())));
        } else {
            return noexcept(std::make_reverse_iterator(ranges::begin(std::declval<T &>())));
        }
    }
};
} // namespace __etl::rend_cpo

namespace ranges {
inline namespace __cpo {
inline constexpr __etl::rend_cpo::function rend{};
} // namespace __cpo
} // namespace ranges

// The constant access objects ([range.access.cbegin] and following)
namespace __etl {
template <ranges::input_range R> constexpr auto &possibly_const_range(R &r) noexcept {
    if constexpr (ranges::constant_range<const R> && !ranges::constant_range<R>) {
        return const_cast<const R &>(r);
    } else {
        return r;
    }
}

template <typename It> constexpr auto as_const_pointer(It it) noexcept { return static_cast<const remove_pointer_t<It> *>(it); }

struct ranges_cbegin {
    template <maybe_borrowed T>
        requires requires(T &t) { std::make_const_iterator(ranges::begin(__etl::possibly_const_range(t))); }
    [[nodiscard]] constexpr auto operator()(T &&t) const
        noexcept(noexcept(std::make_const_iterator(ranges::begin(__etl::possibly_const_range(t))))) {
        return const_iterator<decltype(ranges::begin(__etl::possibly_const_range(t)))>(
            ranges::begin(__etl::possibly_const_range(t)));
    }
};
struct ranges_cend {
    template <maybe_borrowed T>
        requires requires(T &t) { std::make_const_sentinel(ranges::end(__etl::possibly_const_range(t))); }
    [[nodiscard]] constexpr auto operator()(T &&t) const
        noexcept(noexcept(std::make_const_sentinel(ranges::end(__etl::possibly_const_range(t))))) {
        return const_sentinel<decltype(ranges::end(__etl::possibly_const_range(t)))>(
            ranges::end(__etl::possibly_const_range(t)));
    }
};
struct ranges_crbegin {
    template <maybe_borrowed T>
        requires requires(T &t) { std::make_const_iterator(ranges::rbegin(__etl::possibly_const_range(t))); }
    [[nodiscard]] constexpr auto operator()(T &&t) const
        noexcept(noexcept(std::make_const_iterator(ranges::rbegin(__etl::possibly_const_range(t))))) {
        return const_iterator<decltype(ranges::rbegin(__etl::possibly_const_range(t)))>(
            ranges::rbegin(__etl::possibly_const_range(t)));
    }
};
struct ranges_crend {
    template <maybe_borrowed T>
        requires requires(T &t) { std::make_const_sentinel(ranges::rend(__etl::possibly_const_range(t))); }
    [[nodiscard]] constexpr auto operator()(T &&t) const
        noexcept(noexcept(std::make_const_sentinel(ranges::rend(__etl::possibly_const_range(t))))) {
        return const_sentinel<decltype(ranges::rend(__etl::possibly_const_range(t)))>(
            ranges::rend(__etl::possibly_const_range(t)));
    }
};
struct ranges_cdata {
    template <maybe_borrowed T>
        requires requires(T &t) { ranges::data(__etl::possibly_const_range(t)); }
    [[nodiscard]] constexpr auto operator()(T &&t) const noexcept(noexcept(ranges::data(__etl::possibly_const_range(t)))) {
        return __etl::as_const_pointer(ranges::data(__etl::possibly_const_range(t)));
    }
};
} // namespace __etl

namespace ranges {
inline namespace __cpo {
inline constexpr __etl::ranges_cbegin cbegin{};
inline constexpr __etl::ranges_cend cend{};
inline constexpr __etl::ranges_crbegin crbegin{};
inline constexpr __etl::ranges_crend crend{};
inline constexpr __etl::ranges_cdata cdata{};
} // namespace __cpo

template <typename T>
concept contiguous_range = random_access_range<T> && contiguous_iterator<iterator_t<T>> && requires(T &t) {
    { ranges::data(t) } -> same_as<add_pointer_t<range_reference_t<T>>>;
};

template <range R> using const_iterator_t = decltype(ranges::cbegin(std::declval<R &>()));
template <range R> using const_sentinel_t = decltype(ranges::cend(std::declval<R &>()));
template <range R> using range_const_reference_t = iter_const_reference_t<iterator_t<R>>;
} // namespace ranges

} // namespace std

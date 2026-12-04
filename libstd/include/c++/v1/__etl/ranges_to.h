#pragma once

// ranges::to and from_range ([range.utility.conv])

#include "ranges_cartesian.h"

namespace std {

struct from_range_t {
    explicit from_range_t() = default;
};
inline constexpr from_range_t from_range{};

namespace __etl {
template <typename C>
concept reservable_container = ranges::sized_range<C> && requires(C &c, ranges::range_size_t<C> n) {
    c.reserve(n);
    { c.capacity() } -> same_as<decltype(n)>;
    { c.max_size() } -> same_as<decltype(n)>;
};
template <typename C, typename Ref>
concept container_appendable = requires(C &c, Ref &&ref) {
    requires(
        requires { c.emplace_back(std::forward<Ref>(ref)); } || requires { c.push_back(std::forward<Ref>(ref)); } ||
        requires { c.emplace(c.end(), std::forward<Ref>(ref)); } || requires { c.insert(c.end(), std::forward<Ref>(ref)); });
};
template <typename C, typename Ref> constexpr void container_append(C &c, Ref &&ref) {
    if constexpr (requires { c.emplace_back(std::forward<Ref>(ref)); })
        c.emplace_back(std::forward<Ref>(ref));
    else if constexpr (requires { c.push_back(std::forward<Ref>(ref)); })
        c.push_back(std::forward<Ref>(ref));
    else if constexpr (requires { c.emplace(c.end(), std::forward<Ref>(ref)); })
        c.emplace(c.end(), std::forward<Ref>(ref));
    else
        c.insert(c.end(), std::forward<Ref>(ref));
}

template <typename R>
concept legacy_input_range = requires {
    typename iterator_traits<ranges::iterator_t<R>>::iterator_category;
} && derived_from<typename iterator_traits<ranges::iterator_t<R>>::iterator_category, input_iterator_tag>;

// Whether the elements of R convert to those of C; true for a C which is not a range
template <typename C, typename R> consteval bool converts_elements() {
    if constexpr (ranges::input_range<C>)
        return convertible_to<ranges::range_reference_t<R>, ranges::range_value_t<C>>;
    else
        return true;
}
template <typename C, typename R> consteval bool nested_range() {
    if constexpr (ranges::input_range<C>)
        return ranges::input_range<ranges::range_reference_t<R>>;
    else
        return false;
}

// The iterator of the exposition, for deducing the specialization of a container
template <typename R> struct deduction_iterator {
    using iterator_category = input_iterator_tag;
    using value_type = ranges::range_value_t<R>;
    using difference_type = ptrdiff_t;
    using pointer = add_pointer_t<ranges::range_reference_t<R>>;
    using reference = ranges::range_reference_t<R>;
    reference operator*() const;
    pointer operator->() const;
    deduction_iterator &operator++();
    deduction_iterator operator++(int);
    bool operator==(const deduction_iterator &) const;
};
} // namespace __etl

namespace ranges {
template <typename C, input_range R, typename... Args>
    requires(!view<C>)
constexpr C to(R &&r, Args &&...args) {
    static_assert(!is_const_v<C> && !is_volatile_v<C>, "ranges::to builds a cv-unqualified container");
    static_assert(is_class_v<C> || is_union_v<C>, "ranges::to builds a class");
    if constexpr (__etl::converts_elements<C, R>()) {
        if constexpr (constructible_from<C, R, Args...>) {
            return C(std::forward<R>(r), std::forward<Args>(args)...);
        } else if constexpr (constructible_from<C, from_range_t, R, Args...>) {
            return C(from_range, std::forward<R>(r), std::forward<Args>(args)...);
        } else if constexpr (common_range<R> && __etl::legacy_input_range<R> &&
                             constructible_from<C, iterator_t<R>, sentinel_t<R>, Args...>) {
            return C(ranges::begin(r), ranges::end(r), std::forward<Args>(args)...);
        } else {
            static_assert(constructible_from<C, Args...> && __etl::container_appendable<C, range_reference_t<R>>,
                          "ranges::to cannot construct this container from this range");
            C c(std::forward<Args>(args)...);
            if constexpr (sized_range<R> && __etl::reservable_container<C>)
                c.reserve(static_cast<range_size_t<C>>(ranges::size(r)));
            auto it = ranges::begin(r);
            const auto last = ranges::end(r);
            for (; it != last; ++it)
                __etl::container_append(c, *it);
            return c;
        }
    } else {
        static_assert(__etl::nested_range<C, R>(), "ranges::to cannot convert the elements of this range");
        return ranges::to<C>(ref_view(r) | views::transform([](auto &&element) {
                                 return ranges::to<range_value_t<C>>(std::forward<decltype(element)>(element));
                             }),
                             std::forward<Args>(args)...);
    }
}
} // namespace ranges

namespace __etl {
template <template <typename...> class C, typename R, typename... Args> consteval auto deduced_container() {
    if constexpr (requires { C(std::declval<R>(), std::declval<Args>()...); }) {
        return type_identity<decltype(C(std::declval<R>(), std::declval<Args>()...))>{};
    } else if constexpr (requires { C(from_range, std::declval<R>(), std::declval<Args>()...); }) {
        return type_identity<decltype(C(from_range, std::declval<R>(), std::declval<Args>()...))>{};
    } else {
        using I = deduction_iterator<R>;
        return type_identity<decltype(C(std::declval<I>(), std::declval<I>(), std::declval<Args>()...))>{};
    }
}
template <template <typename...> class C, typename R, typename... Args>
using deduced_container_t = typename decltype(deduced_container<C, R, Args...>())::type;

template <typename C> struct to_closure {
    template <ranges::input_range R, typename... Args> constexpr auto operator()(R &&r, Args &&...args) const {
        return ranges::to<C>(std::forward<R>(r), std::forward<Args>(args)...);
    }
};
} // namespace __etl

namespace ranges {
template <template <typename...> class C, input_range R, typename... Args> constexpr auto to(R &&r, Args &&...args) {
    return ranges::to<__etl::deduced_container_t<C, R, Args...>>(std::forward<R>(r), std::forward<Args>(args)...);
}
} // namespace ranges

namespace __etl {
template <template <typename...> class C> struct to_template_closure {
    template <ranges::input_range R, typename... Args> constexpr auto operator()(R &&r, Args &&...args) const {
        return ranges::to<C>(std::forward<R>(r), std::forward<Args>(args)...);
    }
};
} // namespace __etl

namespace ranges {
template <typename C, typename... Args>
    requires(!view<C>)
constexpr auto to(Args &&...args) {
    return __etl::pipe::bind_adaptor(__etl::to_closure<C>{}, std::forward<Args>(args)...);
}
template <template <typename...> class C, typename... Args> constexpr auto to(Args &&...args) {
    return __etl::pipe::bind_adaptor(__etl::to_template_closure<C>{}, std::forward<Args>(args)...);
}
} // namespace ranges

} // namespace std

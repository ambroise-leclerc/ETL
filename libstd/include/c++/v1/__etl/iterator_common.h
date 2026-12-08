#pragma once

// std::common_iterator ([iterators.common])

#include "construct.h"
#include "harden.h"
#include "iterator_concepts.h"

namespace std {

namespace __etl {
/// The alternative a common_iterator holds; valueless after a failed replacement, as a variant
enum class common_state : unsigned char { iterator, sentinel, valueless };

template <typename I, typename S> union common_union {
    I iterator;
    S sentinel;
    char none;
    constexpr common_union() : none() {}
    common_union(const common_union &) = default;
    common_union(common_union &&) = default;
    common_union &operator=(const common_union &) = default;
    common_union &operator=(common_union &&) = default;
    // NOLINTNEXTLINE(modernize-use-equals-default): a defaulted destructor is deleted for a union of such members
    constexpr ~common_union()
        requires(!is_trivially_destructible_v<I> || !is_trivially_destructible_v<S>)
    {}
    ~common_union()
        requires(is_trivially_destructible_v<I> && is_trivially_destructible_v<S>)
    = default;
};

template <typename I, typename S>
concept trivially_common = is_trivially_copyable_v<I> && is_trivially_copyable_v<S>;

template <typename T> class arrow_proxy {
    T keep;

public:
    template <typename Reference> constexpr explicit arrow_proxy(Reference &&x) : keep(std::forward<Reference>(x)) {}
    constexpr const T *operator->() const noexcept { return __builtin_addressof(keep); }
};

template <typename T> class postfix_proxy {
    T keep;

public:
    template <typename Reference> constexpr explicit postfix_proxy(Reference &&x) : keep(std::forward<Reference>(x)) {}
    constexpr const T &operator*() const { return keep; }
};

template <typename I>
concept common_arrow = indirectly_readable<const I> && (requires(const I &i) {
                           i.operator->();
                       } || is_reference_v<iter_reference_t<I>> || constructible_from<iter_value_t<I>, iter_reference_t<I>>);
} // namespace __etl

template <input_or_output_iterator I, sentinel_for<I> S>
    requires(!same_as<I, S> && copyable<I>)
class common_iterator {
    using state = __etl::common_state;

public:
    constexpr common_iterator()
        requires default_initializable<I>
    {
        emplace_iterator();
    }
    constexpr common_iterator(I i) { emplace_iterator(std::move(i)); }
    constexpr common_iterator(S s) { emplace_sentinel(std::move(s)); }
    template <typename I2, typename S2>
        requires convertible_to<const I2 &, I> && convertible_to<const S2 &, S>
    constexpr common_iterator(const common_iterator<I2, S2> &x) {
        __ETL_HARDEN(x.__index() != state::valueless);
        if (x.__index() == state::iterator)
            emplace_iterator(x.__iterator());
        else if (x.__index() == state::sentinel)
            emplace_sentinel(x.__sentinel());
    }

    // Trivial copies for trivial alternatives
    common_iterator(const common_iterator &)
        requires __etl::trivially_common<I, S>
    = default;
    constexpr common_iterator(const common_iterator &x) { construct_from(x); }
    common_iterator(common_iterator &&)
        requires __etl::trivially_common<I, S>
    = default;
    constexpr common_iterator(common_iterator &&x) noexcept(is_nothrow_move_constructible_v<I> &&
                                                            is_nothrow_move_constructible_v<S>) {
        construct_from(std::move(x));
    }
    common_iterator &operator=(const common_iterator &)
        requires __etl::trivially_common<I, S>
    = default;
    // NOLINTNEXTLINE(bugprone-unhandled-self-assignment): the same alternative is assigned to itself
    constexpr common_iterator &operator=(const common_iterator &x) {
        assign_from(x);
        return *this;
    }
    common_iterator &operator=(common_iterator &&)
        requires __etl::trivially_common<I, S>
    = default;
    constexpr common_iterator &operator=(common_iterator &&x) noexcept(is_nothrow_move_constructible_v<I> &&
                                                                       is_nothrow_move_constructible_v<S> &&
                                                                       is_nothrow_move_assignable_v<I> &&
                                                                       is_nothrow_move_assignable_v<S>) {
        assign_from(std::move(x));
        return *this;
    }
    template <typename I2, typename S2>
        requires convertible_to<const I2 &, I> && convertible_to<const S2 &, S> && assignable_from<I &, const I2 &> &&
                 assignable_from<S &, const S2 &>
    constexpr common_iterator &operator=(const common_iterator<I2, S2> &x) {
        __ETL_HARDEN(x.__index() != state::valueless);
        if (x.__index() == state::iterator) {
            if (index == state::iterator)
                storage.iterator = x.__iterator();
            else {
                I tmp(x.__iterator());
                reset();
                emplace_iterator(std::move(tmp));
            }
        } else if (x.__index() == state::sentinel) {
            if (index == state::sentinel)
                storage.sentinel = x.__sentinel();
            else {
                S tmp(x.__sentinel());
                reset();
                emplace_sentinel(std::move(tmp));
            }
        } else {
            reset();
        }
        return *this;
    }

    ~common_iterator()
        requires(is_trivially_destructible_v<I> && is_trivially_destructible_v<S>)
    = default;
    constexpr ~common_iterator() { reset(); }

    constexpr decltype(auto) operator*() {
        __ETL_HARDEN(index == state::iterator);
        return *storage.iterator;
    }
    constexpr decltype(auto) operator*() const
        requires __etl::dereferenceable<const I>
    {
        __ETL_HARDEN(index == state::iterator);
        return *storage.iterator;
    }

    constexpr auto operator->() const
        requires __etl::common_arrow<I>
    {
        __ETL_HARDEN(index == state::iterator);
        if constexpr (is_pointer_v<I> || requires(const I &i) { i.operator->(); }) {
            return storage.iterator;
        } else if constexpr (is_reference_v<iter_reference_t<I>>) {
            auto &&tmp = *storage.iterator;
            return __builtin_addressof(tmp);
        } else {
            return __etl::arrow_proxy<iter_value_t<I>>(*storage.iterator);
        }
    }

    constexpr common_iterator &operator++() {
        __ETL_HARDEN(index == state::iterator);
        ++storage.iterator;
        return *this;
    }
    constexpr decltype(auto) operator++(int) {
        __ETL_HARDEN(index == state::iterator);
        if constexpr (forward_iterator<I>) {
            common_iterator tmp = *this;
            ++*this;
            return tmp;
        } else if constexpr (requires(I &i) {
                                 { *i++ } -> __etl::can_reference;
                             } || !(indirectly_readable<I> && constructible_from<iter_value_t<I>, iter_reference_t<I>> &&
                                    move_constructible<iter_value_t<I>>)) {
            return storage.iterator++;
        } else {
            __etl::postfix_proxy<iter_value_t<I>> proxy(**this);
            ++*this;
            return proxy;
        }
    }

    // One function for the two overloads of the standard, distinct by subsumption only: GCC 13 and Clang take
    // minutes to order constraints as large as these
    template <typename I2, sentinel_for<I> S2>
        requires sentinel_for<S, I2>
    friend constexpr bool operator==(const common_iterator &x, const common_iterator<I2, S2> &y) {
        __ETL_HARDEN(x.__index() != state::valueless && y.__index() != state::valueless);
        if (x.__index() == state::sentinel && y.__index() == state::sentinel)
            return true;
        if (x.__index() == state::sentinel)
            return y.__iterator() == x.__sentinel();
        if (y.__index() == state::sentinel)
            return x.__iterator() == y.__sentinel();
        if constexpr (equality_comparable_with<I, I2>) {
            return x.__iterator() == y.__iterator();
        } else {
            return true;
        }
    }
    template <sized_sentinel_for<I> I2, sized_sentinel_for<I> S2>
        requires sized_sentinel_for<S, I2>
    friend constexpr iter_difference_t<I2> operator-(const common_iterator &x, const common_iterator<I2, S2> &y) {
        __ETL_HARDEN(x.__index() != state::valueless && y.__index() != state::valueless);
        if (x.__index() == state::sentinel)
            return y.__index() == state::sentinel ? 0 : x.__sentinel() - y.__iterator();
        return y.__index() == state::sentinel ? x.__iterator() - y.__sentinel() : x.__iterator() - y.__iterator();
    }

    friend constexpr decltype(auto)
    iter_move(const common_iterator &i) noexcept(noexcept(ranges::iter_move(std::declval<const I &>())))
        requires input_iterator<I>
    {
        __ETL_HARDEN(i.__index() == state::iterator);
        return ranges::iter_move(i.__iterator());
    }
    template <indirectly_swappable<I> I2, typename S2>
    friend constexpr void iter_swap(const common_iterator &x, const common_iterator<I2, S2> &y) noexcept(
        noexcept(ranges::iter_swap(std::declval<const I &>(), std::declval<const I2 &>()))) {
        __ETL_HARDEN(x.__index() == state::iterator && y.__index() == state::iterator);
        ranges::iter_swap(x.__iterator(), y.__iterator());
    }

    // Reserved names: the hidden friends reach the other specializations through them
    constexpr state __index() const noexcept { return index; }
    constexpr const I &__iterator() const noexcept { return storage.iterator; }
    constexpr const S &__sentinel() const noexcept { return storage.sentinel; }

private:
    template <typename... Args> constexpr void emplace_iterator(Args &&...args) {
        std::construct_at(__builtin_addressof(storage.iterator), std::forward<Args>(args)...);
        index = state::iterator;
    }
    template <typename... Args> constexpr void emplace_sentinel(Args &&...args) {
        std::construct_at(__builtin_addressof(storage.sentinel), std::forward<Args>(args)...);
        index = state::sentinel;
    }
    constexpr void reset() noexcept {
        if (index == state::iterator)
            std::destroy_at(__builtin_addressof(storage.iterator));
        else if (index == state::sentinel)
            std::destroy_at(__builtin_addressof(storage.sentinel));
        index = state::valueless;
    }
    template <typename Other> constexpr void construct_from(Other &&x) {
        if (x.index == state::iterator)
            emplace_iterator(std::forward<Other>(x).storage.iterator);
        else if (x.index == state::sentinel)
            emplace_sentinel(std::forward<Other>(x).storage.sentinel);
    }
    template <typename Other> constexpr void assign_from(Other &&x) {
        if (index == x.index) {
            if (index == state::iterator)
                storage.iterator = std::forward<Other>(x).storage.iterator;
            else if (index == state::sentinel)
                storage.sentinel = std::forward<Other>(x).storage.sentinel;
        } else {
            reset();
            construct_from(std::forward<Other>(x));
        }
    }

    __etl::common_union<I, S> storage;
    state index = state::valueless;
};

template <typename I, typename S> struct incrementable_traits<common_iterator<I, S>> {
    using difference_type = iter_difference_t<I>;
};

namespace __etl {
template <typename Common> struct common_pointer {
    using type = void;
};
template <typename Common>
    requires requires(const Common &a) { a.operator->(); }
struct common_pointer<Common> {
    using type = decltype(std::declval<const Common &>().operator->());
};
template <typename I>
concept forward_category = requires { typename iterator_traits<I>::iterator_category; } &&
                           derived_from<typename iterator_traits<I>::iterator_category, forward_iterator_tag>;
} // namespace __etl

template <input_iterator I, typename S> struct iterator_traits<common_iterator<I, S>> {
    using iterator_concept = conditional_t<forward_iterator<I>, forward_iterator_tag, input_iterator_tag>;
    using iterator_category = conditional_t<__etl::forward_category<I>, forward_iterator_tag, input_iterator_tag>;
    using value_type = iter_value_t<I>;
    using difference_type = iter_difference_t<I>;
    using pointer = typename __etl::common_pointer<common_iterator<I, S>>::type;
    using reference = iter_reference_t<I>;
};

} // namespace std

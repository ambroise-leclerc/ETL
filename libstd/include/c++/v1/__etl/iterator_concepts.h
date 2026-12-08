#pragma once

// Iterator customization points and concepts ([iterator.cust], [iterator.concepts], [indirectcallable], [alg.req])

#include "../concepts"
#include "../type_traits"
#include "../utility"
#include "iterator_traits.h"
#include "pointer.h"
#include "ranges_function_objects.h"

namespace std {

namespace __etl {
template <typename T>
concept class_or_enumeration = __is_class(remove_cvref_t<T>) || __is_union(remove_cvref_t<T>) || __is_enum(remove_cvref_t<T>);
} // namespace __etl

// [iterator.cust.move]
namespace __etl::iter_move_cpo {
void iter_move() = delete;

template <typename T>
concept found_by_adl = class_or_enumeration<T> && requires(T &&t) { iter_move(static_cast<T &&>(t)); };

struct function {
    template <typename T>
        requires found_by_adl<T> || requires(T &&t) { *static_cast<T &&>(t); }
    constexpr decltype(auto) operator()(T &&t) const noexcept(nothrow<T>()) {
        if constexpr (found_by_adl<T>) {
            return iter_move(static_cast<T &&>(t));
        } else if constexpr (is_lvalue_reference_v<decltype(*static_cast<T &&>(t))>) {
            return std::move(*static_cast<T &&>(t));
        } else {
            return *static_cast<T &&>(t);
        }
    }

private:
    template <typename T> static consteval bool nothrow() {
        if constexpr (found_by_adl<T>) {
            return noexcept(iter_move(std::declval<T>()));
        } else {
            return noexcept(*std::declval<T>());
        }
    }
};
} // namespace __etl::iter_move_cpo

namespace ranges {
inline namespace __cpo {
inline constexpr __etl::iter_move_cpo::function iter_move{};
} // namespace __cpo
} // namespace ranges

template <__etl::dereferenceable T>
    requires requires(T &t) {
        { ranges::iter_move(t) } -> __etl::can_reference;
    }
using iter_rvalue_reference_t = decltype(ranges::iter_move(std::declval<T &>()));

// [iterator.concept.readable]
namespace __etl {
template <typename In>
concept indirectly_readable_impl =
    requires(const In in) {
        typename iter_value_t<In>;
        typename iter_reference_t<In>;
        typename iter_rvalue_reference_t<In>;
        { *in } -> same_as<iter_reference_t<In>>;
        { ranges::iter_move(in) } -> same_as<iter_rvalue_reference_t<In>>;
    } && common_reference_with<iter_reference_t<In> &&, iter_value_t<In> &> &&
    common_reference_with<iter_reference_t<In> &&, iter_rvalue_reference_t<In> &&> &&
    common_reference_with<iter_rvalue_reference_t<In> &&, const iter_value_t<In> &>;
} // namespace __etl

template <typename In>
concept indirectly_readable = __etl::indirectly_readable_impl<remove_cvref_t<In>>;

namespace __etl {
/// indirect-value-t: the projections apply to the value type of the underlying iterator
template <typename T> struct indirect_value {
    using type = iter_value_t<T> &;
};
template <typename T>
    requires requires { typename T::__projected_iterator; }
struct indirect_value<T> {
    using type = invoke_result_t<typename T::__projection &, typename indirect_value<typename T::__projected_iterator>::type>;
};
template <typename T> using indirect_value_t = typename indirect_value<T>::type;
} // namespace __etl

template <indirectly_readable T>
using iter_common_reference_t = common_reference_t<iter_reference_t<T>, __etl::indirect_value_t<T>>;

// [iterator.concept.writable]
template <typename Out, typename T>
concept indirectly_writable = requires(Out &&o, T &&t) {
    *o = static_cast<T &&>(t);
    *static_cast<Out &&>(o) = static_cast<T &&>(t);
    const_cast<const iter_reference_t<Out> &&>(*o) = static_cast<T &&>(t);
    const_cast<const iter_reference_t<Out> &&>(*static_cast<Out &&>(o)) = static_cast<T &&>(t);
};

// [iterator.concept.winc] to [iterator.concept.sizedsentinel]
namespace __etl {
// The integer-class types are not used: only the integral types are integer-like
template <typename T>
concept integer_like = integral<T> && !same_as<remove_cv_t<T>, bool>;
template <typename T>
concept signed_integer_like = integer_like<T> && signed_integral<T>;
} // namespace __etl

template <typename I>
concept weakly_incrementable = movable<I> && requires(I i) {
    typename iter_difference_t<I>;
    requires __etl::signed_integer_like<iter_difference_t<I>>;
    { ++i } -> same_as<I &>;
    i++;
};

template <typename I>
concept incrementable = regular<I> && weakly_incrementable<I> && requires(I i) {
    { i++ } -> same_as<I>;
};

template <typename I>
concept input_or_output_iterator = requires(I i) {
    { *i } -> __etl::can_reference;
} && weakly_incrementable<I>;

template <typename S, typename I>
concept sentinel_for = semiregular<S> && input_or_output_iterator<I> && __etl::weakly_equality_comparable_with<S, I>;

template <typename S, typename I> inline constexpr bool disable_sized_sentinel_for = false;

template <typename S, typename I>
concept sized_sentinel_for =
    sentinel_for<S, I> && !disable_sized_sentinel_for<remove_cv_t<S>, remove_cv_t<I>> && requires(const I &i, const S &s) {
        { s - i } -> same_as<iter_difference_t<I>>;
        { i - s } -> same_as<iter_difference_t<I>>;
    };

// ITER_TRAITS and ITER_CONCEPT ([iterator.concepts.general])
namespace __etl {
template <typename I> struct traits_of {
    using type = iterator_traits<I>;
};
template <primary_iterator_traits I> struct traits_of<I> {
    using type = I;
};
template <typename I> using iter_traits = typename traits_of<I>::type;

template <typename I> struct iter_concept_of {};
template <typename I>
    requires requires { typename iter_traits<I>::iterator_concept; }
struct iter_concept_of<I> {
    using type = typename iter_traits<I>::iterator_concept;
};
template <typename I>
    requires(!requires { typename iter_traits<I>::iterator_concept; }) &&
            requires { typename iter_traits<I>::iterator_category; }
struct iter_concept_of<I> {
    using type = typename iter_traits<I>::iterator_category;
};
template <typename I>
    requires(!requires { typename iter_traits<I>::iterator_concept; }) &&
            (!requires { typename iter_traits<I>::iterator_category; }) && primary_iterator_traits<I>
struct iter_concept_of<I> {
    using type = random_access_iterator_tag;
};
template <typename I> using iter_concept = typename iter_concept_of<I>::type;
} // namespace __etl

// [iterator.concept.input] to [iterator.concept.contiguous]
template <typename I>
concept input_iterator = input_or_output_iterator<I> && indirectly_readable<I> && requires {
    typename __etl::iter_concept<I>;
} && derived_from<__etl::iter_concept<I>, input_iterator_tag>;

template <typename I, typename T>
concept output_iterator =
    input_or_output_iterator<I> && indirectly_writable<I, T> && requires(I i, T &&t) { *i++ = static_cast<T &&>(t); };

template <typename I>
concept forward_iterator =
    input_iterator<I> && derived_from<__etl::iter_concept<I>, forward_iterator_tag> && incrementable<I> && sentinel_for<I, I>;

template <typename I>
concept bidirectional_iterator =
    forward_iterator<I> && derived_from<__etl::iter_concept<I>, bidirectional_iterator_tag> && requires(I i) {
        { --i } -> same_as<I &>;
        { i-- } -> same_as<I>;
    };

template <typename I>
concept random_access_iterator =
    bidirectional_iterator<I> && derived_from<__etl::iter_concept<I>, random_access_iterator_tag> && totally_ordered<I> &&
    sized_sentinel_for<I, I> && requires(I i, const I j, const iter_difference_t<I> n) {
        { i += n } -> same_as<I &>;
        { j + n } -> same_as<I>;
        { n + j } -> same_as<I>;
        { i -= n } -> same_as<I &>;
        { j - n } -> same_as<I>;
        { j[n] } -> same_as<iter_reference_t<I>>;
    };

template <typename I>
concept contiguous_iterator = random_access_iterator<I> && derived_from<__etl::iter_concept<I>, contiguous_iterator_tag> &&
                              is_lvalue_reference_v<iter_reference_t<I>> &&
                              same_as<iter_value_t<I>, remove_cvref_t<iter_reference_t<I>>> && requires(const I &i) {
                                  { std::to_address(i) } -> same_as<add_pointer_t<iter_reference_t<I>>>;
                              };

// [indirectcallable.indirectinvocable]

template <typename F, typename I>
concept indirectly_unary_invocable =
    indirectly_readable<I> && copy_constructible<F> && invocable<F &, __etl::indirect_value_t<I>> &&
    invocable<F &, iter_reference_t<I>> && invocable<F &, iter_common_reference_t<I>> &&
    common_reference_with<invoke_result_t<F &, __etl::indirect_value_t<I>>, invoke_result_t<F &, iter_reference_t<I>>>;

template <typename F, typename I>
concept indirectly_regular_unary_invocable =
    indirectly_readable<I> && copy_constructible<F> && regular_invocable<F &, __etl::indirect_value_t<I>> &&
    regular_invocable<F &, iter_reference_t<I>> && regular_invocable<F &, iter_common_reference_t<I>> &&
    common_reference_with<invoke_result_t<F &, __etl::indirect_value_t<I>>, invoke_result_t<F &, iter_reference_t<I>>>;

template <typename F, typename I>
concept indirect_unary_predicate =
    indirectly_readable<I> && copy_constructible<F> && predicate<F &, __etl::indirect_value_t<I>> &&
    predicate<F &, iter_reference_t<I>> && predicate<F &, iter_common_reference_t<I>>;

template <typename F, typename I1, typename I2>
concept indirect_binary_predicate = indirectly_readable<I1> && indirectly_readable<I2> && copy_constructible<F> &&
                                    predicate<F &, __etl::indirect_value_t<I1>, __etl::indirect_value_t<I2>> &&
                                    predicate<F &, __etl::indirect_value_t<I1>, iter_reference_t<I2>> &&
                                    predicate<F &, iter_reference_t<I1>, __etl::indirect_value_t<I2>> &&
                                    predicate<F &, iter_reference_t<I1>, iter_reference_t<I2>> &&
                                    predicate<F &, iter_common_reference_t<I1>, iter_common_reference_t<I2>>;

template <typename F, typename I1, typename I2 = I1>
concept indirect_equivalence_relation = indirectly_readable<I1> && indirectly_readable<I2> && copy_constructible<F> &&
                                        equivalence_relation<F &, __etl::indirect_value_t<I1>, __etl::indirect_value_t<I2>> &&
                                        equivalence_relation<F &, __etl::indirect_value_t<I1>, iter_reference_t<I2>> &&
                                        equivalence_relation<F &, iter_reference_t<I1>, __etl::indirect_value_t<I2>> &&
                                        equivalence_relation<F &, iter_reference_t<I1>, iter_reference_t<I2>> &&
                                        equivalence_relation<F &, iter_common_reference_t<I1>, iter_common_reference_t<I2>>;

template <typename F, typename I1, typename I2 = I1>
concept indirect_strict_weak_order = indirectly_readable<I1> && indirectly_readable<I2> && copy_constructible<F> &&
                                     strict_weak_order<F &, __etl::indirect_value_t<I1>, __etl::indirect_value_t<I2>> &&
                                     strict_weak_order<F &, __etl::indirect_value_t<I1>, iter_reference_t<I2>> &&
                                     strict_weak_order<F &, iter_reference_t<I1>, __etl::indirect_value_t<I2>> &&
                                     strict_weak_order<F &, iter_reference_t<I1>, iter_reference_t<I2>> &&
                                     strict_weak_order<F &, iter_common_reference_t<I1>, iter_common_reference_t<I2>>;

template <typename F, typename... Is>
    requires(indirectly_readable<Is> && ...) && invocable<F, iter_reference_t<Is>...>
using indirect_result_t = invoke_result_t<F, iter_reference_t<Is>...>;

// [projected]
template <indirectly_readable I, indirectly_regular_unary_invocable<I> Proj> struct projected {
    using value_type = remove_cvref_t<indirect_result_t<Proj &, I>>;
    // Only for unevaluated operands. Defined, as Clang rejects an undeclared body for a local type
    indirect_result_t<Proj &, I> operator*() const { __builtin_unreachable(); }
    using __projected_iterator = I;
    using __projection = Proj;
};

template <weakly_incrementable I, typename Proj> struct incrementable_traits<projected<I, Proj>> {
    using difference_type = iter_difference_t<I>;
};

// [alg.req]
template <typename In, typename Out>
concept indirectly_movable = indirectly_readable<In> && indirectly_writable<Out, iter_rvalue_reference_t<In>>;

template <typename In, typename Out>
concept indirectly_movable_storable =
    indirectly_movable<In, Out> && indirectly_writable<Out, iter_value_t<In>> && movable<iter_value_t<In>> &&
    constructible_from<iter_value_t<In>, iter_rvalue_reference_t<In>> &&
    assignable_from<iter_value_t<In> &, iter_rvalue_reference_t<In>>;

template <typename In, typename Out>
concept indirectly_copyable = indirectly_readable<In> && indirectly_writable<Out, iter_reference_t<In>>;

template <typename In, typename Out>
concept indirectly_copyable_storable =
    indirectly_copyable<In, Out> && indirectly_writable<Out, iter_value_t<In> &> &&
    indirectly_writable<Out, const iter_value_t<In> &> && indirectly_writable<Out, iter_value_t<In> &&> &&
    indirectly_writable<Out, const iter_value_t<In> &&> && copyable<iter_value_t<In>> &&
    constructible_from<iter_value_t<In>, iter_reference_t<In>> && assignable_from<iter_value_t<In> &, iter_reference_t<In>>;

// [iterator.cust.swap]
namespace __etl::iter_swap_cpo {
template <typename I1, typename I2> void iter_swap(I1, I2) = delete;

template <typename T, typename U>
concept found_by_adl = (class_or_enumeration<T> || class_or_enumeration<U>) &&
                       requires(T &&t, U &&u) { iter_swap(static_cast<T &&>(t), static_cast<U &&>(u)); };

template <typename T, typename U>
concept swappable_references =
    indirectly_readable<T> && indirectly_readable<U> && swappable_with<iter_reference_t<T>, iter_reference_t<U>>;

template <typename X, typename Y>
constexpr iter_value_t<X> iter_exchange_move(X &&x, Y &&y) noexcept(noexcept(iter_value_t<X>(ranges::iter_move(x))) &&
                                                                    noexcept(*x = ranges::iter_move(y))) {
    iter_value_t<X> old_value(ranges::iter_move(x));
    *x = ranges::iter_move(y);
    return old_value;
}

struct function {
    template <typename T, typename U>
        requires found_by_adl<T, U> || swappable_references<T, U> ||
                 (indirectly_movable_storable<T, U> && indirectly_movable_storable<U, T>)
    constexpr void operator()(T &&t, U &&u) const noexcept(nothrow<T, U>()) {
        if constexpr (found_by_adl<T, U>) {
            static_cast<void>(iter_swap(static_cast<T &&>(t), static_cast<U &&>(u)));
        } else if constexpr (swappable_references<T, U>) {
            ranges::swap(*static_cast<T &&>(t), *static_cast<U &&>(u));
        } else {
            *static_cast<T &&>(t) = iter_swap_cpo::iter_exchange_move(u, t);
        }
    }

private:
    template <typename T, typename U> static consteval bool nothrow() {
        if constexpr (found_by_adl<T, U>) {
            return noexcept(iter_swap(std::declval<T>(), std::declval<U>()));
        } else if constexpr (swappable_references<T, U>) {
            return noexcept(ranges::swap(*std::declval<T>(), *std::declval<U>()));
        } else {
            return noexcept(*std::declval<T>() = iter_swap_cpo::iter_exchange_move(std::declval<U &>(), std::declval<T &>()));
        }
    }
};
} // namespace __etl::iter_swap_cpo

namespace ranges {
inline namespace __cpo {
inline constexpr __etl::iter_swap_cpo::function iter_swap{};
} // namespace __cpo
} // namespace ranges

template <typename I1, typename I2 = I1>
concept indirectly_swappable = indirectly_readable<I1> && indirectly_readable<I2> && requires(const I1 i1, const I2 i2) {
    ranges::iter_swap(i1, i1);
    ranges::iter_swap(i2, i2);
    ranges::iter_swap(i1, i2);
    ranges::iter_swap(i2, i1);
};

template <typename I1, typename I2, typename R, typename P1 = identity, typename P2 = identity>
concept indirectly_comparable = indirect_binary_predicate<R, projected<I1, P1>, projected<I2, P2>>;

template <typename I>
concept permutable = forward_iterator<I> && indirectly_movable_storable<I, I> && indirectly_swappable<I, I>;

template <typename I1, typename I2, typename Out, typename R = ranges::less, typename P1 = identity, typename P2 = identity>
concept mergeable = input_iterator<I1> && input_iterator<I2> && weakly_incrementable<Out> && indirectly_copyable<I1, Out> &&
                    indirectly_copyable<I2, Out> && indirect_strict_weak_order<R, projected<I1, P1>, projected<I2, P2>>;

template <typename I, typename R = ranges::less, typename P = identity>
concept sortable = permutable<I> && indirect_strict_weak_order<R, projected<I, P>>;

} // namespace std

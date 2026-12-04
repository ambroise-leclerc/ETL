#pragma once

// Iterator tags, associated types and iterator_traits ([iterator.assoc.types], [iterator.traits])

#include "../concepts"
#include "../cstddef"
#include "../type_traits"

namespace std {

struct input_iterator_tag {};
struct output_iterator_tag {};
struct forward_iterator_tag : public input_iterator_tag {};
struct bidirectional_iterator_tag : public forward_iterator_tag {};
struct random_access_iterator_tag : public bidirectional_iterator_tag {};
struct contiguous_iterator_tag : public random_access_iterator_tag {};

template <typename T> struct iterator_traits;

namespace __etl {
template <typename T> using with_reference = T &;
template <typename T>
concept can_reference = requires { typename with_reference<T>; };
template <typename T>
concept dereferenceable = requires(T &t) {
    { *t } -> can_reference;
};

/// iterator_traits<I> names a specialization generated from the primary template
template <typename I>
concept primary_iterator_traits = requires { typename iterator_traits<I>::__primary_template; } &&
                                  __is_same(typename iterator_traits<I>::__primary_template, iterator_traits<I>);
} // namespace __etl

// [incrementable.traits]
template <typename T> struct incrementable_traits {};
template <typename T>
    requires is_object_v<T>
struct incrementable_traits<T *> {
    using difference_type = ptrdiff_t;
};
template <typename I> struct incrementable_traits<const I> : incrementable_traits<I> {};
template <typename T>
    requires requires { typename T::difference_type; }
struct incrementable_traits<T> {
    using difference_type = typename T::difference_type;
};
template <typename T>
    requires(!requires { typename T::difference_type; }) && requires(const T &a, const T &b) {
        { a - b } -> integral;
    }
struct incrementable_traits<T> {
    using difference_type = make_signed_t<decltype(std::declval<T>() - std::declval<T>())>;
};

namespace __etl {
template <typename I> struct difference_source {
    using type = iterator_traits<I>;
};
template <primary_iterator_traits I> struct difference_source<I> {
    using type = incrementable_traits<I>;
};
} // namespace __etl

template <typename T> using iter_difference_t = typename __etl::difference_source<remove_cvref_t<T>>::type::difference_type;

// [readable.traits]
namespace __etl {
template <typename T> struct readable_value {};
template <typename T>
    requires is_object_v<T>
struct readable_value<T> {
    using value_type = remove_cv_t<T>;
};
template <typename T>
concept has_member_value_type = requires { typename T::value_type; };
template <typename T>
concept has_member_element_type = requires { typename T::element_type; };
} // namespace __etl

template <typename I> struct indirectly_readable_traits {};
template <typename T> struct indirectly_readable_traits<T *> : __etl::readable_value<T> {};
template <typename I>
    requires is_array_v<I>
struct indirectly_readable_traits<I> {
    using value_type = remove_cv_t<remove_extent_t<I>>;
};
template <typename I> struct indirectly_readable_traits<const I> : indirectly_readable_traits<I> {};
template <__etl::has_member_value_type T>
struct indirectly_readable_traits<T> : __etl::readable_value<typename T::value_type> {};
template <__etl::has_member_element_type T>
struct indirectly_readable_traits<T> : __etl::readable_value<typename T::element_type> {};
// Both members: a value type only when they agree
template <__etl::has_member_value_type T>
    requires __etl::has_member_element_type<T>
struct indirectly_readable_traits<T> {};
template <__etl::has_member_value_type T>
    requires __etl::has_member_element_type<T> &&
             same_as<remove_cv_t<typename T::element_type>, remove_cv_t<typename T::value_type>>
struct indirectly_readable_traits<T> : __etl::readable_value<typename T::value_type> {};

namespace __etl {
template <typename I> struct value_source {
    using type = iterator_traits<I>;
};
template <primary_iterator_traits I> struct value_source<I> {
    using type = indirectly_readable_traits<I>;
};
} // namespace __etl

template <typename T> using iter_value_t = typename __etl::value_source<remove_cvref_t<T>>::type::value_type;

template <__etl::dereferenceable T> using iter_reference_t = decltype(*std::declval<T &>());

// [iterator.traits]
namespace __etl {
template <typename I>
concept cpp17_iterator = requires(I it) {
    { *it } -> can_reference;
    { ++it } -> same_as<I &>;
    { *it++ } -> can_reference;
} && copyable<I>;

template <typename I>
concept cpp17_input_iterator = cpp17_iterator<I> && equality_comparable<I> && requires(I it) {
    typename incrementable_traits<I>::difference_type;
    typename indirectly_readable_traits<I>::value_type;
    typename common_reference_t<iter_reference_t<I> &&, typename indirectly_readable_traits<I>::value_type &>;
    typename common_reference_t<decltype(*it++) &&, typename indirectly_readable_traits<I>::value_type &>;
    requires signed_integral<typename incrementable_traits<I>::difference_type>;
};

template <typename I>
concept cpp17_forward_iterator =
    cpp17_input_iterator<I> && constructible_from<I> && is_reference_v<iter_reference_t<I>> &&
    same_as<remove_cvref_t<iter_reference_t<I>>, typename indirectly_readable_traits<I>::value_type> && requires(I it) {
        { it++ } -> convertible_to<const I &>;
        { *it++ } -> same_as<iter_reference_t<I>>;
    };

template <typename I>
concept cpp17_bidirectional_iterator = cpp17_forward_iterator<I> && requires(I it) {
    { --it } -> same_as<I &>;
    { it-- } -> convertible_to<const I &>;
    { *it-- } -> same_as<iter_reference_t<I>>;
};

template <typename I>
concept cpp17_random_access_iterator = cpp17_bidirectional_iterator<I> && totally_ordered<I> &&
                                       requires(I it, typename incrementable_traits<I>::difference_type n) {
                                           { it += n } -> same_as<I &>;
                                           { it -= n } -> same_as<I &>;
                                           { it + n } -> same_as<I>;
                                           { n + it } -> same_as<I>;
                                           { it - n } -> same_as<I>;
                                           { it - it } -> same_as<decltype(n)>;
                                           { it[n] } -> convertible_to<iter_reference_t<I>>;
                                       };

template <typename I>
concept member_iterator_types = requires {
    typename I::difference_type;
    typename I::value_type;
    typename I::reference;
    typename I::iterator_category;
};

template <typename I> struct pointer_member {
    using type = void;
};
template <typename I>
    requires requires { typename I::pointer; }
struct pointer_member<I> {
    using type = typename I::pointer;
};

/// pointer of an input iterator: I::pointer, else the type of operator->, else void
template <typename I> struct deduced_pointer {
    using type = void;
};
template <typename I>
    requires requires(I &i) { i.operator->(); }
struct deduced_pointer<I> {
    using type = decltype(std::declval<I &>().operator->());
};
template <typename I>
    requires requires { typename I::pointer; }
struct deduced_pointer<I> {
    using type = typename I::pointer;
};

template <typename I> struct deduced_reference {
    using type = iter_reference_t<I>;
};
template <typename I>
    requires requires { typename I::reference; }
struct deduced_reference<I> {
    using type = typename I::reference;
};

template <typename I> struct deduced_category {
    using type =
        conditional_t<cpp17_random_access_iterator<I>, random_access_iterator_tag,
                      conditional_t<cpp17_bidirectional_iterator<I>, bidirectional_iterator_tag,
                                    conditional_t<cpp17_forward_iterator<I>, forward_iterator_tag, input_iterator_tag>>>;
};
// conditional_t only names the concepts' results: they are bool, evaluated in any case
template <typename I>
    requires requires { typename I::iterator_category; }
struct deduced_category<I> {
    using type = typename I::iterator_category;
};

template <typename I> struct output_difference {
    using type = void;
};
template <typename I>
    requires requires { typename incrementable_traits<I>::difference_type; }
struct output_difference<I> {
    using type = typename incrementable_traits<I>::difference_type;
};

template <typename I> struct iterator_traits_base {};
template <member_iterator_types I> struct iterator_traits_base<I> {
    using iterator_category = typename I::iterator_category;
    using value_type = typename I::value_type;
    using difference_type = typename I::difference_type;
    using pointer = typename pointer_member<I>::type;
    using reference = typename I::reference;
};
template <typename I>
    requires(!member_iterator_types<I>) && cpp17_input_iterator<I>
struct iterator_traits_base<I> {
    using iterator_category = typename deduced_category<I>::type;
    using value_type = typename indirectly_readable_traits<I>::value_type;
    using difference_type = typename incrementable_traits<I>::difference_type;
    using pointer = typename deduced_pointer<I>::type;
    using reference = typename deduced_reference<I>::type;
};
template <typename I>
    requires(!member_iterator_types<I>) && (!cpp17_input_iterator<I>) && cpp17_iterator<I>
struct iterator_traits_base<I> {
    using iterator_category = output_iterator_tag;
    using value_type = void;
    using difference_type = typename output_difference<I>::type;
    using pointer = void;
    using reference = void;
};
} // namespace __etl

template <typename I> struct iterator_traits : __etl::iterator_traits_base<I> {
    using __primary_template = iterator_traits;
};

template <typename T>
    requires is_object_v<T>
struct iterator_traits<T *> {
    using iterator_concept = contiguous_iterator_tag;
    using iterator_category = random_access_iterator_tag;
    using value_type = remove_cv_t<T>;
    using difference_type = ptrdiff_t;
    using pointer = T *;
    using reference = T &;
};

} // namespace std

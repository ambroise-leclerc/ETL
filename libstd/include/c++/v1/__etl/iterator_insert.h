#pragma once

// Insert iterators ([insert.iterators])

#include "pointer.h"
#include "ranges_access.h"

namespace std {

template <typename Container> class back_insert_iterator {
public:
    using iterator_category = output_iterator_tag;
    using value_type = void;
    using difference_type = ptrdiff_t;
    using pointer = void;
    using reference = void;
    using container_type = Container;

    constexpr explicit back_insert_iterator(Container &x) : container(__builtin_addressof(x)) {}
    constexpr back_insert_iterator &operator=(const typename Container::value_type &value) {
        container->push_back(value);
        return *this;
    }
    constexpr back_insert_iterator &operator=(typename Container::value_type &&value) {
        container->push_back(std::move(value));
        return *this;
    }
    constexpr back_insert_iterator &operator*() { return *this; }
    constexpr back_insert_iterator &operator++() { return *this; }
    constexpr back_insert_iterator operator++(int) { return *this; }

protected:
    Container *container;
};
template <typename Container> [[nodiscard]] constexpr back_insert_iterator<Container> back_inserter(Container &x) {
    return back_insert_iterator<Container>(x);
}

template <typename Container> class front_insert_iterator {
public:
    using iterator_category = output_iterator_tag;
    using value_type = void;
    using difference_type = ptrdiff_t;
    using pointer = void;
    using reference = void;
    using container_type = Container;

    constexpr explicit front_insert_iterator(Container &x) : container(__builtin_addressof(x)) {}
    constexpr front_insert_iterator &operator=(const typename Container::value_type &value) {
        container->push_front(value);
        return *this;
    }
    constexpr front_insert_iterator &operator=(typename Container::value_type &&value) {
        container->push_front(std::move(value));
        return *this;
    }
    constexpr front_insert_iterator &operator*() { return *this; }
    constexpr front_insert_iterator &operator++() { return *this; }
    constexpr front_insert_iterator operator++(int) { return *this; }

protected:
    Container *container;
};
template <typename Container> [[nodiscard]] constexpr front_insert_iterator<Container> front_inserter(Container &x) {
    return front_insert_iterator<Container>(x);
}

template <typename Container> class insert_iterator {
public:
    using iterator_category = output_iterator_tag;
    using value_type = void;
    using difference_type = ptrdiff_t;
    using pointer = void;
    using reference = void;
    using container_type = Container;

    constexpr insert_iterator(Container &x, ranges::iterator_t<Container> i) : container(__builtin_addressof(x)), iter(i) {}
    constexpr insert_iterator &operator=(const typename Container::value_type &value) {
        iter = container->insert(iter, value);
        ++iter;
        return *this;
    }
    constexpr insert_iterator &operator=(typename Container::value_type &&value) {
        iter = container->insert(iter, std::move(value));
        ++iter;
        return *this;
    }
    constexpr insert_iterator &operator*() { return *this; }
    constexpr insert_iterator &operator++() { return *this; }
    constexpr insert_iterator &operator++(int) { return *this; }

protected:
    Container *container;
    ranges::iterator_t<Container> iter;
};
template <typename Container>
[[nodiscard]] constexpr insert_iterator<Container> inserter(Container &x, ranges::iterator_t<Container> i) {
    return insert_iterator<Container>(x, i);
}

} // namespace std

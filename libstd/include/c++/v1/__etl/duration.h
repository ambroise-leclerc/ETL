/// @file __etl/duration.h
/// @brief chrono::duration, time_point, their arithmetic, conversions and literals ([time]).
//
// Embedded Template Library
// Copyright (c) 2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include "../compare"
#include "../cstdint"
#include "../limits"
#include "../ratio"
#include "../type_traits"

namespace std {

namespace chrono {
template <typename Rep, typename Period = ratio<1>> class duration;
template <typename Clock, typename Duration = typename Clock::duration> class time_point;

template <typename Rep> struct treat_as_floating_point : is_floating_point<Rep> {};
template <typename Rep> inline constexpr bool treat_as_floating_point_v = treat_as_floating_point<Rep>::value;

template <typename Rep> struct duration_values {
    static constexpr Rep zero() noexcept { return Rep(0); }
    static constexpr Rep min() noexcept { return numeric_limits<Rep>::lowest(); }
    static constexpr Rep max() noexcept { return numeric_limits<Rep>::max(); }
};
} // namespace chrono

namespace __etl {
template <typename T> inline constexpr bool is_duration_v = false;
template <typename Rep, typename Period> inline constexpr bool is_duration_v<chrono::duration<Rep, Period>> = true;

// Whether ratio_divide<From, To> is representable, without the hard error of ratio_divide
template <typename From, typename To> consteval bool period_quotient_representable() {
    const intmax_t g1 = ratio_gcd(From::num, To::num);
    const intmax_t g2 = ratio_gcd(To::den, From::den);
    return !ratio_checked_mul(From::num / g1, To::den / g2).overflow &&
           !ratio_checked_mul(From::den / g2, To::num / g1).overflow;
}
} // namespace __etl

template <typename Rep1, typename Period1, typename Rep2, typename Period2>
    requires requires { typename common_type<Rep1, Rep2>::type; }
struct common_type<chrono::duration<Rep1, Period1>, chrono::duration<Rep2, Period2>> {
    using type = chrono::duration<typename common_type<Rep1, Rep2>::type,
                                  typename __etl::ratio_PGCD<typename Period1::type, typename Period2::type>::type::type>;
};

template <typename Clock, typename Duration1, typename Duration2>
    requires requires { typename common_type<Duration1, Duration2>::type; }
struct common_type<chrono::time_point<Clock, Duration1>, chrono::time_point<Clock, Duration2>> {
    using type = chrono::time_point<Clock, typename common_type<Duration1, Duration2>::type>;
};

namespace chrono {

template <typename ToDuration, typename Rep, typename Period>
    requires std::__etl::is_duration_v<ToDuration>
constexpr ToDuration duration_cast(const duration<Rep, Period> &d) {
    using CF = ratio_divide<typename duration<Rep, Period>::period, typename ToDuration::period>;
    using ToRep = typename ToDuration::rep;
    using CR = common_type_t<ToRep, Rep, intmax_t>;
    if constexpr (CF::num == 1 && CF::den == 1) {
        return ToDuration(static_cast<ToRep>(d.count()));
    } else if constexpr (CF::den == 1) {
        return ToDuration(static_cast<ToRep>(static_cast<CR>(d.count()) * static_cast<CR>(CF::num)));
    } else if constexpr (CF::num == 1) {
        return ToDuration(static_cast<ToRep>(static_cast<CR>(d.count()) / static_cast<CR>(CF::den)));
    } else {
        return ToDuration(static_cast<ToRep>(static_cast<CR>(d.count()) * static_cast<CR>(CF::num) / static_cast<CR>(CF::den)));
    }
}

template <typename Rep, typename Period> class duration {
    static_assert(!std::__etl::is_duration_v<Rep>, "the representation of a duration cannot be a duration");
    static_assert(std::__etl::is_ratio<Period>::value, "the period of a duration must be a std::ratio");
    static_assert(Period::num > 0, "the period of a duration must be positive");

public:
    using rep = Rep;
    using period = typename Period::type;

    constexpr duration() = default;
    duration(const duration &) = default;
    ~duration() = default;
    duration &operator=(const duration &) = default;

    template <typename Rep2>
        requires is_convertible_v<const Rep2 &, rep> && (treat_as_floating_point_v<rep> || !treat_as_floating_point_v<Rep2>)
    constexpr explicit duration(const Rep2 &r) : ticks_(static_cast<rep>(r)) {}

    template <typename Rep2, typename Period2>
        requires is_convertible_v<const Rep2 &, rep> && (std::__etl::period_quotient_representable<Period2, period>()) &&
                 (treat_as_floating_point_v<rep> ||
                  (ratio_divide<Period2, period>::den == 1 && !treat_as_floating_point_v<Rep2>))
    constexpr duration(const duration<Rep2, Period2> &d) : ticks_(std::chrono::duration_cast<duration>(d).count()) {}

    constexpr rep count() const { return ticks_; }

    constexpr common_type_t<duration> operator+() const { return common_type_t<duration>(*this); }
    constexpr common_type_t<duration> operator-() const { return common_type_t<duration>(-ticks_); }
    constexpr duration &operator++() {
        ++ticks_;
        return *this;
    }
    constexpr duration operator++(int) { return duration(ticks_++); }
    constexpr duration &operator--() {
        --ticks_;
        return *this;
    }
    constexpr duration operator--(int) { return duration(ticks_--); }
    constexpr duration &operator+=(const duration &d) {
        ticks_ += d.count();
        return *this;
    }
    constexpr duration &operator-=(const duration &d) {
        ticks_ -= d.count();
        return *this;
    }
    constexpr duration &operator*=(const rep &r) {
        ticks_ *= r;
        return *this;
    }
    constexpr duration &operator/=(const rep &r) {
        ticks_ /= r;
        return *this;
    }
    constexpr duration &operator%=(const rep &r) {
        ticks_ %= r;
        return *this;
    }
    constexpr duration &operator%=(const duration &d) {
        ticks_ %= d.count();
        return *this;
    }

    static constexpr duration zero() noexcept { return duration(duration_values<rep>::zero()); }
    static constexpr duration min() noexcept { return duration(duration_values<rep>::min()); }
    static constexpr duration max() noexcept { return duration(duration_values<rep>::max()); }

private:
    rep ticks_;
};

template <typename Rep1, typename Period1, typename Rep2, typename Period2>
constexpr common_type_t<duration<Rep1, Period1>, duration<Rep2, Period2>> operator+(const duration<Rep1, Period1> &a,
                                                                                    const duration<Rep2, Period2> &b) {
    using CD = common_type_t<duration<Rep1, Period1>, duration<Rep2, Period2>>;
    return CD(CD(a).count() + CD(b).count());
}
template <typename Rep1, typename Period1, typename Rep2, typename Period2>
constexpr common_type_t<duration<Rep1, Period1>, duration<Rep2, Period2>> operator-(const duration<Rep1, Period1> &a,
                                                                                    const duration<Rep2, Period2> &b) {
    using CD = common_type_t<duration<Rep1, Period1>, duration<Rep2, Period2>>;
    return CD(CD(a).count() - CD(b).count());
}
template <typename Rep1, typename Period, typename Rep2>
    requires is_convertible_v<const Rep2 &, common_type_t<Rep1, Rep2>>
constexpr duration<common_type_t<Rep1, Rep2>, Period> operator*(const duration<Rep1, Period> &d, const Rep2 &s) {
    using CD = duration<common_type_t<Rep1, Rep2>, Period>;
    return CD(CD(d).count() * s);
}
template <typename Rep1, typename Rep2, typename Period>
    requires is_convertible_v<const Rep1 &, common_type_t<Rep1, Rep2>>
constexpr duration<common_type_t<Rep1, Rep2>, Period> operator*(const Rep1 &s, const duration<Rep2, Period> &d) {
    return d * s;
}
template <typename Rep1, typename Period, typename Rep2>
    requires(!std::__etl::is_duration_v<Rep2>) && is_convertible_v<const Rep2 &, common_type_t<Rep1, Rep2>>
constexpr duration<common_type_t<Rep1, Rep2>, Period> operator/(const duration<Rep1, Period> &d, const Rep2 &s) {
    using CD = duration<common_type_t<Rep1, Rep2>, Period>;
    return CD(CD(d).count() / s);
}
template <typename Rep1, typename Period1, typename Rep2, typename Period2>
constexpr common_type_t<Rep1, Rep2> operator/(const duration<Rep1, Period1> &a, const duration<Rep2, Period2> &b) {
    using CD = common_type_t<duration<Rep1, Period1>, duration<Rep2, Period2>>;
    return CD(a).count() / CD(b).count();
}
template <typename Rep1, typename Period, typename Rep2>
    requires(!std::__etl::is_duration_v<Rep2>) && is_convertible_v<const Rep2 &, common_type_t<Rep1, Rep2>>
constexpr duration<common_type_t<Rep1, Rep2>, Period> operator%(const duration<Rep1, Period> &d, const Rep2 &s) {
    using CD = duration<common_type_t<Rep1, Rep2>, Period>;
    return CD(CD(d).count() % s);
}
template <typename Rep1, typename Period1, typename Rep2, typename Period2>
constexpr common_type_t<duration<Rep1, Period1>, duration<Rep2, Period2>> operator%(const duration<Rep1, Period1> &a,
                                                                                    const duration<Rep2, Period2> &b) {
    using CD = common_type_t<duration<Rep1, Period1>, duration<Rep2, Period2>>;
    return CD(CD(a).count() % CD(b).count());
}

template <typename Rep1, typename Period1, typename Rep2, typename Period2>
constexpr bool operator==(const duration<Rep1, Period1> &a, const duration<Rep2, Period2> &b) {
    using CD = common_type_t<duration<Rep1, Period1>, duration<Rep2, Period2>>;
    return CD(a).count() == CD(b).count();
}
template <typename Rep1, typename Period1, typename Rep2, typename Period2>
constexpr bool operator<(const duration<Rep1, Period1> &a, const duration<Rep2, Period2> &b) {
    using CD = common_type_t<duration<Rep1, Period1>, duration<Rep2, Period2>>;
    return CD(a).count() < CD(b).count();
}
template <typename Rep1, typename Period1, typename Rep2, typename Period2>
constexpr bool operator>(const duration<Rep1, Period1> &a, const duration<Rep2, Period2> &b) {
    return b < a;
}
template <typename Rep1, typename Period1, typename Rep2, typename Period2>
constexpr bool operator<=(const duration<Rep1, Period1> &a, const duration<Rep2, Period2> &b) {
    return !(b < a);
}
template <typename Rep1, typename Period1, typename Rep2, typename Period2>
constexpr bool operator>=(const duration<Rep1, Period1> &a, const duration<Rep2, Period2> &b) {
    return !(a < b);
}
template <typename Rep1, typename Period1, typename Rep2, typename Period2>
    requires three_way_comparable<typename common_type_t<duration<Rep1, Period1>, duration<Rep2, Period2>>::rep>
constexpr auto operator<=>(const duration<Rep1, Period1> &a, const duration<Rep2, Period2> &b) {
    using CD = common_type_t<duration<Rep1, Period1>, duration<Rep2, Period2>>;
    return CD(a).count() <=> CD(b).count();
}

} // namespace chrono

namespace __etl {
// duration_cast, except that a count beyond an integral destination gives its nearest bound instead of wrapping
template <typename To, typename Rep, typename Period>
constexpr To saturating_duration_cast(const chrono::duration<Rep, Period> &d) {
    using ToRep = typename To::rep;
    if constexpr (is_integral_v<ToRep> && is_arithmetic_v<Rep>) {
        using CR = common_type_t<ToRep, Rep, intmax_t>;
        CR wide{};
        if constexpr (is_integral_v<Rep>) {
            // As duration_cast, in two parts so that no intermediate product can overflow before the bounds are checked
            using CF = ratio_divide<Period, typename To::period>;
            const CR count = static_cast<CR>(d.count());
            const CR num = static_cast<CR>(CF::num), den = static_cast<CR>(CF::den);
            CR whole{};
            if (__builtin_mul_overflow(count / den, num, &whole) ||
                __builtin_add_overflow(whole, count % den * num / den, &wide)) {
                if constexpr (is_signed_v<CR>) {
                    if (count < 0)
                        return To::min();
                }
                return To::max();
            }
        } else {
            wide = std::chrono::duration_cast<chrono::duration<CR, typename To::period>>(d).count();
        }
        if (wide > static_cast<CR>(numeric_limits<ToRep>::max()))
            return To::max();
        if constexpr (is_signed_v<CR>) {
            if (wide < static_cast<CR>(numeric_limits<ToRep>::min()))
                return To::min();
        }
        return To(static_cast<ToRep>(wide));
    } else {
        return std::chrono::duration_cast<To>(d);
    }
}

// The representable value just below value, for the IEEE binary32 and binary64 formats
template <typename T>
inline constexpr bool has_adjacent_value_v = is_floating_point_v<T> && ((sizeof(T) == 4 && numeric_limits<T>::digits == 24) ||
                                                                        (sizeof(T) == 8 && numeric_limits<T>::digits == 53));
template <typename T> constexpr T next_below(T value) {
    using Bits = conditional_t<sizeof(T) == 4, uint32_t, uint64_t>;
    constexpr Bits sign = static_cast<Bits>(Bits{1} << (sizeof(T) * __CHAR_BIT__ - 1));
    Bits bits = __builtin_bit_cast(Bits, value);
    if (value == T(0))
        bits = static_cast<Bits>(sign | 1U);
    else
        bits = static_cast<Bits>((bits & sign) != 0 ? bits + 1U : bits - 1U);
    return __builtin_bit_cast(T, bits);
}

// Whether every count of the source is a whole number of ticks of the integral destination: nothing to round, and
// comparing the result with the source could overflow
template <typename To, typename Rep, typename Period>
inline constexpr bool is_exact_conversion_v =
    is_integral_v<Rep> && is_integral_v<typename To::rep> && ratio_divide<Period, typename To::period>::den == 1;

// One step down, or up, from a conversion which went past the source: the adjacent value of a floating
// representation, one tick otherwise. An integral count never steps beyond its bounds
template <bool Up, typename To> constexpr To step_duration(const To &d) {
    using ToRep = typename To::rep;
    if constexpr (has_adjacent_value_v<ToRep>) {
        return To(Up ? -next_below(-d.count()) : next_below(d.count()));
    } else {
        if constexpr (is_integral_v<ToRep>) {
            if (d.count() == (Up ? numeric_limits<ToRep>::max() : numeric_limits<ToRep>::min()))
                return d;
        }
        return To(static_cast<ToRep>(Up ? d.count() + ToRep(1) : d.count() - ToRep(1)));
    }
}
} // namespace __etl

namespace chrono {

template <typename To, typename Rep, typename Period>
    requires std::__etl::is_duration_v<To>
constexpr To floor(const duration<Rep, Period> &d) {
    const To result = std::__etl::saturating_duration_cast<To>(d);
    if constexpr (std::__etl::is_exact_conversion_v<To, Rep, Period>)
        return result;
    else
        return result > d ? std::__etl::step_duration<false>(result) : result;
}
template <typename To, typename Rep, typename Period>
    requires std::__etl::is_duration_v<To>
constexpr To ceil(const duration<Rep, Period> &d) {
    const To result = std::__etl::saturating_duration_cast<To>(d);
    if constexpr (std::__etl::is_exact_conversion_v<To, Rep, Period>)
        return result;
    else
        return result < d ? std::__etl::step_duration<true>(result) : result;
}
// To the nearest value, to the even one on a tie
template <typename To, typename Rep, typename Period>
    requires std::__etl::is_duration_v<To> && (!treat_as_floating_point_v<typename To::rep>)
constexpr To round(const duration<Rep, Period> &d) {
    // From the conversion towards zero: it never exceeds the source in magnitude, so that no operation below overflows
    const To near = std::__etl::saturating_duration_cast<To>(d);
    if constexpr (std::__etl::is_exact_conversion_v<To, Rep, Period>) {
        return near;
    } else {
        if (near == d)
            return near;
        const bool up = near < d;
        const To far = up ? std::__etl::step_duration<true>(near) : std::__etl::step_duration<false>(near);
        if (far == near)
            return near; // d is beyond every value of To
        const auto distance = up ? d - near : near - d;
        const auto remaining = To(up ? far - near : near - far) - distance;
        if (distance == remaining)
            return (near.count() & 1) != 0 ? far : near;
        return distance < remaining ? near : far;
    }
}
template <typename Rep, typename Period>
    requires numeric_limits<Rep>::is_signed
constexpr duration<Rep, Period> abs(duration<Rep, Period> d) {
    return d >= duration<Rep, Period>::zero() ? d : duration<Rep, Period>(static_cast<Rep>(-d.count()));
}

// The signed types have at least the bits [time.syn] requires: int has 16 bits on AVR
using nanoseconds = duration<long long, nano>;
using microseconds = duration<long long, micro>;
using milliseconds = duration<long long, milli>;
using seconds = duration<long long>;
using minutes = duration<long, ratio<60>>;
using hours = duration<long, ratio<3600>>;
using days = duration<long, ratio_multiply<ratio<24>, hours::period>>;
using weeks = duration<long, ratio_multiply<ratio<7>, days::period>>;
using years = duration<long, ratio_multiply<ratio<146097, 400>, days::period>>;
using months = duration<long, ratio_divide<years::period, ratio<12>>>;

template <typename Clock, typename Duration> class time_point {
    static_assert(std::__etl::is_duration_v<Duration>, "the second argument of time_point must be a duration");

public:
    using clock = Clock;
    using duration = Duration;
    using rep = typename duration::rep;
    using period = typename duration::period;

    constexpr time_point() : since_(duration::zero()) {}
    constexpr explicit time_point(const duration &d) : since_(d) {}
    template <typename Duration2>
        requires is_convertible_v<Duration2, duration>
    constexpr time_point(const time_point<clock, Duration2> &t) : since_(t.time_since_epoch()) {}

    constexpr duration time_since_epoch() const { return since_; }

    constexpr time_point &operator++() {
        ++since_;
        return *this;
    }
    constexpr time_point operator++(int) { return time_point(since_++); }
    constexpr time_point &operator--() {
        --since_;
        return *this;
    }
    constexpr time_point operator--(int) { return time_point(since_--); }
    constexpr time_point &operator+=(const duration &d) {
        since_ += d;
        return *this;
    }
    constexpr time_point &operator-=(const duration &d) {
        since_ -= d;
        return *this;
    }

    static constexpr time_point min() noexcept { return time_point(duration::min()); }
    static constexpr time_point max() noexcept { return time_point(duration::max()); }

private:
    duration since_;
};

template <typename Clock, typename Duration1, typename Rep2, typename Period2>
constexpr time_point<Clock, common_type_t<Duration1, duration<Rep2, Period2>>> operator+(const time_point<Clock, Duration1> &t,
                                                                                         const duration<Rep2, Period2> &d) {
    return time_point<Clock, common_type_t<Duration1, duration<Rep2, Period2>>>(t.time_since_epoch() + d);
}
template <typename Rep1, typename Period1, typename Clock, typename Duration2>
constexpr time_point<Clock, common_type_t<duration<Rep1, Period1>, Duration2>>
operator+(const duration<Rep1, Period1> &d, const time_point<Clock, Duration2> &t) {
    return t + d;
}
template <typename Clock, typename Duration1, typename Rep2, typename Period2>
constexpr time_point<Clock, common_type_t<Duration1, duration<Rep2, Period2>>> operator-(const time_point<Clock, Duration1> &t,
                                                                                         const duration<Rep2, Period2> &d) {
    return time_point<Clock, common_type_t<Duration1, duration<Rep2, Period2>>>(t.time_since_epoch() - d);
}
template <typename Clock, typename Duration1, typename Duration2>
constexpr common_type_t<Duration1, Duration2> operator-(const time_point<Clock, Duration1> &a,
                                                        const time_point<Clock, Duration2> &b) {
    return a.time_since_epoch() - b.time_since_epoch();
}

template <typename Clock, typename Duration1, typename Duration2>
constexpr bool operator==(const time_point<Clock, Duration1> &a, const time_point<Clock, Duration2> &b) {
    return a.time_since_epoch() == b.time_since_epoch();
}
template <typename Clock, typename Duration1, typename Duration2>
constexpr bool operator<(const time_point<Clock, Duration1> &a, const time_point<Clock, Duration2> &b) {
    return a.time_since_epoch() < b.time_since_epoch();
}
template <typename Clock, typename Duration1, typename Duration2>
constexpr bool operator>(const time_point<Clock, Duration1> &a, const time_point<Clock, Duration2> &b) {
    return b < a;
}
template <typename Clock, typename Duration1, typename Duration2>
constexpr bool operator<=(const time_point<Clock, Duration1> &a, const time_point<Clock, Duration2> &b) {
    return !(b < a);
}
template <typename Clock, typename Duration1, typename Duration2>
constexpr bool operator>=(const time_point<Clock, Duration1> &a, const time_point<Clock, Duration2> &b) {
    return !(a < b);
}
template <typename Clock, typename Duration1, typename Duration2>
    requires three_way_comparable_with<Duration1, Duration2>
constexpr auto operator<=>(const time_point<Clock, Duration1> &a, const time_point<Clock, Duration2> &b) {
    return a.time_since_epoch() <=> b.time_since_epoch();
}

template <typename To, typename Clock, typename Duration>
    requires std::__etl::is_duration_v<To>
constexpr time_point<Clock, To> time_point_cast(const time_point<Clock, Duration> &t) {
    return time_point<Clock, To>(std::chrono::duration_cast<To>(t.time_since_epoch()));
}
template <typename To, typename Clock, typename Duration>
    requires std::__etl::is_duration_v<To>
constexpr time_point<Clock, To> floor(const time_point<Clock, Duration> &t) {
    return time_point<Clock, To>(std::chrono::floor<To>(t.time_since_epoch()));
}
template <typename To, typename Clock, typename Duration>
    requires std::__etl::is_duration_v<To>
constexpr time_point<Clock, To> ceil(const time_point<Clock, Duration> &t) {
    return time_point<Clock, To>(std::chrono::ceil<To>(t.time_since_epoch()));
}
template <typename To, typename Clock, typename Duration>
    requires std::__etl::is_duration_v<To> && (!treat_as_floating_point_v<typename To::rep>)
constexpr time_point<Clock, To> round(const time_point<Clock, Duration> &t) {
    return time_point<Clock, To>(std::chrono::round<To>(t.time_since_epoch()));
}

template <typename T> struct is_clock : false_type {};
template <typename T>
    requires requires {
        typename T::rep;
        typename T::period;
        typename T::duration;
        typename T::time_point;
        T::is_steady;
        T::now();
    }
struct is_clock<T> : true_type {};
template <typename T> inline constexpr bool is_clock_v = is_clock<T>::value;

} // namespace chrono

namespace __etl {
struct literal_value {
    unsigned long long value;
    bool fits;
};

// The value of the integer literal spelled by the characters, with its prefix and digit separators
template <char... Chars> consteval literal_value parse_integer_literal() {
    constexpr char text[] = {Chars..., '\0'};
    unsigned base = 10;
    unsigned first = 0;
    if (text[0] == '0' && text[1] != '\0') {
        if (text[1] == 'x' || text[1] == 'X') {
            base = 16;
            first = 2;
        } else if (text[1] == 'b' || text[1] == 'B') {
            base = 2;
            first = 2;
        } else {
            base = 8;
            first = 1;
        }
    }
    literal_value result{0, true};
    for (unsigned i = first; text[i] != '\0'; ++i) {
        const char c = text[i];
        if (c == '\'')
            continue;
        const unsigned digit = c <= '9' ? static_cast<unsigned>(c - '0') : static_cast<unsigned>((c | 0x20) - 'a' + 10);
        unsigned long long next = 0;
        if (__builtin_mul_overflow(result.value, base, &next) || __builtin_add_overflow(next, digit, &next))
            result.fits = false;
        result.value = next;
    }
    return result;
}

// An integer literal whose duration cannot represent it makes the program ill-formed
template <typename Duration, char... Chars> consteval Duration literal_duration() {
    constexpr literal_value parsed = parse_integer_literal<Chars...>();
    static_assert(parsed.fits && parsed.value <= static_cast<unsigned long long>(numeric_limits<typename Duration::rep>::max()),
                  "the duration literal is not representable");
    return Duration(static_cast<typename Duration::rep>(parsed.value));
}
} // namespace __etl

inline namespace literals {
inline namespace chrono_literals {

template <char... Chars> constexpr chrono::hours operator""h() {
    return std::__etl::literal_duration<chrono::hours, Chars...>();
}
constexpr chrono::duration<long double, ratio<3600>> operator""h(long double value) {
    return chrono::duration<long double, ratio<3600>>(value);
}
template <char... Chars> constexpr chrono::minutes operator""min() {
    return std::__etl::literal_duration<chrono::minutes, Chars...>();
}
constexpr chrono::duration<long double, ratio<60>> operator""min(long double value) {
    return chrono::duration<long double, ratio<60>>(value);
}
template <char... Chars> constexpr chrono::seconds operator""s() {
    return std::__etl::literal_duration<chrono::seconds, Chars...>();
}
constexpr chrono::duration<long double> operator""s(long double value) { return chrono::duration<long double>(value); }
template <char... Chars> constexpr chrono::milliseconds operator""ms() {
    return std::__etl::literal_duration<chrono::milliseconds, Chars...>();
}
constexpr chrono::duration<long double, milli> operator""ms(long double value) {
    return chrono::duration<long double, milli>(value);
}
template <char... Chars> constexpr chrono::microseconds operator""us() {
    return std::__etl::literal_duration<chrono::microseconds, Chars...>();
}
constexpr chrono::duration<long double, micro> operator""us(long double value) {
    return chrono::duration<long double, micro>(value);
}
template <char... Chars> constexpr chrono::nanoseconds operator""ns() {
    return std::__etl::literal_duration<chrono::nanoseconds, Chars...>();
}
constexpr chrono::duration<long double, nano> operator""ns(long double value) {
    return chrono::duration<long double, nano>(value);
}

} // namespace chrono_literals
} // namespace literals

namespace chrono {
using namespace std::literals::chrono_literals;
} // namespace chrono

} // namespace std

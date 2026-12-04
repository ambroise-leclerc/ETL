// <cctype> alone: self-contained, expected macros and namespace declarations.
#include <cctype>

static_assert(__is_same(decltype(std::isalnum), decltype(::isalnum)));
static_assert(__is_same(decltype(std::isalpha), decltype(::isalpha)));
static_assert(__is_same(decltype(std::isblank), decltype(::isblank)));
static_assert(__is_same(decltype(std::iscntrl), decltype(::iscntrl)));
static_assert(__is_same(decltype(std::isdigit), decltype(::isdigit)));
static_assert(__is_same(decltype(std::isgraph), decltype(::isgraph)));
static_assert(__is_same(decltype(std::islower), decltype(::islower)));
static_assert(__is_same(decltype(std::isprint), decltype(::isprint)));
static_assert(__is_same(decltype(std::ispunct), decltype(::ispunct)));
static_assert(__is_same(decltype(std::isspace), decltype(::isspace)));
static_assert(__is_same(decltype(std::isupper), decltype(::isupper)));
static_assert(__is_same(decltype(std::isxdigit), decltype(::isxdigit)));
static_assert(__is_same(decltype(std::tolower), decltype(::tolower)));
static_assert(__is_same(decltype(std::toupper), decltype(::toupper)));

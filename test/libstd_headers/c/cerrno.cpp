// <cerrno> alone: self-contained, expected macros and namespace declarations.
#include <cerrno>

#if !defined(errno) || !defined(EDOM) || !defined(ERANGE) || !defined(EILSEQ)
#error "errno, EDOM, ERANGE and EILSEQ must be macros"
#endif

int provoke() {
    errno = ERANGE;
    return errno;
}

/// @brief Hides the origin of a pointer from the compiler
#pragma once

namespace {

// The objects go through a volatile pointer, for the compiler not to resolve the casts itself
template <typename T> T *opaque(T *pointer) {
    T *volatile hidden = pointer;
    return hidden;
}

} // namespace

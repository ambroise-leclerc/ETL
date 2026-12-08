/// @brief Helpers of the exception suites
#pragma once

namespace {

/// Whether the handler takes the value, and receives what the conversion of the value gives
template <typename Handler, typename Thrown> bool taken(Thrown value, Handler expected) {
    try {
        throw value;
    } catch (Handler received) { return received == expected; } catch (...) {
        return false;
    }
}

template <typename Handler, typename Thrown> bool refused(Thrown value) {
    try {
        throw value;
    } catch (Handler) { return false; } catch (...) {
        return true;
    }
}

} // namespace

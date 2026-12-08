/// @file libstd/src/abi/personality.cpp
/// @brief The personality routine of AVR GCC (setjmp/longjmp scheme)
// The unwinder of libgcc walks the frames which registered themselves, and asks this routine what each one does with
// the exception. The language-specific data area of a function holds a table of its call sites, a table of actions
// (handler type, next action) and a table of types, read backwards from its end.

#include "exception.h"

namespace {

using __etl::abi::ExceptionHeader;

constexpr unsigned char omitted = 0xff; // DW_EH_PE_omit

unsigned int read_unsigned(const unsigned char *&data) {
    unsigned int value = 0;
    unsigned char shift = 0;
    unsigned char byte;
    do {
        byte = *data++;
        value |= static_cast<unsigned int>(byte & 0x7f) << shift;
        shift += 7;
    } while ((byte & 0x80) != 0);
    return value;
}

int read_signed(const unsigned char *&data) {
    unsigned int value = 0;
    unsigned char shift = 0;
    unsigned char byte;
    do {
        byte = *data++;
        value |= static_cast<unsigned int>(byte & 0x7f) << shift;
        shift += 7;
    } while ((byte & 0x80) != 0);
    if (shift < 8 * sizeof(value) && (byte & 0x40) != 0) {
        value |= ~0u << shift;
    }
    return static_cast<int>(value);
}

struct Action {
    bool handler = false; // a handler takes the exception, or it must not leave this call
    bool cleanup = false;
    int switch_value = 0;
    _Unwind_Ptr landing_pad = 0; // zero with handler: terminate
    void *adjusted = nullptr;
};

/// What the function of this context does with the exception, from the call it is in.
Action find_action(const ExceptionHeader &header, _Unwind_Context *context) {
    Action action;
    const unsigned char *data = static_cast<const unsigned char *>(_Unwind_GetLanguageSpecificData(context));
    if (data == nullptr) {
        return action;
    }
    // The "instruction pointer" of this scheme is the index of the call site, plus one
    int before_instruction = 0;
    int call_site = static_cast<int>(_Unwind_GetIPInfo(context, &before_instruction));
    if (before_instruction == 0) {
        --call_site;
    }
    if (call_site < 0) {
        return action;
    }
    if (*data++ != omitted) {
        std::terminate(); // a landing pad base, which AVR GCC does not emit
    }
    const unsigned char type_encoding = *data++;
    const std::type_info *const *types_end = nullptr;
    if (type_encoding != omitted) {
        if (type_encoding != 0) {
            std::terminate(); // only absolute addresses are expected
        }
        const unsigned int offset = read_unsigned(data);
        types_end = reinterpret_cast<const std::type_info *const *>(data + offset);
    }
    ++data; // the encoding of the call site table: always variable length integers
    const unsigned int length = read_unsigned(data);
    const unsigned char *const actions = data + length;
    if (call_site == 0) {
        action.handler = true; // must not throw
        return action;
    }
    unsigned int landing_pad;
    unsigned int first_action;
    do {
        landing_pad = read_unsigned(data);
        first_action = read_unsigned(data);
    } while (--call_site != 0);
    action.landing_pad = landing_pad + 1;
    if (first_action == 0) {
        action.cleanup = true;
        return action;
    }
    const unsigned char *record = actions + first_action - 1;
    for (;;) {
        const int filter = read_signed(record);
        const unsigned char *const link = record;
        const int next = read_signed(record);
        if (filter == 0) {
            action.cleanup = true;
        } else if (filter > 0) {
            // A null type is catch (...). Negative filters are dynamic exception specifications, gone since C++17.
            const std::type_info *const type = types_end[-filter];
            void *object = header.object;
            if (type == nullptr || __etl::abi::catches(*type, *header.type, object)) {
                action.handler = true;
                action.switch_value = filter;
                action.adjusted = object;
                return action;
            }
        }
        if (next == 0) {
            return action;
        }
        record = link + next;
    }
}

_Unwind_Reason_Code install(_Unwind_Context *context, _Unwind_Exception *unwind, int switch_value, _Unwind_Ptr landing_pad) {
    // The data of this scheme are two words of the context of the function: the exception and the switch value. The
    // register numbers of __builtin_eh_return_data_regno do not apply to it, AVR defining none.
    _Unwind_SetGR(context, 0, static_cast<_Unwind_Word>(reinterpret_cast<__UINTPTR_TYPE__>(unwind)));
    _Unwind_SetGR(context, 1, static_cast<_Unwind_Word>(switch_value));
    _Unwind_SetIP(context, landing_pad);
    return _URC_INSTALL_CONTEXT;
}

} // namespace

extern "C" _Unwind_Reason_Code __gxx_personality_sj0(int version, _Unwind_Action phase, _Unwind_Exception_Class,
                                                     _Unwind_Exception *unwind, _Unwind_Context *context) {
    if (version != 1) {
        return _URC_FATAL_PHASE1_ERROR;
    }
    ExceptionHeader &header = __etl::abi::header_of_unwind(unwind);
    if ((phase & _UA_HANDLER_FRAME) != 0) {
        // The frame found by the search phase
        if (header.landing_pad == 0) {
            __cxxabiv1::__cxa_begin_catch(unwind);
            std::terminate();
        }
        return install(context, unwind, header.switch_value, header.landing_pad);
    }
    const Action action = find_action(header, context);
    if ((phase & _UA_SEARCH_PHASE) != 0) {
        if (!action.handler) {
            return _URC_CONTINUE_UNWIND;
        }
        header.switch_value = action.switch_value;
        header.landing_pad = action.landing_pad;
        header.adjusted = action.adjusted;
        return _URC_HANDLER_FOUND;
    }
    return action.cleanup ? install(context, unwind, 0, action.landing_pad) : _URC_CONTINUE_UNWIND;
}

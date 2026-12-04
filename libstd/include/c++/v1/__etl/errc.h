/// @file errc.h
/// @author Ambroise Leclerc
/// @brief std::errc, [system.error.syn]
//
// Copyright (c) 2026, Ambroise Leclerc
//   All rights reserved.
//
//   Redistribution and use in source and binary forms, with or without
//   modification, are permitted provided that the following conditions are met:
//
//   * Redistributions of source code must retain the above copyright
//     notice, this list of conditions and the following disclaimer.
//   * Redistributions in binary form must reproduce the above copyright
//     notice, this list of conditions and the following disclaimer in
//     the documentation and/or other materials provided with the
//     distribution.
//   * Neither the name of the copyright holders nor the names of
//     contributors may be used to endorse or promote products derived
//     from this software without specific prior written permission.
//
//  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS 'AS IS'
//  AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
//  IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
//  ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
//  LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
//  CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
//  SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
//  INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
//  CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
//  ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
//  POSSIBILITY OF SUCH DAMAGE.
#pragma once
#include "../cerrno"

// Each enumerator has the value of its POSIX macro. avr-libc does not define all of them: the missing ones
// get a distinct implementation value.
namespace std {

enum class errc {
#ifdef EAFNOSUPPORT
    address_family_not_supported = EAFNOSUPPORT,
#else
    address_family_not_supported = 0x7F00 + 0,
#endif
#ifdef EADDRINUSE
    address_in_use = EADDRINUSE,
#else
    address_in_use = 0x7F00 + 1,
#endif
#ifdef EADDRNOTAVAIL
    address_not_available = EADDRNOTAVAIL,
#else
    address_not_available = 0x7F00 + 2,
#endif
#ifdef EISCONN
    already_connected = EISCONN,
#else
    already_connected = 0x7F00 + 3,
#endif
#ifdef E2BIG
    argument_list_too_long = E2BIG,
#else
    argument_list_too_long = 0x7F00 + 4,
#endif
#ifdef EDOM
    argument_out_of_domain = EDOM,
#else
    argument_out_of_domain = 0x7F00 + 5,
#endif
#ifdef EFAULT
    bad_address = EFAULT,
#else
    bad_address = 0x7F00 + 6,
#endif
#ifdef EBADF
    bad_file_descriptor = EBADF,
#else
    bad_file_descriptor = 0x7F00 + 7,
#endif
#ifdef EBADMSG
    bad_message = EBADMSG,
#else
    bad_message = 0x7F00 + 8,
#endif
#ifdef EPIPE
    broken_pipe = EPIPE,
#else
    broken_pipe = 0x7F00 + 9,
#endif
#ifdef ECONNABORTED
    connection_aborted = ECONNABORTED,
#else
    connection_aborted = 0x7F00 + 10,
#endif
#ifdef EALREADY
    connection_already_in_progress = EALREADY,
#else
    connection_already_in_progress = 0x7F00 + 11,
#endif
#ifdef ECONNREFUSED
    connection_refused = ECONNREFUSED,
#else
    connection_refused = 0x7F00 + 12,
#endif
#ifdef ECONNRESET
    connection_reset = ECONNRESET,
#else
    connection_reset = 0x7F00 + 13,
#endif
#ifdef EXDEV
    cross_device_link = EXDEV,
#else
    cross_device_link = 0x7F00 + 14,
#endif
#ifdef EDESTADDRREQ
    destination_address_required = EDESTADDRREQ,
#else
    destination_address_required = 0x7F00 + 15,
#endif
#ifdef EBUSY
    device_or_resource_busy = EBUSY,
#else
    device_or_resource_busy = 0x7F00 + 16,
#endif
#ifdef ENOTEMPTY
    directory_not_empty = ENOTEMPTY,
#else
    directory_not_empty = 0x7F00 + 17,
#endif
#ifdef ENOEXEC
    executable_format_error = ENOEXEC,
#else
    executable_format_error = 0x7F00 + 18,
#endif
#ifdef EEXIST
    file_exists = EEXIST,
#else
    file_exists = 0x7F00 + 19,
#endif
#ifdef EFBIG
    file_too_large = EFBIG,
#else
    file_too_large = 0x7F00 + 20,
#endif
#ifdef ENAMETOOLONG
    filename_too_long = ENAMETOOLONG,
#else
    filename_too_long = 0x7F00 + 21,
#endif
#ifdef ENOSYS
    function_not_supported = ENOSYS,
#else
    function_not_supported = 0x7F00 + 22,
#endif
#ifdef EHOSTUNREACH
    host_unreachable = EHOSTUNREACH,
#else
    host_unreachable = 0x7F00 + 23,
#endif
#ifdef EIDRM
    identifier_removed = EIDRM,
#else
    identifier_removed = 0x7F00 + 24,
#endif
#ifdef EILSEQ
    illegal_byte_sequence = EILSEQ,
#else
    illegal_byte_sequence = 0x7F00 + 25,
#endif
#ifdef ENOTTY
    inappropriate_io_control_operation = ENOTTY,
#else
    inappropriate_io_control_operation = 0x7F00 + 26,
#endif
#ifdef EINTR
    interrupted = EINTR,
#else
    interrupted = 0x7F00 + 27,
#endif
#ifdef EINVAL
    invalid_argument = EINVAL,
#else
    invalid_argument = 0x7F00 + 28,
#endif
#ifdef ESPIPE
    invalid_seek = ESPIPE,
#else
    invalid_seek = 0x7F00 + 29,
#endif
#ifdef EIO
    io_error = EIO,
#else
    io_error = 0x7F00 + 30,
#endif
#ifdef EISDIR
    is_a_directory = EISDIR,
#else
    is_a_directory = 0x7F00 + 31,
#endif
#ifdef EMSGSIZE
    message_size = EMSGSIZE,
#else
    message_size = 0x7F00 + 32,
#endif
#ifdef ENETDOWN
    network_down = ENETDOWN,
#else
    network_down = 0x7F00 + 33,
#endif
#ifdef ENETRESET
    network_reset = ENETRESET,
#else
    network_reset = 0x7F00 + 34,
#endif
#ifdef ENETUNREACH
    network_unreachable = ENETUNREACH,
#else
    network_unreachable = 0x7F00 + 35,
#endif
#ifdef ENOBUFS
    no_buffer_space = ENOBUFS,
#else
    no_buffer_space = 0x7F00 + 36,
#endif
#ifdef ECHILD
    no_child_process = ECHILD,
#else
    no_child_process = 0x7F00 + 37,
#endif
#ifdef ENOLINK
    no_link = ENOLINK,
#else
    no_link = 0x7F00 + 38,
#endif
#ifdef ENOLCK
    no_lock_available = ENOLCK,
#else
    no_lock_available = 0x7F00 + 39,
#endif
#ifdef ENODATA
    no_message_available = ENODATA,
#else
    no_message_available = 0x7F00 + 40,
#endif
#ifdef ENOMSG
    no_message = ENOMSG,
#else
    no_message = 0x7F00 + 41,
#endif
#ifdef ENOPROTOOPT
    no_protocol_option = ENOPROTOOPT,
#else
    no_protocol_option = 0x7F00 + 42,
#endif
#ifdef ENOSPC
    no_space_on_device = ENOSPC,
#else
    no_space_on_device = 0x7F00 + 43,
#endif
#ifdef ENOSR
    no_stream_resources = ENOSR,
#else
    no_stream_resources = 0x7F00 + 44,
#endif
#ifdef ENXIO
    no_such_device_or_address = ENXIO,
#else
    no_such_device_or_address = 0x7F00 + 45,
#endif
#ifdef ENODEV
    no_such_device = ENODEV,
#else
    no_such_device = 0x7F00 + 46,
#endif
#ifdef ENOENT
    no_such_file_or_directory = ENOENT,
#else
    no_such_file_or_directory = 0x7F00 + 47,
#endif
#ifdef ESRCH
    no_such_process = ESRCH,
#else
    no_such_process = 0x7F00 + 48,
#endif
#ifdef ENOTDIR
    not_a_directory = ENOTDIR,
#else
    not_a_directory = 0x7F00 + 49,
#endif
#ifdef ENOTSOCK
    not_a_socket = ENOTSOCK,
#else
    not_a_socket = 0x7F00 + 50,
#endif
#ifdef ENOSTR
    not_a_stream = ENOSTR,
#else
    not_a_stream = 0x7F00 + 51,
#endif
#ifdef ENOTCONN
    not_connected = ENOTCONN,
#else
    not_connected = 0x7F00 + 52,
#endif
#ifdef ENOMEM
    not_enough_memory = ENOMEM,
#else
    not_enough_memory = 0x7F00 + 53,
#endif
#ifdef ENOTSUP
    not_supported = ENOTSUP,
#else
    not_supported = 0x7F00 + 54,
#endif
#ifdef ECANCELED
    operation_canceled = ECANCELED,
#else
    operation_canceled = 0x7F00 + 55,
#endif
#ifdef EINPROGRESS
    operation_in_progress = EINPROGRESS,
#else
    operation_in_progress = 0x7F00 + 56,
#endif
#ifdef EPERM
    operation_not_permitted = EPERM,
#else
    operation_not_permitted = 0x7F00 + 57,
#endif
#ifdef EOPNOTSUPP
    operation_not_supported = EOPNOTSUPP,
#else
    operation_not_supported = 0x7F00 + 58,
#endif
#ifdef EWOULDBLOCK
    operation_would_block = EWOULDBLOCK,
#else
    operation_would_block = 0x7F00 + 59,
#endif
#ifdef EOWNERDEAD
    owner_dead = EOWNERDEAD,
#else
    owner_dead = 0x7F00 + 60,
#endif
#ifdef EACCES
    permission_denied = EACCES,
#else
    permission_denied = 0x7F00 + 61,
#endif
#ifdef EPROTO
    protocol_error = EPROTO,
#else
    protocol_error = 0x7F00 + 62,
#endif
#ifdef EPROTONOSUPPORT
    protocol_not_supported = EPROTONOSUPPORT,
#else
    protocol_not_supported = 0x7F00 + 63,
#endif
#ifdef EROFS
    read_only_file_system = EROFS,
#else
    read_only_file_system = 0x7F00 + 64,
#endif
#ifdef EDEADLK
    resource_deadlock_would_occur = EDEADLK,
#else
    resource_deadlock_would_occur = 0x7F00 + 65,
#endif
#ifdef EAGAIN
    resource_unavailable_try_again = EAGAIN,
#else
    resource_unavailable_try_again = 0x7F00 + 66,
#endif
#ifdef ERANGE
    result_out_of_range = ERANGE,
#else
    result_out_of_range = 0x7F00 + 67,
#endif
#ifdef ENOTRECOVERABLE
    state_not_recoverable = ENOTRECOVERABLE,
#else
    state_not_recoverable = 0x7F00 + 68,
#endif
#ifdef ETIME
    stream_timeout = ETIME,
#else
    stream_timeout = 0x7F00 + 69,
#endif
#ifdef ETXTBSY
    text_file_busy = ETXTBSY,
#else
    text_file_busy = 0x7F00 + 70,
#endif
#ifdef ETIMEDOUT
    timed_out = ETIMEDOUT,
#else
    timed_out = 0x7F00 + 71,
#endif
#ifdef ENFILE
    too_many_files_open_in_system = ENFILE,
#else
    too_many_files_open_in_system = 0x7F00 + 72,
#endif
#ifdef EMFILE
    too_many_files_open = EMFILE,
#else
    too_many_files_open = 0x7F00 + 73,
#endif
#ifdef EMLINK
    too_many_links = EMLINK,
#else
    too_many_links = 0x7F00 + 74,
#endif
#ifdef ELOOP
    too_many_symbolic_link_levels = ELOOP,
#else
    too_many_symbolic_link_levels = 0x7F00 + 75,
#endif
#ifdef EOVERFLOW
    value_too_large = EOVERFLOW,
#else
    value_too_large = 0x7F00 + 76,
#endif
#ifdef EPROTOTYPE
    wrong_protocol_type = EPROTOTYPE,
#else
    wrong_protocol_type = 0x7F00 + 77,
#endif
};

} // namespace std

// Copies and clears plain records a word at a time. The small C library for these processors works byte by
// byte, which took a fifth of the 4 kHz tick.

#pragma once

#include <stdint.h>

#include <type_traits>

// Or the compiler turns the loop back into a library call.
#if defined(__GNUC__) && !defined(__clang__)
#define GIMBAL_KEEP_LOOP __attribute__((optimize("no-tree-loop-distribute-patterns")))
#else
#define GIMBAL_KEEP_LOOP
#endif

namespace Gimbal {

template <typename Record>
GIMBAL_KEEP_LOOP void copy_record(Record &to, const Record &from)
{
    static_assert(std::is_trivially_copyable<Record>::value && sizeof(Record) % 4 == 0 && alignof(Record) >= 4, "whole words");
    auto *out = reinterpret_cast<unsigned char *>(&to);
    const auto *in = reinterpret_cast<const unsigned char *>(&from);
    for (uint32_t i = 0; i < sizeof(Record); i += 4) {
        __builtin_memcpy(out + i, in + i, 4);
    }
}

// To the record's default value. That must be all zero.
template <typename Record>
GIMBAL_KEEP_LOOP void clear_record(Record &to)
{
    static_assert(std::is_trivially_copyable<Record>::value && sizeof(Record) % 4 == 0 && alignof(Record) >= 4, "whole words");
    auto *out = reinterpret_cast<unsigned char *>(&to);
    constexpr uint32_t ZERO = 0;
    for (uint32_t i = 0; i < sizeof(Record); i += 4) {
        __builtin_memcpy(out + i, &ZERO, 4);
    }
}

}  // namespace Gimbal

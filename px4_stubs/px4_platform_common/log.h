#pragma once

// Stand-in for PX4's px4_platform_common/log.h: errors go to stderr, debug output is dropped.

#include <cstdio>

#define PX4_ERR(...) \
    do { \
        std::fprintf(stderr, "[PX4] " __VA_ARGS__); \
        std::fputc('\n', stderr); \
    } while (0)
#define PX4_DEBUG(...) \
    do { \
    } while (0)

#pragma once

// Stand-in for PX4's systemlib/mavlink_log.h: the adapter has no MAVLink log.

#define mavlink_log_critical(pub, ...) \
    do { \
        (void)(pub); \
    } while (0)

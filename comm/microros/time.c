#include "FreeRTOS.h"
#include "task.h"

#include <time.h>
#include <sys/time.h>

/* micro-ROS needs a monotonic time source before ROS-time synchronization. */
int clock_gettime(clockid_t clock_id, struct timespec *tp)
{
    TimeOut_t timeout;
    uint64_t ticks;
    uint64_t nanoseconds;
    (void)clock_id;
    if (tp == NULL) {
        return -1;
    }
    vTaskSetTimeOutState(&timeout);
    ticks = ((uint64_t)timeout.xOverflowCount << 32) |
            (uint64_t)timeout.xTimeOnEntering;
    nanoseconds = ticks * (1000000000ULL / configTICK_RATE_HZ);
    tp->tv_sec = (time_t)(nanoseconds / 1000000000ULL);
    tp->tv_nsec = (long)(nanoseconds % 1000000000ULL);
    return 0;
}

/* Newlib's gettimeofday path is used by some ROS dependencies. Before Agent
 * time synchronization it is an uptime clock, matching clock_gettime above. */
int _gettimeofday(struct timeval *tv, void *timezone)
{
    struct timespec now;
    (void)timezone;
    if ((tv == NULL) || (clock_gettime(CLOCK_REALTIME, &now) != 0)) {
        return -1;
    }
    tv->tv_sec = now.tv_sec;
    tv->tv_usec = now.tv_nsec / 1000L;
    return 0;
}

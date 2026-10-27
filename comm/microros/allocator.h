#ifndef AMR_MICROROS_ALLOCATOR_H
#define AMR_MICROROS_ALLOCATOR_H

#include <rcutils/allocator.h>

/** Install an allocator backed by the existing FreeRTOS heap_4. */
bool amr_microros_allocator_install(void);

#endif

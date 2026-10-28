#include "allocator.h"

#include "FreeRTOS.h"

#include <stdint.h>
#include <string.h>

/* Header retains the old size so realloc can copy safely without relying on
 * heap_4 internals or introducing the upstream utility's second heap. */
typedef union {
    size_t size;
    uintptr_t alignment;
} allocation_header_t;

static void *amr_alloc(size_t size, void *state)
{
    allocation_header_t *header;
    (void)state;
    if (size > (SIZE_MAX - sizeof(*header))) {
        return NULL;
    }
    header = pvPortMalloc(sizeof(*header) + size);
    if (header == NULL) {
        return NULL;
    }
    header->size = size;
    return (void *)(header + 1);
}

static void amr_free(void *pointer, void *state)
{
    (void)state;
    if (pointer != NULL) {
        vPortFree(((allocation_header_t *)pointer) - 1);
    }
}

static void *amr_realloc(void *pointer, size_t size, void *state)
{
    allocation_header_t *old_header;
    void *fresh;
    size_t copy_size;

    if (pointer == NULL) {
        return amr_alloc(size, state);
    }
    if (size == 0u) {
        amr_free(pointer, state);
        return NULL;
    }
    old_header = ((allocation_header_t *)pointer) - 1;
    fresh = amr_alloc(size, state);
    if (fresh == NULL) {
        return NULL;
    }
    copy_size = old_header->size < size ? old_header->size : size;
    memcpy(fresh, pointer, copy_size);
    amr_free(pointer, state);
    return fresh;
}

static void *amr_calloc(size_t count, size_t size, void *state)
{
    void *pointer;
    if ((size != 0u) && (count > SIZE_MAX / size)) {
        return NULL;
    }
    pointer = amr_alloc(count * size, state);
    if (pointer != NULL) {
        memset(pointer, 0, count * size);
    }
    return pointer;
}

bool amr_microros_allocator_install(void)
{
    rcutils_allocator_t allocator = rcutils_get_zero_initialized_allocator();
    allocator.allocate = amr_alloc;
    allocator.deallocate = amr_free;
    allocator.reallocate = amr_realloc;
    allocator.zero_allocate = amr_calloc;
    return rcutils_set_default_allocator(&allocator);
}

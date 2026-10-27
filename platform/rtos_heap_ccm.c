#include "FreeRTOS.h"

/* heap_4.c explicitly supports configAPPLICATION_ALLOCATED_HEAP. The heap
 * stores task/queue/ROS CPU data; ETH DMA buffers stay in ordinary SRAM. */
uint8_t ucHeap[configTOTAL_HEAP_SIZE]
    __attribute__((section(".ccmram"), aligned(8)));

#include "ota_nor.h"
#include <string.h>

static bool fail(amr_ota_nor_t *n)
{
    n->spi.select(n->spi.context, false); n->ready = false; return false;
}

static bool transaction(amr_ota_nor_t *n, uint8_t op, uint32_t address,
                         const uint8_t *tx, uint8_t *rx, size_t size, bool addressed)
{
    uint8_t discard;
    n->spi.select(n->spi.context, true);
    if (!n->spi.byte(n->spi.context, op, &discard)) return fail(n);
    if (addressed) {
        for (int shift = 16; shift >= 0; shift -= 8)
            if (!n->spi.byte(n->spi.context, (uint8_t)(address >> shift), &discard)) return fail(n);
    }
    for (size_t i = 0; i < size; ++i) {
        uint8_t byte;
        if (!n->spi.byte(n->spi.context, tx ? tx[i] : 0xFF, &byte)) return fail(n);
        if (rx) rx[i] = byte;
        n->spi.feed(n->spi.context);
    }
    n->spi.select(n->spi.context, false);
    return true;
}

static bool wait_ready(amr_ota_nor_t *n, uint32_t timeout)
{
    uint32_t start = n->spi.millis(n->spi.context);
    do {
        uint8_t status;
        if (!transaction(n, 5, 0, NULL, &status, 1, false)) return false;
        if (!(status & 1u)) return true;
        n->spi.feed(n->spi.context);
    } while ((uint32_t)(n->spi.millis(n->spi.context) - start) < timeout);
    return fail(n);
}

static bool writable(amr_ota_nor_t *n)
{
    uint8_t s1, s2, s3;
    if (!wait_ready(n, 100) ||
        !transaction(n, 5, 0, NULL, &s1, 1, false) ||
        !transaction(n, 0x35, 0, NULL, &s2, 1, false) ||
        !transaction(n, 0x15, 0, NULL, &s3, 1, false)) return false;
    if ((s1 & 0xFCu) || (s2 & 0x41u) || (s3 & 4u)) return fail(n);
    if (!transaction(n, 6, 0, NULL, NULL, 0, false) ||
        !transaction(n, 5, 0, NULL, &s1, 1, false)) return false;
    return (s1 & 2u) ? true : fail(n);
}

bool amr_ota_nor_init(amr_ota_nor_t *n, const amr_ota_spi_t *spi)
{
    if (n) n->ready = false;
    if (!n || !spi || !spi->select || !spi->byte || !spi->millis || !spi->feed) return false;
    n->spi = *spi; n->ready = false;
    n->spi.select(n->spi.context, false);
    uint8_t id[3];
    if (!wait_ready(n, 2000) || !transaction(n, 0x9F, 0, NULL, id, 3, false)) return false;
    if (id[0] != 0xEF || id[1] != 0x40 || id[2] != 0x18) return fail(n);
    n->ready = true;
    return true;
}

static bool range(amr_ota_nor_t *n, uint32_t address, size_t size)
{
    return n && n->ready && size <= UINT32_MAX &&
           amr_ota_range_contains(AMR_OTA_META_A, AMR_OTA_END - AMR_OTA_META_A, address, (uint32_t)size);
}

bool amr_ota_nor_read(void *context, uint32_t address, uint8_t *bytes, size_t size)
{
    amr_ota_nor_t *n = context;
    if (!bytes || size > 256 || !range(n, address, size)) return false;
    if (!wait_ready(n, 100)) return false;
    return transaction(n, 3, address, NULL, bytes, size, true);
}

bool amr_ota_nor_program(void *context, uint32_t address, const uint8_t *bytes, size_t size)
{
    amr_ota_nor_t *n = context; uint8_t check[256];
    if (!bytes || !range(n, address, size) || size > 256 || (address & 255u) + size > 256u) return false;
    if (!amr_ota_nor_read(n, address, check, size)) return false;
    for (size_t i = 0; i < size; ++i) if ((check[i] & bytes[i]) != bytes[i]) return false;
    if (!writable(n) || !transaction(n, 2, address, bytes, NULL, size, true) ||
        !wait_ready(n, 100) || !amr_ota_nor_read(n, address, check, size)) return false;
    return memcmp(bytes, check, size) == 0 ? true : fail(n);
}

bool amr_ota_nor_erase(void *context, uint32_t address)
{
    amr_ota_nor_t *n = context; uint8_t check[256];
    if (!range(n, address, AMR_OTA_SECTOR_SIZE) || (address & (AMR_OTA_SECTOR_SIZE - 1u))) return false;
    if (!writable(n) || !transaction(n, 0x20, address, NULL, NULL, 0, true) || !wait_ready(n, 2000)) return false;
    for (unsigned pos = 0; pos < AMR_OTA_SECTOR_SIZE; pos += sizeof check) {
        if (!amr_ota_nor_read(n, address + pos, check, sizeof check)) return false;
        for (unsigned i = 0; i < sizeof check; ++i) if (check[i] != 0xFF) return fail(n);
        n->spi.feed(n->spi.context);
    }
    return true;
}

amr_ota_io_t amr_ota_nor_io(amr_ota_nor_t *n)
{
    amr_ota_io_t io = {n, amr_ota_nor_read, amr_ota_nor_erase, amr_ota_nor_program};
    return io;
}

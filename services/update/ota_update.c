#include "ota_update.h"
#include <string.h>

static uint32_t get32(const uint8_t *p)
{
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 |
           (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static void put32(uint8_t *p, uint32_t value)
{
    for (unsigned i = 0; i < 4; ++i) p[i] = (uint8_t)(value >> (i * 8));
}

bool amr_ota_range_contains(uint32_t base, uint32_t capacity,
                            uint32_t address, uint32_t length)
{
    return length != 0 && length <= capacity && address >= base &&
           address - base <= capacity - length &&
           base <= UINT32_MAX - (capacity - 1u);
}

uint32_t amr_ota_crc32(const uint8_t *data, size_t length)
{
    return amr_ota_crc32_update(UINT32_MAX, data, length) ^ UINT32_MAX;
}

uint32_t amr_ota_crc32_update(uint32_t crc, const uint8_t *data, size_t length)
{
    for (size_t i = 0; i < length; ++i) {
        crc ^= data[i];
        for (unsigned j = 0; j < 8; ++j)
            crc = (crc >> 1) ^ ((crc & 1u) ? UINT32_C(0xEDB88320) : 0u);
    }
    return crc;
}

bool amr_ota_image_valid(const amr_ota_image_t *image)
{
    return image && image->size >= 512u && image->size <= AMR_OTA_APP_SIZE &&
           image->load_address == AMR_OTA_APP_BASE &&
           image->interface_version == AMR_OTA_INTERFACE;
}

bool amr_ota_image_check(const amr_ota_image_t *image,
                          const uint8_t *bytes, size_t length)
{
    if (!amr_ota_image_valid(image) || !bytes || length != image->size) return false;
    return amr_ota_vectors_valid(image, bytes) && amr_ota_crc32(bytes, length) == image->crc32;
}

bool amr_ota_vectors_valid(const amr_ota_image_t *image, const uint8_t bytes[8])
{
    if (!amr_ota_image_valid(image) || !bytes) return false;
    uint32_t sp = get32(bytes), reset = get32(bytes + 4);
    bool stack_ok = (sp > UINT32_C(0x20000000) && sp <= AMR_OTA_HANDOFF_BASE) ||
                    (sp > UINT32_C(0x10000000) && sp <= UINT32_C(0x10010000));
    return stack_ok && (sp & 7u) == 0 && (reset & 1u) != 0 &&
           amr_ota_range_contains(AMR_OTA_APP_BASE, image->size, reset & ~1u, 2u);
}

amr_ota_rc_t amr_ota_header_decode(const uint8_t p[AMR_OTA_HEADER_SIZE], bool lab, amr_ota_image_t *out)
{
    if (!p || !out) return AMR_OTA_INVALID;
    if (memcmp(p, "AMR1", 4) || get32(p + 4) != UINT32_C(0x00400001) ||
        get32(p + 8) != AMR_OTA_BOARD_CLASS || get32(p + 12) != AMR_OTA_BOOT_ABI ||
        get32(p + 36) != 1u || amr_ota_crc32(p, 60) != get32(p + 60))
        return AMR_OTA_INVALID;
    for (unsigned i = 40; i < 60; ++i) if (p[i]) return AMR_OTA_INVALID;
    amr_ota_image_t image = {get32(p + 24), get32(p + 28), get32(p + 32),
                            get32(p + 16), get32(p + 20)};
    if (!amr_ota_image_valid(&image)) return AMR_OTA_INVALID;
    if (!lab) return AMR_OTA_AUTH_REQUIRED;
    *out = image;
    return AMR_OTA_OK;
}

static bool same(const amr_ota_image_t *a, const amr_ota_image_t *b)
{
    return a->size == b->size && a->crc32 == b->crc32 && a->version == b->version &&
           a->interface_version == b->interface_version && a->load_address == b->load_address;
}

static bool absent(const amr_ota_image_t *image)
{
    const amr_ota_image_t zero = {0};
    return same(image, &zero);
}

static bool metadata_valid(const amr_ota_metadata_t *m)
{
    if (!m || !amr_ota_image_valid(&m->active) ||
        m->state < AMR_OTA_CONFIRMED || m->state > AMR_OTA_RESTORING ||
        m->trial_attempts > 1u || (m->state != AMR_OTA_TRIAL && m->trial_attempts)) return false;
    if (m->state == AMR_OTA_CONFIRMED)
        return absent(&m->candidate) && (absent(&m->rollback) || amr_ota_image_valid(&m->rollback));
    if (!amr_ota_image_valid(&m->candidate)) return false;
    if (m->state == AMR_OTA_STAGED) return absent(&m->rollback);
    return amr_ota_image_valid(&m->rollback) && same(&m->rollback, &m->active);
}

static void image_encode(uint8_t *p, const amr_ota_image_t *image)
{
    put32(p, image->size); put32(p + 4, image->crc32); put32(p + 8, image->version);
    put32(p + 12, image->interface_version); put32(p + 16, image->load_address);
}

static amr_ota_image_t image_decode(const uint8_t *p)
{
    amr_ota_image_t image = {get32(p), get32(p + 4), get32(p + 8), get32(p + 12), get32(p + 16)};
    return image;
}

amr_ota_rc_t amr_ota_metadata_encode(const amr_ota_metadata_t *m, uint8_t p[AMR_OTA_RECORD_SIZE])
{
    if (!p || !metadata_valid(m)) return AMR_OTA_INVALID;
    memset(p, 0, AMR_OTA_RECORD_SIZE);
    memcpy(p, "OTAM", 4); put32(p + 4, UINT32_C(0x00800001));
    put32(p + 8, m->generation); put32(p + 12, (uint32_t)m->state);
    put32(p + 16, m->trial_attempts);
    image_encode(p + 20, &m->active); image_encode(p + 40, &m->candidate);
    image_encode(p + 60, &m->rollback);
    put32(p + 120, amr_ota_crc32(p, 120)); memcpy(p + 124, "CMIT", 4);
    return AMR_OTA_OK;
}

amr_ota_rc_t amr_ota_metadata_decode(const uint8_t p[AMR_OTA_RECORD_SIZE], amr_ota_metadata_t *out)
{
    if (!p || !out) return AMR_OTA_INVALID;
    if (memcmp(p, "OTAM", 4) || get32(p + 4) != UINT32_C(0x00800001) ||
        get32(p + 12) < AMR_OTA_CONFIRMED || get32(p + 12) > AMR_OTA_RESTORING ||
        memcmp(p + 124, "CMIT", 4) || get32(p + 120) != amr_ota_crc32(p, 120)) return AMR_OTA_CORRUPT;
    for (unsigned i = 80; i < 120; ++i) if (p[i]) return AMR_OTA_CORRUPT;
    amr_ota_metadata_t m = {get32(p + 8), (amr_ota_state_t)get32(p + 12), get32(p + 16),
        image_decode(p + 20), image_decode(p + 40), image_decode(p + 60)};
    if (!metadata_valid(&m)) return AMR_OTA_CORRUPT;
    *out = m;
    return AMR_OTA_OK;
}

static uint32_t slot_address(unsigned slot)
{
    return slot ? AMR_OTA_META_B : AMR_OTA_META_A;
}

amr_ota_rc_t amr_ota_metadata_load(const amr_ota_io_t *io, amr_ota_metadata_t *out, unsigned *slot)
{
    uint8_t bytes[2][AMR_OTA_RECORD_SIZE];
    amr_ota_metadata_t m[2]; bool valid[2], blank = true;
    if (!io || !io->read || !out || !slot) return AMR_OTA_INVALID;
    for (unsigned i = 0; i < 2; ++i) {
        if (!io->read(io->context, slot_address(i), bytes[i], sizeof bytes[i])) return AMR_OTA_IO_ERROR;
        valid[i] = amr_ota_metadata_decode(bytes[i], &m[i]) == AMR_OTA_OK;
        for (unsigned j = 0; j < sizeof bytes[i]; ++j) if (bytes[i][j] != 0xFFu) blank = false;
    }
    if (!valid[0] && !valid[1]) return blank ? AMR_OTA_EMPTY : AMR_OTA_CORRUPT;
    unsigned chosen = valid[0] ? 0u : 1u;
    if (valid[0] && valid[1]) {
        uint32_t delta = m[1].generation - m[0].generation;
        if (delta == UINT32_C(0x80000000) ||
            (delta == 0 && memcmp(bytes[0], bytes[1], sizeof bytes[0]))) return AMR_OTA_CONFLICT;
        if (delta != 0 && delta < UINT32_C(0x80000000)) chosen = 1;
    }
    *out = m[chosen]; *slot = chosen;
    return AMR_OTA_OK;
}

amr_ota_rc_t amr_ota_metadata_store(const amr_ota_io_t *io, const amr_ota_metadata_t *m)
{
    amr_ota_metadata_t current; unsigned latest = 1;
    uint8_t bytes[AMR_OTA_RECORD_SIZE], verify[AMR_OTA_RECORD_SIZE];
    if (!io || !io->erase_sector || !io->program || !metadata_valid(m)) return AMR_OTA_INVALID;
    amr_ota_rc_t rc = amr_ota_metadata_load(io, &current, &latest);
    if (rc != AMR_OTA_OK && rc != AMR_OTA_EMPTY) return rc;
    amr_ota_metadata_t next = *m;
    next.generation = rc == AMR_OTA_EMPTY ? 0u : current.generation + 1u;
    (void)amr_ota_metadata_encode(&next, bytes);
    uint32_t address = slot_address(latest ^ 1u);
    if (!io->erase_sector(io->context, address) ||
        !io->program(io->context, address, bytes, 124) ||
        !io->read(io->context, address, verify, 124)) return AMR_OTA_IO_ERROR;
    if (memcmp(bytes, verify, 124)) return AMR_OTA_CORRUPT;
    if (!io->program(io->context, address + 124u, bytes + 124, 4) ||
        !io->read(io->context, address, verify, sizeof verify)) return AMR_OTA_IO_ERROR;
    if (memcmp(bytes, verify, sizeof verify)) return AMR_OTA_CORRUPT;
    return amr_ota_metadata_decode(verify, &current);
}

amr_ota_rc_t amr_ota_stage(const amr_ota_metadata_t *in,
                          const amr_ota_image_t *candidate, amr_ota_metadata_t *out)
{
    if (!out || !metadata_valid(in) || in->state != AMR_OTA_CONFIRMED ||
        !amr_ota_image_valid(candidate)) return AMR_OTA_INVALID;
    amr_ota_metadata_t next = *in;
    next.candidate = *candidate; memset(&next.rollback, 0, sizeof next.rollback);
    next.state = AMR_OTA_STAGED; *out = next;
    return AMR_OTA_OK;
}

amr_ota_rc_t amr_ota_transition(const amr_ota_metadata_t *in,
                               amr_ota_event_t event, amr_ota_metadata_t *out)
{
    if (!out || !metadata_valid(in)) return AMR_OTA_INVALID;
    amr_ota_metadata_t next = *in;
    switch (event) {
    case AMR_OTA_BACKUP_VERIFIED:
        if (in->state != AMR_OTA_STAGED) return AMR_OTA_INVALID;
        next.rollback = in->active; next.state = AMR_OTA_BACKUP_READY; break;
    case AMR_OTA_BEGIN_INSTALL:
        if (in->state != AMR_OTA_BACKUP_READY) return AMR_OTA_INVALID;
        next.state = AMR_OTA_INSTALLING; break;
    case AMR_OTA_INSTALL_VERIFIED:
        if (in->state != AMR_OTA_INSTALLING) return AMR_OTA_INVALID;
        next.state = AMR_OTA_TRIAL; break;
    case AMR_OTA_TRY_ONCE:
        if (in->state != AMR_OTA_TRIAL || in->trial_attempts) return AMR_OTA_INVALID;
        next.trial_attempts = 1; break;
    case AMR_OTA_CONFIRM:
        if (in->state != AMR_OTA_TRIAL || in->trial_attempts != 1) return AMR_OTA_INVALID;
        next.active = in->candidate; next.state = AMR_OTA_CONFIRMED;
        next.trial_attempts = 0; memset(&next.candidate, 0, sizeof next.candidate); break;
    case AMR_OTA_REQUEST_RESTORE:
        if (in->state != AMR_OTA_BACKUP_READY && in->state != AMR_OTA_INSTALLING &&
            in->state != AMR_OTA_TRIAL) return AMR_OTA_INVALID;
        next.state = AMR_OTA_RESTORING; next.trial_attempts = 0; break;
    case AMR_OTA_RESTORE_VERIFIED:
        if (in->state != AMR_OTA_RESTORING) return AMR_OTA_INVALID;
        next.state = AMR_OTA_CONFIRMED;
        memset(&next.candidate, 0, sizeof next.candidate); break;
    default: return AMR_OTA_INVALID;
    }
    *out = next;
    return AMR_OTA_OK;
}

amr_ota_plan_t amr_ota_plan(const amr_ota_metadata_t *m,
                           bool internal_ok, bool candidate_ok, bool rollback_ok)
{
    if (!metadata_valid(m)) return AMR_OTA_MAINTENANCE;
    switch (m->state) {
    case AMR_OTA_CONFIRMED: return internal_ok ? AMR_OTA_BOOT_ACTIVE : AMR_OTA_MAINTENANCE;
    case AMR_OTA_STAGED:
        if (!internal_ok) return AMR_OTA_MAINTENANCE;
        return candidate_ok ? AMR_OTA_MAKE_BACKUP : AMR_OTA_BOOT_ACTIVE;
    case AMR_OTA_BACKUP_READY: case AMR_OTA_INSTALLING:
        if (!rollback_ok) return AMR_OTA_MAINTENANCE;
        return candidate_ok ? AMR_OTA_INSTALL : AMR_OTA_RESTORE;
    case AMR_OTA_TRIAL:
        if (!rollback_ok) return AMR_OTA_MAINTENANCE;
        return internal_ok && m->trial_attempts == 0 ? AMR_OTA_BOOT_TRIAL : AMR_OTA_RESTORE;
    case AMR_OTA_RESTORING: return rollback_ok ? AMR_OTA_RESTORE : AMR_OTA_MAINTENANCE;
    default: return AMR_OTA_MAINTENANCE;
    }
}

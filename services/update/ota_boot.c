#include "ota_boot.h"
#include <string.h>

static bool io_valid(const amr_ota_boot_io_t *io)
{
    return io && io->nor.read && io->nor.program && io->nor.erase_sector &&
           io->app_read && io->app_erase && io->app_program && io->feed;
}

static bool same_image(const amr_ota_image_t *a, const amr_ota_image_t *b)
{
    return a->size == b->size && a->crc32 == b->crc32 && a->version == b->version &&
           a->load_address == b->load_address && a->interface_version == b->interface_version;
}

static bool read_source(const amr_ota_boot_io_t *io, bool internal, uint32_t address,
                        uint8_t *buffer, size_t size)
{
    return internal ? io->app_read(io->context, address, buffer, size) :
                      io->nor.read(io->nor.context, address, buffer, size);
}

static amr_ota_rc_t verify(const amr_ota_boot_io_t *io, const amr_ota_image_t *image,
                           bool internal, uint32_t address)
{
    uint8_t buffer[256]; uint32_t crc = UINT32_MAX;
    if (!amr_ota_image_valid(image)) return AMR_OTA_CORRUPT;
    for (uint32_t pos = 0; pos < image->size;) {
        uint32_t size = image->size - pos;
        if (size > sizeof buffer) size = sizeof buffer;
        if (!read_source(io, internal, address + pos, buffer, size)) return AMR_OTA_IO_ERROR;
        if (pos == 0 && !amr_ota_vectors_valid(image, buffer)) return AMR_OTA_CORRUPT;
        crc = amr_ota_crc32_update(crc, buffer, size);
        pos += size; io->feed(io->context);
    }
    return (crc ^ UINT32_MAX) == image->crc32 ? AMR_OTA_OK : AMR_OTA_CORRUPT;
}

static amr_ota_rc_t candidate(const amr_ota_boot_io_t *io, bool lab, amr_ota_image_t *image)
{
    uint8_t header[64];
    if (!io->nor.read(io->nor.context, AMR_OTA_CANDIDATE, header, sizeof header)) return AMR_OTA_IO_ERROR;
    amr_ota_rc_t rc = amr_ota_header_decode(header, lab, image);
    return rc == AMR_OTA_OK ? verify(io, image, false, AMR_OTA_CANDIDATE + 64u) : rc;
}

static amr_ota_rc_t transition(const amr_ota_boot_io_t *io,
                              const amr_ota_metadata_t *m, amr_ota_event_t event)
{
    amr_ota_metadata_t next;
    amr_ota_rc_t rc = amr_ota_transition(m, event, &next);
    return rc == AMR_OTA_OK ? amr_ota_metadata_store(&io->nor, &next) : rc;
}

static amr_ota_rc_t backup(const amr_ota_boot_io_t *io, const amr_ota_image_t *image)
{
    uint8_t buffer[256];
    for (uint32_t pos = 0; pos < image->size; pos += AMR_OTA_SECTOR_SIZE) {
        if (!io->nor.erase_sector(io->nor.context, AMR_OTA_ROLLBACK + pos)) return AMR_OTA_IO_ERROR;
        io->feed(io->context);
    }
    for (uint32_t pos = 0; pos < image->size;) {
        uint32_t size = image->size - pos;
        if (size > sizeof buffer) size = sizeof buffer;
        if (!io->app_read(io->context, AMR_OTA_APP_BASE + pos, buffer, size) ||
            !io->nor.program(io->nor.context, AMR_OTA_ROLLBACK + pos, buffer, size)) return AMR_OTA_IO_ERROR;
        pos += size; io->feed(io->context);
    }
    return verify(io, image, false, AMR_OTA_ROLLBACK);
}

static amr_ota_rc_t install(const amr_ota_boot_io_t *io, const amr_ota_image_t *image, uint32_t source)
{
    uint8_t buffer[256];
    if (!io->app_erase(io->context)) return AMR_OTA_IO_ERROR;
    for (uint32_t pos = 0; pos < image->size;) {
        uint32_t size = image->size - pos;
        if (size > sizeof buffer) size = sizeof buffer;
        if (!io->nor.read(io->nor.context, source + pos, buffer, size) ||
            !io->app_program(io->context, AMR_OTA_APP_BASE + pos, buffer, size)) return AMR_OTA_IO_ERROR;
        pos += size; io->feed(io->context);
    }
    return verify(io, image, true, AMR_OTA_APP_BASE);
}

amr_ota_boot_result_t amr_ota_boot_run(const amr_ota_boot_io_t *io, bool lab)
{
    amr_ota_boot_result_t result = {AMR_OTA_MAINTENANCE, AMR_OTA_INVALID, 0};
    if (!io_valid(io)) return result;
    for (unsigned iteration = 0; iteration < 8; ++iteration) {
        amr_ota_metadata_t m; unsigned slot;
        result.error = amr_ota_metadata_load(&io->nor, &m, &slot);
        if (result.error != AMR_OTA_OK) return result;
        result.state = m.state;
        bool trial = m.state == AMR_OTA_TRIAL;
        amr_ota_rc_t active_rc = verify(io, trial ? &m.candidate : &m.active, true, AMR_OTA_APP_BASE);
        if (active_rc == AMR_OTA_IO_ERROR) { result.error = active_rc; return result; }
        amr_ota_rc_t candidate_rc = AMR_OTA_CORRUPT, rollback_rc = AMR_OTA_CORRUPT;
        if (m.state != AMR_OTA_CONFIRMED) {
            amr_ota_image_t image;
            candidate_rc = candidate(io, lab, &image);
            if (candidate_rc == AMR_OTA_OK && !same_image(&image, &m.candidate)) candidate_rc = AMR_OTA_CORRUPT;
            if (m.state != AMR_OTA_STAGED) rollback_rc = verify(io, &m.rollback, false, AMR_OTA_ROLLBACK);
        }
        if (candidate_rc == AMR_OTA_IO_ERROR || rollback_rc == AMR_OTA_IO_ERROR) {
            result.error = AMR_OTA_IO_ERROR; return result;
        }
        amr_ota_plan_t plan = amr_ota_plan(&m,
            active_rc == AMR_OTA_OK && (!trial || candidate_rc == AMR_OTA_OK),
            candidate_rc == AMR_OTA_OK, rollback_rc == AMR_OTA_OK);
        amr_ota_rc_t rc = AMR_OTA_OK;
        switch (plan) {
        case AMR_OTA_BOOT_ACTIVE:
            result.action = plan; result.error = AMR_OTA_OK; return result;
        case AMR_OTA_BOOT_TRIAL:
            rc = transition(io, &m, AMR_OTA_TRY_ONCE);
            if (rc == AMR_OTA_OK) { result.action = plan; result.error = rc; return result; }
            break;
        case AMR_OTA_MAKE_BACKUP:
            rc = backup(io, &m.active);
            if (rc == AMR_OTA_OK) rc = transition(io, &m, AMR_OTA_BACKUP_VERIFIED);
            break;
        case AMR_OTA_INSTALL:
            if (m.state == AMR_OTA_BACKUP_READY) rc = transition(io, &m, AMR_OTA_BEGIN_INSTALL);
            else {
                rc = install(io, &m.candidate, AMR_OTA_CANDIDATE + 64u);
                if (rc == AMR_OTA_OK) rc = transition(io, &m, AMR_OTA_INSTALL_VERIFIED);
            }
            break;
        case AMR_OTA_RESTORE:
            if (m.state != AMR_OTA_RESTORING) rc = transition(io, &m, AMR_OTA_REQUEST_RESTORE);
            else {
                rc = install(io, &m.rollback, AMR_OTA_ROLLBACK);
                if (rc == AMR_OTA_OK) rc = transition(io, &m, AMR_OTA_RESTORE_VERIFIED);
            }
            break;
        default: result.error = AMR_OTA_CORRUPT; return result;
        }
        if (rc != AMR_OTA_OK) { result.error = rc; return result; }
    }
    result.error = AMR_OTA_CONFLICT;
    return result;
}

amr_ota_rc_t amr_ota_boot_initialize(const amr_ota_boot_io_t *io, const amr_ota_image_t *baseline)
{
    if (!io_valid(io)) return AMR_OTA_INVALID;
    amr_ota_metadata_t m; unsigned slot;
    amr_ota_rc_t rc = amr_ota_metadata_load(&io->nor, &m, &slot);
    if (rc != AMR_OTA_EMPTY) return rc == AMR_OTA_OK ? AMR_OTA_CONFLICT : rc;
    rc = verify(io, baseline, true, AMR_OTA_APP_BASE);
    if (rc != AMR_OTA_OK) return rc;
    memset(&m, 0, sizeof m); m.state = AMR_OTA_CONFIRMED; m.active = *baseline;
    return amr_ota_metadata_store(&io->nor, &m);
}

amr_ota_rc_t amr_ota_boot_stage(const amr_ota_boot_io_t *io, bool lab)
{
    if (!io_valid(io)) return AMR_OTA_INVALID;
    amr_ota_metadata_t m, next; amr_ota_image_t image; unsigned slot;
    amr_ota_rc_t rc = amr_ota_metadata_load(&io->nor, &m, &slot);
    if (rc != AMR_OTA_OK) return rc;
    if (m.state != AMR_OTA_CONFIRMED) return AMR_OTA_INVALID;
    rc = verify(io, &m.active, true, AMR_OTA_APP_BASE);
    if (rc == AMR_OTA_OK) rc = candidate(io, lab, &image);
    if (rc == AMR_OTA_OK) rc = amr_ota_stage(&m, &image, &next);
    return rc == AMR_OTA_OK ? amr_ota_metadata_store(&io->nor, &next) : rc;
}

amr_ota_rc_t amr_ota_boot_confirm(const amr_ota_boot_io_t *io)
{
    if (!io_valid(io)) return AMR_OTA_INVALID;
    amr_ota_metadata_t m; unsigned slot;
    amr_ota_rc_t rc = amr_ota_metadata_load(&io->nor, &m, &slot);
    if (rc != AMR_OTA_OK) return rc;
    if (m.state != AMR_OTA_TRIAL || m.trial_attempts != 1) return AMR_OTA_INVALID;
    rc = verify(io, &m.candidate, true, AMR_OTA_APP_BASE);
    return rc == AMR_OTA_OK ? transition(io, &m, AMR_OTA_CONFIRM) : rc;
}

amr_ota_rc_t amr_ota_boot_accept_request(const amr_ota_boot_io_t *io,
    const amr_ota_handoff_t *h,const amr_ota_confirm_request_t *request,bool software,bool lab)
{
    if(!io_valid(io))return AMR_OTA_INVALID;
    amr_ota_metadata_t m;unsigned slot;amr_ota_image_t image;
    amr_ota_rc_t rc=amr_ota_metadata_load(&io->nor,&m,&slot);
    if(rc!=AMR_OTA_OK)return rc;
    if(!amr_ota_request_matches(h,request,&m,software))return AMR_OTA_INVALID;
    rc=candidate(io,lab,&image);
    if(rc!=AMR_OTA_OK)return rc;
    if(!same_image(&image,&m.candidate))return AMR_OTA_INVALID;
    return amr_ota_boot_confirm(io);
}

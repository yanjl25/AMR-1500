#include "ota_update.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#include <io.h>
#include <fcntl.h>
#include <sys/stat.h>
#endif

static unsigned checks;
#define CHECK(x) do { ++checks; if (!(x)) { \
    fprintf(stderr, "line %d: %s\n", __LINE__, #x); exit(1); } } while (0)

typedef struct {
    uint8_t bytes[2 * AMR_OTA_SECTOR_SIZE];
    long budget;
    bool read_error, corrupt_write;
    unsigned reads, fail_read_call;
} nor_t;

static bool offset(uint32_t address, size_t length, size_t *out)
{
    CHECK(length <= UINT32_MAX);
    CHECK(amr_ota_range_contains(AMR_OTA_META_A, 2u * AMR_OTA_SECTOR_SIZE,
                                 address, (uint32_t)length));
    *out = address - AMR_OTA_META_A;
    return true;
}

static bool read_nor(void *ctx, uint32_t address, uint8_t *out, size_t length)
{
    nor_t *n = ctx; size_t pos;
    (void)offset(address, length, &pos);
    ++n->reads;
    if (n->read_error || (n->fail_read_call && n->reads == n->fail_read_call)) return false;
    memcpy(out, n->bytes + pos, length); return true;
}

static bool consume(nor_t *n)
{
    if (n->budget == 0) return false;
    if (n->budget > 0) --n->budget;
    return true;
}

static bool erase_nor(void *ctx, uint32_t address)
{
    nor_t *n = ctx; size_t pos;
    CHECK(address == AMR_OTA_META_A || address == AMR_OTA_META_B);
    (void)offset(address, AMR_OTA_SECTOR_SIZE, &pos);
    for (size_t i = 0; i < AMR_OTA_SECTOR_SIZE; ++i) {
        if (!consume(n)) return false;
        n->bytes[pos + i] = 0xFF;
    }
    return true;
}

static bool program_nor(void *ctx, uint32_t address, const uint8_t *in, size_t length)
{
    nor_t *n = ctx; size_t pos;
    (void)offset(address, length, &pos);
    CHECK((address & 255u) + length <= 256u);
    for (size_t i = 0; i < length; ++i) {
        if (!consume(n)) return false;
        CHECK((n->bytes[pos + i] & in[i]) == in[i]);
        n->bytes[pos + i] &= in[i];
    }
    if (n->corrupt_write) n->bytes[pos] ^= 1;
    return true;
}

static amr_ota_io_t io_for(nor_t *n)
{
    amr_ota_io_t io = {n, read_nor, erase_nor, program_nor}; return io;
}

static amr_ota_image_t image(unsigned version)
{
    amr_ota_image_t value = {512, version * 77u, version, AMR_OTA_INTERFACE, AMR_OTA_APP_BASE};
    return value;
}

static amr_ota_metadata_t initial(void)
{
    amr_ota_metadata_t m = {0}; m.state = AMR_OTA_CONFIRMED; m.active = image(1); return m;
}

static void put32(uint8_t *p, uint32_t value)
{
    for (unsigned i = 0; i < 4; ++i) p[i] = (uint8_t)(value >> (i * 8));
}

static void test_images(void)
{
    CHECK(amr_ota_crc32((const uint8_t *)"123456789", 9) == UINT32_C(0xCBF43926));
    CHECK(amr_ota_crc32(NULL, 0) == 0);
    CHECK(amr_ota_range_contains(AMR_OTA_APP_BASE, AMR_OTA_APP_SIZE, AMR_OTA_APP_BASE, AMR_OTA_APP_SIZE));
    CHECK(!amr_ota_range_contains(AMR_OTA_APP_BASE, AMR_OTA_APP_SIZE, AMR_OTA_APP_BASE - 1u, 1));
    CHECK(!amr_ota_range_contains(0, 10, 0, 0));
    CHECK(!amr_ota_range_contains(UINT32_MAX - 1, 4, UINT32_MAX, 1));
    CHECK(!amr_ota_range_contains(AMR_OTA_META_A, 0x200000, UINT32_MAX, 2));
    CHECK(!amr_ota_range_contains(AMR_OTA_META_A, 0x200000, AMR_OTA_END - 1, 2));
    uint8_t bytes[512] = {0}, header[64] = {0};
    put32(bytes, AMR_OTA_HANDOFF_BASE); put32(bytes + 4, AMR_OTA_APP_BASE + 257u);
    amr_ota_image_t img = image(2); img.crc32 = amr_ota_crc32(bytes, sizeof bytes);
    CHECK(amr_ota_image_check(&img, bytes, sizeof bytes));
    CHECK(!amr_ota_image_check(&img, bytes, sizeof bytes - 1));
    bytes[20] ^= 1; CHECK(!amr_ota_image_check(&img, bytes, sizeof bytes)); bytes[20] ^= 1;
    const uint32_t bad_stack[] = {0x20000000, 0x20020008, 0x20000104, 0x10000000, 0x10010008};
    for (size_t i = 0; i < sizeof bad_stack / sizeof bad_stack[0]; ++i) {
        put32(bytes, bad_stack[i]); img.crc32 = amr_ota_crc32(bytes, sizeof bytes);
        CHECK(!amr_ota_image_check(&img, bytes, sizeof bytes));
    }
    put32(bytes, 0x10010000); img.crc32 = amr_ota_crc32(bytes, sizeof bytes);
    CHECK(amr_ota_image_check(&img, bytes, sizeof bytes));
    put32(bytes + 4, AMR_OTA_APP_BASE + 512u + 1u); img.crc32 = amr_ota_crc32(bytes, sizeof bytes);
    CHECK(!amr_ota_image_check(&img, bytes, sizeof bytes));
    put32(bytes + 4, AMR_OTA_APP_BASE + 256u); img.crc32 = amr_ota_crc32(bytes, sizeof bytes);
    CHECK(!amr_ota_image_check(&img, bytes, sizeof bytes));
    memcpy(header, "AMR1", 4); put32(header + 4, 0x00400001);
    put32(header + 8, AMR_OTA_BOARD_CLASS); put32(header + 12, AMR_OTA_BOOT_ABI);
    put32(header + 16, AMR_OTA_INTERFACE); put32(header + 20, AMR_OTA_APP_BASE);
    put32(header + 24, 512); put32(header + 28, 123); put32(header + 32, 2);
    put32(header + 36, 1); put32(header + 60, amr_ota_crc32(header, 60));
    amr_ota_image_t decoded = image(99);
    CHECK(amr_ota_header_decode(header, false, &decoded) == AMR_OTA_AUTH_REQUIRED);
    CHECK(decoded.version == 99);
    CHECK(amr_ota_header_decode(header, true, &decoded) == AMR_OTA_OK);
    CHECK(decoded.size == 512 && decoded.crc32 == 123 && decoded.version == 2);
    for (unsigned i = 0; i < sizeof header; ++i) {
        header[i] ^= 1;
        CHECK(amr_ota_header_decode(header, true, &decoded) != AMR_OTA_OK);
        header[i] ^= 1;
    }
    const unsigned fields[] = {4, 8, 12, 16, 20, 24, 36, 40};
    for (unsigned i = 0; i < sizeof fields / sizeof fields[0]; ++i) {
        uint8_t bad[64]; memcpy(bad, header, sizeof bad); bad[fields[i]] ^= 1;
        if (fields[i] == 24) put32(bad + 24, 511);
        put32(bad + 60, amr_ota_crc32(bad, 60));
        CHECK(amr_ota_header_decode(bad, true, &decoded) == AMR_OTA_INVALID);
    }
}

static void test_journal(void)
{
    nor_t nor; memset(&nor, 0, sizeof nor); memset(nor.bytes, 0xFF, sizeof nor.bytes); nor.budget = -1;
    amr_ota_io_t io = io_for(&nor);
    amr_ota_metadata_t m = initial(), loaded; unsigned slot;
    CHECK(amr_ota_metadata_load(&io, &loaded, &slot) == AMR_OTA_EMPTY);
    CHECK(amr_ota_metadata_store(&io, &m) == AMR_OTA_OK);
    CHECK(amr_ota_metadata_store(&io, &m) == AMR_OTA_OK);
    CHECK(amr_ota_metadata_load(&io, &loaded, &slot) == AMR_OTA_OK);
    CHECK(loaded.generation == 1 && slot == 1);
    amr_ota_image_t candidate = image(2);
    CHECK(amr_ota_stage(&m, &candidate, &m) == AMR_OTA_OK);
    nor_t saved = nor;
    /* A reset after every byte of erase, record body and final commit. */
    const long end = (long)(AMR_OTA_SECTOR_SIZE + AMR_OTA_RECORD_SIZE);
    for (long cut = 0; cut <= end; ++cut) {
        nor = saved; nor.budget = cut;
        amr_ota_rc_t rc = amr_ota_metadata_store(&io, &m);
        CHECK(rc == (cut == end ? AMR_OTA_OK : AMR_OTA_IO_ERROR));
        nor.budget = -1;
        CHECK(amr_ota_metadata_load(&io, &loaded, &slot) == AMR_OTA_OK);
        CHECK(loaded.active.version == 1);
        CHECK(loaded.state == (rc == AMR_OTA_OK ? AMR_OTA_STAGED : AMR_OTA_CONFIRMED));
        CHECK(loaded.generation == (rc == AMR_OTA_OK ? 2u : 1u));
        CHECK(memcmp(nor.bytes + AMR_OTA_SECTOR_SIZE, saved.bytes + AMR_OTA_SECTOR_SIZE,
                     AMR_OTA_SECTOR_SIZE) == 0);
    }
    nor = saved; nor.read_error = true;
    CHECK(amr_ota_metadata_store(&io, &m) == AMR_OTA_IO_ERROR);
    CHECK(memcmp(nor.bytes, saved.bytes, sizeof nor.bytes) == 0);
    for (unsigned fail = 3; fail <= 4; ++fail) {
        nor = saved; nor.fail_read_call = nor.reads + fail;
        CHECK(amr_ota_metadata_store(&io, &m) == AMR_OTA_IO_ERROR);
        nor.fail_read_call = 0;
        CHECK(amr_ota_metadata_load(&io, &loaded, &slot) == AMR_OTA_OK);
        CHECK(loaded.state == (fail == 4 ? AMR_OTA_STAGED : AMR_OTA_CONFIRMED));
    }
    nor = saved; nor.corrupt_write = true;
    CHECK(amr_ota_metadata_store(&io, &m) == AMR_OTA_CORRUPT);
    nor.corrupt_write = false;
    CHECK(amr_ota_metadata_load(&io, &loaded, &slot) == AMR_OTA_OK && loaded.generation == 1);
    /* Check every record bit, not just CRC and commit fields. */
    uint8_t record[128]; m = initial();
    CHECK(amr_ota_metadata_encode(&m, record) == AMR_OTA_OK);
    put32(record+12,0x101);put32(record+120,amr_ota_crc32(record,120));
    CHECK(amr_ota_metadata_decode(record,&loaded)==AMR_OTA_CORRUPT);
    CHECK(amr_ota_metadata_encode(&m,record)==AMR_OTA_OK);
    for (unsigned i = 0; i < sizeof record * 8u; ++i) {
        record[i / 8] ^= (uint8_t)(1u << (i % 8));
        CHECK(amr_ota_metadata_decode(record, &loaded) == AMR_OTA_CORRUPT);
        record[i / 8] ^= (uint8_t)(1u << (i % 8));
    }
    nor = saved; m.generation = UINT32_MAX;
    CHECK(amr_ota_metadata_encode(&m, nor.bytes) == AMR_OTA_OK);
    m.generation = 0;
    CHECK(amr_ota_metadata_encode(&m, nor.bytes + AMR_OTA_SECTOR_SIZE) == AMR_OTA_OK);
    CHECK(amr_ota_metadata_load(&io, &loaded, &slot) == AMR_OTA_OK && slot == 1);
    m.generation = UINT32_C(0x7FFFFFFF);
    CHECK(amr_ota_metadata_encode(&m, nor.bytes + AMR_OTA_SECTOR_SIZE) == AMR_OTA_OK);
    CHECK(amr_ota_metadata_load(&io, &loaded, &slot) == AMR_OTA_CONFLICT);
    m.generation = UINT32_MAX; m.active.version = 3;
    CHECK(amr_ota_metadata_encode(&m, nor.bytes + AMR_OTA_SECTOR_SIZE) == AMR_OTA_OK);
    CHECK(amr_ota_metadata_load(&io, &loaded, &slot) == AMR_OTA_CONFLICT);
    memset(nor.bytes, 0, sizeof nor.bytes);
    CHECK(amr_ota_metadata_store(&io, &m) == AMR_OTA_CORRUPT);
    CHECK(nor.bytes[0] == 0);
}

static void test_states(void)
{
    amr_ota_metadata_t m = initial(), before;
    amr_ota_metadata_t states[7];
    states[0] = m;
    amr_ota_image_t candidate = image(2);
    CHECK(amr_ota_plan(&m, true, false, false) == AMR_OTA_BOOT_ACTIVE);
    CHECK(amr_ota_plan(&m, false, true, true) == AMR_OTA_MAINTENANCE);
    CHECK(amr_ota_transition(&m, AMR_OTA_BEGIN_INSTALL, &m) == AMR_OTA_INVALID);
    CHECK(amr_ota_stage(&m, &candidate, &m) == AMR_OTA_OK);
    states[1] = m;
    CHECK(amr_ota_plan(&m, true, true, false) == AMR_OTA_MAKE_BACKUP);
    CHECK(amr_ota_plan(&m, true, false, false) == AMR_OTA_BOOT_ACTIVE);
    CHECK(amr_ota_plan(&m, false, true, true) == AMR_OTA_MAINTENANCE);
    CHECK(amr_ota_transition(&m, AMR_OTA_REQUEST_RESTORE, &m) == AMR_OTA_INVALID);
    CHECK(amr_ota_transition(&m, AMR_OTA_BACKUP_VERIFIED, &m) == AMR_OTA_OK);
    states[2] = m;
    CHECK(amr_ota_plan(&m, true, true, false) == AMR_OTA_MAINTENANCE);
    CHECK(amr_ota_plan(&m, false, true, true) == AMR_OTA_INSTALL);
    CHECK(amr_ota_plan(&m, false, false, true) == AMR_OTA_RESTORE);
    CHECK(amr_ota_transition(&m, AMR_OTA_BEGIN_INSTALL, &m) == AMR_OTA_OK);
    states[3] = m;
    CHECK(amr_ota_plan(&m, false, true, true) == AMR_OTA_INSTALL);
    CHECK(amr_ota_transition(&m, AMR_OTA_INSTALL_VERIFIED, &m) == AMR_OTA_OK);
    states[4] = m;
    CHECK(amr_ota_plan(&m, true, true, true) == AMR_OTA_BOOT_TRIAL);
    CHECK(amr_ota_transition(&m, AMR_OTA_CONFIRM, &m) == AMR_OTA_INVALID);
    CHECK(amr_ota_transition(&m, AMR_OTA_TRY_ONCE, &m) == AMR_OTA_OK);
    states[5] = m;
    CHECK(amr_ota_plan(&m, true, true, true) == AMR_OTA_RESTORE);
    before = m;
    CHECK(amr_ota_transition(&m, AMR_OTA_TRY_ONCE, &m) == AMR_OTA_INVALID);
    CHECK(memcmp(&before, &m, sizeof m) == 0);
    CHECK(amr_ota_transition(&m, AMR_OTA_CONFIRM, &m) == AMR_OTA_OK);
    CHECK(m.active.version == 2 && m.candidate.size == 0 && m.rollback.version == 1);
    CHECK(amr_ota_plan(&m, false, true, true) == AMR_OTA_MAINTENANCE);
    m = before;
    CHECK(amr_ota_transition(&m, AMR_OTA_REQUEST_RESTORE, &m) == AMR_OTA_OK);
    states[6] = m;
    CHECK(amr_ota_plan(&m, false, false, true) == AMR_OTA_RESTORE);
    CHECK(amr_ota_plan(&m, false, false, false) == AMR_OTA_MAINTENANCE);
    CHECK(amr_ota_transition(&m, AMR_OTA_RESTORE_VERIFIED, &m) == AMR_OTA_OK);
    CHECK(m.active.version == 1 && m.candidate.size == 0);
    CHECK(amr_ota_transition(&m, (amr_ota_event_t)999, &m) == AMR_OTA_INVALID);
    CHECK(amr_ota_plan(NULL, true, true, true) == AMR_OTA_MAINTENANCE);
    const unsigned allowed[] = {0u, 1u << AMR_OTA_BACKUP_VERIFIED,
        (1u << AMR_OTA_BEGIN_INSTALL) | (1u << AMR_OTA_REQUEST_RESTORE),
        (1u << AMR_OTA_INSTALL_VERIFIED) | (1u << AMR_OTA_REQUEST_RESTORE),
        (1u << AMR_OTA_TRY_ONCE) | (1u << AMR_OTA_REQUEST_RESTORE),
        (1u << AMR_OTA_CONFIRM) | (1u << AMR_OTA_REQUEST_RESTORE),
        1u << AMR_OTA_RESTORE_VERIFIED};
    for (unsigned state = 0; state < 7; ++state) {
        for (unsigned event = 0; event <= AMR_OTA_RESTORE_VERIFIED; ++event) {
            m = states[state]; before = m;
            amr_ota_rc_t rc = amr_ota_transition(&m, (amr_ota_event_t)event, &m);
            CHECK((rc == AMR_OTA_OK) == ((allowed[state] & (1u << event)) != 0));
            if (rc != AMR_OTA_OK) CHECK(memcmp(&m, &before, sizeof m) == 0);
        }
    }
}

static int check_package(const char *path)
{
    FILE *file = fopen(path, "rb");
    if (!file) return 2;
    uint8_t header[64]; amr_ota_image_t img;
    if (fread(header, 1, sizeof header, file) != sizeof header ||
        amr_ota_header_decode(header, true, &img) != AMR_OTA_OK) { fclose(file); return 3; }
    uint8_t *bytes = malloc(img.size);
    if (!bytes) { fclose(file); return 4; }
    bool ok = fread(bytes, 1, img.size, file) == img.size && fgetc(file) == EOF &&
              amr_ota_image_check(&img, bytes, img.size);
    free(bytes); fclose(file); return ok ? 0 : 5;
}

static int check_seed(const char *path,const char *image_path)
{
    FILE *file=fopen(path,"rb");uint8_t bytes[8192];
    if(!file)return 2;
    bool ok=fread(bytes,1,sizeof bytes,file)==sizeof bytes && fgetc(file)==EOF;
    fclose(file);if(!ok)return 3;
    amr_ota_metadata_t a,b;
    if(amr_ota_metadata_decode(bytes,&a)!=AMR_OTA_OK ||
       amr_ota_metadata_decode(bytes+4096,&b)!=AMR_OTA_OK || a.generation!=0 || b.generation!=1 ||
       a.state!=AMR_OTA_CONFIRMED || b.state!=AMR_OTA_CONFIRMED ||
       a.active.size!=b.active.size || a.active.crc32!=b.active.crc32 ||
       a.active.version!=b.active.version || a.candidate.size || b.candidate.size ||
       a.rollback.size || b.rollback.size)return 4;
    for(unsigned i=0;i<4096;++i)if(i>=128 && (bytes[i]!=0xFF || bytes[4096+i]!=0xFF))return 5;
    file=fopen(image_path,"rb");if(!file)return 6;
    uint8_t *image=malloc(a.active.size);if(!image){fclose(file);return 7;}
    ok=fread(image,1,a.active.size,file)==a.active.size && fgetc(file)==EOF &&
       amr_ota_image_check(&a.active,image,a.active.size);
    free(image);fclose(file);return ok?0:8;
}

/* Local maintenance planning only: production codec/state machine over a file
 * snapshot. Does not access hardware. Device writer must recheck the snapshot. */
static int metadata_file(const char *path, nor_t *nor)
{
    FILE *f=fopen(path,"rb"); if(!f)return 2;
    memset(nor,0,sizeof *nor);nor->budget=-1;
    bool ok=fread(nor->bytes,1,sizeof nor->bytes,f)==sizeof nor->bytes && fgetc(f)==EOF;
    fclose(f);return ok?0:3;
}
static int stage_file(const char *seed,const char *package,const char *output)
{
    nor_t nor; if(metadata_file(seed,&nor))return 2;
    if(check_package(package))return 3;
    FILE *f=fopen(package,"rb"); if(!f)return 4;
    uint8_t h[64];bool ok=fread(h,1,64,f)==64;fclose(f);
    amr_ota_image_t candidate;amr_ota_metadata_t m,next;unsigned slot;
    amr_ota_io_t io=io_for(&nor);
    if(!ok || amr_ota_header_decode(h,true,&candidate)!=AMR_OTA_OK ||
       amr_ota_metadata_load(&io,&m,&slot)!=AMR_OTA_OK ||
       candidate.version<=m.active.version ||
       amr_ota_stage(&m,&candidate,&next)!=AMR_OTA_OK ||
       amr_ota_metadata_store(&io,&next)!=AMR_OTA_OK)return 5;
#ifdef _WIN32
    /* The installed MinGW uses MSVCRT, which lacks fopen's C11 x mode. */
    int fd=_open(output,_O_CREAT|_O_EXCL|_O_WRONLY|_O_BINARY,_S_IREAD|_S_IWRITE);
    if(fd<0)return 6;
    f=_fdopen(fd,"wb");if(!f){_close(fd);return 6;}
#else
    f=fopen(output,"wbx");if(!f)return 6;
#endif
    ok=fwrite(nor.bytes,1,sizeof nor.bytes,f)==sizeof nor.bytes;
    if(fclose(f))ok=false;
    return ok?0:7;
}
static int metadata_json(const char *path)
{
    nor_t nor;if(metadata_file(path,&nor))return 2;
    amr_ota_io_t io=io_for(&nor);amr_ota_metadata_t m;unsigned slot;
    if(amr_ota_metadata_load(&io,&m,&slot)!=AMR_OTA_OK)return 3;
    printf("{\"slot\":%u,\"generation\":%lu,\"state\":%u,\"attempts\":%lu,"
           "\"active_version\":%lu,\"active_size\":%lu,\"active_crc\":%lu,"
           "\"candidate_version\":%lu,\"rollback_version\":%lu}\n",slot,
           (unsigned long)m.generation,(unsigned)m.state,(unsigned long)m.trial_attempts,
           (unsigned long)m.active.version,(unsigned long)m.active.size,(unsigned long)m.active.crc32,
           (unsigned long)m.candidate.version,(unsigned long)m.rollback.version);
    return 0;
}
int main(int argc, char **argv)
{
    if(argc==5 && strcmp(argv[1],"--plan-stage")==0)return stage_file(argv[2],argv[3],argv[4]);
    if(argc==3 && strcmp(argv[1],"--metadata-json")==0)return metadata_json(argv[2]);
    if (argc == 3 && strcmp(argv[1], "--check-package") == 0) return check_package(argv[2]);
    if (argc == 4 && strcmp(argv[1], "--check-seed") == 0) return check_seed(argv[2],argv[3]);
    test_images(); test_journal(); test_states();
    printf("OTA offline core: %u checks PASS (4225 erase/program cut points)\n", checks);
    return 0;
}

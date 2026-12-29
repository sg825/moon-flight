/* FatFs fault-injection tests. No real disk, filesystem, RTOS or SDIO calls. */
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "blackbox.h"
#include "blackbox_fatfs.h"
#include "blackbox_sdio.h"
#include "diskio.h"

#define CHECK(cond) do { if (!(cond)) { \
    fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #cond); exit(1); \
} } while (0)

static DSTATUS disk_status_result;
static FRESULT mount_result, open_result, write_result, sync_result;
static unsigned mounts, opens, closes, writes, syncs;
static FIL *current;
static char name[32];
static UINT max_write = UINT_MAX;
static uint8_t bytes[16 * BB_BUFFER_SIZE];
static size_t used;

DSTATUS disk_initialize(BYTE drive)
{
    CHECK(drive == 0);
    return disk_status_result;
}

FRESULT f_mount(FATFS *fs, const TCHAR *path, BYTE opt)
{
    CHECK(fs && path && opt == 1);
    ++mounts;
    return mount_result;
}

FRESULT f_mkfs(const TCHAR *path, const MKFS_PARM *opt, void *work, UINT len)
{
    CHECK(0 && "automatic format attempt");
    return FR_DENIED;
}

FRESULT f_open(FIL *file, const TCHAR *path, BYTE mode)
{
    CHECK(!current && file && path);
    CHECK(mode == (FA_CREATE_NEW | FA_WRITE));
    ++opens;
    if (!strcmp(path, "BBL001.bbl") || !strcmp(path, "BBL002.bbl"))
        return FR_EXIST;
    if (open_result != FR_OK)
        return open_result;
    current = file;
    used = 0;
    snprintf(name, sizeof(name), "%s", path);
    return FR_OK;
}

FRESULT f_close(FIL *file)
{
    CHECK(file && current == file);
    current = NULL;
    ++closes;
    return FR_OK;
}

FRESULT f_write(FIL *file, const void *data, UINT n, UINT *bw)
{
    CHECK(current && file == current && data && n && bw);
    ++writes;
    *bw = n > max_write ? max_write : n;
    CHECK(used + *bw <= sizeof(bytes));
    memcpy(bytes + used, data, *bw);
    used += *bw;
    return write_result;
}

FRESULT f_sync(FIL *file)
{
    CHECK(current && file == current);
    ++syncs;
    return sync_result;
}

int main(void)
{
    disk_status_result = STA_NOINIT;
    bb_init();
    bb_open();
    CHECK(!g_bb_storage.initialized && !bb_is_open() && !mounts && !opens);
    disk_status_result = 0;
    mount_result = FR_NO_FILESYSTEM;
    bb_init();
    bb_open();
    CHECK(!g_bb_storage.initialized && mounts == 1 && !opens);
    mount_result = FR_DISK_ERR;
    bb_init();
    bb_open();
    CHECK(!g_bb_storage.initialized && mounts == 2 && !opens);
    puts("PASS missing disk, unformatted disk and mount failure never format or open");

    mount_result = FR_OK;
    bb_init();
    CHECK(g_bb_storage.initialized);
    bb_open();
    CHECK(bb_is_open() && bb_is_logging() && opens == 3);
    CHECK(!strcmp(name, "BBL003.bbl") && bb_get_log_number() == 3);
    bb_open();
    bb_init();
    CHECK(opens == 3 && mounts == 3 && bb_is_logging());
    bb_main_state_t state = {0};
    for (int m = 0; m < MOTOR_COUNT; ++m) state.motor[m] = 1000;
    for (int i = 1; i <= 256; ++i)
    {
        state.time = i * 1000;
        bb_update(&state);
    }
    bb_close();
    bb_close();
    CHECK(!bb_is_open() && !bb_is_logging() && !current && closes == 1);
    CHECK(used > 100 && !memcmp(bytes, "H Product:", 10));
    open_result = FR_DENIED;
    bb_open();
    CHECK(opens == 4 && !bb_is_logging() && !bb_is_open());
    open_result = FR_OK;
    puts("PASS create-new collisions, duplicate open/close, encoder output and open denial");

    static uint8_t payload[3 * BB_BUFFER_SIZE + 127];
    for (size_t i = 0; i < sizeof(payload); ++i) payload[i] = (uint8_t)(i * 17 + i / 256);
    CHECK(!bb_fatfs_write(payload, 1) && bb_fatfs_open());
    CHECK(!bb_fatfs_write(NULL, 1) && !bb_fatfs_write(payload, 0));
    CHECK(bb_fatfs_write(payload, 17));
    CHECK(bb_fatfs_write(payload + 17, sizeof(payload) - 17));
    CHECK(used == 3 * BB_BUFFER_SIZE);
    bb_fatfs_close();
    CHECK(used == sizeof(payload) && !memcmp(bytes, payload, used));
    puts("PASS continuous multi-buffer writes and final partial buffer on close");

    for (int i = 0; i < 3; ++i)
    {
        CHECK(bb_fatfs_open());
        max_write = i == 0 ? 0 : 357;
        write_result = i == 2 ? FR_DISK_ERR : FR_OK;
        CHECK(!bb_fatfs_write(payload, BB_BUFFER_SIZE));
        CHECK(used == max_write && !memcmp(bytes, payload, used));
        write_result = FR_OK;
        max_write = UINT_MAX;
        CHECK(bb_fatfs_flush());
        CHECK(used == BB_BUFFER_SIZE && !memcmp(bytes, payload, used));
        CHECK(bb_fatfs_write(payload + used, 127));
        bb_fatfs_close();
        CHECK(used == BB_BUFFER_SIZE + 127 && !memcmp(bytes, payload, used));
    }
    puts("PASS zero, short and partial-error writes retry exactly the unwritten suffix");

    CHECK(bb_fatfs_open());
    CHECK(bb_fatfs_write(payload, 100));
    sync_result = FR_DISK_ERR;
    CHECK(!bb_fatfs_flush() && used == 100);
    unsigned saved_writes = writes, saved_syncs = syncs;
    sync_result = FR_OK;
    CHECK(bb_fatfs_flush());
    CHECK(syncs == saved_syncs + 1 && writes == saved_writes);
    CHECK(used == 100 && !memcmp(bytes, payload, used));
    bb_fatfs_close();
    CHECK(!bb_fatfs_flush());
    puts("PASS sync retry without duplicate data");

    bb_open();
    CHECK(bb_is_logging() && bb_is_open());
    max_write = 5;
    write_result = FR_DISK_ERR;
    bb_flush();
    CHECK(!bb_is_logging() && bb_is_open() && used == 5);
    max_write = UINT_MAX;
    write_result = FR_OK;
    bb_close();
    CHECK(!bb_is_open() && !bb_is_logging() && used > 10);
    CHECK(!memcmp(bytes, "H Product:", 10));
    puts("PASS storage failure stops logging while preserving the handle for final close");
    return 0;
}

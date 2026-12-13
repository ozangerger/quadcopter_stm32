#include "sdlog.h"
#include "ff.h"
#include "drivers/sdmmc.h"
#include "watchdog.h"
#include "time.h"
#include <stdio.h>
#include <string.h>

#define RING_RECS     256u                              // 64 KB, about 1 s of card stall
#define PER_SECTOR    (512u / SDLOG_REC_BYTES)
#define RING_SECTORS  (RING_RECS / PER_SECTOR)
#define CHUNK_SECTORS 8u                                // written when this much is waiting
// First bytes of a prepared file that no flight has written yet. Such a file is reused.
static const char EMPTY[] = "SDLOG-EMPTY";

// AXI SRAM: the SD DMA reaches no other RAM. Not zeroed at reset.
static uint8_t ring[RING_RECS * SDLOG_REC_BYTES] __attribute__((section(".ram_d1"), aligned(32)));
static uint32_t wr, rd;                  // records put in and taken out (rd in whole sectors)
static uint32_t inflight;                // sectors being written

static FATFS fs;
static FIL fil;
static bool open, ready;                 // file open; ready: it can take records
static unsigned number;                  // of the open file
static uint32_t first_lba, done_sectors; // where its data starts, sectors written

static bool active, ending;              // armed; disarmed with data or the file still to close
static uint32_t session, seq, arm_ms, stop_ms, dropped;
static float gsum[3], asum[3];
static unsigned nsum;
static sdlog_ticks_t ticks;
static char status[96] = "not started";

const char *sdlog_status(void) { return status; }

static void set_status(const char *what, const char *detail)
{
    snprintf(status, sizeof(status), "%s%s%s", what, detail ? ": " : "", detail ? detail : "");
}

static sdlog_rec_t *slot(uint32_t n) { return (sdlog_rec_t *)&ring[(n % RING_RECS) * SDLOG_REC_BYTES]; }

// A new record in the ring, header fields filled, or NULL when the ring is full.
static sdlog_rec_t *put(uint8_t type, uint32_t now_ms)
{
    uint32_t n = seq++;
    if (wr - rd >= RING_RECS) { dropped++; return NULL; }
    sdlog_rec_t *r = slot(wr++);
    memset(r, 0, sizeof(*r));
    r->magic = SDLOG_MAGIC;
    r->type = type;
    r->version = SDLOG_VERSION;
    r->session = session;
    r->seq = n;
    r->ms = now_ms - arm_ms;
    return r;
}

// ---- disarmed: files ----

static void file_name(char *out, size_t len, unsigned n) { snprintf(out, len, "LOG%04u.BIN", n); }

// Cuts the file to what was written and closes it.
static bool close_file(void)
{
    if (!open) return true;
    open = ready = false;
    FRESULT r = FR_OK;
    if (done_sectors) {                  // untouched files stay as they are, to be reused
        r = f_lseek(&fil, (FSIZE_t)done_sectors * 512);
        if (r == FR_OK) r = f_truncate(&fil);
    }
    FRESULT rc = f_close(&fil);
    return r == FR_OK && rc == FR_OK;
}

// Highest LOGnnnn.BIN in the root directory, 0 if none.
static bool newest_file(unsigned *out)
{
    DIR dir;
    FILINFO info;
    *out = 0;
    if (f_opendir(&dir, "") != FR_OK) return false;
    for (;;) {
        if (f_readdir(&dir, &info) != FR_OK) { f_closedir(&dir); return false; }
        if (!info.fname[0]) break;
        const char *p = info.fname;
        if (strncmp(p, "LOG", 3) || strlen(p) != 11 || strcmp(p + 7, ".BIN")) continue;
        unsigned n = 0, i = 3;
        while (i < 7 && p[i] >= '0' && p[i] <= '9') n = n * 10 + (unsigned)(p[i++] - '0');
        if (i == 7 && n > *out) *out = n;
    }
    f_closedir(&dir);
    return true;
}

static bool is_unused(const char *name)
{
    char head[sizeof(EMPTY)];
    UINT got = 0;
    if (f_open(&fil, name, FA_READ) != FR_OK) return false;
    bool yes = f_read(&fil, head, sizeof(head), &got) == FR_OK && got == sizeof(head)
               && !memcmp(head, EMPTY, sizeof(head));
    f_close(&fil);
    return yes;
}

// Writes a test pattern over the first sectors of the new file with the DMA path used in flight and
// reads it back. The pattern starts with the EMPTY mark.
static bool write_test(void)
{
    for (unsigned i = 0; i < CHUNK_SECTORS * 512u; i++) ring[i] = (uint8_t)(i * 7 + (i >> 9) + number);
    memcpy(ring, EMPTY, sizeof(EMPTY));
    if (!sd_write_start(first_lba, ring, CHUNK_SECTORS)) return false;
    sd_result_t r;
    while ((r = sd_write_poll()) == SD_BUSY) watchdog_feed();
    if (r != SD_DONE) return false;
    static uint8_t back[512] __attribute__((aligned(4)));
    for (unsigned s = 0; s < CHUNK_SECTORS; s++)
        if (!sd_read_block(first_lba + s, back) || memcmp(back, ring + 512 * s, 512)) return false;
    return true;
}

void sdlog_prepare(void)
{
    if (active) return;
    while (ready && (inflight || wr != rd)) {       // the end of the last flight first
        watchdog_feed();
        sdlog_poll(millis());
    }
    ending = false;
    if (!ready) sd_init();                          // start the card again after any failure
    bool closed = sd_card()->ok ? close_file() : true;
    open = ready = false;
    wr = rd = inflight = done_sectors = 0;

    if (!sd_card()->ok && !sd_init()) { set_status("off, no card", sd_error()); return; }
    if (f_mount(&fs, "", 1) != FR_OK) { set_status("off, no FAT32 file system", NULL); return; }

    unsigned n;
    char name[16];
    if (!newest_file(&n)) { set_status("off, cannot list the card", sd_error()); return; }
    file_name(name, sizeof(name), n);
    if (n && is_unused(name)) f_unlink(name);
    else n++;
    if (n > 9999) { set_status("off, 9999 logs on the card", NULL); return; }
    number = n;
    file_name(name, sizeof(name), n);
    watchdog_feed();
    if (f_open(&fil, name, FA_CREATE_NEW | FA_WRITE | FA_READ) != FR_OK) {
        set_status("off, cannot create a file", sd_error());
        return;
    }
    if (f_expand(&fil, SDLOG_FILE_BYTES, 1) != FR_OK) {
        f_close(&fil);
        f_unlink(name);
        set_status("off, no 64 MB of contiguous free space", NULL);
        return;
    }
    if (f_sync(&fil) != FR_OK) { f_close(&fil); set_status("off, cannot write the card", sd_error()); return; }
    open = true;
    first_lba = (uint32_t)(fs.database + (LBA_t)(fil.obj.sclust - 2) * fs.csize);
    if (!write_test()) {
        set_status("off, DMA write test failed", sd_error());
        open = false;
        f_close(&fil);
        f_unlink(name);
        return;
    }
    ready = true;
    snprintf(status, sizeof(status), "ready, next %s%s", name,
             closed ? "" : " (the last file could not be cut to length)");
}

// ---- armed ----

void sdlog_start(const sdlog_info_t *info, uint32_t now_ms)
{
    if (!ready) return;
    active = true;
    nsum = 0;
    memset(gsum, 0, sizeof(gsum));
    memset(asum, 0, sizeof(asum));
    if (!ending) {                       // armed again before the close: same file, new header
        session = micros() ^ (number << 20);
        seq = dropped = 0;
    }
    ending = false;
    arm_ms = now_ms;
    sdlog_rec_t *r = put(SDLOG_HEADER, now_ms);
    if (r) r->info = *info;
}

void sdlog_stop(const char *why, uint32_t now_ms)
{
    if (!active) return;
    active = false;
    ending = true;
    stop_ms = now_ms;
    sdlog_rec_t *r = put(SDLOG_END, now_ms);
    if (r) {
        strncpy(r->end.why, why, sizeof(r->end.why) - 1);
        r->end.dropped = dropped;
    }
    while (wr % PER_SECTOR && wr - rd < RING_RECS) memset(slot(wr++), 0, SDLOG_REC_BYTES);
}

void sdlog_event(const baro_event_t *e, uint32_t step_ms)
{
    if (!active || !ready) return;
    sdlog_rec_t *r = put(SDLOG_BARO, step_ms);
    if (r) r->baro = *e;
}

bool sdlog_accumulate(const float gyro_dps[3], const float accel_g[3], const sdlog_tick_t *tick)
{
    if (!active || !ready) return false;
    if (nsum < SDLOG_DIV) {
        for (int i = 0; i < 2; i++) {
            ticks.imu[nsum][i] = tick->imu[i];
            ticks.t_us[nsum][i] = tick->t_us[i];
            ticks.temp[i] = tick->temp[i];
        }
        ticks.flags[nsum] = tick->flags;
    }
    for (int i = 0; i < 3; i++) { gsum[i] += gyro_dps[i]; asum[i] += accel_g[i]; }
    return ++nsum >= SDLOG_DIV;
}

static int16_t i16(float v)
{
    if (!(v > -32768.0f)) return -32768;
    return v > 32767.0f ? 32767 : (int16_t)v;
}

void sdlog_push(const fl_sample_t *s, const sdlog_extra_t *x, uint32_t now_ms)
{
    if (!active || !ready || !nsum) return;
    sdlog_rec_t *r = put(SDLOG_DATA, now_ms);
    if (r) {
        r->data.s = *s;
        r->data.x = *x;
        r->data.ticks = ticks;
        for (int i = 0; i < 3; i++) {
            r->data.gyro[i] = i16(gsum[i] * 10 / nsum);
            r->data.acc[i]  = i16(asum[i] * 1000 / nsum);
        }
    }
    nsum = 0;
    memset(gsum, 0, sizeof(gsum));
    memset(asum, 0, sizeof(asum));
}

// The card failed or the file is full: stop logging. What is on the card stays.
static void give_up(const char *what)
{
    ready = false;
    inflight = 0;
    rd = wr;
    set_status(what, sd_error());
}

void sdlog_poll(uint32_t now_ms)
{
    (void)now_ms;
    if (!ready) return;
    if (inflight) {
        sd_result_t r = sd_write_poll();
        if (r == SD_BUSY) return;
        if (r == SD_FAILED) { give_up("stopped, write failed"); return; }
        rd += inflight * PER_SECTOR;
        done_sectors += inflight;
        inflight = 0;
    }
    uint32_t pending = (wr - rd) / PER_SECTOR;          // full sectors waiting
    if (!pending) return;
    uint32_t pos = (rd / PER_SECTOR) % RING_SECTORS;
    uint32_t want = RING_SECTORS - pos < CHUNK_SECTORS ? RING_SECTORS - pos : CHUNK_SECTORS;
    if (pending < want && !ending) return;
    uint32_t n = pending < want ? pending : want;
    if (done_sectors + n > SDLOG_FILE_BYTES / 512) { give_up("stopped, file full"); return; }
    if (!sd_write_start(first_lba + done_sectors, ring + 512 * pos, n)) { give_up("stopped, write failed"); return; }
    inflight = n;
}

bool sdlog_close_due(uint32_t now_ms)
{
    if (!ending || active || now_ms - stop_ms < SDLOG_CLOSE_MS) return false;
    return !ready || (!inflight && wr == rd);          // after a failure: close what there is
}

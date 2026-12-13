// PC test of the SD logger: the real sdlog.c, diskio.c, flightlog.c and FatFs, with the SD card
// replaced by a FAT32 image file. tests/sdlog/run.sh builds it, runs it and checks the output.
#include "sdlog.h"
#include "sdxfer.h"
#include "flightlog.h"
#include "drivers/sdmmc.h"
#include "ff.h"
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// ---- fakes ----
static FILE *img, *dump;
static sd_card_t card;
static uint32_t now_ms;
static int write_polls;            // polls a DMA write takes
static bool stall, broken;         // card never finishes / fails every DMA write
static const uint8_t *dma_buf;
static uint32_t dma_lba, dma_n;
static int busy;

uint32_t millis(void) { return now_ms; }
uint32_t micros(void) { return now_ms * 1000u + 12345u; }
void watchdog_feed(void) {}

void console_printf(const char *fmt, ...)
{
    if (!dump) return;
    va_list ap;
    va_start(ap, fmt);
    vfprintf(dump, fmt, ap);
    va_end(ap);
}

static FILE *usb;                  // what the board sends for @L and @G
int console_write(const void *data, int len)
{
    static unsigned k;
    int n = 1 + (int)(k++ % 200);      // the USB buffer takes only part
    if (n > len) n = len;
    fwrite(data, 1, (size_t)n, usb);
    return n;
}

#define CHECK_KEY(x) do { if (!(x)) { printf("FAIL: key not taken\n"); exit(1); } } while (0)
static void command(const char *c)
{
    for (; *c; c++) CHECK_KEY(sdxfer_key(*c, false));
    for (int i = 0; i < 100000 && sdxfer_active(); i++) sdxfer_poll(true, false);
    if (sdxfer_active()) { printf("FAIL: transfer did not end\n"); exit(1); }
}

const sd_card_t *sd_card(void) { return &card; }
const char *sd_error(void) { return "fake"; }

bool sd_init(void)
{
    card.ok = true;
    dma_n = 0;
    fseek(img, 0, SEEK_END);
    card.sectors = (uint32_t)(ftell(img) / 512);
    return true;
}
bool sd_read_block(uint32_t lba, uint8_t *buf)
{
    return !fseek(img, (long)lba * 512, SEEK_SET) && fread(buf, 1, 512, img) == 512;
}
bool sd_write_block(uint32_t lba, const uint8_t *buf)
{
    return !fseek(img, (long)lba * 512, SEEK_SET) && fwrite(buf, 1, 512, img) == 512;
}
bool sd_write_start(uint32_t lba, const uint8_t *buf, uint32_t n)
{
    if (dma_n || broken) return false;
    dma_lba = lba; dma_buf = buf; dma_n = n; busy = write_polls;
    return true;
}
sd_result_t sd_write_poll(void)
{
    if (!dma_n) return SD_DONE;
    if (stall || busy-- > 0) return SD_BUSY;
    for (uint32_t i = 0; i < dma_n; i++) sd_write_block(dma_lba + i, dma_buf + 512 * i);   // data read at the end, as DMA might
    dma_n = 0;
    return SD_DONE;
}

#define CHECK(x) do { if (!(x)) { printf("FAIL line %d: %s  [%s]\n", __LINE__, #x, sdlog_status()); exit(1); } } while (0)

// ---- a flight, 1 ms steps as in main() ----
static void sample(int i, fl_sample_t *out, bool also_ram)
{
    ctrl_out_t o = { 0 };
    for (int k = 0; k < 2; k++) o.angle_sp[k] = 0.01f * (k + 1);
    for (int k = 0; k < 3; k++) {
        o.rate[k] = 0.002f * (i % 100) - 0.05f * k;
        o.torque[k] = 0.0001f * (i % 77) - 0.002f * k;
        o.integ[k] = 0.001f * k;
    }
    o.rate_sp[2] = 0.3f;
    fl_extra_t x = { 1.5f, -2.5f, 1.01f, 0.9f, 7, 0.4f, -0.4f, 123, 110, -12, 100, 15.5f, 1 };
    float g[3] = { 1.0f + i % 13, -2.0f - i % 7, 0.5f };
    uint16_t m[4] = { 1500, 1501, (uint16_t)(1400 + i % 200), 1503 };
    flightlog_pack(out, 0.1f * (i % 90), -0.2f * (i % 45), g, &o, 1490, m, 11.73f, &x);
    if (also_ram) flightlog_add(0.1f * (i % 90), -0.2f * (i % 45), g, &o, 1490, m, 11.73f, &x);
}

static void run_ms(int ms, bool armed, int *count, bool also_ram)
{
    for (int t = 0; t < ms; t++) {
        now_ms++;
        sdlog_poll(now_ms);
        if (armed) {
            float g[3] = { 10, 20, -30 }, a[3] = { 0.1f, -0.2f, -1.0f };
            sdlog_tick_t k = { .imu = { { { 164, -328, 16 }, { 2048, -1024, -2048 } },
                                        { { -164, 328, -16 }, { 1024, 2048, -4096 } } },
                               .t_us = { (uint16_t)(now_ms * 1000u), (uint16_t)(now_ms * 1000u + 40u) },
                               .flags = now_ms % 100 ? 0x0F : 0x07, .temp = { 3150, 3475 } };
            if (sdlog_accumulate(g, a, &k)) {
                fl_sample_t s;
                sample((*count)++, &s, also_ram);
                sdlog_extra_t x = { .rc = { 1501, 1502, 1003, 1504, 2000, 1000, 1700, 1508, 1509, 1510 },
                                    .link = 1, .yaw = -1234 };
                sdlog_push(&s, &x, now_ms);
            }
        } else if (sdlog_close_due(now_ms)) {
            sdlog_prepare();
        }
    }
}

static const sdlog_info_t info = { SDLOG_DIV, { 0.035f, 0.035f, 0.2f }, { 0.04f, 0.04f, 0.05f }, { 0, 0, 0 }, 3, 0.25f, -0.5f,
                                   { { 0.1f, 0.2f, 0.3f }, { 1.0f, 2.0f, 3.0f } } };

int main(int argc, char **argv)
{
    img = fopen(argv[1], "r+b");
    CHECK(img);
    write_polls = 3;

    sdlog_prepare();
    printf("boot: %s\n", sdlog_status());
    CHECK(strstr(sdlog_status(), "ready, next LOG0001.BIN"));
    sdlog_prepare();                               // unused file is reused (power cycle, key s)
    CHECK(strstr(sdlog_status(), "LOG0001.BIN"));

    // Flight 1: 20 s, several times round the ring, one 0.5 s card stall that the ring covers.
    int n = 0;
    flightlog_clear();
    sdlog_start(&info, now_ms);
    run_ms(8000, true, &n, true);
    stall = true;  run_ms(500, true, &n, true);
    stall = false; run_ms(3900, true, &n, true);
    baro_event_t ev = { .n = 8, .cfg_ok = 1, .cfg = { 0x53, 0x20, 0xF7, 0x00 }, .temp_c = { 25.5f, 3.25f },
                        .i2c_ok = 1000, .i2c_err = 2 };
    for (int i = 0; i < 8; i++) { ev.rdy[i] = 0xF7; ev.pa[i] = i < 4 ? 101000.0f : 101800.0f; ev.raw[i][0] = i; }
    sdlog_event(&ev, now_ms - 100);                // a barometer step in the middle of the flight
    dump = fopen("ram.csv", "w");                  // what console key `l` prints for the same flight
    sdlog_stop("SwA", now_ms);
    flightlog_dump_start("SwA");
    for (int i = 0; i < 10000; i++) flightlog_dump_tick();
    fclose(dump); dump = NULL;
    run_ms(2000, false, &n, false);
    printf("flight 1: %d records; then %s\n", n, sdlog_status());
    CHECK(n == 3100);
    CHECK(strstr(sdlog_status(), "next LOG0002.BIN"));

    // Flight 2: card stalls 2 s (records are dropped, logging goes on), then re-arm before the close.
    n = 0;
    sdlog_start(&info, now_ms);
    run_ms(1000, true, &n, false);
    stall = true;  run_ms(2000, true, &n, false);
    stall = false; run_ms(1000, true, &n, false);
    sdlog_stop("tilted too far", now_ms);
    run_ms(300, false, &n, false);
    sdlog_start(&info, now_ms);
    run_ms(1000, true, &n, false);
    sdlog_stop("SwA", now_ms);
    sdlog_prepare();                               // key `s` right after a flight must lose nothing
    CHECK(strstr(sdlog_status(), "next LOG0003.BIN"));

    // Flight 3: the card fails in the air; the file keeps what was written.
    sdlog_start(&info, now_ms);
    run_ms(2000, true, &n, false);
    broken = true; run_ms(1000, true, &n, false);
    CHECK(strstr(sdlog_status(), "stopped, write failed"));
    sdlog_stop("radio link lost", now_ms);
    broken = false;
    run_ms(2000, false, &n, false);
    CHECK(strstr(sdlog_status(), "next LOG0004.BIN"));

    // Flight 4: power lost while armed: the file stays at 64 MB with the data at the start.
    sdlog_start(&info, now_ms);
    run_ms(3000, true, &n, false);
    fclose(img);

    // Copy the files out for the converter.
    img = fopen(argv[1], "r+b");
    sd_init();
    static FATFS fs;
    CHECK(f_mount(&fs, "", 1) == FR_OK);
    for (int k = 1; k <= 4; k++) {
        char name[16];
        static FIL f;
        static uint8_t buf[65536];
        snprintf(name, sizeof(name), "LOG%04d.BIN", k);
        CHECK(f_open(&f, name, FA_READ) == FR_OK);
        printf("%s %lu bytes\n", name, (unsigned long)f_size(&f));
        FILE *out = fopen(name, "wb");
        UINT got;
        while (f_read(&f, buf, sizeof(buf), &got) == FR_OK && got) fwrite(buf, 1, got, out);
        fclose(out);
        f_close(&f);
    }
    // The same files over USB (scripts/sdpull.py reads this in run.sh).
    usb = fopen("usb.bin", "wb");
    command("@L\r");
    command("@G1\r");
    command("@G4\r");                 // left at 64 MB by the power cut
    command("@G9\r");
    fclose(usb);
    // Arming or a key ends a transfer at once.
    usb = fopen("aborted.bin", "wb");
    for (const char *c = "@G1\r"; *c; c++) sdxfer_key(*c, false);
    sdxfer_poll(true, false);
    sdxfer_poll(true, true);
    CHECK(!sdxfer_active());
    for (const char *c = "@G1\r"; *c; c++) sdxfer_key(*c, false);
    CHECK(sdxfer_key('x', false) && !sdxfer_active());
    fclose(usb);
    CHECK(!sdxfer_key('s', false));    // ordinary keys pass
    fclose(img);
    return 0;
}

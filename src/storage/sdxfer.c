#include "sdxfer.h"
#include "sdlog.h"
#include "ff.h"
#include "console.h"
#include <stdio.h>
#include <string.h>

#define FRAME_DATA 0x01
#define FRAME_END  0x02

static enum { X_IDLE, X_LIST, X_GET, X_FLUSH } state;
static DIR dir;
static FIL file;
static bool file_open;
static uint8_t out[3 + 512];             // what is being sent: a line or a frame
static unsigned out_len, out_pos;
static uint32_t crc, total, session;
static char cmd[8];
static int cmd_len = -1;                 // -1: not in a command

bool sdxfer_active(void) { return state != X_IDLE; }

static uint32_t crc32_add(uint32_t c, const uint8_t *p, unsigned n)
{
    c = ~c;
    while (n--) {
        c ^= *p++;
        for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    }
    return ~c;
}

static void send_text(const char *s)
{
    out_len = (unsigned)strlen(s);
    memcpy(out, s, out_len);
    out_pos = 0;
}

static void stop(void)
{
    if (file_open) f_close(&file);
    file_open = false;
    state = X_IDLE;
    out_len = out_pos = 0;
}

static void file_name(char *name, size_t len, unsigned n) { snprintf(name, len, "LOG%04u.BIN", n % 10000u); }

static void start(void)
{
    char *p = cmd + 1;
    unsigned n = 0;
    while (*p >= '0' && *p <= '9') n = n * 10 + (unsigned)(*p++ - '0');
    if (cmd[0] == 'L') {
        if (f_opendir(&dir, "") != FR_OK) { send_text("SDF end\r\n"); state = X_FLUSH; return; }
        out_len = out_pos = 0;
        state = X_LIST;
    } else if (cmd[0] == 'G' && n && !*p) {
        char name[16];
        file_name(name, sizeof(name), n);
        if (f_open(&file, name, FA_READ) != FR_OK) {
            send_text("SDG error,no such file\r\n");
            state = X_FLUSH;
            return;
        }
        file_open = true;
        crc = total = session = 0;
        char line[24];
        snprintf(line, sizeof(line), "SDG,%u\r\n", n);
        send_text(line);
        state = X_GET;
    }
}

bool sdxfer_key(int c, bool armed)
{
    if (state != X_IDLE) { stop(); return true; }
    if (c == '@') { cmd_len = 0; return true; }
    if (cmd_len < 0) return false;
    if (c != '\r' && c != '\n') {
        if (cmd_len < (int)sizeof(cmd) - 1) cmd[cmd_len++] = (char)c;
        else cmd_len = -1;
        return true;
    }
    cmd[cmd_len] = '\0';
    cmd_len = -1;
    if (armed) console_printf("disarm first (SwA up)\r\n");
    else start();
    return true;
}

// One directory entry; lists it if it is a log with something in it.
static void list_step(void)
{
    FILINFO info;
    if (f_readdir(&dir, &info) != FR_OK || !info.fname[0]) {
        f_closedir(&dir);
        send_text("SDF end\r\n");
        state = X_FLUSH;
        return;
    }
    const char *p = info.fname;
    if (strncmp(p, "LOG", 3) || strlen(p) != 11 || strcmp(p + 7, ".BIN")) return;
    unsigned n = 0, i = 3;
    while (i < 7 && p[i] >= '0' && p[i] <= '9') n = n * 10 + (unsigned)(p[i++] - '0');
    if (i != 7 || f_open(&file, p, FA_READ) != FR_OK) return;
    sdlog_rec_t r;
    UINT got = 0;
    bool logged = f_read(&file, &r, 16, &got) == FR_OK && got == 16
                  && r.magic == SDLOG_MAGIC && r.type == SDLOG_HEADER;
    f_close(&file);
    if (!logged) return;                             // an unused, prepared file
    char line[64];
    snprintf(line, sizeof(line), "SDF,%u,%lu,%08lx\r\n", n, (unsigned long)info.fsize, (unsigned long)r.session);
    send_text(line);
}

// The next sector of the file, or the end frame once the log stops.
static void get_step(void)
{
    UINT got = 0;
    uint8_t *data = out + 3;
    if (f_read(&file, data, 512, &got) != FR_OK) {
        stop();                                      // the host sees the transfer stop short
        return;
    }
    sdlog_rec_t r;
    memcpy(&r, data, 16);
    bool good = got == 512 && r.magic == SDLOG_MAGIC && (total ? r.session == session : r.type == SDLOG_HEADER);
    if (good) {
        session = r.session;
        out[0] = FRAME_DATA;
        out[1] = 512 & 0xFF;
        out[2] = 512 >> 8;
        crc = crc32_add(crc, data, 512);
        total += 512;
        out_len = 3 + 512;
    } else {
        out[0] = FRAME_END;
        memcpy(out + 1, &crc, 4);
        memcpy(out + 5, &total, 4);
        out_len = 9;
        f_close(&file);
        file_open = false;
        state = X_FLUSH;
    }
    out_pos = 0;
}

void sdxfer_poll(bool connected, bool armed)
{
    if (state == X_IDLE) return;
    if (!connected || armed) { stop(); return; }
    if (out_pos < out_len) {
        out_pos += (unsigned)console_write(out + out_pos, (int)(out_len - out_pos));
        return;
    }
    if (state == X_LIST) list_step();
    else if (state == X_GET) get_step();
    else stop();
}

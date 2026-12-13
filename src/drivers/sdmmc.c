#include "sdmmc.h"
#include "gpio.h"
#include "time.h"
#include "watchdog.h"
#include <string.h>

#define SD SDMMC1

static sd_card_t card;
static const char *err = "not initialised";
static uint32_t resp[4];
static uint32_t cmd_timeout_ms = 100;     // shortened while the control loop is running

#define R1_ERRORS 0xFDFFE008u             // error bits of the card status (R1)

enum { R_NONE = 0, R_SHORT = 1, R_SHORT_NOCRC = 2, R_LONG = 3 };
#define ICR_ALL 0x1FFFFFFFu
#define ICR_STATIC (SDMMC_ICR_CCRCFAILC | SDMMC_ICR_DCRCFAILC | SDMMC_ICR_CTIMEOUTC | SDMMC_ICR_DTIMEOUTC \
                  | SDMMC_ICR_TXUNDERRC | SDMMC_ICR_RXOVERRC | SDMMC_ICR_CMDRENDC | SDMMC_ICR_CMDSENTC \
                  | SDMMC_ICR_DATAENDC | SDMMC_ICR_DBCKENDC | SDMMC_ICR_DABORTC | SDMMC_ICR_IDMATEC)

const sd_card_t *sd_card(void) { return &card; }
const char *sd_error(void) { return err; }

static bool fail(const char *what) { err = what; return false; }

// One command. `flags`: SDMMC_CMD_CMDTRANS for a data command (the data path starts after the
// response), SDMMC_CMD_CMDSTOP for the command that ends a transfer.
static bool command(uint32_t idx, uint32_t arg, int rtype, uint32_t flags, const char *what)
{
    SD->ICR = ICR_STATIC;
    SD->ARG = arg;
    SD->CMD = idx | ((uint32_t)rtype << SDMMC_CMD_WAITRESP_Pos) | flags | SDMMC_CMD_CPSMEN;
    uint32_t t = millis();
    for (;;) {
        uint32_t sta = SD->STA;
        if (rtype == R_NONE ? (sta & SDMMC_STA_CMDSENT) : (sta & (SDMMC_STA_CMDREND | SDMMC_STA_CCRCFAIL | SDMMC_STA_CTIMEOUT))) {
            if (sta & SDMMC_STA_CTIMEOUT) return fail(what);
            if ((sta & SDMMC_STA_CCRCFAIL) && rtype != R_SHORT_NOCRC) return fail(what);
            break;
        }
        if (millis() - t > cmd_timeout_ms) return fail(what);
    }
    SD->ICR = ICR_STATIC;
    resp[0] = SD->RESP1; resp[1] = SD->RESP2; resp[2] = SD->RESP3; resp[3] = SD->RESP4;
    return true;
}

static bool wait_not_busy(void)
{
    uint32_t t = millis();
    while (SD->STA & SDMMC_STA_BUSYD0) if (millis() - t > 500) return fail("card busy");
    return true;
}

static bool acmd(uint32_t idx, uint32_t arg, int rtype, const char *what)
{
    return command(55, card.rca << 16, R_SHORT, false, "CMD55") && command(idx, arg, rtype, false, what);
}

static enum { W_IDLE, W_DATA, W_PROG } wstate;
static uint32_t wsince, wpolled;

bool sd_init(void)
{
    memset(&card, 0, sizeof(card));
    wstate = W_IDLE;
    cmd_timeout_ms = 100;
    RCC->AHB3RSTR |= RCC_AHB3RSTR_SDMMC1RST;        // drop whatever an earlier error left behind
    RCC->AHB3RSTR &= ~RCC_AHB3RSTR_SDMMC1RST;
    RCC->AHB3ENR |= RCC_AHB3ENR_SDMMC1EN;
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOCEN | RCC_AHB4ENR_GPIODEN;
    for (unsigned p = 8; p <= 12; p++) gpio_config(GPIOC, p, GPIO_AF, 12, GPIO_SPEED_VHIGH);
    gpio_config(GPIOD, 2, GPIO_AF, 12, GPIO_SPEED_VHIGH);
    GPIOC->PUPDR |= (1u << 16) | (1u << 18) | (1u << 20) | (1u << 22);   // pull-ups on D0..D3
    GPIOD->PUPDR |= (1u << 4);                                           // and on CMD

    SD->POWER = 0;
    delay_ms(2);
    SD->CLKCR = 125;                                // 100 MHz / (2 * 125) = 400 kHz while identifying
    SD->POWER = 3;                                  // power on
    delay_ms(10);                                   // 74+ clocks

    if (!command(0, 0, R_NONE, false, "CMD0 (no card?)")) return false;
    delay_ms(2);
    bool v2 = command(8, 0x1AA, R_SHORT, false, "CMD8") && (resp[0] & 0xFFF) == 0x1AA;
    uint32_t t = millis();
    for (;;) {
        if (!acmd(41, (v2 ? 0x40000000u : 0) | 0x00FF8000u, R_SHORT_NOCRC, "ACMD41")) return false;
        if (resp[0] & 0x80000000u) break;
        if (millis() - t > 1000) return fail("card never ready (ACMD41)");
        watchdog_feed();
        delay_ms(5);
    }
    card.ocr = resp[0];
    card.sdhc = (resp[0] & 0x40000000u) != 0;
    if (!command(2, 0, R_LONG, false, "CMD2")) return false;
    for (int i = 0; i < 4; i++) for (int b = 0; b < 4; b++) card.cid[i * 4 + b] = (uint8_t)(resp[i] >> (24 - 8 * b));
    if (!command(3, 0, R_SHORT, false, "CMD3")) return false;
    card.rca = resp[0] >> 16;
    if (!command(9, card.rca << 16, R_LONG, false, "CMD9")) return false;
    if (((resp[0] >> 30) & 3) == 1) {               // CSD v2: C_SIZE bits 69..48
        uint32_t c_size = ((resp[1] & 0x3F) << 16) | (resp[2] >> 16);
        card.sectors = (c_size + 1) * 1024;
    } else {                                        // CSD v1
        uint32_t c_size = ((resp[1] >> 30) & 3) | ((resp[1] & 0x3FF) << 2);
        uint32_t mult = (resp[2] >> 15) & 7, read_bl = (resp[1] >> 16) & 15;
        card.sectors = (c_size + 1) * (1u << (mult + 2)) * (1u << read_bl) / 512;
    }
    if (!command(7, card.rca << 16, R_SHORT, false, "CMD7")) return false;
    if (!wait_not_busy()) return false;
    if (!acmd(6, 2, R_SHORT, "ACMD6 (4-bit)")) return false;
    SD->CLKCR = 2 | (1u << SDMMC_CLKCR_WIDBUS_Pos) | SDMMC_CLKCR_HWFC_EN;   // 25 MHz, 4-bit
    delay_ms(1);
    card.ok = true;
    err = "ok";
    return true;
}

// Card status (CMD13): true once the card is back in the transfer state and can take data.
static bool card_ready(bool *ready)
{
    *ready = false;
    if (!command(13, card.rca << 16, R_SHORT, 0, "CMD13")) return false;
    if (resp[0] & R1_ERRORS) return fail("card status error");
    *ready = (resp[0] & (1u << 8)) && ((resp[0] >> 9) & 15) == 4;
    return true;
}

// Ends a transfer that went wrong.
static void abort_transfer(void)
{
    const char *why = err;
    SD->IDMACTRL = 0;
    command(12, 0, R_SHORT, SDMMC_CMD_CMDSTOP, "CMD12");
    SD->DCTRL |= SDMMC_DCTRL_FIFORST;
    SD->ICR = ICR_STATIC;
    err = why;
}

bool sd_read_block(uint32_t lba, uint8_t *buf)
{
    if (!card.ok || wstate != W_IDLE) return fail("no card or busy");
    SD->DTIMER = 0xFFFFFFFFu;
    SD->DLEN = 512;
    SD->DCTRL = (9u << SDMMC_DCTRL_DBLOCKSIZE_Pos) | SDMMC_DCTRL_DTDIR | SDMMC_DCTRL_FIFORST;
    SD->IDMACTRL = 0;
    if (!command(17, card.sdhc ? lba : lba * 512, R_SHORT, SDMMC_CMD_CMDTRANS, "CMD17")) return false;
    uint32_t t = millis();
    unsigned n = 0;
    for (;;) {
        uint32_t sta = SD->STA;
        if (sta & (SDMMC_STA_DCRCFAIL | SDMMC_STA_DTIMEOUT | SDMMC_STA_RXOVERR)) {
            fail("read data error"); abort_transfer(); return false;
        }
        while (!(SD->STA & SDMMC_STA_RXFIFOE) && n < 128) {
            uint32_t w = SD->FIFO;
            memcpy(buf + 4 * n++, &w, 4);
        }
        if (n >= 128) break;
        if (millis() - t > 200) { fail("read timeout"); abort_transfer(); return false; }
    }
    t = millis();
    while (!(SD->STA & SDMMC_STA_DATAEND)) if (millis() - t > 50) break;
    SD->ICR = ICR_STATIC;
    return true;
}

bool sd_write_block(uint32_t lba, const uint8_t *buf)
{
    if (!card.ok || wstate != W_IDLE) return fail("no card or busy");
    SD->DTIMER = 0xFFFFFFFFu;
    SD->DLEN = 512;
    SD->DCTRL = 9u << SDMMC_DCTRL_DBLOCKSIZE_Pos;
    SD->IDMACTRL = 0;
    if (!command(24, card.sdhc ? lba : lba * 512, R_SHORT, SDMMC_CMD_CMDTRANS, "CMD24")) return false;
    if (resp[0] & R1_ERRORS) { fail("CMD24 status"); abort_transfer(); return false; }
    uint32_t t = millis();
    unsigned n = 0;
    for (;;) {
        uint32_t sta = SD->STA;
        if (sta & (SDMMC_STA_DCRCFAIL | SDMMC_STA_DTIMEOUT | SDMMC_STA_TXUNDERR)) {
            fail("write data error"); abort_transfer(); return false;
        }
        if (sta & SDMMC_STA_DATAEND) break;
        if (n < 128 && (sta & SDMMC_STA_TXFIFOHE))
            for (int i = 0; i < 8; i++) {
                uint32_t w;
                memcpy(&w, buf + 4 * n++, 4);
                SD->FIFO = w;
            }
        if (millis() - t > 500) { fail("write timeout"); abort_transfer(); return false; }
    }
    SD->ICR = ICR_STATIC;
    t = millis();
    for (;;) {                                      // the card programs the block
        bool ready;
        if (!card_ready(&ready)) return false;
        if (ready) return true;
        if (millis() - t > 750) return fail("card busy");
        watchdog_feed();
    }
}

bool sd_write_start(uint32_t lba, const uint8_t *buf, uint32_t blocks)
{
    if (!card.ok || wstate != W_IDLE) return fail("no card or busy");
    cmd_timeout_ms = 2;
    SD->DTIMER = 0xFFFFFFFFu;
    SD->DLEN = blocks * 512;
    SD->DCTRL = 9u << SDMMC_DCTRL_DBLOCKSIZE_Pos;
    SD->IDMABASE0 = (uint32_t)buf;
    SD->IDMACTRL = SDMMC_IDMA_IDMAEN;
    bool ok = command(25, card.sdhc ? lba : lba * 512, R_SHORT, SDMMC_CMD_CMDTRANS, "CMD25");
    if (ok && (resp[0] & R1_ERRORS)) ok = fail("CMD25 status");
    if (!ok) abort_transfer();
    cmd_timeout_ms = 100;
    if (!ok) return false;
    wstate = W_DATA;
    wsince = millis();
    return true;
}

static sd_result_t write_step(void)
{
    uint32_t now = millis();
    if (wstate == W_DATA) {
        uint32_t sta = SD->STA;
        if (sta & (SDMMC_STA_DCRCFAIL | SDMMC_STA_DTIMEOUT | SDMMC_STA_TXUNDERR)) {
            fail("write data error");
        } else if (sta & SDMMC_STA_DATAEND) {
            SD->IDMACTRL = 0;
            SD->ICR = ICR_STATIC;
            if (command(12, 0, R_SHORT, SDMMC_CMD_CMDSTOP, "CMD12")) {
                SD->ICR = ICR_STATIC;
                wstate = W_PROG;
                wsince = wpolled = now;
                return SD_BUSY;
            }
        } else if (now - wsince > 1000) {
            fail("write timeout");
        } else {
            return SD_BUSY;
        }
    } else {
        if (now == wpolled) return SD_BUSY;         // ask the card once a millisecond
        wpolled = now;
        bool ready;
        if (card_ready(&ready)) {
            if (ready) { wstate = W_IDLE; return SD_DONE; }
            if (now - wsince <= 1000) return SD_BUSY;
            fail("card busy");
        }
    }
    abort_transfer();
    wstate = W_IDLE;
    return SD_FAILED;
}

sd_result_t sd_write_poll(void)
{
    if (wstate == W_IDLE) return SD_DONE;
    cmd_timeout_ms = 2;
    sd_result_t r = write_step();
    cmd_timeout_ms = 100;
    return r;
}

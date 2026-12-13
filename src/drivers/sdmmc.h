// microSD card on SDMMC1 (Matek H743-SLIM V3: PC8..PC11 = D0..D3, PC12 = CK, PD2 = CMD).
// Stage 1: identify the card and read blocks by polling (console key `s`, disarmed only).
#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool     ok;
    bool     sdhc;          // block addressed (>= 4 GB cards)
    uint32_t rca;
    uint32_t sectors;       // 512-byte sectors (0 if unknown)
    uint8_t  cid[16];
    uint32_t ocr;
} sd_card_t;

// Powers up the interface and the card, 4-bit bus at 25 MHz. Blocks up to ~1.2 s. Returns false
// with sd_error() saying where it stopped.
bool sd_init(void);
const sd_card_t *sd_card(void);
const char *sd_error(void);
// Reads one 512-byte block by polling. Blocks about 1 ms.
bool sd_read_block(uint32_t lba, uint8_t *buf);

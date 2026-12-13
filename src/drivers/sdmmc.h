// microSD card on SDMMC1 (Matek H743-SLIM V3: PC8..PC11 = D0..D3, PC12 = CK, PD2 = CMD).
// Blocks are read and written by polling (for the file system, disarmed only). The flight log uses
// sd_write_start / sd_write_poll, which move the data by DMA and never wait for the card.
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
// Reads or writes one 512-byte block by polling. A read blocks about 1 ms, a write until the card
// has programmed the block (a few ms, at worst some hundred).
bool sd_read_block(uint32_t lba, uint8_t *buf);
bool sd_write_block(uint32_t lba, const uint8_t *buf);

// Starts a write of `blocks` blocks. `buf` must be word aligned, in AXI SRAM (the DMA of SDMMC1
// reaches no other RAM) and stay unchanged until sd_write_poll stops returning SD_BUSY.
typedef enum { SD_BUSY, SD_DONE, SD_FAILED } sd_result_t;
bool sd_write_start(uint32_t lba, const uint8_t *buf, uint32_t blocks);
// Advances the write started above; returns in microseconds. SD_DONE when nothing is pending.
sd_result_t sd_write_poll(void);

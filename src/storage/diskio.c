// FatFs disk layer on top of the SD driver (polling, disarmed only). The watchdog is fed per
// block: after the first arm it is running, and preparing a file takes a while.
#include "ff.h"
#include "diskio.h"
#include "drivers/sdmmc.h"
#include "watchdog.h"

DSTATUS disk_status(BYTE pdrv) { return pdrv == 0 && sd_card()->ok ? 0 : STA_NOINIT; }

DSTATUS disk_initialize(BYTE pdrv)
{
    if (pdrv != 0) return STA_NOINIT;
    if (!sd_card()->ok) sd_init();
    return disk_status(pdrv);
}

DRESULT disk_read(BYTE pdrv, BYTE *buff, LBA_t sector, UINT count)
{
    if (disk_status(pdrv)) return RES_NOTRDY;
    for (UINT i = 0; i < count; i++) {
        watchdog_feed();
        if (!sd_read_block((uint32_t)sector + i, buff + 512 * i)) return RES_ERROR;
    }
    return RES_OK;
}

DRESULT disk_write(BYTE pdrv, const BYTE *buff, LBA_t sector, UINT count)
{
    if (disk_status(pdrv)) return RES_NOTRDY;
    for (UINT i = 0; i < count; i++) {
        watchdog_feed();
        if (!sd_write_block((uint32_t)sector + i, buff + 512 * i)) return RES_ERROR;
    }
    return RES_OK;
}

DRESULT disk_ioctl(BYTE pdrv, BYTE cmd, void *buff)
{
    if (disk_status(pdrv)) return RES_NOTRDY;
    switch (cmd) {
    case CTRL_SYNC:        return RES_OK;            // every write already waits for the card
    case GET_SECTOR_COUNT: *(LBA_t *)buff = sd_card()->sectors; return RES_OK;
    case GET_SECTOR_SIZE:  *(WORD *)buff = 512; return RES_OK;
    case GET_BLOCK_SIZE:   *(DWORD *)buff = 1; return RES_OK;
    default:               return RES_PARERR;
    }
}

// Sends the SD card logs to the computer over the USB console (scripts/sdpull.py). Disarmed only.
//
// Commands, ended by '\r':
//   @L      lists the files that hold a log: "SDF,<number>,<bytes on card>,<session>" lines, then "SDF end".
//   @G<n>   sends LOGn: "SDG,<n>", then frames 0x01 <u16 length> <data>, then 0x02 <u32 crc32> <u32 total>.
//           Only the logged part is sent: a file left at 64 MB by a power cut ends at its last record.
//           "SDG error,<why>" instead of any of it if the file cannot be read.
// Numbers are little endian; the CRC is zlib's. Any other key, arming or unplugging ends a transfer.
#pragma once
#include <stdbool.h>

// Takes a key from the console. True if it was part of a command (or ended a transfer).
bool sdxfer_key(int c, bool armed);
// Every pass of the main loop: sends what fits in the USB buffer. Never waits for USB.
void sdxfer_poll(bool connected, bool armed);
bool sdxfer_active(void);

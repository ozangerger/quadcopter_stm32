// Text console over USB CDC. Output is dropped when no terminal is open.
#pragma once
#include <stdbool.h>

void console_init(void);
void console_task(void);                 // call often from the main loop
bool console_connected(void);
void console_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
int  console_getc(void);                 // -1 if nothing received
// Binary output: takes what fits in the USB buffer now and returns how many bytes that was.
int  console_write(const void *data, int len);

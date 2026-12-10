/* Single-channel X1 encoder (rising edge only, no direction):
 * same GPIO v1 event ABI as tools/hw_tests/encoder_x1_single_test.c */
#ifndef TT02_HW_ENCODER_X1_H
#define TT02_HW_ENCODER_X1_H

#ifdef __cplusplus
extern "C" {
#endif

/* Request rising-edge events on one line. Returns non-blocking event fd or -1. */
int encoder_open(const char *gpiochip, unsigned line, const char *label);

/* Wait up to timeout_ms, then drain pending rising edges (max 512).
 * Returns number of edges read (>=0) or -1 on error. */
int encoder_read_edges(int fd, int timeout_ms);

void encoder_close(int fd);

#ifdef __cplusplus
}
#endif

#endif

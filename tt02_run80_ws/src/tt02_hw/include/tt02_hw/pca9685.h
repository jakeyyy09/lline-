/* PCA9685 PWM driver: same register sequence as tools/hw_tests/steering_radius_test.c */
#ifndef TT02_HW_PCA9685_H
#define TT02_HW_PCA9685_H

#ifdef __cplusplus
extern "C" {
#endif

/* Open I2C device, set prescale, write initial pulses and wake the chip.
 * Returns file descriptor (>=0) or -1 (errno set). */
int pca9685_open(const char *i2c_dev, int addr, int prescale,
                 int steer_ch, int steer_center_us,
                 int esc_ch, int neutral_us);

/* Write one pulse width in microseconds: ticks = round(us * 25 / 61). */
int pca9685_pulse(int fd, int ch, int us);

void pca9685_close(int fd);

#ifdef __cplusplus
}
#endif

#endif

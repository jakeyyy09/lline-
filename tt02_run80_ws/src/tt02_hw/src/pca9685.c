#include "tt02_hw/pca9685.h"

#include <errno.h>
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <math.h>
#include <stdint.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

static int reg(int fd, uint8_t r, uint8_t v)
{
    uint8_t b[] = {r, v};
    return write(fd, b, 2) == 2 ? 0 : -1;
}

int pca9685_pulse(int fd, int ch, int us)
{
    if (fd < 0 || ch < 0 || ch > 15) { errno = EINVAL; return -1; }
    int n = (int)lround(us * 25.0 / 61.0);
    if (n < 0) n = 0;
    if (n > 4095) n = 4095;
    uint8_t b[] = {(uint8_t)(6 + 4 * ch), 0, 0,
                   (uint8_t)(n & 255), (uint8_t)((n >> 8) & 15)};
    return write(fd, b, 5) == 5 ? 0 : -1;
}

int pca9685_open(const char *i2c_dev, int addr, int prescale,
                 int steer_ch, int steer_center_us,
                 int esc_ch, int neutral_us)
{
    int fd = open(i2c_dev, O_RDWR | O_CLOEXEC);
    if (fd < 0) return -1;
    if (ioctl(fd, I2C_SLAVE, addr) < 0) goto fail;
    /* MODE1: sleep + auto-increment, PRESCALE, MODE2: totem-pole output */
    if (reg(fd, 0x00, 0x30) < 0 || reg(fd, 0xFE, (uint8_t)prescale) < 0 ||
        reg(fd, 0x01, 0x04) < 0) goto fail;
    if (pca9685_pulse(fd, esc_ch, neutral_us) < 0 ||
        pca9685_pulse(fd, steer_ch, steer_center_us) < 0) goto fail;
    if (reg(fd, 0x00, 0x20) < 0) goto fail;          /* wake */
    struct timespec d = {0, 5000000};
    nanosleep(&d, NULL);
    if (reg(fd, 0x00, 0xA0) < 0) goto fail;          /* restart + AI */
    return fd;
fail:
    {
        int saved = errno;
        close(fd);
        errno = saved;
    }
    return -1;
}

void pca9685_close(int fd)
{
    if (fd >= 0) close(fd);
}

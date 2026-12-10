#define _GNU_SOURCE
#include "tt02_hw/encoder_x1.h"

#include <errno.h>
#include <fcntl.h>
#include <linux/gpio.h>
#include <poll.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

int encoder_open(const char *gpiochip, unsigned line, const char *label)
{
    int chip = open(gpiochip, O_RDONLY | O_CLOEXEC);
    if (chip < 0) return -1;
    struct gpioevent_request req;
    memset(&req, 0, sizeof req);
    req.lineoffset = line;
    req.handleflags = GPIOHANDLE_REQUEST_INPUT;
    req.eventflags = GPIOEVENT_REQUEST_RISING_EDGE;
    snprintf(req.consumer_label, sizeof req.consumer_label, "%s",
             label ? label : "tt02_encoder");
    if (ioctl(chip, GPIO_GET_LINEEVENT_IOCTL, &req) < 0) {
        int saved = errno;
        close(chip);
        errno = saved;
        return -1;
    }
    close(chip);
    int flags = fcntl(req.fd, F_GETFL);
    if (flags < 0 || fcntl(req.fd, F_SETFL, flags | O_NONBLOCK) < 0) {
        int saved = errno;
        close(req.fd);
        errno = saved;
        return -1;
    }
    return req.fd;
}

int encoder_read_edges(int fd, int timeout_ms)
{
    struct pollfd p = {.fd = fd, .events = POLLIN};
    int r = poll(&p, 1, timeout_ms);
    if (r < 0) return errno == EINTR ? 0 : -1;
    if (r == 0) return 0;
    if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) { errno = EIO; return -1; }
    int edges = 0;
    for (int i = 0; i < 512; ++i) {
        struct gpioevent_data ev;
        ssize_t n = read(fd, &ev, sizeof ev);
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) break;
        if (n < 0 && errno == EINTR) continue;
        if (n != (ssize_t)sizeof ev) { errno = EIO; return -1; }
        if (ev.id == GPIOEVENT_EVENT_RISING_EDGE) ++edges;
    }
    return edges;
}

void encoder_close(int fd)
{
    if (fd >= 0) close(fd);
}

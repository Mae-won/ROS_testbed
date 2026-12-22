#include <cstdio>
#include <fcntl.h>
#include <unistd.h>
#include <time.h>
#include <poll.h>
#include <cerrno>

int main()
{
    unsigned long long prev_seq = 0;

    int fd = open("/dev/virtual_sensor",
                  O_RDONLY | O_NONBLOCK);

    if (fd < 0) {
        perror("open");
        return 1;
    }

    struct pollfd pfd = {};
    pfd.fd = fd;
    pfd.events = POLLIN;

    while (true)
    {
        int ret = poll(&pfd, 1, 500);

        if (ret == 0) {
            printf("[TIMEOUT] No sensor data\n");
            continue;
        }

        if (ret < 0) {
            if (errno == EINTR)
                continue;

            perror("poll");
            break;
        }

        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL))
            break;

        if (!(pfd.revents & POLLIN))
            continue;

        char buf[128] = {};
        ssize_t len = read(fd, buf, sizeof(buf) - 1);

        if (len < 0) {
            if (errno == EAGAIN)
                continue;

            perror("read");
            break;
        }

        if (len == 0)
            continue;

        struct timespec now;
        clock_gettime(CLOCK_MONOTONIC, &now);

        unsigned long long seq, ts;
        int lat, lon;

        if (sscanf(buf, "%llu,%llu,%d,%d",
                   &seq, &ts, &lat, &lon) != 4)
            continue;

        unsigned long long now_ns =
            now.tv_sec * 1000000000ULL + now.tv_nsec;

        double age_ms =
            (now_ns - ts) / 1000000.0;

        unsigned long long missed =
            (prev_seq && seq > prev_seq)
            ? seq - prev_seq - 1 : 0;

        printf("SEQ: %llu | Age: %.3f ms | "
               "Missed: %llu | GNSS: %.6f, %.6f\n",
               seq, age_ms, missed,
               lat / 1000000.0,
               lon / 1000000.0);

        prev_seq = seq;
    }

    close(fd);
    return 0;
}

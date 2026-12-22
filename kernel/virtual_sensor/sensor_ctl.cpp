#include <iostream>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <cstring>
#include <cstdlib>
#include <cstdio>
#include "sensor_ioctl.h"

int main(int argc, char **argv)
{
    if (argc < 2) {
        printf("Usage: %s start|stop|period <ms>\n",
               argv[0]);
        return 1;
    }

    int fd = open("/dev/virtual_sensor", O_RDWR);

    if (fd < 0) {
        perror("open");
        return 1;
    }

    int ret = -1;

    if (!strcmp(argv[1], "start")) {
        ret = ioctl(fd, SENSOR_START);
    }
    else if (!strcmp(argv[1], "stop")) {
        ret = ioctl(fd, SENSOR_STOP);
    }
    else if (!strcmp(argv[1], "period") && argc == 3) {
        char *end;
        long val = strtol(argv[2], &end, 10);

        if (*end || val < 1 || val > 10000) {
            printf("Invalid period\n");
            close(fd);
            return 1;
        }

        __u32 period = val;
        ret = ioctl(fd, SENSOR_SET_PERIOD, &period);
    }
    else {
        printf("Invalid command\n");
        close(fd);
        return 1;
    }

    if (ret < 0)
        perror("ioctl");
    else
        printf("Command success\n");

    close(fd);
    return ret < 0 ? 1 : 0;
}

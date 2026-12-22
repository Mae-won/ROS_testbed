#ifndef SENSOR_IOCTL_H
#define SENSOR_IOCTL_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define SENSOR_MAGIC 'S'

#define SENSOR_START      _IO(SENSOR_MAGIC, 1)
#define SENSOR_STOP       _IO(SENSOR_MAGIC, 2)
#define SENSOR_SET_PERIOD _IOW(SENSOR_MAGIC, 3, __u32)

#endif

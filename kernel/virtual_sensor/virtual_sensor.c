#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/uaccess.h>
#include <linux/hrtimer.h>
#include <linux/ktime.h>
#include <linux/spinlock.h>
#include <linux/wait.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/mutex.h>
#include "sensor_ioctl.h"

#define SENSOR_PERIOD_MS 100
static bool sensor_enabled = true;
static unsigned int sensor_period_ms = SENSOR_PERIOD_MS;

static DECLARE_WAIT_QUEUE_HEAD(sensor_wq);

struct sensor_file_ctx {
    u64 last_seq;
    struct mutex read_lock;
};

static struct hrtimer sensor_timer;
static DEFINE_SPINLOCK(sensor_lock);

static u64 sequence;
static u64 timestamp_ns;
static int latitude = 37123400;
static int longitude = 127123400;

/* 100ms마다 실행되는 커널 타이머 */
static enum hrtimer_restart sensor_timer_callback(struct hrtimer *t)
{
    unsigned long flags;
    unsigned int period;
    bool updated = false;

    spin_lock_irqsave(&sensor_lock, flags);

    if (sensor_enabled) {
        sequence++;
        timestamp_ns = ktime_get_ns();
        latitude++;
        longitude++;
	updated = true;
    }

    period = sensor_period_ms;

    spin_unlock_irqrestore(&sensor_lock, flags);

    if(updated)
	wake_up_interruptible(&sensor_wq);

    hrtimer_forward_now(
        t, ms_to_ktime(period));

    return HRTIMER_RESTART;
}

static int sensor_open(struct inode *inode,
                       struct file *file)
{
    struct sensor_file_ctx *ctx;

    ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);

    if (!ctx)
        return -ENOMEM;

    mutex_init(&ctx->read_lock);
    file->private_data = ctx;

    return 0;
}

static int sensor_release(struct inode *inode,
                          struct file *file)
{
    kfree(file->private_data);

    return 0;
}

/* User Space에서 read() 호출 시 실행 */
static ssize_t sensor_read(struct file *file,
                           char __user *buf,
                           size_t count,
                           loff_t *offset)
{
    struct sensor_file_ctx *ctx =
        file->private_data;

    char data[128];
    int len;
    ssize_t ret;
    unsigned long flags;

    u64 seq, ts;
    int lat, lon;

    if (mutex_lock_interruptible(&ctx->read_lock))
        return -ERESTARTSYS;

    spin_lock_irqsave(&sensor_lock, flags);

    seq = sequence;
    ts = timestamp_ns;
    lat = latitude;
    lon = longitude;

    if (seq == 0 || seq == ctx->last_seq) {
        spin_unlock_irqrestore(&sensor_lock, flags);
        ret = -EAGAIN;
        goto out;
    }

    spin_unlock_irqrestore(&sensor_lock, flags);

    len = scnprintf(data, sizeof(data),
                   "%llu,%llu,%d,%d\n",
                   seq, ts, lat, lon);

    if (count < len) {
        ret = -EMSGSIZE;
        goto out;
    }

    if (copy_to_user(buf, data, len)) {
        ret = -EFAULT;
        goto out;
    }

    spin_lock_irqsave(&sensor_lock, flags);
    ctx->last_seq = seq;
    spin_unlock_irqrestore(&sensor_lock, flags);

    ret = len;

out:
    mutex_unlock(&ctx->read_lock);
    return ret;
}

static __poll_t sensor_poll(struct file *file,
                            poll_table *wait)
{
    struct sensor_file_ctx *ctx =
        file->private_data;

    unsigned long flags;
    __poll_t mask = 0;

    poll_wait(file, &sensor_wq, wait);

    spin_lock_irqsave(&sensor_lock, flags);

    if (sequence != 0 &&
        sequence != ctx->last_seq)
    {
        mask = EPOLLIN | EPOLLRDNORM;
    }

    spin_unlock_irqrestore(&sensor_lock, flags);

    return mask;
}

static long sensor_ioctl(struct file *file,
                         unsigned int cmd,
                         unsigned long arg)
{
    unsigned long flags;
    __u32 period;

    if (!(file->f_mode & FMODE_WRITE))
        return -EPERM;

    switch (cmd) {
    case SENSOR_START:

        spin_lock_irqsave(&sensor_lock, flags);
        sensor_enabled = true;
        spin_unlock_irqrestore(&sensor_lock, flags);

        pr_info("[virtual_sensor] START\n");
        break;

    case SENSOR_STOP:

        spin_lock_irqsave(&sensor_lock, flags);
        sensor_enabled = false;
        spin_unlock_irqrestore(&sensor_lock, flags);

        pr_info("[virtual_sensor] STOP\n");
        break;

    case SENSOR_SET_PERIOD:

        if (copy_from_user(&period,
                          (void __user *)arg,
                          sizeof(period)))
            return -EFAULT;

        if (period < 1 || period > 10000)
            return -EINVAL;

        spin_lock_irqsave(&sensor_lock, flags);
        sensor_period_ms = period;
        spin_unlock_irqrestore(&sensor_lock, flags);

        pr_info("[virtual_sensor] Period: %u ms\n",
                period);
        break;

    default:
        return -ENOTTY;
    }

    return 0;
}

static const struct file_operations sensor_fops = {
    .owner = THIS_MODULE,
    .open = sensor_open,
    .release = sensor_release,
    .read = sensor_read,
    .poll = sensor_poll,
    .unlocked_ioctl = sensor_ioctl,
};

static struct miscdevice sensor_dev = {
    .minor = MISC_DYNAMIC_MINOR,
    .name = "virtual_sensor",
    .fops = &sensor_fops,
    .mode = 0644,
};

static int __init virtual_sensor_init(void)
{
    int ret;

    ret = misc_register(&sensor_dev);
    if (ret)
        return ret;

    hrtimer_setup(&sensor_timer,
                  sensor_timer_callback,
                  CLOCK_MONOTONIC,
                  HRTIMER_MODE_REL);

    hrtimer_start(&sensor_timer,
                  ms_to_ktime(SENSOR_PERIOD_MS),
                  HRTIMER_MODE_REL);

    pr_info("[virtual_sensor] 10Hz sensor started\n");

    return 0;
}

static void __exit virtual_sensor_exit(void)
{
    hrtimer_cancel(&sensor_timer);
    misc_deregister(&sensor_dev);

    pr_info("[virtual_sensor] Sensor stopped\n");
}

module_init(virtual_sensor_init);
module_exit(virtual_sensor_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("HW");
MODULE_DESCRIPTION("10Hz Virtual GNSS Sensor Driver");

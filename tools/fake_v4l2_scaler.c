/*
 * This file is part of FFmpeg.
 *
 * FFmpeg is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * FFmpeg is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with FFmpeg; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA
 */

/**
 * @file
 * An LD_PRELOAD emulation of a V4L2 mem2mem scaler, to test scale_v4l2m2m
 * without hardware. Nothing under /dev or /sys is touched: opens of
 * /sys/class/video4linux and /dev/video7 are answered here.
 *
 * Scaling is nearest neighbour, so that the result can be compared bit for bit
 * with "scale=W:H:flags=neighbor"-like references computed by the test script.
 * Buffers are memfds; a "dma-buf" is a duplicate of one. A job reads its source
 * and writes its result when it completes, and the output buffer is filled with
 * garbage when it is queued, so taking a result early or giving a source back
 * early shows in the pixels. As in the kernel, a queue without buffers cannot be
 * started, and stopping one waits for the running job.
 *
 * Environment:
 *   FAKE_SCALER_NAME     the device and driver name (default apple-msr)
 *   FAKE_SCALER_ABSENT   no device
 *   FAKE_SCALER_ALIGN    line stride alignment (default 16)
 *   FAKE_SCALER_CAP_ALIGN  the same for the CAPTURE queue only
 *   FAKE_SCALER_CROP     program the crop (otherwise accepted and ignored)
 *   FAKE_SCALER_FAIL_AT  fail job N with V4L2_BUF_FLAG_ERROR
 *   FAKE_SCALER_FAIL_FROM  fail job N and all later ones
 *   FAKE_SCALER_HANG_AT  job N ends only after 2 s, with an error (a watchdog)
 *   FAKE_SCALER_NO_IMPORT  refuse dma-bufs: 1 at REQBUFS, 2 at QBUF
 *   FAKE_SCALER_DELAY_US time per job (default 500)
 *   FAKE_SCALER_STATS    append statistics to this file at exit
 *
 * Build: cc -O2 -Wall -shared -fPIC -o fake_v4l2_scaler.so fake_v4l2_scaler.c -ldl -lpthread
 */

#define _GNU_SOURCE
#include <dirent.h>
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <poll.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include <linux/dma-buf.h>
#include <linux/videodev2.h>

#define NODE     "/dev/video7"
#define SYSFS    "/sys/class/video4linux"
#define MAX_DEV  16
#define MAX_BUFS 32

enum state { IDLE, QUEUED, DONE };

struct buf {
    int fd;                 /* memfd, or the imported one */
    size_t len;
    enum state state;
    uint32_t flags;
    dev_t imp_dev;          /* identity of the last import, to count mappings */
    ino_t imp_ino;
    int64_t done_at;
    struct buf *peer;       /* of a source: the buffer its job writes to */
};

struct queue {
    struct v4l2_pix_format_mplane fmt;
    struct v4l2_rect crop;
    struct buf b[MAX_BUFS];
    int n, memory, streaming;
};

struct dev {
    int used, fd;
    struct queue q[2];      /* 0: OUTPUT, 1: CAPTURE */
};

static struct dev devs[MAX_DEV];
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static int jobs, imports, mappings, opens, creates, max_open;

static int (*r_open)(const char *, int, ...);
static int (*r_close)(int);
static int (*r_ioctl)(int, unsigned long, ...);
static int (*r_poll)(struct pollfd *, nfds_t, int);
static void *(*r_mmap)(void *, size_t, int, int, int, off_t);
static DIR *(*r_opendir)(const char *);
static char sysdir[64];

static int env(const char *name, int def)
{
    const char *v = getenv(name);
    return v ? atoi(v) : def;
}

static const char *dev_name(void)
{
    const char *v = getenv("FAKE_SCALER_NAME");
    return v ? v : "apple-msr";
}

static int64_t now(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * INT64_C(1000000) + ts.tv_nsec / 1000;
}

static void write_name(const char *node, const char *name)
{
    char p[160];
    FILE *f;

    snprintf(p, sizeof(p), "%s/%s", sysdir, node);
    mkdir(p, 0700);
    snprintf(p, sizeof(p), "%s/%s/name", sysdir, node);
    f = fopen(p, "w");
    if (f) {
        fprintf(f, "%s\n", name);
        fclose(f);
    }
}

__attribute__((constructor)) static void start(void)
{
    r_open    = dlsym(RTLD_NEXT, "open");
    r_close   = dlsym(RTLD_NEXT, "close");
    r_ioctl   = dlsym(RTLD_NEXT, "ioctl");
    r_poll    = dlsym(RTLD_NEXT, "poll");
    r_mmap    = dlsym(RTLD_NEXT, "mmap");
    r_opendir = dlsym(RTLD_NEXT, "opendir");
    snprintf(sysdir, sizeof(sysdir), "/tmp/fake-v4l-%d", getpid());
    mkdir(sysdir, 0700);
    write_name("video3", "some-other-device");
    if (!getenv("FAKE_SCALER_ABSENT"))
        write_name("video7", dev_name());
}

__attribute__((destructor)) static void stop(void)
{
    const char *stats = getenv("FAKE_SCALER_STATS");
    const char *nodes[] = { "video3", "video7" };
    char p[160];
    int left = 0;

    for (int i = 0; i < MAX_DEV; i++)
        left += devs[i].used;
    if (stats && opens) {
        FILE *f = fopen(stats, "a");
        if (f) {
            fprintf(f, "jobs=%d imports=%d mappings=%d creates=%d opens=%d max_open=%d left_open=%d\n",
                    jobs, imports, mappings, creates, opens, max_open, left);
            fclose(f);
        }
    }
    for (int i = 0; i < 2; i++) {
        snprintf(p, sizeof(p), "%s/%s/name", sysdir, nodes[i]);
        unlink(p);
        snprintf(p, sizeof(p), "%s/%s", sysdir, nodes[i]);
        rmdir(p);
    }
    rmdir(sysdir);
}

static struct dev *find(int fd)
{
    for (int i = 0; i < MAX_DEV; i++)
        if (devs[i].used && devs[i].fd == fd)
            return &devs[i];
    return NULL;
}

static void fill(struct v4l2_pix_format_mplane *p, uint32_t w, uint32_t h, int capture)
{
    const uint32_t align = env("FAKE_SCALER_ALIGN", 16);
    const uint32_t a = capture ? env("FAKE_SCALER_CAP_ALIGN", align) : align;

    w = w < 2 ? 2 : w > 16384 ? 16384 : (w + 1) & ~1;
    h = h < 2 ? 2 : h > 16384 ? 16384 : (h + 1) & ~1;
    p->width       = w;
    p->height      = h;
    p->pixelformat = V4L2_PIX_FMT_NV12;
    p->field       = V4L2_FIELD_NONE;
    p->num_planes  = 1;
    memset(p->plane_fmt, 0, sizeof(p->plane_fmt));
    p->plane_fmt[0].bytesperline = (w + a - 1) / a * a;
    p->plane_fmt[0].sizeimage    = p->plane_fmt[0].bytesperline * h * 3 / 2;
}

static void free_bufs(struct queue *q)
{
    for (int i = 0; i < q->n; i++)
        if (q->memory == V4L2_MEMORY_MMAP && q->b[i].fd >= 0)
            r_close(q->b[i].fd);
    memset(q->b, 0, sizeof(q->b));
    q->n = 0;
}

static int new_buf(struct queue *q)
{
    struct buf *b;

    if (q->n == MAX_BUFS)
        return -ENOBUFS;
    b = &q->b[q->n];
    memset(b, 0, sizeof(*b));
    b->fd = -1;
    if (q->memory == V4L2_MEMORY_MMAP) {
        b->len = q->fmt.plane_fmt[0].sizeimage;
        b->fd  = memfd_create("fake-scaler", MFD_CLOEXEC);
        if (b->fd < 0 || ftruncate(b->fd, b->len))
            return -ENOMEM;
    }
    return q->n++;
}

static void scale(struct dev *d, struct buf *in, struct buf *out)
{
    const struct queue *sq = &d->q[0], *dq = &d->q[1];
    const int crop = !!getenv("FAKE_SCALER_CROP");
    const int sw = crop ? sq->crop.width  : sq->fmt.width;
    const int sh = crop ? sq->crop.height : sq->fmt.height;
    const int sp = sq->fmt.plane_fmt[0].bytesperline, dp = dq->fmt.plane_fmt[0].bytesperline;
    const int dw = dq->fmt.width, dh = dq->fmt.height;
    const size_t slen = (size_t)sp * sq->fmt.height * 3 / 2;
    uint8_t *s = r_mmap(NULL, slen, PROT_READ, MAP_SHARED, in->fd, 0);
    uint8_t *o = r_mmap(NULL, out->len, PROT_READ | PROT_WRITE, MAP_SHARED, out->fd, 0);

    if (s == MAP_FAILED || o == MAP_FAILED) {
        in->flags = out->flags = V4L2_BUF_FLAG_ERROR;
        return;
    }
    for (int y = 0; y < dh; y++)
        for (int x = 0; x < dw; x++)
            o[y * dp + x] = s[(int64_t)y * sh / dh * sp + (int64_t)x * sw / dw];
    for (int y = 0; y < dh / 2; y++)
        for (int x = 0; x < dw / 2; x++)
            memcpy(o + (size_t)dp * dh + y * dp + 2 * x,
                   s + (size_t)sp * sq->fmt.height + (int64_t)y * (sh / 2) / (dh / 2) * sp +
                   (int64_t)x * (sw / 2) / (dw / 2) * 2, 2);
    munmap(s, slen);
    munmap(o, out->len);
}

static void try_run(struct dev *d)
{
    while (d->q[0].streaming && d->q[1].streaming) {
        struct buf *in = NULL, *out = NULL;

        for (int i = 0; i < d->q[0].n && !in; i++)
            if (d->q[0].b[i].state == QUEUED && !d->q[0].b[i].done_at)
                in = &d->q[0].b[i];
        for (int i = 0; i < d->q[1].n && !out; i++)
            if (d->q[1].b[i].state == QUEUED && !d->q[1].b[i].done_at)
                out = &d->q[1].b[i];
        if (!in || !out)
            return;
        jobs++;
        in->flags = out->flags = 0;
        in->done_at = out->done_at = now() + env("FAKE_SCALER_DELAY_US", 500);
        in->peer = out;
        if (jobs == env("FAKE_SCALER_HANG_AT", -1)) {
            in->done_at = out->done_at = now() + 2000000;
            in->flags   = out->flags   = V4L2_BUF_FLAG_ERROR;
        } else if (jobs == env("FAKE_SCALER_FAIL_AT", -1) ||
                   jobs >= env("FAKE_SCALER_FAIL_FROM", INT_MAX)) {
            in->flags = out->flags = V4L2_BUF_FLAG_ERROR;
        }
    }
}

/* run the jobs whose time has come */
static void finish(struct dev *d)
{
    for (int i = 0; i < d->q[0].n; i++) {
        struct buf *in = &d->q[0].b[i];

        if (in->peer && in->done_at <= now()) {
            if (!in->flags)
                scale(d, in, in->peer);
            in->peer = NULL;
        }
    }
}

static int64_t next_done(struct dev *d, struct queue *q, int complete)
{
    int64_t t = INT64_MAX;

    finish(d);

    for (int i = 0; i < q->n; i++)
        if (q->b[i].state == QUEUED && q->b[i].done_at && q->b[i].done_at < t)
            t = q->b[i].done_at;
        else if (q->b[i].state == DONE)
            return 0;
    if (complete && t <= now()) {
        for (int i = 0; i < q->n; i++)
            if (q->b[i].state == QUEUED && q->b[i].done_at == t) {
                q->b[i].state   = DONE;
                q->b[i].done_at = 0;
                return 0;
            }
    }
    return t;
}

static int do_ioctl(struct dev *d, unsigned long req, void *arg)
{
    struct queue *q;

#define QUEUE(t) \
    ((t) == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE ? &d->q[0] : \
     (t) == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE ? &d->q[1] : NULL)

    switch (req) {
    case VIDIOC_QUERYCAP: {
        struct v4l2_capability *c = arg;
        memset(c, 0, sizeof(*c));
        snprintf((char *)c->driver, sizeof(c->driver), "%s", dev_name());
        c->device_caps  = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
        c->capabilities = c->device_caps | V4L2_CAP_DEVICE_CAPS;
        return 0;
    }
    case VIDIOC_S_FMT: {
        struct v4l2_format *f = arg;
        if (!(q = QUEUE(f->type)))
            return -EINVAL;
        if (q->n)
            return -EBUSY;
        fill(&f->fmt.pix_mp, f->fmt.pix_mp.width, f->fmt.pix_mp.height, q == &d->q[1]);
        if (q == &d->q[1]) {    /* at most 16:1, like the hardware */
            uint32_t w = f->fmt.pix_mp.width, h = f->fmt.pix_mp.height;
            if (w * 16 < d->q[0].fmt.width)  w = d->q[0].fmt.width / 16;
            if (h * 16 < d->q[0].fmt.height) h = d->q[0].fmt.height / 16;
            fill(&f->fmt.pix_mp, w, h, 1);
        }
        q->fmt  = f->fmt.pix_mp;
        q->crop = (struct v4l2_rect) { 0, 0, q->fmt.width, q->fmt.height };
        return 0;
    }
    case VIDIOC_S_SELECTION: {
        struct v4l2_selection *s = arg;
        if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT || s->target != V4L2_SEL_TGT_CROP ||
            s->r.width > d->q[0].fmt.width || s->r.height > d->q[0].fmt.height)
            return -EINVAL;
        d->q[0].crop = s->r;
        return 0;
    }
    case VIDIOC_REQBUFS: {
        struct v4l2_requestbuffers *r = arg;
        if (!(q = QUEUE(r->type)))
            return -EINVAL;
        if (q->streaming)
            return -EBUSY;
        if (r->count && r->memory == V4L2_MEMORY_DMABUF && env("FAKE_SCALER_NO_IMPORT", 0) == 1)
            return -EINVAL;
        free_bufs(q);
        q->memory = r->memory;
        for (unsigned i = 0; i < r->count; i++)
            if (new_buf(q) < 0)
                break;
        r->count = q->n;
        r->capabilities = V4L2_BUF_CAP_SUPPORTS_MMAP | V4L2_BUF_CAP_SUPPORTS_DMABUF;
        return 0;
    }
    case VIDIOC_CREATE_BUFS: {
        struct v4l2_create_buffers *c = arg;
        int ret;
        if (!(q = QUEUE(c->format.type)))
            return -EINVAL;
        q->memory = c->memory;
        ret = new_buf(q);
        if (ret < 0)
            return ret;
        creates++;
        c->index = ret;
        return 0;
    }
    case VIDIOC_QUERYBUF: {
        struct v4l2_buffer *b = arg;
        if (!(q = QUEUE(b->type)) || b->index >= q->n)
            return -EINVAL;
        b->m.planes[0].length       = q->b[b->index].len;
        b->m.planes[0].m.mem_offset = ((q == &d->q[1]) << 28) | (b->index << 20);
        return 0;
    }
    case VIDIOC_EXPBUF: {
        struct v4l2_exportbuffer *e = arg;
        if (!(q = QUEUE(e->type)) || e->index >= q->n)
            return -EINVAL;
        e->fd = fcntl(q->b[e->index].fd, F_DUPFD_CLOEXEC, 0);
        return e->fd < 0 ? -errno : 0;
    }
    case VIDIOC_QBUF: {
        struct v4l2_buffer *b = arg;
        struct buf *v;
        if (!(q = QUEUE(b->type)) || b->index >= q->n || b->memory != q->memory)
            return -EINVAL;
        v = &q->b[b->index];
        if (v->state != IDLE)
            return -EINVAL;
        /* the kernel trusts the caller's length for imported buffers */
        if (b->memory == V4L2_MEMORY_DMABUF &&
            b->m.planes[0].bytesused > b->m.planes[0].length)
            return -EINVAL;
        if (b->memory == V4L2_MEMORY_DMABUF) {
            struct stat st;
            if (env("FAKE_SCALER_NO_IMPORT", 0) == 2)
                return -EFAULT;
            if (fstat(b->m.planes[0].m.fd, &st))
                return -EBADF;
            if (st.st_size < q->fmt.plane_fmt[0].sizeimage)
                return -EINVAL;
            imports++;
            if (st.st_dev != v->imp_dev || st.st_ino != v->imp_ino)
                mappings++;
            v->imp_dev = st.st_dev;
            v->imp_ino = st.st_ino;
            v->fd  = b->m.planes[0].m.fd;
            v->len = st.st_size;
        }
        v->state   = QUEUED;
        v->done_at = 0;
        if (q == &d->q[1]) {
            uint8_t *m = r_mmap(NULL, v->len, PROT_WRITE, MAP_SHARED, v->fd, 0);
            if (m != MAP_FAILED) {
                memset(m, 0xa5, v->len);
                munmap(m, v->len);
            }
        }
        try_run(d);
        return 0;
    }
    case VIDIOC_DQBUF: {
        struct v4l2_buffer *b = arg;
        if (!(q = QUEUE(b->type)) || !q->streaming)
            return -EINVAL;
        if (next_done(d, q, 1))
            return -EAGAIN;
        for (int i = 0; i < q->n; i++)
            if (q->b[i].state == DONE) {
                q->b[i].state = IDLE;
                b->index = i;
                b->flags = q->b[i].flags;
                return 0;
            }
        return -EAGAIN;
    }
    case VIDIOC_STREAMON:
    case VIDIOC_STREAMOFF:
        if (!(q = QUEUE(*(int *)arg)))
            return -EINVAL;
        if (req == VIDIOC_STREAMON && !q->n)
            return -EINVAL;
        if (req == VIDIOC_STREAMOFF) {
            for (int i = 0; i < d->q[0].n; i++)
                while (d->q[0].b[i].peer) {
                    finish(d);
                    usleep(100);
                }
        }
        q->streaming = req == VIDIOC_STREAMON;
        if (!q->streaming)
            for (int i = 0; i < q->n; i++) {
                q->b[i].state   = IDLE;
                q->b[i].done_at = 0;
            }
        else
            try_run(d);
        return 0;
    }
    return -ENOTTY;
}

static const char *redirect(const char *path, char *tmp, size_t size)
{
    const size_t n = strlen(SYSFS);

    if (strncmp(path, SYSFS, n) || (path[n] && path[n] != '/'))
        return path;
    snprintf(tmp, size, "%s%s", sysdir, path + n);
    return tmp;
}

static int do_open(const char *path, int flags, int mode)
{
    char tmp[256];

    if (!r_open)
        start();
    if (!strcmp(path, NODE)) {
        struct dev *d = NULL;
        int n = 0;

        if (getenv("FAKE_SCALER_ABSENT")) {
            errno = ENOENT;
            return -1;
        }
        pthread_mutex_lock(&lock);
        for (int i = 0; i < MAX_DEV; i++) {
            n += devs[i].used;
            if (!d && !devs[i].used)
                d = &devs[i];
        }
        if (d) {
            memset(d, 0, sizeof(*d));
            d->fd   = memfd_create("fake-scaler-node", MFD_CLOEXEC);
            d->used = 1;
            fill(&d->q[0].fmt, 128, 128, 0);
            fill(&d->q[1].fmt, 128, 128, 1);
            opens++;
            if (n + 1 > max_open)
                max_open = n + 1;
        }
        pthread_mutex_unlock(&lock);
        return d ? d->fd : -1;
    }
    if (!strncmp(path, "/dev/video", 10) || !strncmp(path, "/dev/media", 10)) {
        fprintf(stderr, "fake_v4l2_scaler: refused to open %s\n", path);
        errno = EACCES;
        return -1;
    }
    return r_open(redirect(path, tmp, sizeof(tmp)), flags, mode);
}

int open(const char *path, int flags, ...)
{
    int mode = 0;

    if (flags & (O_CREAT | O_TMPFILE)) {
        va_list ap;
        va_start(ap, flags);
        mode = va_arg(ap, int);
        va_end(ap);
    }
    return do_open(path, flags, mode);
}

int open64(const char *path, int flags, ...) __attribute__((alias("open")));
int __open_2(const char *path, int flags) { return do_open(path, flags, 0); }
int __open64_2(const char *path, int flags) { return do_open(path, flags, 0); }

DIR *opendir(const char *path)
{
    char tmp[256];
    return r_opendir(redirect(path, tmp, sizeof(tmp)));
}

int close(int fd)
{
    struct dev *d;

    if (!r_close)
        start();
    pthread_mutex_lock(&lock);
    d = find(fd);
    if (d) {
        free_bufs(&d->q[0]);
        free_bufs(&d->q[1]);
        d->used = 0;
    }
    pthread_mutex_unlock(&lock);
    return r_close(fd);
}

int ioctl(int fd, unsigned long req, ...)
{
    struct dev *d;
    va_list ap;
    void *arg;
    int ret;

    va_start(ap, req);
    arg = va_arg(ap, void *);
    va_end(ap);

    pthread_mutex_lock(&lock);
    d   = find(fd);
    ret = d ? do_ioctl(d, req, arg) : 0;
    pthread_mutex_unlock(&lock);
    if (!d)
        return req == DMA_BUF_IOCTL_SYNC ? 0 : r_ioctl(fd, req, arg);
    if (ret < 0) {
        errno = -ret;
        return -1;
    }
    return ret;
}

int poll(struct pollfd *fds, nfds_t n, int timeout)
{
    int64_t end = now() + timeout * INT64_C(1000);
    struct dev *d;

    pthread_mutex_lock(&lock);
    d = n == 1 ? find(fds[0].fd) : NULL;
    pthread_mutex_unlock(&lock);
    if (!d)
        return r_poll(fds, n, timeout);

    while (1) {
        pthread_mutex_lock(&lock);
        fds[0].revents = 0;
        if (next_done(d, &d->q[0], 1) <= 0)
            fds[0].revents |= fds[0].events & POLLOUT;
        if (next_done(d, &d->q[1], 1) <= 0)
            fds[0].revents |= fds[0].events & POLLIN;
        pthread_mutex_unlock(&lock);
        if (fds[0].revents)
            return 1;
        if (timeout >= 0 && now() >= end)
            return 0;
        usleep(50);
    }
}

void *mmap(void *addr, size_t len, int prot, int flags, int fd, off_t off)
{
    struct dev *d;

    if (!r_mmap)
        r_mmap = dlsym(RTLD_NEXT, "mmap");
    if (fd >= 0) {
        pthread_mutex_lock(&lock);
        d = find(fd);
        if (d) {
            const struct buf *b = &d->q[off >> 28 & 1].b[off >> 20 & 0xff];
            fd  = b->fd;
            off = 0;
        }
        pthread_mutex_unlock(&lock);
    }
    return r_mmap(addr, len, prot, flags, fd, off);
}

void *mmap64(void *addr, size_t len, int prot, int flags, int fd, off_t off)
    __attribute__((alias("mmap")));

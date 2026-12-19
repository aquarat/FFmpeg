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
 * Scale NV12 pictures with a V4L2 mem2mem scaler.
 *
 * One job is run per frame, synchronously: a scaler takes about a millisecond,
 * the input frame can be given back at once and there is no delay to account
 * for. DRM PRIME input is imported when V4L2 can describe its layout and copied
 * otherwise. Output buffers are exported, and their pool grows on demand up to
 * the kernel's limit (32 buffers by default).
 *
 * A failed job costs its frame, not the stream: the device is set up again for
 * the next one, and the filter gives up only when that keeps failing.
 */

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <linux/videodev2.h>

#include "libavutil/avstring.h"
#include "libavutil/buffer.h"
#include "libavutil/file_open.h"
#include "libavutil/hwcontext.h"
#include "libavutil/hwcontext_drm.h"
#include "libavutil/imgutils.h"
#include "libavutil/mem.h"
#include "libavutil/opt.h"
#include "libavutil/pixdesc.h"
#include "libavutil/refstruct.h"
#include "libavutil/time.h"

#include "avfilter.h"
#include "filters.h"
#include "formats.h"
#include "scale_eval.h"
#include "v4l2m2m_layout.h"
#include "video.h"

#define SYSFS_V4L "/sys/class/video4linux"

/**
 * Imported buffers the device may keep mapped. The kernel keeps a buffer's
 * mapping when the same one is queued in the same slot again, so this should
 * cover a decoder's frame pool. A wrong guess only costs a new mapping.
 */
#define IMPORT_SLOTS 24

/** Give up after this many frames in a row could not be scaled */
#define MAX_FAILURES 5

#define OUT V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE
#define CAP V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE

/** An open device. Output frames hold references, so it outlives the filter. */
typedef struct ScalerDevice {
    int fd;
} ScalerDevice;

/** An output buffer, the data of the pool's AVBufferRefs */
typedef struct CaptureBuffer {
    AVDRMFrameDescriptor desc;      ///< must be first: this is AVFrame.data[0]
    ScalerDevice *dev;
    uint8_t *mem;
    size_t length;
    uint32_t index;
} CaptureBuffer;

typedef struct ScaleV4L2Context {
    const AVClass *class;

    char *w_expr, *h_expr;
    char *device;
    int import_crop;
    int timeout;

    char path[64];                  ///< the device found at init
    ScalerDevice *dev;              ///< NULL until the first frame
    int failures;                   ///< in a row
    int no_import;                  ///< importing failed before, copy instead

    /* what dev is set up for */
    enum AVPixelFormat in_format;
    int in_width, in_height;
    int import;                     ///< input buffers are imported, not copied
    V4L2NV12Layout layout;          ///< of the imported buffers

    struct v4l2_pix_format_mplane out_fmt, cap_fmt;
    int cached;                     ///< ask for cacheable capture buffers
    AVBufferPool *cap_pool;

    uint8_t *copy_mem;              ///< the input buffer when copying
    size_t copy_length;

    struct {
        int fd;
        uint64_t used;
    } slots[IMPORT_SLOTS];
    int nb_slots;
    uint64_t nb_jobs;

    AVBufferRef *hw_device, *hw_frames;
} ScaleV4L2Context;

static int xioctl(int fd, unsigned long request, void *arg)
{
    int ret;

    do {
        ret = ioctl(fd, request, arg);
    } while (ret < 0 && errno == EINTR);

    return ret < 0 ? AVERROR(errno) : 0;
}

static void device_free(AVRefStructOpaque opaque, void *obj)
{
    ScalerDevice *dev = obj;

    if (dev->fd >= 0)
        close(dev->fd);
}

/**
 * Open a node and check that it is a mem2mem device.
 */
static int open_node(AVFilterContext *avctx, const char *path)
{
    struct v4l2_capability cap = { 0 };
    uint32_t caps;
    int fd, ret;

    fd = avpriv_open(path, O_RDWR | O_NONBLOCK);
    if (fd < 0) {
        ret = AVERROR(errno);
        av_log(avctx, AV_LOG_ERROR, "Cannot open %s: %s\n", path, av_err2str(ret));
        return ret;
    }

    ret = xioctl(fd, VIDIOC_QUERYCAP, &cap);
    if (ret < 0)
        goto fail;

    ret  = AVERROR(ENODEV);
    caps = cap.capabilities & V4L2_CAP_DEVICE_CAPS ? cap.device_caps : cap.capabilities;
    if (!(caps & V4L2_CAP_VIDEO_M2M_MPLANE) || !(caps & V4L2_CAP_STREAMING))
        goto fail;

    return fd;

fail:
    av_log(avctx, AV_LOG_ERROR, "%s is not a usable multi-planar mem2mem device\n", path);
    close(fd);
    return ret;
}

/**
 * Find the node by the name its driver gave it, read from sysfs, so that no
 * other device is opened, and open it. Nodes can be renumbered while a driver is
 * reloaded, so this is done for every open.
 */
static int open_device(AVFilterContext *avctx)
{
    ScaleV4L2Context *s = avctx->priv;
    struct dirent *entry;
    unsigned best = UINT_MAX;
    DIR *dir;
    int fd;

    if (s->device[0] == '/') {
        if (av_strlcpy(s->path, s->device, sizeof(s->path)) >= sizeof(s->path))
            return AVERROR(ENAMETOOLONG);
        return open_node(avctx, s->path);
    }

    dir = opendir(SYSFS_V4L);
    while (dir && (entry = readdir(dir))) {
        char path[sizeof(SYSFS_V4L) + sizeof(entry->d_name) + 8], name[64] = "";
        unsigned num;
        ssize_t len;

        if (sscanf(entry->d_name, "video%u", &num) != 1 || num >= best)
            continue;
        snprintf(path, sizeof(path), SYSFS_V4L "/%s/name", entry->d_name);
        fd = avpriv_open(path, O_RDONLY);
        if (fd < 0)
            continue;
        len = read(fd, name, sizeof(name) - 1);
        close(fd);
        if (len <= 0)
            continue;
        name[strcspn(name, "\n")] = 0;
        if (!strcmp(name, s->device))
            best = num;
    }
    if (dir)
        closedir(dir);

    if (best == UINT_MAX) {
        av_log(avctx, AV_LOG_ERROR, "No V4L2 device named '%s'\n", s->device);
        return AVERROR(ENODEV);
    }

    snprintf(s->path, sizeof(s->path), "/dev/video%u", best);
    av_log(avctx, AV_LOG_VERBOSE, "Using %s (%s)\n", s->path, s->device);
    return open_node(avctx, s->path);
}

static av_cold int init(AVFilterContext *avctx)
{
    /* Fail here, before anything is decoded, when there is no scaler */
    int fd = open_device(avctx);

    if (fd < 0)
        return fd;
    close(fd);
    return 0;
}

/** Drop the filter's hold on the device. Frames downstream keep theirs. */
static void release_device(ScaleV4L2Context *s)
{
    if (s->copy_mem)
        munmap(s->copy_mem, s->copy_length);
    s->copy_mem = NULL;

    if (s->dev && s->dev->fd >= 0) {
        struct v4l2_requestbuffers req = {
            .type   = OUT,
            .memory = s->import ? V4L2_MEMORY_DMABUF : V4L2_MEMORY_MMAP,
        };
        int type;

        type = OUT;
        xioctl(s->dev->fd, VIDIOC_STREAMOFF, &type);
        type = CAP;
        xioctl(s->dev->fd, VIDIOC_STREAMOFF, &type);
        /* Let go of the imported buffers: frames downstream may keep the device
         * open for longer than the decoder can do without them */
        xioctl(s->dev->fd, VIDIOC_REQBUFS, &req);
    }
    av_buffer_pool_uninit(&s->cap_pool);
    av_refstruct_unref(&s->dev);
}

static av_cold void uninit(AVFilterContext *avctx)
{
    ScaleV4L2Context *s = avctx->priv;

    release_device(s);
    av_buffer_unref(&s->hw_frames);
    av_buffer_unref(&s->hw_device);
}

static void capture_buffer_free(void *opaque, uint8_t *data)
{
    CaptureBuffer *buf = (CaptureBuffer *)data;

    if (buf->desc.nb_objects)
        close(buf->desc.objects[0].fd);
    if (buf->mem)
        munmap(buf->mem, buf->length);
    av_refstruct_unref(&buf->dev);
    av_free(buf);
}

static AVBufferRef *capture_buffer_alloc(void *opaque, size_t size)
{
    AVFilterContext *avctx = opaque;
    ScaleV4L2Context *s = avctx->priv;
    struct v4l2_create_buffers create = {
        .count  = 1,
        .memory = V4L2_MEMORY_MMAP,
        .format = { .type = CAP, .fmt.pix_mp = s->cap_fmt },
    };
    struct v4l2_plane plane = { 0 };
    struct v4l2_buffer query = { .type = CAP, .memory = V4L2_MEMORY_MMAP,
                                 .length = 1, .m.planes = &plane };
    struct v4l2_exportbuffer export = { .type = CAP, .flags = O_RDWR };
    CaptureBuffer *buf;
    AVBufferRef *ref;
    void *mem;
    int ret;

    buf = av_mallocz(sizeof(*buf));
    if (!buf)
        return NULL;
    ref = av_buffer_create((uint8_t *)buf, sizeof(*buf), capture_buffer_free, NULL, 0);
    if (!ref) {
        av_free(buf);
        return NULL;
    }
    buf->dev = av_refstruct_ref(s->dev);

#ifdef V4L2_MEMORY_FLAG_NON_COHERENT
    if (s->cached)
        create.flags = V4L2_MEMORY_FLAG_NON_COHERENT;
#endif
    ret = xioctl(s->dev->fd, VIDIOC_CREATE_BUFS, &create);
    if (ret >= 0 && !create.count)
        ret = AVERROR(ENOMEM);
    if (ret < 0)
        goto fail;

    buf->index = query.index = export.index = create.index;
    ret = xioctl(s->dev->fd, VIDIOC_QUERYBUF, &query);
    if (ret < 0)
        goto fail;

    mem = mmap(NULL, plane.length, PROT_READ | PROT_WRITE, MAP_SHARED,
               s->dev->fd, plane.m.mem_offset);
    if (mem == MAP_FAILED) {
        ret = AVERROR(errno);
        goto fail;
    }
    buf->mem    = mem;
    buf->length = plane.length;

    ret = xioctl(s->dev->fd, VIDIOC_EXPBUF, &export);
    if (ret < 0)
        goto fail;

    fcntl(export.fd, F_SETFD, FD_CLOEXEC);

    buf->desc = (AVDRMFrameDescriptor) {
        .nb_objects = 1,
        .objects[0] = {
            .fd              = export.fd,
            .size            = plane.length,
            .format_modifier = DRM_FORMAT_MOD_LINEAR,
        },
        .nb_layers = 1,
        .layers[0] = {
            .format    = DRM_FORMAT_NV12,
            .nb_planes = 2,
            .planes[0] = { .pitch  = s->cap_fmt.plane_fmt[0].bytesperline },
            .planes[1] = { .pitch  = s->cap_fmt.plane_fmt[0].bytesperline,
                           .offset = (ptrdiff_t)s->cap_fmt.plane_fmt[0].bytesperline *
                                     s->cap_fmt.height },
        },
    };

    return ref;

fail:
    av_log(avctx, AV_LOG_ERROR, "Cannot get another output buffer: %s\n", av_err2str(ret));
    av_buffer_unref(&ref);
    return NULL;
}

/**
 * Set a queue's format.
 *
 * @param pitch the line stride to ask for, or 0
 * @return 0, or AVERROR(EINVAL) if the device changed the size or the format
 */
static int set_format(ScaleV4L2Context *s, enum v4l2_buf_type type, int width, int height,
                      int pitch, struct v4l2_pix_format_mplane *res)
{
    struct v4l2_format fmt = {
        .type = type,
        .fmt.pix_mp = {
            .width       = width,
            .height      = height,
            .pixelformat = V4L2_PIX_FMT_NV12,
            .field       = V4L2_FIELD_NONE,
            .num_planes  = 1,
            .plane_fmt[0].bytesperline = pitch,
        },
    };
    int ret = xioctl(s->dev->fd, VIDIOC_S_FMT, &fmt);

    if (ret < 0)
        return ret;
    *res = fmt.fmt.pix_mp;
    if (res->width != width || res->height != height || res->num_planes != 1 ||
        res->pixelformat != V4L2_PIX_FMT_NV12 ||
        res->plane_fmt[0].bytesperline < width || res->plane_fmt[0].bytesperline > INT_MAX ||
        res->plane_fmt[0].sizeimage < (uint64_t)res->plane_fmt[0].bytesperline * height * 3 / 2)
        return AVERROR(EINVAL);

    return 0;
}

/**
 * Set the input queue up for buffers laid out as s->layout.
 *
 * @return 0, or an error if the frames have to be copied instead
 */
static int setup_import(AVFilterContext *avctx, int width, int height)
{
    ScaleV4L2Context *s = avctx->priv;
    int ret;

    /* Prefer the picture's own width: the device may arrive at the same pitch */
    ret = set_format(s, OUT, width, s->layout.lines, s->layout.pitch, &s->out_fmt);
    if (ret < 0 || s->out_fmt.plane_fmt[0].bytesperline != s->layout.pitch) {
        ret = set_format(s, OUT, s->layout.pitch, s->layout.lines, s->layout.pitch, &s->out_fmt);
        if (ret < 0)
            return ret;
        if (s->out_fmt.plane_fmt[0].bytesperline != s->layout.pitch)
            return AVERROR(ENOSYS);
    }

    if (s->out_fmt.width != width || s->out_fmt.height != height) {
        struct v4l2_selection sel = {
            .type     = V4L2_BUF_TYPE_VIDEO_OUTPUT,
            .target   = V4L2_SEL_TGT_CROP,
            .r.width  = width,
            .r.height = height,
        };

        /* Some drivers accept a crop and scale the whole buffer regardless,
         * which cannot be detected, so it takes the user's word. */
        if (!s->import_crop)
            return AVERROR(ENOSYS);
        ret = xioctl(s->dev->fd, VIDIOC_S_SELECTION, &sel);
        if (ret < 0)
            return ret;
        if (sel.r.left || sel.r.top || sel.r.width != width || sel.r.height != height)
            return AVERROR(ENOSYS);
    }

    return 0;
}

static int request_input_buffers(ScaleV4L2Context *s)
{
    struct v4l2_requestbuffers req = {
        .type   = OUT,
        .memory = s->import ? V4L2_MEMORY_DMABUF : V4L2_MEMORY_MMAP,
        .count  = s->import ? IMPORT_SLOTS : 1,
    };
    struct v4l2_plane plane = { 0 };
    struct v4l2_buffer query = { .type = OUT, .memory = V4L2_MEMORY_MMAP,
                                 .length = 1, .m.planes = &plane };
    void *mem;
    int ret;

    ret = xioctl(s->dev->fd, VIDIOC_REQBUFS, &req);
    if (ret < 0)
        return ret;
    if (!req.count)
        return AVERROR(ENOMEM);

    if (s->import) {
        s->nb_slots = FFMIN(req.count, IMPORT_SLOTS);
        for (int i = 0; i < s->nb_slots; i++) {
            s->slots[i].fd   = -1;
            s->slots[i].used = 0;
        }
        return 0;
    }

    ret = xioctl(s->dev->fd, VIDIOC_QUERYBUF, &query);
    if (ret < 0)
        return ret;
    mem = mmap(NULL, plane.length, PROT_READ | PROT_WRITE, MAP_SHARED,
               s->dev->fd, plane.m.mem_offset);
    if (mem == MAP_FAILED)
        return AVERROR(errno);
    s->copy_mem    = mem;
    s->copy_length = plane.length;

    return 0;
}

/** Open the device and set it up for frames like this one */
static int setup_device(AVFilterContext *avctx, int in_width, int in_height, int import)
{
    ScaleV4L2Context *s = avctx->priv;
    AVFilterLink *outlink = avctx->outputs[0];
    struct v4l2_requestbuffers req = { .type = CAP, .memory = V4L2_MEMORY_MMAP };
    const int width = in_width & ~1, height = in_height & ~1;
    AVBufferRef *first;
    int type, ret;

    release_device(s);

    s->dev = av_refstruct_alloc_ext(sizeof(*s->dev), 0, NULL, device_free);
    if (!s->dev)
        return AVERROR(ENOMEM);
    s->dev->fd = open_device(avctx);
    if (s->dev->fd < 0)
        return s->dev->fd;

    s->import = 0;
    if (import) {
        ret = setup_import(avctx, width, height);
        if (ret >= 0)
            s->import = 1;
    }
    if (!s->import) {
        ret = set_format(s, OUT, width, height, 0, &s->out_fmt);
        if (ret < 0) {
            av_log(avctx, AV_LOG_ERROR, "%s does not take %dx%d NV12 pictures\n",
                   s->path, width, height);
            return ret;
        }
    }

    ret = set_format(s, CAP, outlink->w, outlink->h, 0, &s->cap_fmt);
    if (ret < 0) {
        av_log(avctx, AV_LOG_ERROR, "%s cannot scale %dx%d to %dx%d\n",
               s->path, width, height, outlink->w, outlink->h);
        return ret;
    }

    /* With a count of 0 this only reports the queue's capabilities */
    s->cached = 0;
    ret = xioctl(s->dev->fd, VIDIOC_REQBUFS, &req);
    if (ret < 0)
        return ret;
#if defined(V4L2_BUF_CAP_SUPPORTS_MMAP_CACHE_HINTS) && defined(V4L2_MEMORY_FLAG_NON_COHERENT)
    s->cached = !!(req.capabilities & V4L2_BUF_CAP_SUPPORTS_MMAP_CACHE_HINTS);
#endif

    ret = request_input_buffers(s);
    if (ret < 0)
        return ret;

    s->cap_pool = av_buffer_pool_init2(sizeof(CaptureBuffer), avctx, capture_buffer_alloc, NULL);
    if (!s->cap_pool)
        return AVERROR(ENOMEM);

    /* A queue cannot be started before it has a buffer */
    first = av_buffer_pool_get(s->cap_pool);
    if (!first)
        return AVERROR(ENOMEM);
    av_buffer_unref(&first);

    type = OUT;
    ret  = xioctl(s->dev->fd, VIDIOC_STREAMON, &type);
    if (ret < 0)
        return ret;
    type = CAP;
    ret  = xioctl(s->dev->fd, VIDIOC_STREAMON, &type);
    if (ret < 0)
        return ret;

    av_log(avctx, AV_LOG_VERBOSE, "%dx%d to %dx%d, input %s, %s output buffers\n",
           width, height, outlink->w, outlink->h, s->import ? "imported" : "copied",
           s->cached ? "cacheable" : "uncached");

    return 0;
}

static int check_setup(AVFilterContext *avctx, const AVFrame *in)
{
    ScaleV4L2Context *s = avctx->priv;
    V4L2NV12Layout layout = { 0 };
    int import = 0, width, height, ret;

    if (in->crop_left + in->crop_right >= in->width ||
        in->crop_top + in->crop_bottom >= in->height)
        return AVERROR(ERANGE);
    width  = in->width  - (in->crop_left + in->crop_right);
    height = in->height - (in->crop_top  + in->crop_bottom);

    if (in->format == AV_PIX_FMT_DRM_PRIME && !s->no_import &&
        width == in->width && height == in->height)
        import = v4l2_nv12_layout_from_drm(&layout, (const AVDRMFrameDescriptor *)in->data[0],
                                           width, height) >= 0;

    if (s->dev && s->in_format == in->format &&
        s->in_width == width && s->in_height == height &&
        s->layout.pitch == layout.pitch && s->layout.lines == layout.lines)
        return 0;

    s->layout = layout;
    ret = setup_device(avctx, width, height, import);
    if (ret < 0 && s->import) {
        av_log(avctx, AV_LOG_WARNING, "Cannot import buffers: %s\n", av_err2str(ret));
        s->no_import = 1;
        s->layout    = (V4L2NV12Layout) { 0 };
        ret = setup_device(avctx, width, height, 0);
    }
    if (ret < 0) {
        av_log(avctx, AV_LOG_ERROR, "Cannot set up %s: %s\n", s->path, av_err2str(ret));
        release_device(s);
        return ret;
    }

    s->in_format = in->format;
    s->in_width  = width;
    s->in_height = height;
    if (in->format == AV_PIX_FMT_DRM_PRIME && !s->import)
        av_log(avctx, AV_LOG_WARNING, "The device cannot read these DRM PRIME frames "
               "where they are, copying them\n");

    return 0;
}

/** Copy the picture into the input buffer */
static int copy_input(AVFilterContext *avctx, const AVFrame *in)
{
    ScaleV4L2Context *s = avctx->priv;
    const int pitch = s->out_fmt.plane_fmt[0].bytesperline;
    uint8_t *dst[4] = { s->copy_mem, s->copy_mem + (size_t)pitch * s->out_fmt.height };
    const int dst_linesize[4] = { pitch, pitch };
    AVFrame *src;
    int ret;

    src = av_frame_alloc();
    if (!src)
        return AVERROR(ENOMEM);

    if (in->format == AV_PIX_FMT_DRM_PRIME) {
        src->format = AV_PIX_FMT_NV12;
        ret = av_hwframe_map(src, in, AV_HWFRAME_MAP_READ);
        if (ret < 0) {
            av_log(avctx, AV_LOG_ERROR, "Cannot map the input frame: %s\n", av_err2str(ret));
            goto end;
        }
        src->width       = in->width;
        src->height      = in->height;
        src->crop_left   = in->crop_left;
        src->crop_right  = in->crop_right;
        src->crop_top    = in->crop_top;
        src->crop_bottom = in->crop_bottom;
    } else {
        ret = av_frame_ref(src, in);
        if (ret < 0)
            goto end;
    }

    ret = av_frame_apply_cropping(src, AV_FRAME_CROP_UNALIGNED);
    if (ret < 0)
        goto end;

    av_image_copy2(dst, dst_linesize, src->data, src->linesize, AV_PIX_FMT_NV12,
                   s->out_fmt.width, s->out_fmt.height);
    ret = 0;
end:
    av_frame_free(&src);
    return ret;
}

static int queue_input(AVFilterContext *avctx, const AVFrame *in)
{
    ScaleV4L2Context *s = avctx->priv;
    int ret;
    struct v4l2_plane plane = { .bytesused = s->out_fmt.plane_fmt[0].sizeimage };
    struct v4l2_buffer buf = {
        .type     = OUT,
        .memory   = V4L2_MEMORY_MMAP,
        .field    = V4L2_FIELD_NONE,
        .length   = 1,
        .m.planes = &plane,
    };

    if (s->import) {
        const AVDRMFrameDescriptor *desc = (const AVDRMFrameDescriptor *)in->data[0];
        const int fd = desc->objects[0].fd;
        int slot = 0;

        for (int i = 0; i < s->nb_slots; i++) {
            if (s->slots[i].fd == fd) {
                slot = i;
                break;
            }
            if (s->slots[i].used < s->slots[slot].used)
                slot = i;
        }
        s->slots[slot].fd   = fd;
        s->slots[slot].used = ++s->nb_jobs;

        buf.memory = V4L2_MEMORY_DMABUF;
        buf.index  = slot;
        plane.m.fd = fd;
        /* The kernel refuses a payload larger than the length given here */
        plane.length = FFMAX(desc->objects[0].size, plane.bytesused);

        /* The kernel maps the buffer for the device here */
        ret = xioctl(s->dev->fd, VIDIOC_QBUF, &buf);
        if (ret < 0) {
            av_log(avctx, AV_LOG_WARNING, "Cannot import a buffer: %s\n", av_err2str(ret));
            s->no_import = 1;
        }
        return ret;
    } else {
        ret = copy_input(avctx, in);
        if (ret < 0)
            return ret;
    }

    return xioctl(s->dev->fd, VIDIOC_QBUF, &buf);
}

/** Wait for a queue's buffer and take it back */
static int dequeue(ScaleV4L2Context *s, enum v4l2_buf_type type, int memory, int64_t deadline)
{
    struct pollfd pfd = { .fd = s->dev->fd, .events = type == CAP ? POLLIN : POLLOUT };

    while (1) {
        struct v4l2_plane plane = { 0 };
        struct v4l2_buffer buf = { .type = type, .memory = memory,
                                   .length = 1, .m.planes = &plane };
        int64_t left;
        int ret = xioctl(s->dev->fd, VIDIOC_DQBUF, &buf);

        if (ret >= 0)
            return buf.flags & V4L2_BUF_FLAG_ERROR ? AVERROR(EIO) : 0;
        if (ret != AVERROR(EAGAIN))
            return ret;

        left = deadline - av_gettime_relative();
        if (left <= 0)
            return AVERROR(ETIMEDOUT);
        if (poll(&pfd, 1, left / 1000 + 1) < 0 && errno != EINTR)
            return AVERROR(errno);
        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL) && !(pfd.revents & pfd.events))
            return AVERROR(EIO);
        pfd.revents = 0;
    }
}

static int run_job(AVFilterContext *avctx, const AVFrame *in, const CaptureBuffer *cap)
{
    ScaleV4L2Context *s = avctx->priv;
    struct v4l2_plane plane = { 0 };
    struct v4l2_buffer buf = {
        .type     = CAP,
        .memory   = V4L2_MEMORY_MMAP,
        .index    = cap->index,
        .length   = 1,
        .m.planes = &plane,
    };
    int64_t deadline;
    int ret, err;

    ret = queue_input(avctx, in);
    if (ret < 0)
        return ret;
    ret = xioctl(s->dev->fd, VIDIOC_QBUF, &buf);
    if (ret < 0)
        return ret;

    deadline = av_gettime_relative() + s->timeout * INT64_C(1000);
    ret = dequeue(s, CAP, V4L2_MEMORY_MMAP, deadline);
    err = dequeue(s, OUT, s->import ? V4L2_MEMORY_DMABUF : V4L2_MEMORY_MMAP, deadline);

    return ret < 0 ? ret : err;
}

/**
 * Scale one frame into a buffer of the pool.
 *
 * @return 0, or an error after which the device has been let go of
 */
static int scale_frame(AVFilterContext *avctx, const AVFrame *in, AVBufferRef **ref)
{
    ScaleV4L2Context *s = avctx->priv;
    int ret;

    ret = check_setup(avctx, in);
    if (ret < 0)
        return ret;

    *ref = av_buffer_pool_get(s->cap_pool);
    if (!*ref)
        return AVERROR(ENOMEM);

    ret = run_job(avctx, in, (const CaptureBuffer *)(*ref)->data);
    if (ret < 0) {
        /* The device may still own the buffers. This waits for its job to end
         * and the next frame starts afresh. */
        av_buffer_unref(ref);
        release_device(s);
    }
    return ret;
}

static int filter_frame(AVFilterLink *inlink, AVFrame *in)
{
    AVFilterContext *avctx = inlink->dst;
    ScaleV4L2Context *s = avctx->priv;
    AVFilterLink *outlink = avctx->outputs[0];
    AVBufferRef *ref = NULL;
    CaptureBuffer *cap;
    AVFrame *out = NULL;
    int ret, no_import = s->no_import;

    ret = scale_frame(avctx, in, &ref);
    if (ret < 0 && s->no_import != no_import)   /* try again, copying */
        ret = scale_frame(avctx, in, &ref);
    if (ret == AVERROR(EIO) || ret == AVERROR(ETIMEDOUT)) {
        s->failures++;
        av_log(avctx, AV_LOG_ERROR, "%s failed to scale a frame: %s\n",
               s->path, av_err2str(ret));
        if (s->failures < MAX_FAILURES) {
            av_log(avctx, AV_LOG_WARNING, "Dropping the frame\n");
            ret = 0;
        }
        goto end;
    }
    if (ret < 0)
        goto end;
    s->failures = 0;
    cap = (CaptureBuffer *)ref->data;

    if (outlink->format == AV_PIX_FMT_DRM_PRIME) {
        out = av_frame_alloc();
        if (!out) {
            ret = AVERROR(ENOMEM);
            goto end;
        }
        out->format        = AV_PIX_FMT_DRM_PRIME;
        out->width         = outlink->w;
        out->height        = outlink->h;
        out->hw_frames_ctx = av_buffer_ref(s->hw_frames);
        if (!out->hw_frames_ctx) {
            ret = AVERROR(ENOMEM);
            goto end;
        }
        out->buf[0]  = ref;
        out->data[0] = ref->data;
        ref = NULL;
    } else {
        const int pitch = s->cap_fmt.plane_fmt[0].bytesperline;
        const uint8_t *src[4] = { cap->mem, cap->mem + (size_t)pitch * s->cap_fmt.height };
        const int src_linesize[4] = { pitch, pitch };

        out = ff_get_video_buffer(outlink, outlink->w, outlink->h);
        if (!out) {
            ret = AVERROR(ENOMEM);
            goto end;
        }
        av_image_copy(out->data, out->linesize, src, src_linesize,
                      AV_PIX_FMT_NV12, outlink->w, outlink->h);
    }

    ret = av_frame_copy_props(out, in);
    if (ret < 0)
        goto end;
    out->crop_left = out->crop_right = out->crop_top = out->crop_bottom = 0;
    out->sample_aspect_ratio = outlink->sample_aspect_ratio;
    if (out->width != in->width || out->height != in->height)
        av_frame_side_data_remove_by_props(&out->side_data, &out->nb_side_data,
                                           AV_SIDE_DATA_PROP_SIZE_DEPENDENT);

    av_buffer_unref(&ref);
    av_frame_free(&in);
    return ff_filter_frame(outlink, out);

end:
    av_buffer_unref(&ref);
    av_frame_free(&out);
    av_frame_free(&in);
    return ret;
}

static int create_frames_ctx(AVFilterContext *avctx, int width, int height)
{
    ScaleV4L2Context *s = avctx->priv;
    AVHWFramesContext *frames;
    int ret;

    av_buffer_unref(&s->hw_frames);
    if (!s->hw_device) {
        /* The frames are plain dma-bufs: no DRM device is needed for them */
        s->hw_device = av_hwdevice_ctx_alloc(AV_HWDEVICE_TYPE_DRM);
        if (!s->hw_device)
            return AVERROR(ENOMEM);
        ((AVDRMDeviceContext *)((AVHWDeviceContext *)s->hw_device->data)->hwctx)->fd = -1;
        ret = av_hwdevice_ctx_init(s->hw_device);
        if (ret < 0)
            return ret;
    }

    s->hw_frames = av_hwframe_ctx_alloc(s->hw_device);
    if (!s->hw_frames)
        return AVERROR(ENOMEM);
    frames = (AVHWFramesContext *)s->hw_frames->data;
    frames->format    = AV_PIX_FMT_DRM_PRIME;
    frames->sw_format = AV_PIX_FMT_NV12;
    frames->width     = width;
    frames->height    = height;

    return av_hwframe_ctx_init(s->hw_frames);
}

static int config_output(AVFilterLink *outlink)
{
    AVFilterContext *avctx = outlink->src;
    ScaleV4L2Context *s = avctx->priv;
    AVFilterLink *inlink = avctx->inputs[0];
    FilterLink *il = ff_filter_link(inlink), *ol = ff_filter_link(outlink);
    int w, h, ret;

    if (inlink->format == AV_PIX_FMT_DRM_PRIME) {
        const AVHWFramesContext *frames;

        if (!il->hw_frames_ctx) {
            av_log(avctx, AV_LOG_ERROR, "DRM PRIME input needs a hardware frames context\n");
            return AVERROR(EINVAL);
        }
        frames = (const AVHWFramesContext *)il->hw_frames_ctx->data;
        if (frames->sw_format != AV_PIX_FMT_NV12) {
            av_log(avctx, AV_LOG_ERROR, "Only NV12 frames are supported, not %s\n",
                   av_get_pix_fmt_name(frames->sw_format));
            return AVERROR(ENOSYS);
        }
    }

    ret = ff_scale_eval_dimensions(s, s->w_expr, s->h_expr, inlink, outlink, &w, &h);
    if (ret < 0)
        return ret;
    ret = ff_scale_adjust_dimensions(inlink, &w, &h, SCALE_FORCE_OAR_DISABLE, 1, 1.0);
    if (ret < 0)
        return ret;

    /* 4:2:0 in V4L2 has even sizes only */
    if ((w | h) & 1)
        av_log(avctx, AV_LOG_WARNING, "Rounding %dx%d down to even numbers\n", w, h);
    outlink->w = w & ~1;
    outlink->h = h & ~1;
    if (outlink->w <= 0 || outlink->h <= 0 || inlink->w < 2 || inlink->h < 2) {
        av_log(avctx, AV_LOG_ERROR, "Cannot scale %dx%d to %dx%d\n",
               inlink->w, inlink->h, w, h);
        return AVERROR(EINVAL);
    }

    if (inlink->sample_aspect_ratio.num)
        outlink->sample_aspect_ratio =
            av_mul_q((AVRational) { outlink->h * inlink->w, outlink->w * inlink->h },
                     inlink->sample_aspect_ratio);
    else
        outlink->sample_aspect_ratio = inlink->sample_aspect_ratio;

    av_buffer_unref(&ol->hw_frames_ctx);
    if (outlink->format == AV_PIX_FMT_DRM_PRIME) {
        ret = create_frames_ctx(avctx, outlink->w, outlink->h);
        if (ret < 0)
            return ret;
        ol->hw_frames_ctx = av_buffer_ref(s->hw_frames);
        if (!ol->hw_frames_ctx)
            return AVERROR(ENOMEM);
    }

    return 0;
}

static int query_formats(const AVFilterContext *avctx,
                         AVFilterFormatsConfig **cfg_in, AVFilterFormatsConfig **cfg_out)
{
    static const enum AVPixelFormat formats[] = {
        AV_PIX_FMT_DRM_PRIME, AV_PIX_FMT_NV12, AV_PIX_FMT_NONE
    };
    int ret;

    ret = ff_formats_ref(ff_make_pixel_format_list(formats), &cfg_in[0]->formats);
    if (ret < 0)
        return ret;
    return ff_formats_ref(ff_make_pixel_format_list(formats), &cfg_out[0]->formats);
}

#define OFFSET(x) offsetof(ScaleV4L2Context, x)
#define FLAGS (AV_OPT_FLAG_FILTERING_PARAM | AV_OPT_FLAG_VIDEO_PARAM)
static const AVOption scale_v4l2m2m_options[] = {
    { "w", "Output video width",  OFFSET(w_expr), AV_OPT_TYPE_STRING, { .str = "iw" }, .flags = FLAGS },
    { "h", "Output video height", OFFSET(h_expr), AV_OPT_TYPE_STRING, { .str = "ih" }, .flags = FLAGS },
    { "device", "Driver name of the scaler, or the path of its node", OFFSET(device), AV_OPT_TYPE_STRING, { .str = "apple-msr" }, .flags = FLAGS },
    { "import_crop", "Import frames that do not fill their buffer too (the driver must crop)", OFFSET(import_crop), AV_OPT_TYPE_BOOL, { .i64 = 0 }, 0, 1, .flags = FLAGS },
    { "timeout", "Time to wait for a frame, in milliseconds", OFFSET(timeout), AV_OPT_TYPE_INT, { .i64 = 5000 }, 1, INT_MAX, .flags = FLAGS },
    { NULL }
};

AVFILTER_DEFINE_CLASS(scale_v4l2m2m);

static const AVFilterPad scale_v4l2m2m_inputs[] = {
    {
        .name         = "default",
        .type         = AVMEDIA_TYPE_VIDEO,
        .filter_frame = filter_frame,
    },
};

static const AVFilterPad scale_v4l2m2m_outputs[] = {
    {
        .name         = "default",
        .type         = AVMEDIA_TYPE_VIDEO,
        .config_props = config_output,
    },
};

const FFFilter ff_vf_scale_v4l2m2m = {
    .p.name         = "scale_v4l2m2m",
    .p.description  = NULL_IF_CONFIG_SMALL("Scale NV12 video with a V4L2 mem2mem device."),
    .p.priv_class   = &scale_v4l2m2m_class,
    .priv_size      = sizeof(ScaleV4L2Context),
    .init           = init,
    .uninit         = uninit,
    FILTER_INPUTS(scale_v4l2m2m_inputs),
    FILTER_OUTPUTS(scale_v4l2m2m_outputs),
    FILTER_QUERY_FUNC2(query_formats),
    .flags_internal = FF_FILTER_FLAG_HWFRAME_AWARE,
};

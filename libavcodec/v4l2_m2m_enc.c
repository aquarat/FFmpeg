/*
 * V4L2 mem2mem encoders
 *
 * Copyright (C) 2017 Alexis Ballier <aballier@gentoo.org>
 * Copyright (C) 2017 Jorge Ramirez <jorge.ramirez-ortiz@linaro.org>
 *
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

#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <math.h>
#include <search.h>
#include "encode.h"
#include "hwconfig.h"
#include "libavcodec/avcodec.h"
#include "libavcodec/codec_desc.h"
#include "libavutil/mem.h"
#include "libavutil/imgutils.h"
#include "libavutil/time.h"
#include "libavutil/hwcontext.h"
#include "libavutil/pixdesc.h"
#include "libavutil/pixfmt.h"
#include "libavutil/opt.h"
#include "codec_internal.h"
#include "profiles.h"
#include "v4l2_context.h"
#include "v4l2_m2m.h"
#include "v4l2_fmt.h"
#include "v4l2_enc_utils.h"

#define MPEG_CID(x) V4L2_CID_MPEG_VIDEO_##x
#define MPEG_VIDEO(x) V4L2_MPEG_VIDEO_##x

static inline void v4l2_set_timeperframe(V4L2m2mContext *s, unsigned int num, unsigned int den)
{
    struct v4l2_streamparm parm = { 0 };

    parm.type = V4L2_TYPE_IS_MULTIPLANAR(s->output.type) ? V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE : V4L2_BUF_TYPE_VIDEO_OUTPUT;
    parm.parm.output.timeperframe.denominator = den;
    parm.parm.output.timeperframe.numerator = num;

    if (ioctl(s->fd, VIDIOC_S_PARM, &parm) < 0)
        av_log(s->avctx, AV_LOG_WARNING, "Failed to set timeperframe");
}

static inline void v4l2_set_ext_ctrl(V4L2m2mContext *s, unsigned int id, signed int value, const char *name, int log_warning)
{
    struct v4l2_ext_controls ctrls = { { 0 } };
    struct v4l2_ext_control ctrl = { 0 };

    /* set ctrls */
    ctrls.ctrl_class = V4L2_CTRL_CLASS_MPEG;
    ctrls.controls = &ctrl;
    ctrls.count = 1;

    /* set ctrl*/
    ctrl.value = value;
    ctrl.id = id;

    if (ioctl(s->fd, VIDIOC_S_EXT_CTRLS, &ctrls) < 0)
        av_log(s->avctx, log_warning || errno != EINVAL ? AV_LOG_WARNING : AV_LOG_DEBUG,
               "Failed to set %s: %s\n", name, strerror(errno));
    else
        av_log(s->avctx, AV_LOG_DEBUG, "Encoder: %s = %d\n", name, value);
}

static inline int v4l2_get_ext_ctrl(V4L2m2mContext *s, unsigned int id, signed int *value, const char *name, int log_warning)
{
    struct v4l2_ext_controls ctrls = { { 0 } };
    struct v4l2_ext_control ctrl = { 0 };
    int ret;

    /* set ctrls */
    ctrls.ctrl_class = V4L2_CTRL_CLASS_MPEG;
    ctrls.controls = &ctrl;
    ctrls.count = 1;

    /* set ctrl*/
    ctrl.id = id ;

    ret = ioctl(s->fd, VIDIOC_G_EXT_CTRLS, &ctrls);
    if (ret < 0) {
        av_log(s->avctx, log_warning || errno != EINVAL ? AV_LOG_WARNING : AV_LOG_DEBUG,
               "Failed to get %s\n", name);
        return ret;
    }

    *value = ctrl.value;

    return 0;
}

static inline unsigned int v4l2_h264_profile_from_ff(int p)
{
    static const struct h264_profile  {
        unsigned int ffmpeg_val;
        unsigned int v4l2_val;
    } profile[] = {
        { AV_PROFILE_H264_CONSTRAINED_BASELINE, MPEG_VIDEO(H264_PROFILE_CONSTRAINED_BASELINE) },
        { AV_PROFILE_H264_HIGH_444_PREDICTIVE, MPEG_VIDEO(H264_PROFILE_HIGH_444_PREDICTIVE) },
        { AV_PROFILE_H264_HIGH_422_INTRA, MPEG_VIDEO(H264_PROFILE_HIGH_422_INTRA) },
        { AV_PROFILE_H264_HIGH_444_INTRA, MPEG_VIDEO(H264_PROFILE_HIGH_444_INTRA) },
        { AV_PROFILE_H264_HIGH_10_INTRA, MPEG_VIDEO(H264_PROFILE_HIGH_10_INTRA) },
        { AV_PROFILE_H264_HIGH_422, MPEG_VIDEO(H264_PROFILE_HIGH_422) },
        { AV_PROFILE_H264_BASELINE, MPEG_VIDEO(H264_PROFILE_BASELINE) },
        { AV_PROFILE_H264_EXTENDED, MPEG_VIDEO(H264_PROFILE_EXTENDED) },
        { AV_PROFILE_H264_HIGH_10, MPEG_VIDEO(H264_PROFILE_HIGH_10) },
        { AV_PROFILE_H264_MAIN, MPEG_VIDEO(H264_PROFILE_MAIN) },
        { AV_PROFILE_H264_HIGH, MPEG_VIDEO(H264_PROFILE_HIGH) },
    };
    int i;

    for (i = 0; i < FF_ARRAY_ELEMS(profile); i++) {
        if (profile[i].ffmpeg_val == p)
            return profile[i].v4l2_val;
    }
    return AVERROR(ENOENT);
}

static inline int v4l2_mpeg4_profile_from_ff(int p)
{
    static const struct mpeg4_profile {
        unsigned int ffmpeg_val;
        unsigned int v4l2_val;
    } profile[] = {
        { AV_PROFILE_MPEG4_ADVANCED_CODING, MPEG_VIDEO(MPEG4_PROFILE_ADVANCED_CODING_EFFICIENCY) },
        { AV_PROFILE_MPEG4_ADVANCED_SIMPLE, MPEG_VIDEO(MPEG4_PROFILE_ADVANCED_SIMPLE) },
        { AV_PROFILE_MPEG4_SIMPLE_SCALABLE, MPEG_VIDEO(MPEG4_PROFILE_SIMPLE_SCALABLE) },
        { AV_PROFILE_MPEG4_SIMPLE, MPEG_VIDEO(MPEG4_PROFILE_SIMPLE) },
        { AV_PROFILE_MPEG4_CORE, MPEG_VIDEO(MPEG4_PROFILE_CORE) },
    };
    int i;

    for (i = 0; i < FF_ARRAY_ELEMS(profile); i++) {
        if (profile[i].ffmpeg_val == p)
            return profile[i].v4l2_val;
    }
    return AVERROR(ENOENT);
}

/*
 * Ask for -bf B frames and use what the driver kept (it clamps the control
 * to what it can do). The device returns packets in decode order, each with
 * its own frame's timestamp; the reorder delay that the DTS need is at most
 * the number of B frames between references, whatever order the device
 * codes a group of frames in (V4L2EncTimestamps).
 */
static int v4l2_setup_b_frames(V4L2m2mContext *s)
{
    AVCodecContext *avctx = s->avctx;
    int want = FFMAX(avctx->max_b_frames, 0), got = 0;

    if (!(avctx->codec_descriptor->props & AV_CODEC_PROP_REORDER))
        want = 0;

    v4l2_set_ext_ctrl(s, MPEG_CID(B_FRAMES), want, "number of B-frames", want > 0);
    if (v4l2_get_ext_ctrl(s, MPEG_CID(B_FRAMES), &got, "number of B-frames", want > 0) < 0)
        got = 0;
    got = FFMAX(got, 0);

    if (got != want)
        av_log(avctx, want ? AV_LOG_WARNING : AV_LOG_VERBOSE,
               "The device codes %d B-frame(s) between references (%d asked for)\n",
               got, want);

    avctx->max_b_frames = got;
    avctx->has_b_frames = got;

    return 0;
}

static inline void v4l2_subscribe_eos_event(V4L2m2mContext *s)
{
    struct v4l2_event_subscription sub;

    memset(&sub, 0, sizeof(sub));
    sub.type = V4L2_EVENT_EOS;
    if (ioctl(s->fd, VIDIOC_SUBSCRIBE_EVENT, &sub) < 0)
        av_log(s->avctx, AV_LOG_WARNING,
               "the v4l2 driver does not support end of stream VIDIOC_SUBSCRIBE_EVENT\n");
}

/*
 * Drivers round the OUTPUT format up to what the hardware codes (whole
 * macroblocks: 1080 lines become 1088). Ask for the picture's own size as
 * the OUTPUT crop, so that the stream carries it (SPS frame cropping)
 * instead of the padded size.
 */
static int v4l2_set_output_crop(V4L2m2mContext *s)
{
    AVCodecContext *avctx = s->avctx;
    const struct v4l2_format *fmt = &s->output.format;
    const int mplane = V4L2_TYPE_IS_MULTIPLANAR(fmt->type);
    const unsigned width  = mplane ? fmt->fmt.pix_mp.width  : fmt->fmt.pix.width;
    const unsigned height = mplane ? fmt->fmt.pix_mp.height : fmt->fmt.pix.height;
    struct v4l2_selection sel = {
        .type   = s->output.type,
        .target = V4L2_SEL_TGT_CROP,
        .r      = { 0, 0, avctx->width, avctx->height },
    };
    int ret;

    if (width < avctx->width || height < avctx->height) {
        av_log(avctx, AV_LOG_ERROR, "The device cannot take %dx%d frames (it offers %ux%u)\n",
               avctx->width, avctx->height, width, height);
        return AVERROR(EINVAL);
    }
    if (width == avctx->width && height == avctx->height)
        return 0;

    ret = ioctl(s->fd, VIDIOC_S_SELECTION, &sel);
    /* before Linux 4.13 some drivers took only the non-_MPLANE type */
    if (ret < 0 && errno == EINVAL && mplane) {
        sel.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
        sel.r = (struct v4l2_rect){ 0, 0, avctx->width, avctx->height };
        ret = ioctl(s->fd, VIDIOC_S_SELECTION, &sel);
    }
    if (ret < 0) {
        av_log(avctx, AV_LOG_WARNING, "The device codes %ux%u and cannot crop it to "
               "%dx%d (%s): the stream will have the padded size\n",
               width, height, avctx->width, avctx->height, av_err2str(AVERROR(errno)));
        return 0;
    }
    if (sel.r.left || sel.r.top || sel.r.width != avctx->width || sel.r.height != avctx->height)
        av_log(avctx, AV_LOG_WARNING, "Asked for a %dx%d crop of %ux%u, got %ux%u at %d,%d\n",
               avctx->width, avctx->height, width, height,
               sel.r.width, sel.r.height, sel.r.left, sel.r.top);
    else
        av_log(avctx, AV_LOG_VERBOSE, "Coding %ux%u, cropped to %dx%d\n",
               width, height, avctx->width, avctx->height);

    return 0;
}

/* Per-frame-type QP controls for constant-QP coding (rate control off). */
static const struct v4l2_qp_ctrls {
    enum AVCodecID codec_id;
    uint32_t i_cid, p_cid, b_cid;   /* b_cid 0: the codec has no B frames */
    int min, max;
} v4l2_qp_ctrls[] = {
    { AV_CODEC_ID_H264,  MPEG_CID(H264_I_FRAME_QP),  MPEG_CID(H264_P_FRAME_QP),
                         MPEG_CID(H264_B_FRAME_QP),  0,  51 },
#ifdef V4L2_CID_MPEG_VIDEO_HEVC_I_FRAME_QP
    { AV_CODEC_ID_HEVC,  MPEG_CID(HEVC_I_FRAME_QP),  MPEG_CID(HEVC_P_FRAME_QP),
                         MPEG_CID(HEVC_B_FRAME_QP),  0,  51 },
#endif
    { AV_CODEC_ID_MPEG4, MPEG_CID(MPEG4_I_FRAME_QP), MPEG_CID(MPEG4_P_FRAME_QP),
                         MPEG_CID(MPEG4_B_FRAME_QP), 1,  31 },
    { AV_CODEC_ID_H263,  MPEG_CID(H263_I_FRAME_QP),  MPEG_CID(H263_P_FRAME_QP),
                         MPEG_CID(H263_B_FRAME_QP),  1,  31 },
    { AV_CODEC_ID_VP8,   MPEG_CID(VPX_I_FRAME_QP),   MPEG_CID(VPX_P_FRAME_QP),
                         0,                          0, 127 },
};

/* The constant QP asked for (-qp, or -q:v / global_quality), or -1. */
static int v4l2_requested_qp(V4L2m2mContext *s)
{
    AVCodecContext *avctx = s->avctx;
    V4L2m2mPriv *priv = s->priv;

    if (priv->qp >= 0)
        return priv->qp;
    if (avctx->flags & AV_CODEC_FLAG_QSCALE)
        return FFMAX(lrintf(avctx->global_quality / (float)FF_QP2LAMBDA), 0);
    return -1;
}

/*
 * Constant QP: frame-level rate control off, so that the I/P/B QP controls
 * apply (and the CQ bitrate mode for drivers that look at that instead).
 */
static int v4l2_set_constant_qp(V4L2m2mContext *s, int qp)
{
    AVCodecContext *avctx = s->avctx;
    V4L2m2mPriv *priv = s->priv;
    const struct v4l2_qp_ctrls *c = NULL;
    int i, qp_i, qp_p, qp_b;

    for (i = 0; i < FF_ARRAY_ELEMS(v4l2_qp_ctrls); i++)
        if (v4l2_qp_ctrls[i].codec_id == avctx->codec_id)
            c = &v4l2_qp_ctrls[i];
    if (!c) {
        av_log(avctx, AV_LOG_ERROR, "Constant QP is not supported for %s\n",
               avcodec_get_name(avctx->codec_id));
        return AVERROR(ENOSYS);
    }

    qp_i = av_clip(qp, c->min, c->max);
    qp_p = av_clip(qp_i + priv->qp_p_offset, c->min, c->max);
    qp_b = av_clip(qp_i + priv->qp_b_offset, c->min, c->max);
    if (qp_i != qp)
        av_log(avctx, AV_LOG_WARNING, "QP %d out of range, using %d\n", qp, qp_i);

    v4l2_set_ext_ctrl(s, MPEG_CID(FRAME_RC_ENABLE), 0, "frame level rate control", 1);
    v4l2_set_ext_ctrl(s, MPEG_CID(BITRATE_MODE), MPEG_VIDEO(BITRATE_MODE_CQ),
                      "constant quality bitrate mode", 0);
    v4l2_set_ext_ctrl(s, c->i_cid, qp_i, "I-frame QP", 1);
    v4l2_set_ext_ctrl(s, c->p_cid, qp_p, "P-frame QP", 1);
    if (c->b_cid)
        v4l2_set_ext_ctrl(s, c->b_cid, qp_b, "B-frame QP", avctx->max_b_frames > 0);

    av_log(avctx, AV_LOG_VERBOSE, "Constant QP: I %d, P %d, B %d\n", qp_i, qp_p, qp_b);
    s->enc_qp[0] = qp_i;
    s->enc_qp[1] = qp_p;
    s->enc_qp[2] = qp_b;

    return 0;
}

static int v4l2_prepare_encoder(V4L2m2mContext *s)
{
    AVCodecContext *avctx = s->avctx;
    int qmin_cid, qmax_cid, qmin, qmax;
    int ret, val, qp;

    /**
     * requirements
     */
    v4l2_subscribe_eos_event(s);

    ret = v4l2_setup_b_frames(s);
    if (ret)
        return ret;

    /**
     * settings
     */
    if (avctx->framerate.num || avctx->framerate.den)
        v4l2_set_timeperframe(s, avctx->framerate.den, avctx->framerate.num);

    /* set ext ctrls */
    v4l2_set_ext_ctrl(s, MPEG_CID(HEADER_MODE), MPEG_VIDEO(HEADER_MODE_SEPARATE), "header mode", 0);
    qp = v4l2_requested_qp(s);
    if (qp >= 0) {
        ret = v4l2_set_constant_qp(s, qp);
        if (ret < 0)
            return ret;
    } else {
        v4l2_set_ext_ctrl(s, MPEG_CID(BITRATE) , avctx->bit_rate, "bit rate", 1);
        v4l2_set_ext_ctrl(s, MPEG_CID(FRAME_RC_ENABLE), 1, "frame level rate control", 0);
    }
    v4l2_set_ext_ctrl(s, MPEG_CID(GOP_SIZE), avctx->gop_size,"gop size", 1);

    av_log(avctx, AV_LOG_DEBUG,
        "Encoder Context: id (%d), profile (%d), frame rate(%d/%d), number b-frames (%d), "
        "gop size (%d), bit rate (%"PRId64"), qmin (%d), qmax (%d)\n",
        avctx->codec_id, avctx->profile, avctx->framerate.num, avctx->framerate.den,
        avctx->max_b_frames, avctx->gop_size, avctx->bit_rate, avctx->qmin, avctx->qmax);

    switch (avctx->codec_id) {
    case AV_CODEC_ID_H264:
        if (avctx->profile != AV_PROFILE_UNKNOWN) {
            val = v4l2_h264_profile_from_ff(avctx->profile);
            if (val < 0)
                av_log(avctx, AV_LOG_WARNING, "h264 profile not found\n");
            else
                v4l2_set_ext_ctrl(s, MPEG_CID(H264_PROFILE), val, "h264 profile", 1);
        }
        qmin_cid = MPEG_CID(H264_MIN_QP);
        qmax_cid = MPEG_CID(H264_MAX_QP);
        qmin = 0;
        qmax = 51;
        break;
    case AV_CODEC_ID_MPEG4:
        if (avctx->profile != AV_PROFILE_UNKNOWN) {
            val = v4l2_mpeg4_profile_from_ff(avctx->profile);
            if (val < 0)
                av_log(avctx, AV_LOG_WARNING, "mpeg4 profile not found\n");
            else
                v4l2_set_ext_ctrl(s, MPEG_CID(MPEG4_PROFILE), val, "mpeg4 profile", 1);
        }
        qmin_cid = MPEG_CID(MPEG4_MIN_QP);
        qmax_cid = MPEG_CID(MPEG4_MAX_QP);
        if (avctx->flags & AV_CODEC_FLAG_QPEL)
            v4l2_set_ext_ctrl(s, MPEG_CID(MPEG4_QPEL), 1, "qpel", 1);
        qmin = 1;
        qmax = 31;
        break;
    case AV_CODEC_ID_H263:
        qmin_cid = MPEG_CID(H263_MIN_QP);
        qmax_cid = MPEG_CID(H263_MAX_QP);
        qmin = 1;
        qmax = 31;
        break;
    case AV_CODEC_ID_VP8:
        qmin_cid = MPEG_CID(VPX_MIN_QP);
        qmax_cid = MPEG_CID(VPX_MAX_QP);
        qmin = 0;
        qmax = 127;
        break;
    case AV_CODEC_ID_VP9:
        qmin_cid = MPEG_CID(VPX_MIN_QP);
        qmax_cid = MPEG_CID(VPX_MAX_QP);
        qmin = 0;
        qmax = 255;
        break;
    default:
        return 0;
    }

    if (avctx->qmin >= 0 && avctx->qmax >= 0 && avctx->qmin > avctx->qmax) {
        av_log(avctx, AV_LOG_WARNING, "Invalid qmin:%d qmax:%d. qmin should not "
                                      "exceed qmax\n", avctx->qmin, avctx->qmax);
    } else {
        qmin = avctx->qmin >= 0 ? avctx->qmin : qmin;
        qmax = avctx->qmax >= 0 ? avctx->qmax : qmax;
    }

    v4l2_set_ext_ctrl(s, qmin_cid, qmin, "minimum video quantizer scale",
                      avctx->qmin >= 0);
    v4l2_set_ext_ctrl(s, qmax_cid, qmax, "maximum video quantizer scale",
                      avctx->qmax >= 0);

    return 0;
}

static int v4l2_send_frame(AVCodecContext *avctx, const AVFrame *frame)
{
    V4L2m2mContext *s = ((V4L2m2mPriv*)avctx->priv_data)->context;
    V4L2Context *const output = &s->output;

#ifdef V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME
    if (frame && frame->pict_type == AV_PICTURE_TYPE_I)
        v4l2_set_ext_ctrl(s, MPEG_CID(FORCE_KEY_FRAME), 0, "force key frame", 1);
#endif

    return ff_v4l2_context_enqueue_frame(output, frame);
}

static int v4l2_start_streaming(AVCodecContext *avctx, V4L2m2mContext *s)
{
    int ret;

    if (!s->output.streamon) {
        ret = ff_v4l2_context_set_status(&s->output, VIDIOC_STREAMON);
        if (ret) {
            av_log(avctx, AV_LOG_ERROR, "VIDIOC_STREAMON failed on output context\n");
            return ret;
        }
    }

    if (!s->capture.streamon) {
        ret = ff_v4l2_context_set_status(&s->capture, VIDIOC_STREAMON);
        if (ret) {
            av_log(avctx, AV_LOG_ERROR, "VIDIOC_STREAMON failed on capture context\n");
            return ret;
        }
    }

    return 0;
}

/*
 * Queue the next frame, if there is one and the device has room for it; a
 * frame it has no room for stays in s->frame. At the end of the input,
 * start draining.
 */
static int v4l2_queue_input(AVCodecContext *avctx, V4L2m2mContext *s)
{
    AVFrame *frame = s->frame;
    int64_t pts;
    int ret;

    if (!frame->buf[0]) {
        ret = ff_encode_get_frame(avctx, frame);
        if (ret == AVERROR_EOF) {
            ret = v4l2_send_frame(avctx, NULL);
            return ret < 0 ? ret : 0;
        }
        if (ret == AVERROR(EAGAIN))
            return 0;
        if (ret < 0)
            return ret;
    }

    pts = frame->pts;
    ret = v4l2_send_frame(avctx, frame);
    if (ret == AVERROR(EAGAIN))
        return 0;
    av_frame_unref(frame);
    if (ret < 0)
        return ret;

    ret = ff_v4l2_enc_ts_push(&s->ts, pts);
    if (ret < 0)
        return ret;

    return v4l2_start_streaming(avctx, s);
}

/*
 * A packet from the device: put any header-only packet that came before
 * it in front of it, and give it its DTS. AVERROR(EAGAIN): it was a
 * header-only packet (drivers in V4L2_MPEG_VIDEO_HEADER_MODE_SEPARATE),
 * kept for the next one, which is the frame's.
 */
static int v4l2_finish_packet(AVCodecContext *avctx, V4L2m2mContext *s, AVPacket *pkt)
{
    int64_t dts;
    int ret;

    if (!pkt->size) {
        av_log(avctx, AV_LOG_ERROR, "The device returned an empty packet (a frame it could not code)\n");
        return AVERROR(EIO);
    }

    if (!ff_v4l2_enc_has_picture(avctx->codec_id, pkt->data, pkt->size)) {
        uint8_t *hdr;

        if (pkt->size > INT_MAX - AV_INPUT_BUFFER_PADDING_SIZE - s->enc_hdr_size)
            return AVERROR(ERANGE);
        hdr = av_realloc(s->enc_hdr, s->enc_hdr_size + pkt->size);
        if (!hdr)
            return AVERROR(ENOMEM);
        memcpy(hdr + s->enc_hdr_size, pkt->data, pkt->size);
        s->enc_hdr       = hdr;
        s->enc_hdr_size += pkt->size;
        av_packet_unref(pkt);
        return AVERROR(EAGAIN);
    }

    if (s->enc_hdr_size) {
        const int size = pkt->size;

        ret = av_grow_packet(pkt, s->enc_hdr_size);
        if (ret < 0)
            return ret;
        memmove(pkt->data + s->enc_hdr_size, pkt->data, size);
        memcpy(pkt->data, s->enc_hdr, s->enc_hdr_size);
        s->enc_hdr_size = 0;
    }

    ret = ff_v4l2_enc_ts_next_dts(&s->ts, &dts);
    if (ret < 0) {
        av_log(avctx, AV_LOG_WARNING, "The device returned more packets than it was given frames\n");
        dts = pkt->pts;
    }

    if (avctx->max_b_frames <= 0) {
        pkt->dts = pkt->pts;
    } else {
        pkt->dts = dts;
        if (pkt->pts != AV_NOPTS_VALUE && dts != AV_NOPTS_VALUE && dts > pkt->pts)
            av_log(avctx, AV_LOG_WARNING, "DTS %"PRId64" > PTS %"PRId64": the device "
                   "reorders by more than %d frame(s)\n", dts, pkt->pts, avctx->max_b_frames);
    }

    return 0;
}

/* How long to wait for the last packets once the device sent its EOS event. */
#define V4L2_ENC_EOS_WAIT_MS 2000
/* Wake-ups without a packet in a row that mean the device has stopped. */
#define V4L2_ENC_MAX_IDLE    100

static int v4l2_receive_packet(AVCodecContext *avctx, AVPacket *avpkt)
{
    V4L2m2mContext *s = ((V4L2m2mPriv*)avctx->priv_data)->context;
    V4L2Context *const capture = &s->capture;
    int ret, idle = 0;

    for (;;) {
        int pending = 0, eos = s->eos_event, timeout;

        if (!s->draining) {
            ret = v4l2_queue_input(avctx, s);
            if (ret < 0)
                return ret;
            pending = !!s->frame->buf[0];
        }

        if (s->draining) {
            if (!capture->streamon)
                return AVERROR_EOF;
            /* once the EOS event is in, the last buffer is due at once */
            timeout = eos ? V4L2_ENC_EOS_WAIT_MS : -1;
        } else if (pending || ff_v4l2_enc_ts_in_flight(&s->ts) > s->enc_hold) {
            /*
             * The device has more frames than it may keep back (the B frames
             * it holds until their reference arrives, and one being coded):
             * a packet will come. Or the frame waits for room on the OUTPUT
             * queue, which a packet or a returned OUTPUT buffer gives.
             */
            timeout = -1;
        } else {
            /* it may be keeping every frame it has until it gets more */
            timeout = 0;
        }

        ret = ff_v4l2_context_dequeue_packet(capture, avpkt, timeout, pending);
        if (ret == AVERROR(EAGAIN)) {
            if (!timeout)
                return AVERROR(EAGAIN);
            if (pending)
                continue;
            if (s->draining && eos) {
                av_log(avctx, AV_LOG_WARNING, "No last packet from the device after its EOS event\n");
                capture->done = 1;
                return AVERROR_EOF;
            }
            if (++idle > V4L2_ENC_MAX_IDLE) {
                av_log(avctx, AV_LOG_ERROR, "The device stopped returning packets\n");
                return AVERROR(EIO);
            }
            continue;
        }
        if (ret < 0)
            return ret;

        ret = v4l2_finish_packet(avctx, s, avpkt);
        if (ret == AVERROR(EAGAIN))
            continue;
        if (ret < 0)
            av_packet_unref(avpkt);
        return ret;
    }
}

/*
 * Back to the state after init: both queues off, every OUTPUT buffer free,
 * every CAPTURE buffer queued. STREAMOFF hands all buffers back.
 */
static int v4l2_restart_streams(AVCodecContext *avctx, V4L2m2mContext *s)
{
    int i, ret, err = 0;

    ret = ff_v4l2_context_set_status(&s->output, VIDIOC_STREAMOFF);
    if (ret < 0)
        err = ret;
    ret = ff_v4l2_context_set_status(&s->capture, VIDIOC_STREAMOFF);
    if (ret < 0)
        err = ret;
    if (err < 0) {
        av_log(avctx, AV_LOG_ERROR, "VIDIOC_STREAMOFF failed: %s\n", av_err2str(err));
        return err;
    }

    for (i = 0; i < s->output.num_buffers; i++)
        s->output.buffers[i].status = V4L2BUF_AVAILABLE;
    for (i = 0; i < s->capture.num_buffers; i++) {
        ret = ff_v4l2_buffer_enqueue(&s->capture.buffers[i]);
        if (ret < 0) {
            av_log(avctx, AV_LOG_ERROR, "Cannot requeue capture buffer %d: %s\n",
                   i, av_err2str(ret));
            return ret;
        }
    }

    s->output.done = s->capture.done = 0;
    s->draining  = 0;
    s->eos_event = 0;
    av_freep(&s->enc_hdr);
    s->enc_hdr_size = 0;

    return 0;
}

/* How long the device may take to return the first packet. */
#define V4L2_ENC_HEADER_WAIT_MS 5000

/*
 * Matroska and MP4 (AV_CODEC_FLAG_GLOBAL_HEADER) need the parameter sets
 * before the first packet, but a stateful encoder emits them only in its
 * stream. Code one black frame, take them from its packet, and restart the
 * streams: the driver starts the real stream afresh at the next STREAMON,
 * with the same controls, so the stream's own parameter sets match.
 */
static int v4l2_generate_extradata(AVCodecContext *avctx, V4L2m2mContext *s)
{
    AVFrame *frame = NULL;
    AVPacket *pkt = NULL;
    ptrdiff_t linesize[4];
    int64_t deadline;
    int i, ret, err;

    if (avctx->codec_id != AV_CODEC_ID_H264 && avctx->codec_id != AV_CODEC_ID_HEVC) {
        av_log(avctx, AV_LOG_WARNING, "No global header for %s: it stays in the stream\n",
               avcodec_get_name(avctx->codec_id));
        return 0;
    }

    frame = av_frame_alloc();
    pkt   = av_packet_alloc();
    if (!frame || !pkt) {
        ret = AVERROR(ENOMEM);
        goto end;
    }
    frame->format = avctx->pix_fmt;
    frame->width  = avctx->width;
    frame->height = avctx->height;
    frame->pts    = 0;
    ret = av_frame_get_buffer(frame, 0);
    if (ret < 0)
        goto end;
    for (i = 0; i < 4; i++)
        linesize[i] = frame->linesize[i];
    ret = av_image_fill_black(frame->data, linesize, frame->format,
                              AVCOL_RANGE_MPEG, frame->width, frame->height);
    if (ret < 0)
        goto end;

    ret = ff_v4l2_context_enqueue_frame(&s->output, frame);
    if (ret < 0)
        goto end;
    ret = v4l2_start_streaming(avctx, s);
    if (ret < 0)
        goto end;

    deadline = av_gettime_relative() + V4L2_ENC_HEADER_WAIT_MS * 1000LL;
    for (;;) {
        int64_t left = deadline - av_gettime_relative();

        if (left <= 0) {
            av_log(avctx, AV_LOG_ERROR, "No packet from the device within %d ms\n",
                   V4L2_ENC_HEADER_WAIT_MS);
            ret = AVERROR(ETIMEDOUT);
            break;
        }
        ret = ff_v4l2_context_dequeue_packet(&s->capture, pkt, (int)((left + 999) / 1000), 0);
        if (ret == AVERROR(EAGAIN))
            continue;
        if (ret < 0)
            break;

        av_freep(&avctx->extradata);
        avctx->extradata_size = 0;
        ret = ff_v4l2_enc_extract_paramsets(avctx->codec_id, pkt->data, pkt->size,
                                            &avctx->extradata, &avctx->extradata_size);
        av_packet_unref(pkt);
        if (ret != AVERROR_INVALIDDATA)
            break;
        /* a packet without them (cannot happen with an IDR first): try the next */
    }
    if (ret < 0)
        av_log(avctx, AV_LOG_ERROR, "Could not get the parameter sets for the global header: %s\n",
               av_err2str(ret));
    else
        av_log(avctx, AV_LOG_VERBOSE, "Global header: %d bytes of parameter sets\n",
               avctx->extradata_size);

end:
    err = v4l2_restart_streams(avctx, s);
    av_frame_free(&frame);
    av_packet_free(&pkt);
    return ret < 0 ? ret : err;
}

static av_cold int v4l2_encode_init(AVCodecContext *avctx)
{
    V4L2Context *capture, *output;
    V4L2m2mContext *s;
    V4L2m2mPriv *priv = avctx->priv_data;
    enum AVPixelFormat pix_fmt_output, pix_fmt = avctx->pix_fmt;
    uint32_t v4l2_fmt_output;
    int64_t step = 1;
    int ret;

    ret = ff_v4l2_m2m_create_context(priv, &s);
    if (ret < 0)
        return ret;

    capture = &s->capture;
    output  = &s->output;

    /* common settings output/capture */
    output->height = capture->height = avctx->height;
    output->width = capture->width = avctx->width;

    /* output context */
    output->av_codec_id = AV_CODEC_ID_RAWVIDEO;
    if (avctx->pix_fmt == AV_PIX_FMT_DRM_PRIME) {
        if (!avctx->hw_frames_ctx) {
            av_log(avctx, AV_LOG_ERROR, "DRM_PRIME input needs a hw_frames_ctx\n");
            return AVERROR(EINVAL);
        }
        if (avctx->flags & AV_CODEC_FLAG_GLOBAL_HEADER) {
            /* the black frame that yields the headers is not a dma-buf */
            av_log(avctx, AV_LOG_ERROR, "Global headers (Matroska, MP4) are not supported "
                   "with DRM_PRIME input; write H.264, HEVC or MPEG-TS, or use system memory\n");
            return AVERROR(ENOSYS);
        }
        pix_fmt = ((AVHWFramesContext *)avctx->hw_frames_ctx->data)->sw_format;
        output->memory = V4L2_MEMORY_DMABUF;
    }
    output->av_pix_fmt = ff_v4l2_enc_request_fmt(pix_fmt);

    /* capture context */
    capture->av_codec_id = avctx->codec_id;
    capture->av_pix_fmt = AV_PIX_FMT_NONE;

    s->avctx = avctx;
    ret = ff_v4l2_m2m_codec_init(priv);
    if (ret) {
        av_log(avctx, AV_LOG_ERROR, "can't configure encoder\n");
        return ret;
    }

    if (V4L2_TYPE_IS_MULTIPLANAR(output->type))
        v4l2_fmt_output = output->format.fmt.pix_mp.pixelformat;
    else
        v4l2_fmt_output = output->format.fmt.pix.pixelformat;

    pix_fmt_output = ff_v4l2_format_v4l2_to_avfmt(v4l2_fmt_output, AV_CODEC_ID_RAWVIDEO);
    if (output->memory == V4L2_MEMORY_DMABUF ? pix_fmt != pix_fmt_output :
        !ff_v4l2_enc_can_convert(pix_fmt, pix_fmt_output)) {
        const char *name = av_get_pix_fmt_name(pix_fmt_output);
        av_log(avctx, AV_LOG_ERROR, "Encoder requires %s pixel format (%s given); "
               "convert with -pix_fmt %s or a format filter.\n",
               name ? name : av_fourcc2str(v4l2_fmt_output),
               av_get_pix_fmt_name(pix_fmt), name ? name : "...");
        return AVERROR(EINVAL);
    }
    if (pix_fmt_output != pix_fmt)
        av_log(avctx, AV_LOG_VERBOSE, "Converting %s frames to %s while copying them\n",
               av_get_pix_fmt_name(pix_fmt), av_get_pix_fmt_name(pix_fmt_output));
    /* the buffers' format; the frames stay avctx->pix_fmt */
    output->av_pix_fmt = pix_fmt_output;

    ret = v4l2_set_output_crop(s);
    if (ret < 0)
        return ret;

    s->enc_qp[0] = s->enc_qp[1] = s->enc_qp[2] = -1;
    ret = v4l2_prepare_encoder(s);
    if (ret < 0)
        return ret;

    /* the first max_b_frames DTS step back from the first PTS by this */
    if (avctx->framerate.num > 0 && avctx->framerate.den > 0)
        step = av_rescale_q(1, av_inv_q(avctx->framerate), avctx->time_base);
    ret = ff_v4l2_enc_ts_init(&s->ts, avctx->max_b_frames, FFMAX(step, 1));
    if (ret < 0)
        return ret;
    /* the B frames it holds back, and one being coded while we copy the next */
    s->enc_hold = avctx->max_b_frames + 1;

    if (avctx->flags & AV_CODEC_FLAG_GLOBAL_HEADER) {
        ret = v4l2_generate_extradata(avctx, s);
        if (ret < 0)
            return ret;
    }

    return 0;
}

static av_cold int v4l2_encode_close(AVCodecContext *avctx)
{
    return ff_v4l2_m2m_codec_end(avctx->priv_data);
}

#define OFFSET(x) offsetof(V4L2m2mPriv, x)
#define FLAGS AV_OPT_FLAG_VIDEO_PARAM | AV_OPT_FLAG_ENCODING_PARAM

#define V4L_M2M_CAPTURE_OPTS \
    V4L_M2M_DEFAULT_OPTS,\
    { "num_capture_buffers", "Number of buffers in the capture context", \
        OFFSET(num_capture_buffers), AV_OPT_TYPE_INT, {.i64 = 4 }, 4, INT_MAX, FLAGS }, \
    { "qp", "Constant QP for I frames, rate control off (-1: rate control at -b:v)", \
        OFFSET(qp), AV_OPT_TYPE_INT, {.i64 = -1 }, -1, 255, FLAGS }, \
    { "qp_p_offset", "With -qp: P-frame QP minus I-frame QP", \
        OFFSET(qp_p_offset), AV_OPT_TYPE_INT, {.i64 = 0 }, -51, 51, FLAGS }, \
    { "qp_b_offset", "With -qp: B-frame QP minus I-frame QP", \
        OFFSET(qp_b_offset), AV_OPT_TYPE_INT, {.i64 = 3 }, -51, 51, FLAGS }

static const AVOption mpeg4_options[] = {
    V4L_M2M_CAPTURE_OPTS,
    FF_MPEG4_PROFILE_OPTS
    { NULL },
};

static const AVOption options[] = {
    V4L_M2M_CAPTURE_OPTS,
    { NULL },
};

static const FFCodecDefault v4l2_m2m_defaults[] = {
    { "qmin", "-1" },
    { "qmax", "-1" },
    { NULL },
};

static const AVCodecHWConfigInternal *const v4l2_m2m_enc_hw_configs[] = {
    HW_CONFIG_ENCODER_FRAMES(DRM_PRIME, DRM),
    NULL
};

#define M2MENC_CLASS(NAME, OPTIONS_NAME) \
    static const AVClass v4l2_m2m_ ## NAME ## _enc_class = { \
        .class_name = #NAME "_v4l2m2m_encoder", \
        .item_name  = av_default_item_name, \
        .option     = OPTIONS_NAME, \
        .version    = LIBAVUTIL_VERSION_INT, \
    };

#define M2MENC(NAME, LONGNAME, OPTIONS_NAME, CODEC) \
    M2MENC_CLASS(NAME, OPTIONS_NAME) \
    const FFCodec ff_ ## NAME ## _v4l2m2m_encoder = { \
        .p.name         = #NAME "_v4l2m2m" , \
        CODEC_LONG_NAME("V4L2 mem2mem " LONGNAME " encoder wrapper"), \
        .p.type         = AVMEDIA_TYPE_VIDEO, \
        .p.id           = CODEC , \
        .priv_data_size = sizeof(V4L2m2mPriv), \
        .p.priv_class   = &v4l2_m2m_ ## NAME ##_enc_class, \
        .init           = v4l2_encode_init, \
        FF_CODEC_RECEIVE_PACKET_CB(v4l2_receive_packet), \
        .close          = v4l2_encode_close, \
        .defaults       = v4l2_m2m_defaults, \
        .p.capabilities = AV_CODEC_CAP_HARDWARE | AV_CODEC_CAP_DELAY, \
        .color_ranges   = AVCOL_RANGE_MPEG, \
        .caps_internal  = FF_CODEC_CAP_NOT_INIT_THREADSAFE | \
                          FF_CODEC_CAP_INIT_CLEANUP, \
        .p.wrapper_name = "v4l2m2m", \
        .hw_configs     = v4l2_m2m_enc_hw_configs, \
    }

M2MENC(mpeg4,"MPEG4", mpeg4_options, AV_CODEC_ID_MPEG4);
M2MENC(h263, "H.263", options,       AV_CODEC_ID_H263);
M2MENC(h264, "H.264", options,       AV_CODEC_ID_H264);
M2MENC(hevc, "HEVC",  options,       AV_CODEC_ID_HEVC);
M2MENC(vp8,  "VP8",   options,       AV_CODEC_ID_VP8);

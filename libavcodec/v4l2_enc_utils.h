/*
 * V4L2 mem2mem encoder helpers that do not touch the device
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

#ifndef AVCODEC_V4L2_ENC_UTILS_H
#define AVCODEC_V4L2_ENC_UTILS_H

#include <stddef.h>
#include <stdint.h>

#include "libavutil/frame.h"
#include "libavutil/pixfmt.h"

#include "codec_id.h"

struct AVFifo;

/**
 * @return 1 if ff_v4l2_enc_copy_frame() can copy a frame of format src into
 *         a buffer of format dst (the same format, or planar 4:2:0 into
 *         NV12/NV21/P010), 0 otherwise
 */
int ff_v4l2_enc_can_convert(enum AVPixelFormat src, enum AVPixelFormat dst);

/**
 * @return the OUTPUT format to ask the driver for when the frames are src:
 *         src itself if V4L2 has a format for it, else one it converts to
 */
enum AVPixelFormat ff_v4l2_enc_request_fmt(enum AVPixelFormat src);

/**
 * Copy a software frame into the memory of a V4L2 OUTPUT buffer, laid out
 * as the driver's format describes it, converting planar 4:2:0 frames to
 * the semi-planar layout when the buffer is NV12, NV21 or P010.
 *
 * With one memory plane (single-planar NV12, P010, YUV420, ...) the planes
 * are contiguous: plane 0 has bytesperline[0] bytes per line and fmt_height
 * lines, the chroma planes follow at bytesperline[0] * fmt_height with the
 * chroma line length the V4L2 specification derives from bytesperline[0].
 * With several memory planes (NV12M, YUV420M, ...) every plane has its own
 * memory and bytesperline.
 *
 * Only the frame's own lines and columns are read from it. When the format
 * is larger than the frame (the driver rounded it up to whole macroblocks),
 * the last column and line are repeated into the padding, which the encoder
 * codes and the stream's cropping hides.
 *
 * @param src           the frame
 * @param dst_fmt       the buffer's pixel format
 * @param dst           base address of each memory plane
 * @param dst_len       length of each memory plane
 * @param bytesperline  bytesperline of each memory plane (0: tightly packed)
 * @param nb_mem_planes number of memory planes
 * @param fmt_width     the format's width
 * @param fmt_height    the format's height
 * @param bytesused     out: bytes used in each memory plane
 * @return 0 on success, a negative AVERROR code otherwise
 */
int ff_v4l2_enc_copy_frame(const AVFrame *src, enum AVPixelFormat dst_fmt,
                           uint8_t *const dst[], const size_t dst_len[],
                           const int bytesperline[], int nb_mem_planes,
                           int fmt_width, int fmt_height, size_t bytesused[]);

/**
 * Decode timestamps for an encoder that reorders (B frames).
 *
 * The device takes frames in presentation order and returns packets in
 * decode order, each carrying its own frame's PTS. Packet n gets the PTS of
 * the n - delay'th frame as its DTS, where delay bounds how far a frame
 * moves forward in decode order (the number of B frames between
 * references); the first delay packets get the first PTS minus whole frame
 * durations. The DTS then rise strictly (as the input PTS do) and never
 * exceed the packet's PTS.
 */
typedef struct V4L2EncTimestamps {
    struct AVFifo *pts;    ///< PTS of the frames not yet used for a DTS
    int delay;             ///< reorder delay, in frames
    int64_t step;          ///< one frame duration, for the first delay DTS
    int64_t nb_in;         ///< frames sent to the device
    int64_t nb_out;        ///< packets received from it
} V4L2EncTimestamps;

/** (Re)initialize; ts must be zeroed before the first call. */
int  ff_v4l2_enc_ts_init(V4L2EncTimestamps *ts, int delay, int64_t step);
void ff_v4l2_enc_ts_uninit(V4L2EncTimestamps *ts);
/** A frame with this PTS went to the device. */
int  ff_v4l2_enc_ts_push(V4L2EncTimestamps *ts, int64_t pts);
/** A packet came back: its DTS. */
int  ff_v4l2_enc_ts_next_dts(V4L2EncTimestamps *ts, int64_t *dts);

/** Frames sent to the device whose packets have not come back yet. */
static inline int64_t ff_v4l2_enc_ts_in_flight(const V4L2EncTimestamps *ts)
{
    return ts->nb_in - ts->nb_out;
}

/**
 * @return 1 if an H.264/HEVC Annex B buffer holds a coded picture (a VCL NAL
 *         unit), 0 if it holds only headers (parameter sets, SEI); 1 for
 *         other codecs
 */
int ff_v4l2_enc_has_picture(enum AVCodecID codec_id, const uint8_t *data, int size);

/**
 * Collect the parameter sets (H.264: SPS, PPS; HEVC: VPS, SPS, PPS) that
 * precede the first picture of an Annex B packet, as Annex B extradata.
 *
 * @param out      out: the parameter sets, padded with
 *                 AV_INPUT_BUFFER_PADDING_SIZE zero bytes; av_free() it
 * @param out_size out: their size
 * @return 0 on success, AVERROR_INVALIDDATA if a required one is missing
 */
int ff_v4l2_enc_extract_paramsets(enum AVCodecID codec_id, const uint8_t *data, int size,
                                  uint8_t **out, int *out_size);

#endif /* AVCODEC_V4L2_ENC_UTILS_H */

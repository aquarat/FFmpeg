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

#ifndef AVFILTER_V4L2M2M_LAYOUT_H
#define AVFILTER_V4L2M2M_LAYOUT_H

#include <limits.h>
#include <stddef.h>

#include <drm_fourcc.h>

#include "libavutil/error.h"
#include "libavutil/hwcontext_drm.h"

/**
 * An NV12 buffer as a single-plane V4L2 format describes it: one line stride
 * for both planes and the chroma plane right after `lines` lines of luma.
 */
typedef struct V4L2NV12Layout {
    int pitch;      ///< bytes per line, luma and chroma
    int lines;      ///< luma lines in the buffer, at least the picture's height
} V4L2NV12Layout;

/**
 * Describe a DRM PRIME frame as a V4L2_PIX_FMT_NV12 buffer.
 *
 * @return 0, or AVERROR(ENOSYS) when V4L2_PIX_FMT_NV12 cannot describe the
 *         frame (other formats, tiling, several objects, unequal pitches, a
 *         chroma plane that does not follow whole luma lines)
 */
static inline int v4l2_nv12_layout_from_drm(V4L2NV12Layout *l,
                                            const AVDRMFrameDescriptor *desc,
                                            int width, int height)
{
    const AVDRMPlaneDescriptor *y, *uv;
    ptrdiff_t lines;

    if (desc->nb_objects != 1 ||
        desc->objects[0].format_modifier != DRM_FORMAT_MOD_LINEAR)
        return AVERROR(ENOSYS);

    if (desc->nb_layers == 1 && desc->layers[0].nb_planes == 2 &&
        desc->layers[0].format == DRM_FORMAT_NV12) {
        y  = &desc->layers[0].planes[0];
        uv = &desc->layers[0].planes[1];
    } else if (desc->nb_layers == 2 &&
               desc->layers[0].nb_planes == 1 && desc->layers[1].nb_planes == 1 &&
               desc->layers[0].format == DRM_FORMAT_R8 &&
               desc->layers[1].format == DRM_FORMAT_GR88) {
        y  = &desc->layers[0].planes[0];
        uv = &desc->layers[1].planes[0];
    } else
        return AVERROR(ENOSYS);

    if (y->object_index || uv->object_index || y->offset ||
        y->pitch <= 0 || y->pitch > INT_MAX || y->pitch != uv->pitch ||
        y->pitch < width || uv->offset <= 0 || uv->offset % y->pitch)
        return AVERROR(ENOSYS);

    lines = uv->offset / y->pitch;
    if (lines > INT_MAX || lines < height || lines & 1)
        return AVERROR(ENOSYS);

    /* 0: the exporter did not say how large the object is */
    if (desc->objects[0].size &&
        desc->objects[0].size < (size_t)uv->offset + (size_t)uv->pitch * (lines / 2))
        return AVERROR(ENOSYS);

    l->pitch = y->pitch;
    l->lines = lines;
    return 0;
}

#endif /* AVFILTER_V4L2M2M_LAYOUT_H */

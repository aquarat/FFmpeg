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

#include <stdio.h>

#include "libavutil/macros.h"
#include "libavfilter/v4l2m2m_layout.h"

#define NV12(pitch_, lines_) {                                                  \
    .nb_objects = 1, .objects[0] = { .size = (pitch_) * (lines_) * 3 / 2 },     \
    .nb_layers  = 1, .layers[0]  = { .format = DRM_FORMAT_NV12, .nb_planes = 2, \
        .planes[0] = { 0, 0, pitch_ }, .planes[1] = { 0, (pitch_) * (lines_), pitch_ } } }

int main(void)
{
    static const struct {
        const char *name;
        int w, h;
        AVDRMFrameDescriptor desc;
    } tests[] = {
        { "2304x1296, buffer filled",     2304, 1296, NV12(2304, 1296) },
        { "1080 lines in 1088",           1920, 1080, NV12(1920, 1088) },
        { "718 wide, pitch 768",           718,  574, NV12(768, 576) },
        { "buffer shorter than picture",  1920, 1088, NV12(1920, 1080) },
        { "pitch below width",            1920, 1080, NV12(1856, 1088) },
        { "odd number of lines",           640,  360, NV12(640, 361) },
        { "separate layers", 640, 360, {
            .nb_objects = 1, .nb_layers = 2,
            .layers[0] = { .format = DRM_FORMAT_R8,   .nb_planes = 1, .planes[0] = { 0, 0, 640 } },
            .layers[1] = { .format = DRM_FORMAT_GR88, .nb_planes = 1, .planes[0] = { 0, 640 * 368, 640 } } } },
        { "chroma in another object", 640, 360, {
            .nb_objects = 2, .nb_layers = 1,
            .layers[0] = { .format = DRM_FORMAT_NV12, .nb_planes = 2,
                           .planes[0] = { 0, 0, 640 }, .planes[1] = { 1, 0, 640 } } } },
        { "tiled", 640, 360, {
            .nb_objects = 1, .objects[0].format_modifier = DRM_FORMAT_MOD_ALLWINNER_TILED,
            .nb_layers  = 1, .layers[0] = { .format = DRM_FORMAT_NV12, .nb_planes = 2,
                           .planes[0] = { 0, 0, 640 }, .planes[1] = { 0, 640 * 360, 640 } } } },
        { "chroma pitch differs", 640, 360, {
            .nb_objects = 1, .nb_layers = 1,
            .layers[0] = { .format = DRM_FORMAT_NV12, .nb_planes = 2,
                           .planes[0] = { 0, 0, 640 }, .planes[1] = { 0, 640 * 360, 704 } } } },
        { "chroma not on a line", 640, 360, {
            .nb_objects = 1, .nb_layers = 1,
            .layers[0] = { .format = DRM_FORMAT_NV12, .nb_planes = 2,
                           .planes[0] = { 0, 0, 640 }, .planes[1] = { 0, 640 * 360 + 64, 640 } } } },
        { "luma offset", 640, 360, {
            .nb_objects = 1, .nb_layers = 1,
            .layers[0] = { .format = DRM_FORMAT_NV12, .nb_planes = 2,
                           .planes[0] = { 0, 4096, 640 }, .planes[1] = { 0, 640 * 368, 640 } } } },
        { "object too small", 640, 360, {
            .nb_objects = 1, .objects[0].size = 640 * 360, .nb_layers = 1,
            .layers[0] = { .format = DRM_FORMAT_NV12, .nb_planes = 2,
                           .planes[0] = { 0, 0, 640 }, .planes[1] = { 0, 640 * 360, 640 } } } },
        { "P010", 640, 360, {
            .nb_objects = 1, .nb_layers = 1,
            .layers[0] = { .format = DRM_FORMAT_P010, .nb_planes = 2,
                           .planes[0] = { 0, 0, 1280 }, .planes[1] = { 0, 1280 * 360, 1280 } } } },
        { "empty descriptor", 640, 360, { 0 } },
    };

    for (int i = 0; i < FF_ARRAY_ELEMS(tests); i++) {
        V4L2NV12Layout l = { -1, -1 };
        int ret = v4l2_nv12_layout_from_drm(&l, &tests[i].desc, tests[i].w, tests[i].h);

        if (ret < 0)
            printf("%s: no\n", tests[i].name);
        else
            printf("%s: pitch %d, %d lines\n", tests[i].name, l.pitch, l.lines);
    }

    return 0;
}

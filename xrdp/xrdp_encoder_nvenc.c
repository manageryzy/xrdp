/**
 * xrdp: A Remote Desktop Protocol server.
 *
 * Copyright (C) Jay Sorg 2016-2024
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 * NVIDIA NVENC H.264 Encoder
 *
 * Uses the NVENC API headers from FFmpeg's nv-codec-headers (ffnvcodec.pc).
 * libnvidia-encode.so.1 is loaded via dlopen() at runtime so xrdp can be
 * built and packaged without a hard link-time dependency on the NVIDIA
 * driver.
 */

#if defined(HAVE_CONFIG_H)
#include <config_ac.h>
#endif

#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include <dlfcn.h>

#include <ffnvcodec/nvEncodeAPI.h>
#include <ffnvcodec/dynlink_cuda.h>

#include "xrdp.h"
#include "arch.h"
#include "os_calls.h"
#include "string_calls.h"
#include "xrdp_encoder_nvenc.h"
#include "xrdp_tconfig.h"

#define NVENC_MAX_ENCODERS 16
#define NVENC_LIB_SONAME   "libnvidia-encode.so.1"
#define CUDA_LIB_SONAME    "libcuda.so.1"

/* Single process-wide function table. NVENC's function-list is stable for
   the life of the loaded library, so we initialise it once and share it.
   The same applies to the CUDA driver API entry points we resolve. */
struct nvenc_lib
{
    void *enc_dl_handle;
    void *cuda_dl_handle;
    NV_ENCODE_API_FUNCTION_LIST fn;
    /* CUDA driver API function pointers (resolved via dlsym). */
    tcuInit            *cuInit;
    tcuDeviceGet       *cuDeviceGet;
    tcuCtxCreate_v2    *cuCtxCreate;
    tcuCtxDestroy_v2   *cuCtxDestroy;
    tcuCtxPushCurrent_v2 *cuCtxPushCurrent;
    tcuCtxPopCurrent_v2  *cuCtxPopCurrent;
    int initialised;
};

static struct nvenc_lib g_nvenc_lib;

struct nvenc_encoder
{
    void *enc_han;                  /* opaque NVENC encoder handle */
    CUcontext cu_ctx;               /* CUDA context owned by this encoder */
    NV_ENC_INPUT_PTR input_buf;     /* NVENC-allocated NV12 input surface */
    NV_ENC_OUTPUT_PTR output_buf;   /* NVENC-allocated bitstream */
    int aligned_width;              /* width  rounded up to 16 */
    int aligned_height;             /* height rounded up to 16 */
    int width;                      /* raw width  passed in */
    int height;                     /* raw height passed in */
    int initialised;
};

struct nvenc_global
{
    struct nvenc_encoder encoders[NVENC_MAX_ENCODERS];
    struct xrdp_tconfig_gfx_nvenc_param nvenc_param[NUM_CONNECTION_TYPES];
};

/*****************************************************************************/
/* Resolve libcuda.so.1 and the small set of CUDA driver API entry points
   we need to create a context for NVENC. Returns 0 on success.
   Caller already holds g_nvenc_lib; we populate it further. */
static int
nvenc_cuda_resolve(void)
{
    CUresult cures;

    g_nvenc_lib.cuda_dl_handle = dlopen(CUDA_LIB_SONAME,
                                        RTLD_NOW | RTLD_LOCAL);
    if (g_nvenc_lib.cuda_dl_handle == NULL)
    {
        LOG(LOG_LEVEL_ERROR,
            "xrdp_encoder_nvenc: dlopen(%s) failed: %s",
            CUDA_LIB_SONAME, dlerror());
        return 1;
    }

#define RESOLVE_CUDA(field, name) \
    g_nvenc_lib.field = (typeof(g_nvenc_lib.field)) \
                        dlsym(g_nvenc_lib.cuda_dl_handle, name); \
    if (g_nvenc_lib.field == NULL) \
    { \
        LOG(LOG_LEVEL_ERROR, \
            "xrdp_encoder_nvenc: dlsym(%s) failed", name); \
        dlclose(g_nvenc_lib.cuda_dl_handle); \
        g_nvenc_lib.cuda_dl_handle = NULL; \
        return 1; \
    }

    RESOLVE_CUDA(cuInit,           "cuInit");
    RESOLVE_CUDA(cuDeviceGet,      "cuDeviceGet");
    RESOLVE_CUDA(cuCtxCreate,      "cuCtxCreate_v2");
    RESOLVE_CUDA(cuCtxDestroy,     "cuCtxDestroy_v2");
    RESOLVE_CUDA(cuCtxPushCurrent, "cuCtxPushCurrent_v2");
    RESOLVE_CUDA(cuCtxPopCurrent,  "cuCtxPopCurrent_v2");
#undef RESOLVE_CUDA

    cures = g_nvenc_lib.cuInit(0);
    if (cures != CUDA_SUCCESS)
    {
        LOG(LOG_LEVEL_ERROR,
            "xrdp_encoder_nvenc: cuInit failed: %d", (int)cures);
        dlclose(g_nvenc_lib.cuda_dl_handle);
        g_nvenc_lib.cuda_dl_handle = NULL;
        return 1;
    }
    return 0;
}

/*****************************************************************************/
/* Resolve libnvidia-encode and libcuda, populate the NVENC function table
   once. Returns 0 on success, non-zero on failure. */
static int
nvenc_lib_init(void)
{
    typedef NVENCSTATUS (NVENCAPI *create_instance_fn_t)(
        NV_ENCODE_API_FUNCTION_LIST *);
    create_instance_fn_t create_instance;
    NVENCSTATUS status;

    if (g_nvenc_lib.initialised)
    {
        return 0;
    }
    g_nvenc_lib.enc_dl_handle = dlopen(NVENC_LIB_SONAME,
                                       RTLD_NOW | RTLD_LOCAL);
    if (g_nvenc_lib.enc_dl_handle == NULL)
    {
        LOG(LOG_LEVEL_ERROR,
            "xrdp_encoder_nvenc: dlopen(%s) failed: %s",
            NVENC_LIB_SONAME, dlerror());
        return 1;
    }
    create_instance = (create_instance_fn_t)
                      dlsym(g_nvenc_lib.enc_dl_handle,
                            "NvEncodeAPICreateInstance");
    if (create_instance == NULL)
    {
        LOG(LOG_LEVEL_ERROR,
            "xrdp_encoder_nvenc: dlsym(NvEncodeAPICreateInstance) failed");
        dlclose(g_nvenc_lib.enc_dl_handle);
        g_nvenc_lib.enc_dl_handle = NULL;
        return 1;
    }
    g_memset(&g_nvenc_lib.fn, 0, sizeof(g_nvenc_lib.fn));
    g_nvenc_lib.fn.version = NV_ENCODE_API_FUNCTION_LIST_VER;
    status = create_instance(&g_nvenc_lib.fn);
    if (status != NV_ENC_SUCCESS)
    {
        LOG(LOG_LEVEL_ERROR,
            "xrdp_encoder_nvenc: NvEncodeAPICreateInstance failed: %d",
            (int)status);
        dlclose(g_nvenc_lib.enc_dl_handle);
        g_nvenc_lib.enc_dl_handle = NULL;
        return 1;
    }
    if (nvenc_cuda_resolve() != 0)
    {
        dlclose(g_nvenc_lib.enc_dl_handle);
        g_nvenc_lib.enc_dl_handle = NULL;
        return 1;
    }
    g_nvenc_lib.initialised = 1;
    return 0;
}

/*****************************************************************************/
/* Map a textual preset name from gfx.toml to an NVENC preset GUID. */
static GUID
nvenc_preset_guid_from_name(const char *name)
{
    if (g_strcasecmp(name, "p1") == 0)
    {
        return NV_ENC_PRESET_P1_GUID;
    }
    if (g_strcasecmp(name, "p2") == 0)
    {
        return NV_ENC_PRESET_P2_GUID;
    }
    if (g_strcasecmp(name, "p3") == 0)
    {
        return NV_ENC_PRESET_P3_GUID;
    }
    if (g_strcasecmp(name, "p4") == 0)
    {
        return NV_ENC_PRESET_P4_GUID;
    }
    if (g_strcasecmp(name, "p5") == 0)
    {
        return NV_ENC_PRESET_P5_GUID;
    }
    if (g_strcasecmp(name, "p6") == 0)
    {
        return NV_ENC_PRESET_P6_GUID;
    }
    if (g_strcasecmp(name, "p7") == 0)
    {
        return NV_ENC_PRESET_P7_GUID;
    }
    /* P1 = fastest/lowest-quality, suitable default for remote desktop. */
    return NV_ENC_PRESET_P1_GUID;
}

/*****************************************************************************/
static NV_ENC_TUNING_INFO
nvenc_tuning_from_name(const char *name)
{
    if (g_strcasecmp(name, "ull") == 0)
    {
        return NV_ENC_TUNING_INFO_ULTRA_LOW_LATENCY;
    }
    if (g_strcasecmp(name, "ll") == 0)
    {
        return NV_ENC_TUNING_INFO_LOW_LATENCY;
    }
    if (g_strcasecmp(name, "hq") == 0)
    {
        return NV_ENC_TUNING_INFO_HIGH_QUALITY;
    }
    if (g_strcasecmp(name, "lossless") == 0)
    {
        return NV_ENC_TUNING_INFO_LOSSLESS;
    }
    /* Remote desktop is latency-sensitive, default to ULL. */
    return NV_ENC_TUNING_INFO_ULTRA_LOW_LATENCY;
}

/*****************************************************************************/
static GUID
nvenc_profile_guid_from_name(const char *name)
{
    if (g_strcasecmp(name, "baseline") == 0)
    {
        return NV_ENC_H264_PROFILE_BASELINE_GUID;
    }
    if (g_strcasecmp(name, "main") == 0)
    {
        return NV_ENC_H264_PROFILE_MAIN_GUID;
    }
    if (g_strcasecmp(name, "high") == 0)
    {
        return NV_ENC_H264_PROFILE_HIGH_GUID;
    }
    return NV_ENC_H264_PROFILE_MAIN_GUID;
}

/*****************************************************************************/
static NV_ENC_PARAMS_RC_MODE
nvenc_rc_mode_from_name(const char *name)
{
    if (g_strcasecmp(name, "cbr") == 0)
    {
        return NV_ENC_PARAMS_RC_CBR;
    }
    if (g_strcasecmp(name, "vbr") == 0)
    {
        return NV_ENC_PARAMS_RC_VBR;
    }
    if (g_strcasecmp(name, "constqp") == 0)
    {
        return NV_ENC_PARAMS_RC_CONSTQP;
    }
    return NV_ENC_PARAMS_RC_CBR;
}

/*****************************************************************************/
/* Tear down a single per-monitor encoder. Safe to call on partially
   constructed state. */
static void
nvenc_encoder_destroy(struct nvenc_encoder *ne)
{
    if (ne->output_buf != NULL && ne->enc_han != NULL)
    {
        g_nvenc_lib.fn.nvEncDestroyBitstreamBuffer(ne->enc_han, ne->output_buf);
        ne->output_buf = NULL;
    }
    if (ne->input_buf != NULL && ne->enc_han != NULL)
    {
        g_nvenc_lib.fn.nvEncDestroyInputBuffer(ne->enc_han, ne->input_buf);
        ne->input_buf = NULL;
    }
    if (ne->enc_han != NULL)
    {
        g_nvenc_lib.fn.nvEncDestroyEncoder(ne->enc_han);
        ne->enc_han = NULL;
    }
    if (ne->cu_ctx != NULL)
    {
        g_nvenc_lib.cuCtxDestroy(ne->cu_ctx);
        ne->cu_ctx = NULL;
    }
    ne->initialised = 0;
    ne->aligned_width = 0;
    ne->aligned_height = 0;
}

/*****************************************************************************/
/* Open and configure an NVENC encoder for the given size + connection type.
   Returns 0 on success. */
static int
nvenc_encoder_open(struct nvenc_global *ng, struct nvenc_encoder *ne,
                   int width, int height, int ct)
{
    NV_ENC_OPEN_ENCODE_SESSION_EX_PARAMS open_params;
    NV_ENC_INITIALIZE_PARAMS init_params;
    NV_ENC_PRESET_CONFIG preset_cfg;
    NV_ENC_CONFIG enc_cfg;
    NV_ENC_CREATE_INPUT_BUFFER ibuf_params;
    NV_ENC_CREATE_BITSTREAM_BUFFER obuf_params;
    NVENCSTATUS status;
    CUresult cures;
    CUdevice cu_dev;
    int aligned_w;
    int aligned_h;

    aligned_w = (width  + 15) & ~15;
    aligned_h = (height + 15) & ~15;

    /* Create a CUDA context bound to GPU 0. NVENC requires a real device
       handle; passing NULL gives NV_ENC_ERR_INVALID_DEVICE on most drivers.
       cuCtxCreate also pushes the new context onto this thread's stack,
       which is what nvEncOpenEncodeSessionEx expects. */
    cures = g_nvenc_lib.cuDeviceGet(&cu_dev, 0);
    if (cures != CUDA_SUCCESS)
    {
        LOG(LOG_LEVEL_ERROR,
            "xrdp_encoder_nvenc: cuDeviceGet(0) failed: %d", (int)cures);
        return 1;
    }
    cures = g_nvenc_lib.cuCtxCreate(&ne->cu_ctx, 0, cu_dev);
    if (cures != CUDA_SUCCESS)
    {
        LOG(LOG_LEVEL_ERROR,
            "xrdp_encoder_nvenc: cuCtxCreate failed: %d", (int)cures);
        ne->cu_ctx = NULL;
        return 1;
    }

    g_memset(&open_params, 0, sizeof(open_params));
    open_params.version    = NV_ENC_OPEN_ENCODE_SESSION_EX_PARAMS_VER;
    open_params.deviceType = NV_ENC_DEVICE_TYPE_CUDA;
    open_params.device     = ne->cu_ctx;
    open_params.apiVersion = NVENCAPI_VERSION;

    status = g_nvenc_lib.fn.nvEncOpenEncodeSessionEx(&open_params, &ne->enc_han);
    if (status != NV_ENC_SUCCESS || ne->enc_han == NULL)
    {
        LOG(LOG_LEVEL_ERROR,
            "xrdp_encoder_nvenc: nvEncOpenEncodeSessionEx failed: %d",
            (int)status);
        ne->enc_han = NULL;
        return 1;
    }

    /* Pull a preset config so we can override RC/bitrate fields rather than
       building everything from scratch. */
    g_memset(&preset_cfg, 0, sizeof(preset_cfg));
    preset_cfg.version            = NV_ENC_PRESET_CONFIG_VER;
    preset_cfg.presetCfg.version  = NV_ENC_CONFIG_VER;
    status = g_nvenc_lib.fn.nvEncGetEncodePresetConfigEx(
                 ne->enc_han, NV_ENC_CODEC_H264_GUID,
                 nvenc_preset_guid_from_name(ng->nvenc_param[ct].preset),
                 nvenc_tuning_from_name(ng->nvenc_param[ct].tune),
                 &preset_cfg);
    if (status != NV_ENC_SUCCESS)
    {
        LOG(LOG_LEVEL_ERROR,
            "xrdp_encoder_nvenc: nvEncGetEncodePresetConfigEx failed: %d",
            (int)status);
        nvenc_encoder_destroy(ne);
        return 1;
    }
    enc_cfg = preset_cfg.presetCfg;
    enc_cfg.profileGUID = nvenc_profile_guid_from_name(
                              ng->nvenc_param[ct].profile);
    enc_cfg.rcParams.rateControlMode =
        nvenc_rc_mode_from_name(ng->nvenc_param[ct].rc);
    if (ng->nvenc_param[ct].target_bitrate > 0)
    {
        enc_cfg.rcParams.averageBitRate =
            (uint32_t)ng->nvenc_param[ct].target_bitrate * 1000;
    }
    if (ng->nvenc_param[ct].max_bitrate > 0)
    {
        enc_cfg.rcParams.maxBitRate =
            (uint32_t)ng->nvenc_param[ct].max_bitrate * 1000;
    }
    if (ng->nvenc_param[ct].gop_length > 0)
    {
        enc_cfg.gopLength = ng->nvenc_param[ct].gop_length;
        enc_cfg.frameIntervalP = 1;
    }

    g_memset(&init_params, 0, sizeof(init_params));
    init_params.version          = NV_ENC_INITIALIZE_PARAMS_VER;
    init_params.encodeGUID       = NV_ENC_CODEC_H264_GUID;
    init_params.presetGUID       = nvenc_preset_guid_from_name(
                                       ng->nvenc_param[ct].preset);
    init_params.tuningInfo       = nvenc_tuning_from_name(
                                       ng->nvenc_param[ct].tune);
    init_params.encodeWidth      = aligned_w;
    init_params.encodeHeight     = aligned_h;
    init_params.darWidth         = aligned_w;
    init_params.darHeight        = aligned_h;
    init_params.frameRateNum     = ng->nvenc_param[ct].fps_num > 0
                                   ? ng->nvenc_param[ct].fps_num : 24;
    init_params.frameRateDen     = ng->nvenc_param[ct].fps_den > 0
                                   ? ng->nvenc_param[ct].fps_den : 1;
    init_params.enablePTD        = 1;
    init_params.encodeConfig     = &enc_cfg;

    status = g_nvenc_lib.fn.nvEncInitializeEncoder(ne->enc_han, &init_params);
    if (status != NV_ENC_SUCCESS)
    {
        LOG(LOG_LEVEL_ERROR,
            "xrdp_encoder_nvenc: nvEncInitializeEncoder failed: %d",
            (int)status);
        nvenc_encoder_destroy(ne);
        return 1;
    }

    g_memset(&ibuf_params, 0, sizeof(ibuf_params));
    ibuf_params.version    = NV_ENC_CREATE_INPUT_BUFFER_VER;
    ibuf_params.width      = aligned_w;
    ibuf_params.height     = aligned_h;
    ibuf_params.bufferFmt  = NV_ENC_BUFFER_FORMAT_NV12;
    status = g_nvenc_lib.fn.nvEncCreateInputBuffer(ne->enc_han, &ibuf_params);
    if (status != NV_ENC_SUCCESS)
    {
        LOG(LOG_LEVEL_ERROR,
            "xrdp_encoder_nvenc: nvEncCreateInputBuffer failed: %d",
            (int)status);
        nvenc_encoder_destroy(ne);
        return 1;
    }
    ne->input_buf = ibuf_params.inputBuffer;

    g_memset(&obuf_params, 0, sizeof(obuf_params));
    obuf_params.version = NV_ENC_CREATE_BITSTREAM_BUFFER_VER;
    status = g_nvenc_lib.fn.nvEncCreateBitstreamBuffer(ne->enc_han,
                                                       &obuf_params);
    if (status != NV_ENC_SUCCESS)
    {
        LOG(LOG_LEVEL_ERROR,
            "xrdp_encoder_nvenc: nvEncCreateBitstreamBuffer failed: %d",
            (int)status);
        nvenc_encoder_destroy(ne);
        return 1;
    }
    ne->output_buf     = obuf_params.bitstreamBuffer;
    ne->aligned_width  = aligned_w;
    ne->aligned_height = aligned_h;
    ne->width          = width;
    ne->height         = height;
    ne->initialised    = 1;
    LOG(LOG_LEVEL_INFO,
        "xrdp_encoder_nvenc: encoder opened %dx%d (aligned %dx%d)",
        width, height, aligned_w, aligned_h);
    return 0;
}

/*****************************************************************************/
/* Probe the NVENC + CUDA stack by opening (and immediately closing) a real
   encode session. Returns 0 if NVENC is usable, non-zero otherwise.
   This catches things that the dlopen check can't: vGPU licensing
   restrictions (NV_ENC_ERR_INVALID_DEVICE on unlicensed RTX vWS), driver
   session-count limits, missing CUDA runtime, etc. */
static int
nvenc_probe(void)
{
    NV_ENC_OPEN_ENCODE_SESSION_EX_PARAMS open_params;
    CUcontext cu_ctx = NULL;
    void *enc_han = NULL;
    CUdevice cu_dev;
    CUresult cures;
    NVENCSTATUS status;
    int rv = 1;

    cures = g_nvenc_lib.cuDeviceGet(&cu_dev, 0);
    if (cures != CUDA_SUCCESS)
    {
        LOG(LOG_LEVEL_WARNING,
            "xrdp_encoder_nvenc: probe cuDeviceGet failed: %d", (int)cures);
        return 1;
    }
    cures = g_nvenc_lib.cuCtxCreate(&cu_ctx, 0, cu_dev);
    if (cures != CUDA_SUCCESS)
    {
        LOG(LOG_LEVEL_WARNING,
            "xrdp_encoder_nvenc: probe cuCtxCreate failed: %d", (int)cures);
        return 1;
    }
    g_memset(&open_params, 0, sizeof(open_params));
    open_params.version    = NV_ENC_OPEN_ENCODE_SESSION_EX_PARAMS_VER;
    open_params.deviceType = NV_ENC_DEVICE_TYPE_CUDA;
    open_params.device     = cu_ctx;
    open_params.apiVersion = NVENCAPI_VERSION;
    status = g_nvenc_lib.fn.nvEncOpenEncodeSessionEx(&open_params, &enc_han);
    if (status == NV_ENC_SUCCESS && enc_han != NULL)
    {
        g_nvenc_lib.fn.nvEncDestroyEncoder(enc_han);
        rv = 0;
    }
    else
    {
        LOG(LOG_LEVEL_WARNING,
            "xrdp_encoder_nvenc: probe nvEncOpenEncodeSessionEx failed: %d "
            "(common causes: vGPU unlicensed RTX vWS, unsupported device, "
            "or driver session limit reached)",
            (int)status);
    }
    g_nvenc_lib.cuCtxDestroy(cu_ctx);
    return rv;
}

/*****************************************************************************/
void *
xrdp_encoder_nvenc_create(void)
{
    struct nvenc_global *ng;
    struct xrdp_tconfig_gfx gfxconfig;

    LOG_DEVEL(LOG_LEVEL_TRACE, "xrdp_encoder_nvenc_create:");

    if (nvenc_lib_init() != 0)
    {
        return NULL;
    }
    if (nvenc_probe() != 0)
    {
        return NULL;
    }
    ng = g_new0(struct nvenc_global, 1);
    if (ng == NULL)
    {
        return NULL;
    }
    tconfig_load_gfx(GFX_CONF, &gfxconfig);
    memcpy(&ng->nvenc_param, &gfxconfig.nvenc_param,
           sizeof(struct xrdp_tconfig_gfx_nvenc_param) * NUM_CONNECTION_TYPES);
    return ng;
}

/*****************************************************************************/
int
xrdp_encoder_nvenc_delete(void *handle)
{
    struct nvenc_global *ng;
    int index;

    if (handle == NULL)
    {
        return 0;
    }
    ng = (struct nvenc_global *) handle;
    for (index = 0; index < NVENC_MAX_ENCODERS; index++)
    {
        nvenc_encoder_destroy(&ng->encoders[index]);
    }
    g_free(ng);
    return 0;
}

/*****************************************************************************/
int
xrdp_encoder_nvenc_encode(void *handle, int session, int left, int top,
                          int width, int height, int twidth, int theight,
                          int format, const char *data,
                          short *crects, int num_crects,
                          char *cdata, int *cdata_bytes, int connection_type,
                          int *flags_ptr)
{
    struct nvenc_global *ng;
    struct nvenc_encoder *ne;
    NV_ENC_LOCK_INPUT_BUFFER lock_in;
    NV_ENC_LOCK_BITSTREAM lock_bs;
    NV_ENC_PIC_PARAMS pic_params;
    NVENCSTATUS status;
    const char *src8;
    char *y_plane;
    char *uv_plane;
    int luma_size;
    int index;
    int x;
    int y;
    int cx;
    int cy;
    int flags;
    int ct;

    LOG(LOG_LEVEL_TRACE, "xrdp_encoder_nvenc_encode:");
    flags = 0;
    ng = (struct nvenc_global *) handle;
    ne = &(ng->encoders[session % NVENC_MAX_ENCODERS]);

    /* validate connection type */
    ct = connection_type;
    if (ct > CONNECTION_TYPE_LAN || ct < CONNECTION_TYPE_MODEM)
    {
        ct = CONNECTION_TYPE_LAN;
    }

    if (!ne->initialised || ne->width != width || ne->height != height)
    {
        if (ne->initialised)
        {
            LOG(LOG_LEVEL_INFO,
                "xrdp_encoder_nvenc_encode: resize, tearing down encoder %p",
                ne->enc_han);
            nvenc_encoder_destroy(ne);
            flags |= 2;
        }
        if (width > 0 && height > 0)
        {
            if (nvenc_encoder_open(ng, ne, width, height, ct) != 0)
            {
                return 1;
            }
            flags |= 1;
        }
    }

    if (data != NULL && ne->initialised)
    {
        /* Copy NV12 dirty rects into the NVENC input surface. */
        g_memset(&lock_in, 0, sizeof(lock_in));
        lock_in.version     = NV_ENC_LOCK_INPUT_BUFFER_VER;
        lock_in.inputBuffer = ne->input_buf;
        status = g_nvenc_lib.fn.nvEncLockInputBuffer(ne->enc_han, &lock_in);
        if (status != NV_ENC_SUCCESS)
        {
            LOG(LOG_LEVEL_ERROR,
                "xrdp_encoder_nvenc: nvEncLockInputBuffer failed: %d",
                (int)status);
            return 2;
        }
        y_plane  = (char *) lock_in.bufferDataPtr;
        luma_size = lock_in.pitch * ne->aligned_height;
        uv_plane = y_plane + luma_size;

        /* Padding rows (aligned_height up to 16-multiple beyond the
         * caller's surface height) are never written by the c_rects
         * copy loops and would otherwise leak whatever was in the
         * NVENC input buffer — visible as encoded noise outside the
         * rendered area. Wipe Y to black, UV to neutral chroma. */
        g_memset(y_plane, 0,   luma_size);
        g_memset(uv_plane, 128, lock_in.pitch * (ne->aligned_height / 2));

        /* Y plane */
        for (index = 0; index < num_crects; index++)
        {
            x  = crects[index * 4 + 0];
            y  = crects[index * 4 + 1];
            cx = crects[index * 4 + 2];
            cy = crects[index * 4 + 3];
            src8 = data + twidth * y + x;
            {
                char *dst8 = y_plane + lock_in.pitch * (y - top) + (x - left);
                int row;
                for (row = 0; row < cy; row++)
                {
                    g_memcpy(dst8, src8, cx);
                    src8 += twidth;
                    dst8 += lock_in.pitch;
                }
            }
        }
        /* Interleaved UV plane (NV12, half-height). */
        for (index = 0; index < num_crects; index++)
        {
            x  = crects[index * 4 + 0];
            y  = crects[index * 4 + 1];
            cx = crects[index * 4 + 2];
            cy = crects[index * 4 + 3];
            src8 = data + twidth * theight + twidth * (y / 2) + x;
            {
                char *dst8 = uv_plane
                             + lock_in.pitch * ((y - top) / 2)
                             + (x - left);
                int row;
                for (row = 0; row < cy; row += 2)
                {
                    g_memcpy(dst8, src8, cx);
                    src8 += twidth;
                    dst8 += lock_in.pitch;
                }
            }
        }
        g_nvenc_lib.fn.nvEncUnlockInputBuffer(ne->enc_han, ne->input_buf);

        g_memset(&pic_params, 0, sizeof(pic_params));
        pic_params.version         = NV_ENC_PIC_PARAMS_VER;
        pic_params.inputBuffer     = ne->input_buf;
        pic_params.outputBitstream = ne->output_buf;
        pic_params.bufferFmt       = NV_ENC_BUFFER_FORMAT_NV12;
        pic_params.inputWidth      = ne->aligned_width;
        pic_params.inputHeight     = ne->aligned_height;
        pic_params.inputPitch      = ne->aligned_width;
        pic_params.pictureStruct   = NV_ENC_PIC_STRUCT_FRAME;
        status = g_nvenc_lib.fn.nvEncEncodePicture(ne->enc_han, &pic_params);
        if (status != NV_ENC_SUCCESS && status != NV_ENC_ERR_NEED_MORE_INPUT)
        {
            LOG(LOG_LEVEL_ERROR,
                "xrdp_encoder_nvenc: nvEncEncodePicture failed: %d",
                (int)status);
            return 3;
        }

        g_memset(&lock_bs, 0, sizeof(lock_bs));
        lock_bs.version         = NV_ENC_LOCK_BITSTREAM_VER;
        lock_bs.outputBitstream = ne->output_buf;
        status = g_nvenc_lib.fn.nvEncLockBitstream(ne->enc_han, &lock_bs);
        if (status != NV_ENC_SUCCESS)
        {
            LOG(LOG_LEVEL_ERROR,
                "xrdp_encoder_nvenc: nvEncLockBitstream failed: %d",
                (int)status);
            return 4;
        }
        if ((int)lock_bs.bitstreamSizeInBytes > *cdata_bytes)
        {
            LOG(LOG_LEVEL_ERROR,
                "xrdp_encoder_nvenc: output buffer too small (%u > %d)",
                (unsigned)lock_bs.bitstreamSizeInBytes, *cdata_bytes);
            g_nvenc_lib.fn.nvEncUnlockBitstream(ne->enc_han, ne->output_buf);
            return 5;
        }
        g_memcpy(cdata, lock_bs.bitstreamBufferPtr, lock_bs.bitstreamSizeInBytes);
        *cdata_bytes = (int)lock_bs.bitstreamSizeInBytes;
        g_nvenc_lib.fn.nvEncUnlockBitstream(ne->enc_han, ne->output_buf);
    }
    if (flags_ptr != NULL)
    {
        *flags_ptr = flags;
    }
    return 0;
}

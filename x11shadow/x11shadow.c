/**
 * X11 shadow xrdp backend module.
 *
 * Connects to a live :N display via Xlib, scrapes pixels with XShm +
 * XDamage, injects input via XTest. Result: one persistent GNOME (or any
 * X) session that can be reached from the local console *and* over RDP.
 *
 * No Vulkan, no PipeWire, no NVENC required — uses pure X11 primitives
 * that have worked since 2001.
 */
#if defined(HAVE_CONFIG_H)
#include <config_ac.h>
#endif

#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <sys/shm.h>
#include <sys/ipc.h>
#include <sys/stat.h>
#include <sys/mman.h>
#include <pwd.h>
#include <dirent.h>
#include <unistd.h>

#include <X11/Xlib.h>
#include <X11/Xutil.h>
#include <X11/extensions/XShm.h>
#include <X11/extensions/Xdamage.h>
#include <X11/extensions/XTest.h>
#include <X11/extensions/Xrandr.h>
#include <X11/keysym.h>

#include "x11shadow.h"
#include "log.h"
#include "string_calls.h"
#include "xrdp_constants.h"

#define MOD_LOG_PREFIX "x11shadow: "

/* Default Xlib error handler calls exit() — fatal for an xrdp session.    */
/* Install a benign one that logs and continues.                           */
static int
x11shadow_x_error_handler(Display *dpy, XErrorEvent *ev)
{
    char buf[128];
    XGetErrorText(dpy, ev->error_code, buf, sizeof(buf));
    LOG(LOG_LEVEL_WARNING, MOD_LOG_PREFIX
        "X error: %s (code=%d, request=%d.%d, resource=0x%lx)",
        buf, ev->error_code, ev->request_code, ev->minor_code,
        ev->resourceid);
    return 0;
}

/* Forward declarations                                                       */
static int lib_mod_start(struct x11sh *v, int w, int h, int bpp);
static int lib_mod_connect(struct x11sh *v);
static int lib_mod_event(struct x11sh *v, int msg, long p1, long p2,
                         long p3, long p4);
static int lib_mod_signal(struct x11sh *v);
static int lib_mod_end(struct x11sh *v);
static int lib_mod_set_param(struct x11sh *v, const char *n, const char *val);
static int lib_mod_get_wait_objs(struct x11sh *v, tbus *r, int *rc,
                                 tbus *w, int *wc, int *t);
static int lib_mod_check_wait_objs(struct x11sh *v);
static int lib_mod_frame_ack(struct x11sh *v, int flags, int frame_id);
static int lib_mod_suppress_output(struct x11sh *v, int sup,
                                   int l, int t, int r, int b);
static int flush_dirty(struct x11sh *v);
static void mark_dirty(struct x11sh *v, int x, int y, int w, int h);
static int try_resize_x_screen(struct x11sh *v, int new_w, int new_h);
static int rebuild_shm_image(struct x11sh *v);
static int shm_setup(struct x11sh *v);
static int lib_mod_server_monitor_resize(struct x11sh *v, int width,
                                         int height, int num_monitors,
                                         const struct monitor_info *m,
                                         int *in_progress);

/*****************************************************************************/
static int
lib_mod_start(struct x11sh *v, int w, int h, int bpp)
{
    LOG(LOG_LEVEL_INFO, MOD_LOG_PREFIX
        "mod_start surface=%dx%d bpp=%d", w, h, bpp);
    v->bpp = bpp;
    v->surf_width  = w;
    v->surf_height = h;
    return 0;
}

/*****************************************************************************/
/* Tear down the old SHM image (if any) and create a new one matching the    */
/* current root-window dimensions. Used after resize.                        */
static int
rebuild_shm_image(struct x11sh *v)
{
    if (v->shm_attached && v->img != NULL)
    {
        XShmDetach(v->dpy, &v->shm);
        XSync(v->dpy, False);
        v->shm_attached = 0;
    }
    if (v->shm.shmaddr && v->shm.shmaddr != (char *)-1)
    {
        shmdt(v->shm.shmaddr);
        v->shm.shmaddr = NULL;
    }
    if (v->img)
    {
        v->img->data = NULL;
        XDestroyImage(v->img);
        v->img = NULL;
    }
    /* shm_setup re-queries the root window size and creates a fresh image */
    return shm_setup(v);
}

/* Build a CVT-RBv1 modeline for arbitrary w x h @ 60 Hz. These constants  */
/* are the standard reduced-blanking values; on a virtual display the      */
/* exact pixel clock doesn't matter (no hardware constraints).             */
static void
build_cvt_rb_mode(int w, int h, XRRModeInfo *mi, char *name, int name_sz)
{
    int htotal, vtotal;
    g_snprintf(name, name_sz, "x11sh_%dx%d", w, h);
    htotal = w + 160;                     /* 160px reduced-blanking         */
    vtotal = h + 19;                      /* 3 fp + 10 sync + 6 bp          */
    g_memset(mi, 0, sizeof(*mi));
    mi->id = 0;
    mi->width  = w;
    mi->height = h;
    mi->dotClock = (unsigned long)htotal * vtotal * 60UL;
    mi->hSyncStart = w + 48;
    mi->hSyncEnd   = w + 48 + 32;
    mi->hTotal     = htotal;
    mi->hSkew      = 0;
    mi->vSyncStart = h + 3;
    mi->vSyncEnd   = h + 3 + 10;
    mi->vTotal     = vtotal;
    mi->name       = name;
    mi->nameLength = (int)strlen(name);
    mi->modeFlags  = 0;
}

/* Find a mode by name in the resources; return its ID, or 0 if absent.   */
static RRMode
find_mode_by_name(XRRScreenResources *res, const char *name)
{
    int i;
    for (i = 0; i < res->nmode; i++)
    {
        if (g_strcmp(res->modes[i].name, name) == 0)
            return res->modes[i].id;
    }
    return 0;
}

/* Resize the X11 :0 screen by adding a custom mode to the output and     */
/* switching the CRTC to it. This works around Mutter reverting bare     */
/* XRRSetScreenSize calls — Mutter accepts modes that are in the output's */
/* mode list as legitimate hardware modes.                                */
static int
try_resize_x_screen(struct x11sh *v, int new_w, int new_h)
{
    XRRScreenResources *res = NULL;
    XRROutputInfo *oi = NULL;
    XRRCrtcInfo *ci = NULL;
    RROutput target_output = 0;
    RRCrtc target_crtc = 0;
    RRMode mode_id = 0;
    XRRModeInfo mi;
    char modename[64];
    int mm_w, mm_h;
    int i, rc = 1;

    if (v->dpy == NULL || !v->randr_present) return 1;

    res = XRRGetScreenResources(v->dpy, v->root);
    if (res == NULL)
    {
        LOG(LOG_LEVEL_WARNING, MOD_LOG_PREFIX "XRRGetScreenResources failed");
        return 1;
    }
    /* Pick the first connected output.                                   */
    for (i = 0; i < res->noutput; i++)
    {
        oi = XRRGetOutputInfo(v->dpy, res, res->outputs[i]);
        if (oi != NULL && oi->connection == RR_Connected && oi->crtc != 0)
        {
            target_output = res->outputs[i];
            target_crtc   = oi->crtc;
            break;
        }
        if (oi) { XRRFreeOutputInfo(oi); oi = NULL; }
    }
    if (target_output == 0)
    {
        LOG(LOG_LEVEL_WARNING, MOD_LOG_PREFIX
            "no connected XRandr output found");
        goto cleanup;
    }
    LOG(LOG_LEVEL_INFO, MOD_LOG_PREFIX
        "using output '%s' crtc %lu", oi->name, (unsigned long)target_crtc);

    /* Reuse existing mode if name already exists.                         */
    g_snprintf(modename, sizeof(modename), "x11sh_%dx%d", new_w, new_h);
    mode_id = find_mode_by_name(res, modename);
    if (mode_id == 0)
    {
        build_cvt_rb_mode(new_w, new_h, &mi, modename, sizeof(modename));
        mode_id = XRRCreateMode(v->dpy, v->root, &mi);
        XSync(v->dpy, False);
        if (mode_id == 0)
        {
            LOG(LOG_LEVEL_WARNING, MOD_LOG_PREFIX
                "XRRCreateMode(%dx%d) failed", new_w, new_h);
            goto cleanup;
        }
        LOG(LOG_LEVEL_INFO, MOD_LOG_PREFIX
            "created mode %s id=%lu", modename, (unsigned long)mode_id);
        XRRAddOutputMode(v->dpy, target_output, mode_id);
        XSync(v->dpy, False);
    }
    /* Grow the screen to fit the new mode BEFORE switching the CRTC.     */
    /* (XRandr requires screen >= max enabled CRTC bounds.)               */
    mm_w = new_w * 254 / 960;             /* 96 DPI mm equivalent          */
    mm_h = new_h * 254 / 960;
    XRRSetScreenSize(v->dpy, v->root, new_w, new_h, mm_w, mm_h);

    /* Apply the mode on the CRTC.                                        */
    ci = XRRGetCrtcInfo(v->dpy, res, target_crtc);
    if (ci == NULL)
    {
        LOG(LOG_LEVEL_WARNING, MOD_LOG_PREFIX "XRRGetCrtcInfo failed");
        goto cleanup;
    }
    Status st = XRRSetCrtcConfig(v->dpy, res, target_crtc, CurrentTime,
                                 0, 0, mode_id, RR_Rotate_0,
                                 &target_output, 1);
    XSync(v->dpy, False);
    if (st != RRSetConfigSuccess)
    {
        LOG(LOG_LEVEL_WARNING, MOD_LOG_PREFIX
            "XRRSetCrtcConfig failed: status=%d", (int)st);
        goto cleanup;
    }

    if (rebuild_shm_image(v) != 0)
    {
        LOG(LOG_LEVEL_ERROR, MOD_LOG_PREFIX
            "shm rebuild after resize failed");
        goto cleanup;
    }
    LOG(LOG_LEVEL_INFO, MOD_LOG_PREFIX
        "switched %s to %s (%dx%d), screen now %dx%d in XImage",
        oi->name, modename, new_w, new_h, v->width, v->height);
    rc = 0;

cleanup:
    if (ci) XRRFreeCrtcInfo(ci);
    if (oi) XRRFreeOutputInfo(oi);
    if (res) XRRFreeScreenResources(res);
    return rc;
}

/*****************************************************************************/
static int
shm_setup(struct x11sh *v)
{
    Visual *vis;
    XWindowAttributes attr;

    if (XGetWindowAttributes(v->dpy, v->root, &attr) == 0)
    {
        LOG(LOG_LEVEL_ERROR, MOD_LOG_PREFIX "XGetWindowAttributes failed");
        return 1;
    }
    v->width = attr.width;
    v->height = attr.height;
    v->depth = attr.depth;
    vis = attr.visual;

    g_memset(&v->shm, 0, sizeof(v->shm));
    v->img = XShmCreateImage(v->dpy, vis, attr.depth, ZPixmap, NULL,
                             &v->shm, v->width, v->height);
    if (v->img == NULL)
    {
        LOG(LOG_LEVEL_ERROR, MOD_LOG_PREFIX "XShmCreateImage failed");
        return 1;
    }
    v->shm.shmid = shmget(IPC_PRIVATE,
                          (size_t)v->img->bytes_per_line * v->img->height,
                          IPC_CREAT | 0600);
    if (v->shm.shmid < 0)
    {
        LOG(LOG_LEVEL_ERROR, MOD_LOG_PREFIX "shmget failed: %s",
            strerror(errno));
        XDestroyImage(v->img);
        v->img = NULL;
        return 1;
    }
    v->shm.shmaddr = shmat(v->shm.shmid, NULL, 0);
    if (v->shm.shmaddr == (char *)-1)
    {
        LOG(LOG_LEVEL_ERROR, MOD_LOG_PREFIX "shmat failed: %s",
            strerror(errno));
        shmctl(v->shm.shmid, IPC_RMID, NULL);
        XDestroyImage(v->img);
        v->img = NULL;
        return 1;
    }
    v->img->data = v->shm.shmaddr;
    v->shm.readOnly = False;
    if (XShmAttach(v->dpy, &v->shm) == 0)
    {
        LOG(LOG_LEVEL_ERROR, MOD_LOG_PREFIX "XShmAttach failed");
        shmdt(v->shm.shmaddr);
        shmctl(v->shm.shmid, IPC_RMID, NULL);
        XDestroyImage(v->img);
        v->img = NULL;
        return 1;
    }
    XSync(v->dpy, False);
    /* mark the shm segment for deletion when the last attach detaches —    */
    /* avoids leaking a SysV segment if we crash.                           */
    shmctl(v->shm.shmid, IPC_RMID, NULL);
    v->shm_attached = 1;
    LOG(LOG_LEVEL_INFO, MOD_LOG_PREFIX
        "SHM image %dx%d depth=%d bytes_per_line=%d",
        v->width, v->height, v->depth, v->img->bytes_per_line);
    return 0;
}

/*****************************************************************************/
/* Try to locate an Xauthority cookie for the given user. xrdp runs as root  */
/* so it can read mode-600 files in /home/<user>. Returns 1 if XAUTHORITY    */
/* was set, 0 if no candidate file existed.                                  */
static int
try_xauth(const char *path)
{
    struct stat st;
    if (path == NULL || path[0] == '\0') return 0;
    if (stat(path, &st) != 0 || !S_ISREG(st.st_mode) || st.st_size == 0)
    {
        return 0;
    }
    setenv("XAUTHORITY", path, 1);
    LOG(LOG_LEVEL_INFO, MOD_LOG_PREFIX "using XAUTHORITY=%s", path);
    return 1;
}

static int
discover_xauth(const char *username)
{
    struct passwd *pw;
    char path[512];
    DIR *d;
    struct dirent *de;

    if (username == NULL || username[0] == '\0')
    {
        return 0;
    }
    pw = getpwnam(username);
    if (pw == NULL)
    {
        LOG(LOG_LEVEL_WARNING, MOD_LOG_PREFIX "getpwnam(%s) failed", username);
        return 0;
    }
    /* 1: classic ~/.Xauthority                                              */
    g_snprintf(path, sizeof(path), "%s/.Xauthority", pw->pw_dir);
    if (try_xauth(path)) return 1;
    /* 2: gdm-managed at /run/user/<uid>/gdm/Xauthority                     */
    g_snprintf(path, sizeof(path), "/run/user/%u/gdm/Xauthority",
               (unsigned)pw->pw_uid);
    if (try_xauth(path)) return 1;
    /* 3: any cookie under /run/user/<uid>/ (Wayland/Mutter style)          */
    g_snprintf(path, sizeof(path), "/run/user/%u", (unsigned)pw->pw_uid);
    d = opendir(path);
    if (d != NULL)
    {
        while ((de = readdir(d)) != NULL)
        {
            if (strstr(de->d_name, "auth") == NULL &&
                strstr(de->d_name, "Auth") == NULL) continue;
            g_snprintf(path, sizeof(path), "/run/user/%u/%s",
                       (unsigned)pw->pw_uid, de->d_name);
            if (try_xauth(path)) { closedir(d); return 1; }
        }
        closedir(d);
    }
    LOG(LOG_LEVEL_WARNING, MOD_LOG_PREFIX
        "no Xauthority found for user %s; falling back to current env "
        "(may need 'DISPLAY=:0 xhost +SI:localuser:root')", username);
    return 0;
}

/*****************************************************************************/
static int
lib_mod_connect(struct x11sh *v)
{
    const char *display;
    int dummy;
    int xtest_major, xtest_minor;

    display = (v->ip[0] != '\0') ? v->ip : ":0";
    g_strncpy(v->display_name, display, sizeof(v->display_name) - 1);
    LOG(LOG_LEVEL_INFO, MOD_LOG_PREFIX "connecting to display %s", display);

    discover_xauth(v->username);
    XSetErrorHandler(x11shadow_x_error_handler);
    v->dpy = XOpenDisplay(display);
    if (v->dpy == NULL)
    {
        LOG(LOG_LEVEL_ERROR, MOD_LOG_PREFIX
            "XOpenDisplay(%s) failed — make sure XAUTHORITY is set "
            "and the target user is logged in at that display", display);
        v->server_msg(v, "x11shadow: cannot open target X display", 1);
        return 1;
    }
    v->screen = DefaultScreen(v->dpy);
    v->root = RootWindow(v->dpy, v->screen);

    if (!XShmQueryExtension(v->dpy))
    {
        LOG(LOG_LEVEL_ERROR, MOD_LOG_PREFIX "MIT-SHM extension absent");
        XCloseDisplay(v->dpy);
        v->dpy = NULL;
        return 1;
    }
    if (!XDamageQueryExtension(v->dpy, &v->damage_event_base,
                               &v->damage_error_base))
    {
        LOG(LOG_LEVEL_ERROR, MOD_LOG_PREFIX "XDamage extension absent");
        XCloseDisplay(v->dpy);
        v->dpy = NULL;
        return 1;
    }
    if (XTestQueryExtension(v->dpy, &dummy, &dummy,
                            &xtest_major, &xtest_minor))
    {
        v->xtest_present = 1;
        LOG(LOG_LEVEL_INFO, MOD_LOG_PREFIX "XTest %d.%d available",
            xtest_major, xtest_minor);
    }
    else
    {
        v->xtest_present = 0;
        LOG(LOG_LEVEL_WARNING, MOD_LOG_PREFIX
            "XTest absent — input will not be forwarded");
    }
    if (XRRQueryExtension(v->dpy, &v->randr_event_base, &v->randr_error_base))
    {
        v->randr_present = 1;
        LOG(LOG_LEVEL_INFO, MOD_LOG_PREFIX "XRandr available");
    }
    else
    {
        v->randr_present = 0;
        LOG(LOG_LEVEL_WARNING, MOD_LOG_PREFIX
            "XRandr absent — dynamic resize disabled");
    }

    if (shm_setup(v) != 0)
    {
        XCloseDisplay(v->dpy);
        v->dpy = NULL;
        return 1;
    }

    /* Track damage on the root window (covers all visible content)         */
    v->damage = XDamageCreate(v->dpy, v->root,
                              XDamageReportRawRectangles);
    if (v->damage == 0)
    {
        LOG(LOG_LEVEL_ERROR, MOD_LOG_PREFIX "XDamageCreate failed");
        XCloseDisplay(v->dpy);
        v->dpy = NULL;
        return 1;
    }
    XSync(v->dpy, False);

    /* Force a full first paint so the client sees the existing desktop    */
    v->dirty_x1 = 0;
    v->dirty_y1 = 0;
    v->dirty_x2 = v->width;
    v->dirty_y2 = v->height;
    v->has_dirty = 1;

    /* Resize policy: pick a target that matches the client aspect ratio  */
    /* but caps each dimension at half the client surface for less        */
    /* per-pixel load. The encoder still runs at the surface size; the    */
    /* per-frame scaler upscales aspect-preserved. If Mutter reverts the  */
    /* XRandr resize, the letterbox fallback in flush_dirty keeps the     */
    /* aspect intact.                                                     */
    if (v->surf_width > 0 && v->surf_height > 0)
    {
        int target_w, target_h;
        const char *force_native = getenv("XRDP_X11SHADOW_NATIVE");
        if (force_native && force_native[0] == '1')
        {
            target_w = v->surf_width;
            target_h = v->surf_height;
        }
        else
        {
            target_w = v->surf_width  / 2;
            target_h = v->surf_height / 2;
            target_w &= ~15;   /* macroblock-friendly */
            target_h &= ~15;
            if (target_w < 640)  target_w = 640;
            if (target_h < 360)  target_h = 360;
        }
        LOG(LOG_LEVEL_INFO, MOD_LOG_PREFIX
            "target source size %dx%d (client %dx%d, aspect-preserved)",
            target_w, target_h, v->surf_width, v->surf_height);
        if (v->width != target_w || v->height != target_h)
        {
            try_resize_x_screen(v, target_w, target_h);
        }
    }

    LOG(LOG_LEVEL_INFO, MOD_LOG_PREFIX
        "ready, screen %dx%d depth %d xtest=%d randr=%d",
        v->width, v->height, v->depth, v->xtest_present, v->randr_present);
    v->server_msg(v, "x11shadow connected", 0);
    /* Don't paint yet — the EGFX channel handshake is still in flight.   */
    v->needs_initial_paint = 1;
    return 0;
}

/*****************************************************************************/
/* Called by xrdp when the client requests a different surface size during   */
/* a session (window resize, fullscreen toggle, monitor reconfigure).        */
static int
lib_mod_server_monitor_resize(struct x11sh *v, int width, int height,
                              int num_monitors,
                              const struct monitor_info *monitors,
                              int *in_progress)
{
    (void)num_monitors; (void)monitors;
    LOG(LOG_LEVEL_INFO, MOD_LOG_PREFIX
        "client requested resize to %dx%d", width, height);
    v->surf_width  = width;
    v->surf_height = height;
    if (try_resize_x_screen(v, width, height) == 0)
    {
        LOG(LOG_LEVEL_INFO, MOD_LOG_PREFIX
            ":0 followed client resize to %dx%d (1:1 mode)", width, height);
    }
    else
    {
        LOG(LOG_LEVEL_INFO, MOD_LOG_PREFIX
            "could not resize :0; will scale %dx%d -> %dx%d",
            v->width, v->height, width, height);
    }
    /* force full re-paint of the new surface                              */
    v->needs_initial_paint = 1;
    if (in_progress) *in_progress = 0;
    return 0;
}

/*****************************************************************************/
static void
mark_dirty(struct x11sh *v, int x, int y, int w, int h)
{
    int x2 = x + w;
    int y2 = y + h;
    /* clamp to surface bounds, not X11 source bounds — initial paint     */
    /* needs to cover the whole surface even if it's larger than :0       */
    int max_w = (v->surf_width  > 0) ? v->surf_width  : v->width;
    int max_h = (v->surf_height > 0) ? v->surf_height : v->height;
    if (x < 0) x = 0;
    if (y < 0) y = 0;
    if (x2 > max_w) x2 = max_w;
    if (y2 > max_h) y2 = max_h;
    if (x2 <= x || y2 <= y) return;
    if (!v->has_dirty)
    {
        v->dirty_x1 = x; v->dirty_y1 = y;
        v->dirty_x2 = x2; v->dirty_y2 = y2;
        v->has_dirty = 1;
        return;
    }
    if (x  < v->dirty_x1) v->dirty_x1 = x;
    if (y  < v->dirty_y1) v->dirty_y1 = y;
    if (x2 > v->dirty_x2) v->dirty_x2 = x2;
    if (y2 > v->dirty_y2) v->dirty_y2 = y2;
}

/*****************************************************************************/
/* Convert a BGRA32 source to NV12, scaling to a different output size via   */
/* nearest-neighbor sampling. Pixel order on little-endian: B G R X.         */
/* Caller passes source dims (sw,sh) and destination dims (dw,dh).           */
static void
bgra_to_nv12_scaled(const unsigned char *src, int src_stride,
                    int sw, int sh,
                    unsigned char *dst_y, int y_stride,
                    unsigned char *dst_uv, int uv_stride,
                    int dw, int dh)
{
    int dx, dy;

    /* Y plane                                                              */
    for (dy = 0; dy < dh; dy++)
    {
        int sy = (dy * sh) / dh;
        const unsigned char *srow = src + sy * src_stride;
        unsigned char *yp = dst_y + dy * y_stride;
        for (dx = 0; dx < dw; dx++)
        {
            int sx = (dx * sw) / dw;
            const unsigned char *sp = srow + sx * 4;
            int B = sp[0], G = sp[1], R = sp[2];
            int Y = (66 * R + 129 * G + 25 * B + 128) >> 8;
            yp[dx] = (unsigned char)(Y + 16);
        }
    }
    /* UV plane: 4:2:0 subsampling on the scaled output grid                */
    for (dy = 0; dy < dh; dy += 2)
    {
        int sy = (dy * sh) / dh;
        const unsigned char *srow = src + sy * src_stride;
        unsigned char *uv = dst_uv + (dy / 2) * uv_stride;
        for (dx = 0; dx < dw; dx += 2)
        {
            int sx = (dx * sw) / dw;
            const unsigned char *sp = srow + sx * 4;
            int B = sp[0], G = sp[1], R = sp[2];
            int U = (-38 * R - 74 * G + 112 * B + 128) >> 8;
            int V = (112 * R - 94 * G - 18 * B + 128) >> 8;
            uv[0] = (unsigned char)(U + 128);
            uv[1] = (unsigned char)(V + 128);
            uv += 2;
        }
    }
}

/*****************************************************************************/
static int
flush_dirty(struct x11sh *v)
{
    int x, y, w, h;
    int nv12_needed;

    if (!v->has_dirty || v->img == NULL)
    {
        return 0;
    }
    x = v->dirty_x1;
    y = v->dirty_y1;
    w = v->dirty_x2 - v->dirty_x1;
    h = v->dirty_y2 - v->dirty_y1;
    v->has_dirty = 0;

    /* Capture the latest pixels. If root size has drifted (e.g. compositor */
    /* resized underneath us), rebuild the SHM image to match.             */
    {
        XWindowAttributes attr;
        if (XGetWindowAttributes(v->dpy, v->root, &attr) != 0 &&
            (attr.width != v->width || attr.height != v->height))
        {
            LOG(LOG_LEVEL_INFO, MOD_LOG_PREFIX
                "root size drift: had %dx%d, now %dx%d — rebuilding SHM",
                v->width, v->height, attr.width, attr.height);
            rebuild_shm_image(v);
        }
    }
    if (XShmGetImage(v->dpy, v->root, v->img, 0, 0, AllPlanes) == 0)
    {
        LOG(LOG_LEVEL_WARNING, MOD_LOG_PREFIX
            "XShmGetImage failed; rebuilding SHM and retrying");
        if (rebuild_shm_image(v) != 0 ||
            XShmGetImage(v->dpy, v->root, v->img, 0, 0, AllPlanes) == 0)
        {
            LOG(LOG_LEVEL_WARNING, MOD_LOG_PREFIX
                "XShmGetImage still failing after rebuild — skipping frame");
            return 1;
        }
    }

    /* The encoder uses the client SURFACE dimensions (often larger than   */
    /* our X11 source). Allocate a surface-sized NV12 buffer, paint real   */
    /* content in the top-left, leave the rest as black.                   */
    {
        int sw = (v->surf_width  > 0) ? v->surf_width  : v->width;
        int sh = (v->surf_height > 0) ? v->surf_height : v->height;
        int yy_size = sw * sh;
        nv12_needed = yy_size * 3 / 2;
        if (v->nv12_buf_size < nv12_needed)
        {
            g_free(v->nv12_buf);
            v->nv12_buf = (unsigned char *)g_malloc(nv12_needed, 1);
            v->nv12_buf_size = nv12_needed;
            if (v->nv12_buf == NULL)
            {
                v->nv12_buf_size = 0;
                return 1;
            }
        }
        /* Aspect-preserving fit: letterbox or pillarbox to keep ratio.  */
        int fit_w, fit_h, off_x, off_y;
        if ((long)v->width * sh > (long)v->height * sw)
        {
            fit_w = sw;
            fit_h = (int)((long)v->height * sw / v->width);
        }
        else
        {
            fit_h = sh;
            fit_w = (int)((long)v->width * sh / v->height);
        }
        fit_w &= ~1;
        fit_h &= ~1;
        if (fit_w < 2) fit_w = 2;
        if (fit_h < 2) fit_h = 2;
        off_x = ((sw - fit_w) / 2) & ~1;
        off_y = ((sh - fit_h) / 2) & ~1;
        /* Black-fill (Y=16, UV=128 = neutral chroma)                    */
        memset(v->nv12_buf, 16, yy_size);
        memset(v->nv12_buf + yy_size, 128, yy_size / 2);
        /* Scale :0 into the fitted box at (off_x, off_y).               */
        bgra_to_nv12_scaled((const unsigned char *)v->img->data,
                            v->img->bytes_per_line,
                            v->width, v->height,
                            v->nv12_buf + off_y * sw + off_x, sw,
                            v->nv12_buf + yy_size +
                                (off_y / 2) * sw + off_x, sw,
                            fit_w, fit_h);
    }

    /* Build a wiretosurface1 cmd blob and dispatch via server_egfx_cmd.  */
    /* Data goes into a fresh mmap region; xrdp munmaps it after encode.  */
    if (v->server_egfx_cmd != NULL)
    {
        int sw = (v->surf_width  > 0) ? v->surf_width  : v->width;
        int sh = (v->surf_height > 0) ? v->surf_height : v->height;
        int data_bytes = nv12_needed;
        unsigned char *data;
        unsigned char cmd[128];
        int p = 0;
        int rv;
        unsigned int fid;
        int wts1_size = 8 + 9 + 2 + 8 + 2 + 8 + 8;     /* = 45 bytes      */

        data = (unsigned char *)mmap(NULL, data_bytes,
                                     PROT_READ | PROT_WRITE,
                                     MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
        if (data == MAP_FAILED)
        {
            LOG(LOG_LEVEL_ERROR, MOD_LOG_PREFIX
                "mmap(%d) failed: %s", data_bytes, strerror(errno));
            return 1;
        }
        memcpy(data, v->nv12_buf, data_bytes);

        v->frame_id_counter++;
        fid = v->frame_id_counter;

        /* === STARTFRAME (cmd 0x000B), 16 bytes ===                       */
        cmd[p++] = 0x0B; cmd[p++] = 0x00;           /* cmd_id              */
        cmd[p++] = 0; cmd[p++] = 0;                 /* flags               */
        cmd[p++] = 16; cmd[p++] = 0; cmd[p++] = 0; cmd[p++] = 0;
        cmd[p++] = (fid >> 0) & 0xFF; cmd[p++] = (fid >> 8) & 0xFF;
        cmd[p++] = (fid >> 16) & 0xFF; cmd[p++] = (fid >> 24) & 0xFF;
        cmd[p++] = 0; cmd[p++] = 0; cmd[p++] = 0; cmd[p++] = 0; /* time   */

        /* === WIRETOSURFACE_1 (cmd 0x0001), 45 bytes ===                  */
        cmd[p++] = 0x01; cmd[p++] = 0x00;           /* cmd_id              */
        cmd[p++] = 0; cmd[p++] = 0;                 /* flags               */
        cmd[p++] = wts1_size & 0xFF;
        cmd[p++] = (wts1_size >> 8) & 0xFF;
        cmd[p++] = 0; cmd[p++] = 0;
        /* payload: surface_id, codec_id, pixel_format, flags, rects, dst */
        cmd[p++] = 0; cmd[p++] = 0;                 /* surface_id = 0      */
        cmd[p++] = 0x0B; cmd[p++] = 0x00;           /* codec_id = AVC420   */
        cmd[p++] = 0x20;                            /* pixel_format XRGB   */
        cmd[p++] = 0; cmd[p++] = 0;
        cmd[p++] = 0; cmd[p++] = 0;                 /* flags (mon=0)       */
        cmd[p++] = 1; cmd[p++] = 0;                 /* num_rects_d = 1     */
        cmd[p++] = (x >> 0) & 0xFF; cmd[p++] = (x >> 8) & 0xFF;
        cmd[p++] = (y >> 0) & 0xFF; cmd[p++] = (y >> 8) & 0xFF;
        cmd[p++] = (w >> 0) & 0xFF; cmd[p++] = (w >> 8) & 0xFF;
        cmd[p++] = (h >> 0) & 0xFF; cmd[p++] = (h >> 8) & 0xFF;
        cmd[p++] = 1; cmd[p++] = 0;                 /* num_rects_c = 1     */
        cmd[p++] = (x >> 0) & 0xFF; cmd[p++] = (x >> 8) & 0xFF;
        cmd[p++] = (y >> 0) & 0xFF; cmd[p++] = (y >> 8) & 0xFF;
        cmd[p++] = (w >> 0) & 0xFF; cmd[p++] = (w >> 8) & 0xFF;
        cmd[p++] = (h >> 0) & 0xFF; cmd[p++] = (h >> 8) & 0xFF;
        cmd[p++] = 0; cmd[p++] = 0;                 /* dst.left            */
        cmd[p++] = 0; cmd[p++] = 0;                 /* dst.top             */
        cmd[p++] = (sw >> 0) & 0xFF; cmd[p++] = (sw >> 8) & 0xFF;
        cmd[p++] = (sh >> 0) & 0xFF; cmd[p++] = (sh >> 8) & 0xFF;

        /* === ENDFRAME (cmd 0x000C), 12 bytes ===                         */
        cmd[p++] = 0x0C; cmd[p++] = 0x00;           /* cmd_id              */
        cmd[p++] = 0; cmd[p++] = 0;                 /* flags               */
        cmd[p++] = 12; cmd[p++] = 0; cmd[p++] = 0; cmd[p++] = 0;
        cmd[p++] = (fid >> 0) & 0xFF; cmd[p++] = (fid >> 8) & 0xFF;
        cmd[p++] = (fid >> 16) & 0xFF; cmd[p++] = (fid >> 24) & 0xFF;

        rv = v->server_egfx_cmd(v, (char *)cmd, p, (char *)data, data_bytes);
        LOG_DEVEL(LOG_LEVEL_DEBUG, MOD_LOG_PREFIX
                  "egfx_cmd dirty=%d,%d %dx%d frame=%dx%d -> rv=%d",
                  x, y, w, h, v->width, v->height, rv);
        if (rv != 0)
        {
            munmap(data, data_bytes);
        }
    }
    else
    {
        LOG(LOG_LEVEL_ERROR, MOD_LOG_PREFIX
            "server_egfx_cmd unavailable — non-GFX session not supported");
        return 1;
    }
    return 0;
}

/*****************************************************************************/
static int
lib_mod_event(struct x11sh *v, int msg, long p1, long p2,
              long p3, long p4)
{
    int down;
    unsigned int kc;
    unsigned int btn;

    (void)p3;
    if (v->dpy == NULL || !v->xtest_present)
    {
        return 0;
    }
    switch (msg)
    {
        case WM_KEYDOWN:
        case WM_KEYUP:
            down = (msg == WM_KEYDOWN) ? True : False;
            /* p4 is the RDP scancode; X keycode is scancode+8 for PC kbd  */
            kc = (unsigned int)(p4 & 0xFF) + 8;
            XTestFakeKeyEvent(v->dpy, kc, down, CurrentTime);
            XFlush(v->dpy);
            break;
        case WM_MOUSEMOVE:
        {
            /* Client sends coords in surface space; XTest needs :0 space. */
            int sw = (v->surf_width  > 0) ? v->surf_width  : v->width;
            int sh = (v->surf_height > 0) ? v->surf_height : v->height;
            int xs = (int)p1, ys = (int)p2;
            int xd = (sw > 0) ? (xs * v->width  / sw) : xs;
            int yd = (sh > 0) ? (ys * v->height / sh) : ys;
            if (xd < 0) xd = 0;
            if (yd < 0) yd = 0;
            if (xd >= v->width)  xd = v->width  - 1;
            if (yd >= v->height) yd = v->height - 1;
            XTestFakeMotionEvent(v->dpy, v->screen, xd, yd, CurrentTime);
            XFlush(v->dpy);
            break;
        }
        case WM_LBUTTONDOWN:    btn = 1; down = True;  goto btn_event;
        case WM_LBUTTONUP:      btn = 1; down = False; goto btn_event;
        case WM_RBUTTONDOWN:    btn = 3; down = True;  goto btn_event;
        case WM_RBUTTONUP:      btn = 3; down = False; goto btn_event;
        case WM_BUTTON3DOWN:    btn = 2; down = True;  goto btn_event;
        case WM_BUTTON3UP:      btn = 2; down = False; goto btn_event;
        case WM_BUTTON4DOWN:    btn = 4; down = True;  goto btn_event;
        case WM_BUTTON4UP:      btn = 4; down = False; goto btn_event;
        case WM_BUTTON5DOWN:    btn = 5; down = True;  goto btn_event;
        case WM_BUTTON5UP:      btn = 5; down = False; goto btn_event;
btn_event:
            XTestFakeButtonEvent(v->dpy, btn, down, CurrentTime);
            XFlush(v->dpy);
            break;
        default:
            break;
    }
    return 0;
}

/*****************************************************************************/
static int
lib_mod_signal(struct x11sh *v)
{
    (void)v;
    return 0;
}

/*****************************************************************************/
static int
lib_mod_end(struct x11sh *v)
{
    if (v == NULL) return 0;
    if (v->dpy != NULL)
    {
        if (v->damage)
        {
            XDamageDestroy(v->dpy, v->damage);
            v->damage = 0;
        }
        if (v->shm_attached && v->img)
        {
            XShmDetach(v->dpy, &v->shm);
        }
        XSync(v->dpy, False);
        if (v->shm.shmaddr && v->shm.shmaddr != (char *)-1)
        {
            shmdt(v->shm.shmaddr);
            v->shm.shmaddr = NULL;
        }
        if (v->img)
        {
            v->img->data = NULL;   /* don't double-free shm via XDestroy   */
            XDestroyImage(v->img);
            v->img = NULL;
        }
        XCloseDisplay(v->dpy);
        v->dpy = NULL;
    }
    g_free(v->row_buf);
    v->row_buf = NULL;
    v->row_buf_size = 0;
    g_free(v->nv12_buf);
    v->nv12_buf = NULL;
    v->nv12_buf_size = 0;
    return 0;
}

/*****************************************************************************/
static int
lib_mod_set_param(struct x11sh *v, const char *name, const char *value)
{
    if (g_strcasecmp(name, "ip") == 0)
    {
        g_strncpy(v->ip, value, sizeof(v->ip) - 1);
    }
    else if (g_strcasecmp(name, "port") == 0)
    {
        g_strncpy(v->port, value, sizeof(v->port) - 1);
    }
    else if (g_strcasecmp(name, "username") == 0)
    {
        g_strncpy(v->username, value, sizeof(v->username) - 1);
    }
    else if (g_strcasecmp(name, "password") == 0)
    {
        g_strncpy(v->password, value, sizeof(v->password) - 1);
    }
    return 0;
}

/*****************************************************************************/
static int
lib_mod_get_wait_objs(struct x11sh *v, tbus *r, int *rc,
                      tbus *w, int *wc, int *timeout)
{
    int idx = *rc;
    if (v->dpy != NULL)
    {
        r[idx++] = (tbus)(intptr_t)ConnectionNumber(v->dpy);
        *rc = idx;
    }
    /* If we have pending dirty data, wake the encoder soon to flush it     */
    if (v->has_dirty && (*timeout < 0 || *timeout > 16))
    {
        *timeout = 16; /* ~60 fps cap                                      */
    }
    (void)w; (void)wc;
    return 0;
}

/*****************************************************************************/
static int
lib_mod_check_wait_objs(struct x11sh *v)
{
    XEvent ev;
    long long now;

    if (v->dpy == NULL)
    {
        return 0;
    }
    /* If this is the first time we're being driven, the EGFX channel is   */
    /* now confirmed open by xrdp's main loop. Force a full-screen paint.  */
    if (v->needs_initial_paint)
    {
        int sw = (v->surf_width  > 0) ? v->surf_width  : v->width;
        int sh = (v->surf_height > 0) ? v->surf_height : v->height;
        v->needs_initial_paint = 0;
        mark_dirty(v, 0, 0, sw, sh);
        LOG(LOG_LEVEL_INFO, MOD_LOG_PREFIX
            "channel ready — issuing initial full-surface paint %dx%d",
            sw, sh);
    }
    /* Drain queued events; coalesce all damage rectangles. Damage comes  */
    /* in X11 source coordinates; translate to surface coordinates so the */
    /* dirty rect lines up with the scaled NV12 we output.                */
    {
        int sw = (v->surf_width  > 0) ? v->surf_width  : v->width;
        int sh = (v->surf_height > 0) ? v->surf_height : v->height;
        while (XPending(v->dpy) > 0)
        {
            XNextEvent(v->dpy, &ev);
            if (ev.type == v->damage_event_base + XDamageNotify)
            {
                XDamageNotifyEvent *de = (XDamageNotifyEvent *)&ev;
                int dx1 = (de->area.x * sw) / v->width;
                int dy1 = (de->area.y * sh) / v->height;
                int dx2 = ((de->area.x + de->area.width)  * sw + v->width  - 1)
                          / v->width;
                int dy2 = ((de->area.y + de->area.height) * sh + v->height - 1)
                          / v->height;
                mark_dirty(v, dx1, dy1, dx2 - dx1, dy2 - dy1);
            }
        }
    }
    XDamageSubtract(v->dpy, v->damage, None, None);
    /* Throttle paints to ~60 FPS using a real µs clock (CLOCK_MONOTONIC). */
    {
        struct timespec ts;
        clock_gettime(CLOCK_MONOTONIC, &ts);
        now = (long long)ts.tv_sec * 1000000LL + ts.tv_nsec / 1000;
    }
    /* Back-pressure: don't pile frames on the client. Cap in-flight at 2 */
    /* (configurable via XRDP_X11SHADOW_INFLIGHT). When the client is     */
    /* slow to ack, dropping a frame here gives input far less lag than   */
    /* letting xrdp queue keep growing.                                   */
    {
        unsigned int max_inflight = 2;
        const char *e = getenv("XRDP_X11SHADOW_INFLIGHT");
        if (e) { int v_ = atoi(e); if (v_ > 0 && v_ < 32) max_inflight = (unsigned int)v_; }
        unsigned int in_flight = v->frame_id_counter - v->last_acked_frame_id;
        if (in_flight >= max_inflight)
        {
            return 0;  /* defer until client catches up                   */
        }
    }
    if (v->has_dirty && (v->last_paint_us == 0 ||
                         now - v->last_paint_us >= 16000))
    {
        flush_dirty(v);
        v->last_paint_us = now;
    }
    return 0;
}

/*****************************************************************************/
static int
lib_mod_frame_ack(struct x11sh *v, int flags, int frame_id)
{
    (void)flags;
    if (frame_id > 0 &&
        (unsigned int)frame_id > v->last_acked_frame_id)
    {
        v->last_acked_frame_id = (unsigned int)frame_id;
    }
    return 0;
}

/*****************************************************************************/
static int
lib_mod_suppress_output(struct x11sh *v, int suppress,
                        int l, int t, int r, int b)
{
    (void)v; (void)suppress; (void)l; (void)t; (void)r; (void)b;
    return 0;
}

/*****************************************************************************/
tintptr EXPORT_CC
mod_init(void)
{
    struct x11sh *v;

    v = (struct x11sh *)g_malloc(sizeof(struct x11sh), 1);
    if (v == NULL) return 0;
    v->size = sizeof(struct x11sh);
    v->version = CURRENT_MOD_VER;
    v->handle = (tintptr)v;
    v->mod_start = lib_mod_start;
    v->mod_connect = lib_mod_connect;
    v->mod_event = lib_mod_event;
    v->mod_signal = lib_mod_signal;
    v->mod_end = lib_mod_end;
    v->mod_set_param = lib_mod_set_param;
    v->mod_get_wait_objs = lib_mod_get_wait_objs;
    v->mod_check_wait_objs = lib_mod_check_wait_objs;
    v->mod_frame_ack = lib_mod_frame_ack;
    v->mod_suppress_output = lib_mod_suppress_output;
    v->mod_server_monitor_resize = lib_mod_server_monitor_resize;
    return (tintptr)v;
}

/*****************************************************************************/
int EXPORT_CC
mod_exit(tintptr handle)
{
    struct x11sh *v = (struct x11sh *)handle;
    if (v == NULL) return 0;
    lib_mod_end(v);
    g_free(v);
    return 0;
}

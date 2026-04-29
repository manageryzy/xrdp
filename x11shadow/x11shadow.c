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
#include <X11/XKBlib.h>

#include "x11shadow.h"
#include "log.h"
#include "string_calls.h"
#include "xrdp_constants.h"
#include "ms-rdpbcgr.h"

/* Overlay telemetry — weak so the .so still loads if linked against an
 * xrdp build without the overlay (e.g. when overlay is compiled out).
 * Resolved at dlopen time against the xrdp main binary's symbols. */
extern void xrdp_overlay_set_source_size(int w, int h) __attribute__((weak));
extern void xrdp_overlay_set_pointer(int x, int y) __attribute__((weak));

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

/* Look for an existing mode on `output` that exactly matches WxH. The */
/* driver's native modes are stable across resizes and are what well- */
/* behaved compositors expect; reusing them avoids edge-case codepaths */
/* synthetic modes can take in clients like Mutter.                    */
static RRMode
find_existing_mode(XRRScreenResources *res, XRROutputInfo *oi,
                   int w, int h)
{
    int i, j;
    for (i = 0; i < oi->nmode; i++)
    {
        for (j = 0; j < res->nmode; j++)
        {
            XRRModeInfo *m = &res->modes[j];
            if (m->id == oi->modes[i] &&
                (int)m->width == w && (int)m->height == h)
            {
                return m->id;
            }
        }
    }
    return 0;
}

/* Resize :0's CRTC + screen safely. Two correctness rules matter:     */
/*                                                                     */
/* 1) The whole modeset must be ATOMIC from a client's view. Without   */
/*    XGrabServer the X server can dispatch other clients' requests   */
/*    (Mutter's XShmGetImage among them) between our                  */
/*    XRRSetScreenSize and XRRSetCrtcConfig, observing a transitional */
/*    root drawable. That triggered the SIGTRAP gnome-shell crash     */
/*    we saw — a BadDrawable on Mutter's compositor SHM read became   */
/*    a fatal g_log → raise(SIGTRAP).                                 */
/*                                                                     */
/* 2) Order depends on grow vs shrink: XRandr requires the framebuffer */
/*    >= max(enabled CRTC bottom-right). When growing, set screen size */
/*    first then CRTC; when shrinking, do the CRTC reconfig first      */
/*    (with the smaller mode) then shrink the screen. Doing it the     */
/*    other way leaves a window in which the CRTC extends past the new */
/*    screen and the X server rejects the request.                     */
static int
try_resize_x_screen(struct x11sh *v, int new_w, int new_h)
{
    XRRScreenResources *res = NULL;
    XRROutputInfo *oi = NULL;
    RROutput target_output = 0;
    RRCrtc target_crtc = 0;
    RRMode mode_id = 0;
    int growing;
    int mm_w, mm_h;
    int cur_w, cur_h;
    int i, rc = 1;
    Status st;
    int grabbed = 0;

    if (v->dpy == NULL || !v->randr_present) return 1;

    res = XRRGetScreenResources(v->dpy, v->root);
    if (res == NULL)
    {
        LOG(LOG_LEVEL_WARNING, MOD_LOG_PREFIX "XRRGetScreenResources failed");
        return 1;
    }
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

    /* Prefer a native mode if one matches. Only synthesize if none.  */
    mode_id = find_existing_mode(res, oi, new_w, new_h);
    if (mode_id != 0)
    {
        LOG(LOG_LEVEL_INFO, MOD_LOG_PREFIX
            "reusing native mode %dx%d (id %lu)",
            new_w, new_h, (unsigned long)mode_id);
    }
    else
    {
        XRRModeInfo mi;
        char modename[64];
        g_snprintf(modename, sizeof(modename), "x11sh_%dx%d", new_w, new_h);
        mode_id = find_mode_by_name(res, modename);
        if (mode_id == 0)
        {
            build_cvt_rb_mode(new_w, new_h, &mi, modename, sizeof(modename));
            mode_id = XRRCreateMode(v->dpy, v->root, &mi);
            if (mode_id == 0)
            {
                LOG(LOG_LEVEL_WARNING, MOD_LOG_PREFIX
                    "XRRCreateMode(%dx%d) failed", new_w, new_h);
                goto cleanup;
            }
            LOG(LOG_LEVEL_INFO, MOD_LOG_PREFIX
                "synthesized mode %s id=%lu",
                modename, (unsigned long)mode_id);
        }
        XRRAddOutputMode(v->dpy, target_output, mode_id);
        XSync(v->dpy, False);
    }

    cur_w = DisplayWidth(v->dpy,  v->screen);
    cur_h = DisplayHeight(v->dpy, v->screen);
    growing = (new_w > cur_w || new_h > cur_h);
    mm_w = new_w * 254 / 960;             /* 96 DPI mm equivalent */
    mm_h = new_h * 254 / 960;

    /* Begin atomic block: from here until XUngrabServer, no other X   */
    /* client (including Mutter) sees any intermediate state.          */
    XGrabServer(v->dpy);
    grabbed = 1;

    if (growing)
    {
        XRRSetScreenSize(v->dpy, v->root, new_w, new_h, mm_w, mm_h);
        st = XRRSetCrtcConfig(v->dpy, res, target_crtc, CurrentTime,
                              0, 0, mode_id, RR_Rotate_0,
                              &target_output, 1);
    }
    else
    {
        st = XRRSetCrtcConfig(v->dpy, res, target_crtc, CurrentTime,
                              0, 0, mode_id, RR_Rotate_0,
                              &target_output, 1);
        if (st == RRSetConfigSuccess)
        {
            XRRSetScreenSize(v->dpy, v->root, new_w, new_h, mm_w, mm_h);
        }
    }

    XUngrabServer(v->dpy);
    grabbed = 0;
    /* Force the grab/modeset to flush, then let well-behaved clients  */
    /* (Mutter listens for RRScreenChangeNotify) reattach SHM, etc.,   */
    /* before we issue another X request against the new geometry.    */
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
        "switched %s to %dx%d (was %dx%d), screen now %dx%d in XImage",
        oi->name, new_w, new_h, cur_w, cur_h, v->width, v->height);
    rc = 0;

cleanup:
    if (grabbed) XUngrabServer(v->dpy);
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
    if (xrdp_overlay_set_source_size)
    {
        xrdp_overlay_set_source_size(v->width, v->height);
    }
    return 0;
}

/*****************************************************************************/
/* Probe one Xauthority candidate by actually opening the display with
 * it. Existence-only checks aren't enough: ~/.Xauthority can exist
 * with stale cookies from a previous X server. Only a successful
 * XOpenDisplay proves the cookie is valid for THIS server. Returns
 * the live Display* on success, NULL on failure. Caller owns it. */
static Display *
try_xauth_open(const char *path, const char *display_name)
{
    struct stat st;
    Display *dpy;
    if (path == NULL || path[0] == '\0') return NULL;
    if (stat(path, &st) != 0 || !S_ISREG(st.st_mode) || st.st_size == 0)
    {
        return NULL;
    }
    setenv("XAUTHORITY", path, 1);
    dpy = XOpenDisplay(display_name);
    if (dpy == NULL)
    {
        LOG(LOG_LEVEL_INFO, MOD_LOG_PREFIX
            "xauth %s: cookie did not authenticate against %s",
            path, display_name);
        unsetenv("XAUTHORITY");
        return NULL;
    }
    LOG(LOG_LEVEL_INFO, MOD_LOG_PREFIX "using XAUTHORITY=%s", path);
    return dpy;
}

/* Walk likely Xauthority locations and return the first that opens
 * the display successfully. Caller closes the returned Display. */
static Display *
discover_xauth_open(const char *username, const char *display_name)
{
    struct passwd *pw;
    char path[512];
    DIR *d;
    struct dirent *de;
    Display *dpy = NULL;

    pw = (username && username[0]) ? getpwnam(username) : NULL;

    /* 1: lightdm's root-owned greeter cookie first — it's valid the
     *    instant Xorg starts, before any user logs in, so this lets
     *    us shadow the lightdm login screen over RDP. */
    {
        const char *lightdm_paths[] = {
            "/var/run/lightdm/root/:0",
            "/run/lightdm/root/:0",
            NULL
        };
        int i;
        for (i = 0; lightdm_paths[i]; i++)
        {
            dpy = try_xauth_open(lightdm_paths[i], display_name);
            if (dpy) return dpy;
        }
    }

    if (pw != NULL)
    {
        /* 2: classic ~/.Xauthority */
        g_snprintf(path, sizeof(path), "%s/.Xauthority", pw->pw_dir);
        dpy = try_xauth_open(path, display_name);
        if (dpy) return dpy;
        /* 3: gdm-managed at /run/user/<uid>/gdm/Xauthority */
        g_snprintf(path, sizeof(path), "/run/user/%u/gdm/Xauthority",
                   (unsigned)pw->pw_uid);
        dpy = try_xauth_open(path, display_name);
        if (dpy) return dpy;
        /* 4: any cookie under /run/user/<uid>/ */
        g_snprintf(path, sizeof(path), "/run/user/%u",
                   (unsigned)pw->pw_uid);
        d = opendir(path);
        if (d != NULL)
        {
            while ((de = readdir(d)) != NULL)
            {
                if (strstr(de->d_name, "auth") == NULL &&
                    strstr(de->d_name, "Auth") == NULL) continue;
                g_snprintf(path, sizeof(path), "/run/user/%u/%s",
                           (unsigned)pw->pw_uid, de->d_name);
                dpy = try_xauth_open(path, display_name);
                if (dpy) { closedir(d); return dpy; }
            }
            closedir(d);
        }
    }
    /* 5: last resort — current env. */
    dpy = XOpenDisplay(display_name);
    if (dpy) return dpy;
    LOG(LOG_LEVEL_WARNING, MOD_LOG_PREFIX
        "no working Xauthority found for %s on %s",
        (username ? username : "(no user)"), display_name);
    return NULL;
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

    XSetErrorHandler(x11shadow_x_error_handler);
    v->dpy = discover_xauth_open(v->username, display);
    if (v->dpy == NULL)
    {
        LOG(LOG_LEVEL_ERROR, MOD_LOG_PREFIX
            "XOpenDisplay(%s) failed — no working Xauthority cookie. "
            "Looked for lightdm greeter cookie + user's ~/.Xauthority "
            "+ /run/user/<uid> entries. Confirm Xorg is running on %s.",
            display, display);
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

    /* Resize policy: by default, follow the client surface size 1:1
     * via XRandr. The atomic XGrabServer + grow/shrink ordering in
     * try_resize_x_screen makes this safe for well-behaved compositors
     * (e.g. Mutter on driver 535+), and a 1:1 source/surface match
     * removes the per-frame BGRA→NV12 scaler cost. If the resize fails
     * for any reason, the letterbox/pillarbox path in flush_dirty
     * handles the mismatch cleanly. Set XRDP_X11SHADOW_NO_RESIZE=1
     * to disable for environments where modesetting :0 is undesired
     * (e.g. swrast Mutter on the old NVIDIA 525 / kernel 6.8 combo,
     * which corrupted the framebuffer on resize). */
    if (v->surf_width > 0 && v->surf_height > 0)
    {
        const char *no_resize = getenv("XRDP_X11SHADOW_NO_RESIZE");
        int disabled = (no_resize && no_resize[0] == '1');
        int needs_resize =
            (v->width != v->surf_width || v->height != v->surf_height);
        if (!disabled && needs_resize)
        {
            LOG(LOG_LEVEL_INFO, MOD_LOG_PREFIX
                "resizing :0 from %dx%d to client %dx%d (auto)",
                v->width, v->height, v->surf_width, v->surf_height);
            try_resize_x_screen(v, v->surf_width, v->surf_height);
        }
        else if (disabled)
        {
            LOG(LOG_LEVEL_INFO, MOD_LOG_PREFIX
                "auto-resize disabled (XRDP_X11SHADOW_NO_RESIZE=1); "
                "leaving :0 at %dx%d; client %dx%d via letterbox scale",
                v->width, v->height, v->surf_width, v->surf_height);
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
    {
        const char *no_resize = getenv("XRDP_X11SHADOW_NO_RESIZE");
        if (no_resize && no_resize[0] == '1')
        {
            LOG(LOG_LEVEL_INFO, MOD_LOG_PREFIX
                "auto-resize disabled; serving %dx%d via letterbox scale "
                "from %dx%d :0", width, height, v->width, v->height);
        }
        else if (try_resize_x_screen(v, width, height) == 0)
        {
            LOG(LOG_LEVEL_INFO, MOD_LOG_PREFIX
                ":0 followed client resize to %dx%d (1:1)", width, height);
        }
        else
        {
            LOG(LOG_LEVEL_INFO, MOD_LOG_PREFIX
                "could not resize :0 to %dx%d; falling back to letterbox "
                "scale from %dx%d", width, height, v->width, v->height);
        }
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
/* Fast 1:1 BGRA32 -> NV12 path. Used when source dims match output dims
 * (no scaling needed). Hot loop with no per-pixel division so the compiler
 * can auto-vectorize against AVX2. The pragma block bumps optimization
 * locally — the rest of the file builds at the project default -O2, but
 * this function gets -O3 + tree-vectorize + AVX2 ISA so gcc emits the
 * SIMD form. Brings BT.601 limited-range CSC of 1920x1080 from ~15ms
 * scalar to ~2-3ms vectorized.
 */
#pragma GCC push_options
#pragma GCC optimize("O3,tree-vectorize,unroll-loops")
#pragma GCC target("avx2")
__attribute__((hot))
static void
bgra_to_nv12_no_scale(const unsigned char *src, int src_stride,
                      unsigned char *dst_y,  int y_stride,
                      unsigned char *dst_uv, int uv_stride,
                      int w, int h)
{
    int x, y;
    /* Y plane — independent per pixel */
    for (y = 0; y < h; y++)
    {
        const unsigned char *srow = src + y * src_stride;
        unsigned char *yp = dst_y + y * y_stride;
        for (x = 0; x < w; x++)
        {
            int B = srow[x * 4 + 0];
            int G = srow[x * 4 + 1];
            int R = srow[x * 4 + 2];
            yp[x] = (unsigned char)
                (((66 * R + 129 * G + 25 * B + 128) >> 8) + 16);
        }
    }
    /* UV plane — 4:2:0, sample top-left of each 2x2 block (matches the
     * existing scaled implementation's chroma policy). */
    for (y = 0; y < h; y += 2)
    {
        const unsigned char *srow = src + y * src_stride;
        unsigned char *uv = dst_uv + (y / 2) * uv_stride;
        for (x = 0; x < w; x += 2)
        {
            int B = srow[x * 4 + 0];
            int G = srow[x * 4 + 1];
            int R = srow[x * 4 + 2];
            int U = (-38 * R -  74 * G + 112 * B + 128) >> 8;
            int V = (112 * R -  94 * G -  18 * B + 128) >> 8;
            uv[0] = (unsigned char)(U + 128);
            uv[1] = (unsigned char)(V + 128);
            uv += 2;
        }
    }
}
#pragma GCC pop_options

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

/* Compute the aspect-preserving fit box for a source `src_w x src_h`
 * inside a surface `surf_w x surf_h`. Outputs the fitted size
 * (`*fit_w x *fit_h`) and the centered offset (`*off_x, *off_y`).
 * The math here MUST match what flush_dirty uses to lay out the NV12
 * frame, otherwise input coordinates won't line up with what the
 * client sees on the surface. */
static void
compute_fit(int src_w, int src_h, int surf_w, int surf_h,
            int *fit_w, int *fit_h, int *off_x, int *off_y)
{
    int fw, fh, ox, oy;
    if (src_w <= 0 || src_h <= 0 || surf_w <= 0 || surf_h <= 0)
    {
        if (fit_w) *fit_w = surf_w;
        if (fit_h) *fit_h = surf_h;
        if (off_x) *off_x = 0;
        if (off_y) *off_y = 0;
        return;
    }
    if ((long)src_w * surf_h > (long)src_h * surf_w)
    {
        fw = surf_w;
        fh = (int)((long)src_h * surf_w / src_w);
    }
    else
    {
        fh = surf_h;
        fw = (int)((long)src_w * surf_h / src_h);
    }
    fw &= ~1;
    fh &= ~1;
    if (fw < 2) fw = 2;
    if (fh < 2) fh = 2;
    ox = ((surf_w - fw) / 2) & ~1;
    oy = ((surf_h - fh) / 2) & ~1;
    if (fit_w) *fit_w = fw;
    if (fit_h) *fit_h = fh;
    if (off_x) *off_x = ox;
    if (off_y) *off_y = oy;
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

    /* Per-stage profiling. Logged at 1Hz to find bottlenecks. */
    long long t0, t_grab, t_csc, t_dispatch;
    {
        struct timespec ts;
        clock_gettime(CLOCK_MONOTONIC, &ts);
        t0 = (long long)ts.tv_sec * 1000000LL + ts.tv_nsec / 1000;
    }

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
    {
        struct timespec ts;
        clock_gettime(CLOCK_MONOTONIC, &ts);
        t_grab = (long long)ts.tv_sec * 1000000LL + ts.tv_nsec / 1000;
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
        compute_fit(v->width, v->height, sw, sh,
                    &fit_w, &fit_h, &off_x, &off_y);
        /* Black-fill (Y=16, UV=128 = neutral chroma)                    */
        memset(v->nv12_buf, 16, yy_size);
        memset(v->nv12_buf + yy_size, 128, yy_size / 2);
        /* Scale :0 into the fitted box at (off_x, off_y).               */
        if (fit_w == v->width && fit_h == v->height)
        {
            /* No scaling — hot path, vectorized BT.601 CSC. */
            bgra_to_nv12_no_scale(
                (const unsigned char *)v->img->data,
                v->img->bytes_per_line,
                v->nv12_buf + off_y * sw + off_x, sw,
                v->nv12_buf + yy_size + (off_y / 2) * sw + off_x, sw,
                fit_w, fit_h);
        }
        else
        {
            bgra_to_nv12_scaled((const unsigned char *)v->img->data,
                                v->img->bytes_per_line,
                                v->width, v->height,
                                v->nv12_buf + off_y * sw + off_x, sw,
                                v->nv12_buf + yy_size +
                                    (off_y / 2) * sw + off_x, sw,
                                fit_w, fit_h);
        }
    }
    {
        struct timespec ts;
        clock_gettime(CLOCK_MONOTONIC, &ts);
        t_csc = (long long)ts.tv_sec * 1000000LL + ts.tv_nsec / 1000;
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
        /* regionRects describe DESTINATION sub-rects on the surface (in
         * surface coords). The encoded NV12 frame already covers the
         * whole surface (we memset the border to black above and paint
         * :0 into the aspect-fitted box), so the right rect is the full
         * surface — never the :0 dirty rect. Sending source-space coords
         * would either overflow when source > surface, or leave stale
         * letterbox pixels because the region never gets refreshed. */
        cmd[p++] = 1; cmd[p++] = 0;                 /* num_rects_d = 1     */
        cmd[p++] = 0; cmd[p++] = 0;                 /* dst rect.left=0     */
        cmd[p++] = 0; cmd[p++] = 0;                 /* dst rect.top =0     */
        cmd[p++] = (sw >> 0) & 0xFF; cmd[p++] = (sw >> 8) & 0xFF;
        cmd[p++] = (sh >> 0) & 0xFF; cmd[p++] = (sh >> 8) & 0xFF;
        cmd[p++] = 1; cmd[p++] = 0;                 /* num_rects_c = 1     */
        cmd[p++] = 0; cmd[p++] = 0;
        cmd[p++] = 0; cmd[p++] = 0;
        cmd[p++] = (sw >> 0) & 0xFF; cmd[p++] = (sw >> 8) & 0xFF;
        cmd[p++] = (sh >> 0) & 0xFF; cmd[p++] = (sh >> 8) & 0xFF;
        cmd[p++] = 0; cmd[p++] = 0;                 /* dst.left            */
        cmd[p++] = 0; cmd[p++] = 0;                 /* dst.top             */
        cmd[p++] = (sw >> 0) & 0xFF; cmd[p++] = (sw >> 8) & 0xFF;
        cmd[p++] = (sh >> 0) & 0xFF; cmd[p++] = (sh >> 8) & 0xFF;
        (void)x; (void)y; (void)w; (void)h;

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
    {
        struct timespec ts;
        clock_gettime(CLOCK_MONOTONIC, &ts);
        t_dispatch = (long long)ts.tv_sec * 1000000LL + ts.tv_nsec / 1000;
    }
    /* Per-stage timing for perf debugging (xrdp.ini LogLevel=DEBUG to see).
     * Logged at 1Hz so it's cheap to leave in. The three numbers split the
     * frame budget into:
     *   grab     — XGetWindowAttributes + XShmGetImage
     *   csc      — bgra_to_nv12 (AVX2 fast path or scaled scalar fallback)
     *   dispatch — memset border + memcpy NV12 + build cmd + queue to encoder
     */
    {
        static long long last_log_us = 0;
        if (t_dispatch - last_log_us > 1000000LL)
        {
            last_log_us = t_dispatch;
            LOG(LOG_LEVEL_DEBUG, MOD_LOG_PREFIX
                "stage_us grab=%lld csc=%lld dispatch=%lld total=%lld",
                t_grab - t0, t_csc - t_grab,
                t_dispatch - t_csc, t_dispatch - t0);
        }
    }
    return 0;
}

/* Map RDP "extended" scancodes (E0-prefixed in PS/2 Set 1) to Linux
 * evdev keycodes. Non-extended Set 1 codes (0x01..0x58) already
 * numerically match evdev keycodes by design, so they need no table —
 * just the +8 PC X keycode offset. Extended codes are scattered. */
static const unsigned char x11sh_ext_sc_to_evdev[128] =
{
    [0x1C] = 96,   /* KP_Enter        */
    [0x1D] = 97,   /* Right Ctrl      */
    [0x35] = 98,   /* KP_Divide       */
    [0x37] = 99,   /* PrintScreen     */
    [0x38] = 100,  /* Right Alt/AltGr */
    [0x46] = 119,  /* Pause/Break (Ctrl+Break path) */
    [0x47] = 102,  /* Home            */
    [0x48] = 103,  /* Up              */
    [0x49] = 104,  /* PageUp          */
    [0x4B] = 105,  /* Left            */
    [0x4D] = 106,  /* Right           */
    [0x4F] = 107,  /* End             */
    [0x50] = 108,  /* Down            */
    [0x51] = 109,  /* PageDown        */
    [0x52] = 110,  /* Insert          */
    [0x53] = 111,  /* Delete          */
    [0x5B] = 125,  /* Left Meta/Super */
    [0x5C] = 126,  /* Right Meta      */
    [0x5D] = 127,  /* Menu/Compose    */
    [0x5E] = 116,  /* Power           */
    [0x5F] = 142,  /* Sleep           */
    [0x63] = 143,  /* Wake            */
    /* multimedia / browser */
    [0x10] = 165, [0x19] = 163, [0x20] = 113, [0x21] = 140,
    [0x22] = 164, [0x24] = 166, [0x2E] = 114, [0x30] = 115,
    [0x32] = 172,
};

/*****************************************************************************/
static int
lib_mod_event(struct x11sh *v, int msg, long p1, long p2,
              long p3, long p4)
{
    int down;
    unsigned int sc;
    unsigned int kc;
    unsigned int btn;

    (void)p1;
    (void)p2;
    if (v->dpy == NULL || !v->xtest_present)
    {
        return 0;
    }
    switch (msg)
    {
        case WM_KEYDOWN:
        case WM_KEYUP:
            down = (msg == WM_KEYDOWN) ? True : False;
            /* xrdp_wm passes (chr, sym, scan_code, device_flags) as
             * (p1, p2, p3, p4). p3 is the RDP Set-1 scancode. p4 carries
             * KBD_FLAG_EXT (0x0100) for extended (E0-prefixed) keys —
             * those need a lookup table; the rest map 1:1 to evdev. */
            sc = (unsigned int)(p3 & 0x7F);
            if (((unsigned int)p4) & KBD_FLAG_EXT)
            {
                kc = x11sh_ext_sc_to_evdev[sc];
                if (kc == 0 && p2 != 0)
                {
                    /* Unknown extended scancode — fall back to keysym
                     * lookup so unusual keys still produce something. */
                    kc = XKeysymToKeycode(v->dpy, (KeySym)p2);
                    if (kc == 0)
                    {
                        break;
                    }
                    XTestFakeKeyEvent(v->dpy, kc, down, CurrentTime);
                    XFlush(v->dpy);
                    break;
                }
                if (kc == 0)
                {
                    break;
                }
            }
            else
            {
                kc = sc;
            }
            kc += 8; /* X keycode = evdev + 8 */
            XTestFakeKeyEvent(v->dpy, kc, down, CurrentTime);
            XFlush(v->dpy);
            break;
        case WM_MOUSEMOVE:
        {
            /* Client sends coords in SURFACE space. flush_dirty places
             * the :0 content inside a fitted box (fit_w x fit_h) at
             * (off_x, off_y) within the surface; surface pixels
             * outside that box are letterbox/pillarbox black. We
             * need the inverse transform: subtract the offset to land
             * inside the fitted box, then scale fit -> source. With
             * surface == source (no scaling/letterbox), this collapses
             * to identity. */
            int sw = (v->surf_width  > 0) ? v->surf_width  : v->width;
            int sh = (v->surf_height > 0) ? v->surf_height : v->height;
            int fit_w, fit_h, off_x, off_y;
            int xs = (int)p1, ys = (int)p2;
            int xd, yd;
            compute_fit(v->width, v->height, sw, sh,
                        &fit_w, &fit_h, &off_x, &off_y);
            xs -= off_x;
            ys -= off_y;
            /* Clamp to the fitted box so cursor on a black border edge
             * pins to the nearest content pixel rather than wrapping
             * around. */
            if (xs < 0) xs = 0;
            if (ys < 0) ys = 0;
            if (xs >= fit_w) xs = fit_w - 1;
            if (ys >= fit_h) ys = fit_h - 1;
            xd = (fit_w > 0) ? (int)((long)xs * v->width  / fit_w) : xs;
            yd = (fit_h > 0) ? (int)((long)ys * v->height / fit_h) : ys;
            if (xd < 0) xd = 0;
            if (yd < 0) yd = 0;
            if (xd >= v->width)  xd = v->width  - 1;
            if (yd >= v->height) yd = v->height - 1;
            XTestFakeMotionEvent(v->dpy, v->screen, xd, yd, CurrentTime);
            XFlush(v->dpy);
            if (xrdp_overlay_set_pointer)
            {
                xrdp_overlay_set_pointer(xd, yd);
            }
            break;
        }
        case WM_KEYBRD_SYNC:
            /* Intentionally ignored. Syncing caps/num/scroll requires
             * mapping TS_SYNC_* bits to the keymap's XKB indicator slots
             * (which are not stable across keymaps), and a wrong mapping
             * causes us to tap the wrong lock key on every focus-change
             * sync — visible as random caps/num flips writing garbage
             * into the focused window on :0. The local lock state is
             * already correct for the live console session. */
            break;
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
    /* Compute the remaining time until our next paint deadline so the
     * xrdp main loop wakes us right when we should fire, not target_ms
     * AFTER the previous flush returned. (Without this, observed cadence
     * is flush_time + target_ms; e.g. 9ms flush + 16ms wait = 25ms ≈
     * 40 fps even with FPS=60 set.) */
    {
        int target_ms = 16;
        const char *fps_env = getenv("XRDP_X11SHADOW_FPS");
        int pull_mode = 0;
        if (fps_env)
        {
            int fps = atoi(fps_env);
            if (fps > 0 && fps <= 240) { target_ms = 1000 / fps; pull_mode = 1; }
        }
        if (pull_mode || v->has_dirty)
        {
            int wake_ms;
            if (v->last_paint_us == 0)
            {
                wake_ms = 0;             /* fire immediately on first call */
            }
            else
            {
                struct timespec ts;
                long long now_us;
                long long deadline_us;
                clock_gettime(CLOCK_MONOTONIC, &ts);
                now_us = (long long)ts.tv_sec * 1000000LL + ts.tv_nsec / 1000;
                deadline_us = v->last_paint_us + (long long)target_ms * 1000;
                wake_ms = (int)((deadline_us - now_us) / 1000);
                if (wake_ms < 0)  wake_ms = 0;
                if (wake_ms > target_ms) wake_ms = target_ms;
            }
            if (*timeout < 0 || *timeout > wake_ms) *timeout = wake_ms;
        }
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
    /* Paint policy:
     *   default (damage-driven)  : flush only when XDamage reports a change,
     *                              throttled to ~16ms min. Idle GNOME emits
     *                              damage at ~45Hz so steady fps tops out
     *                              there without input.
     *   XRDP_X11SHADOW_FPS=N     : pull-mode at N Hz — capture+encode every
     *                              1000/N ms regardless of damage events.
     *                              Constant fps at the cost of idle CPU. */
    {
        int target_ms = 16; /* default: respect damage timing */
        int pull_mode = 0;
        const char *fps_env = getenv("XRDP_X11SHADOW_FPS");
        if (fps_env)
        {
            int fps = atoi(fps_env);
            if (fps > 0 && fps <= 240)
            {
                target_ms = 1000 / fps;
                pull_mode = 1;
            }
        }
        if (pull_mode)
        {
            if (v->last_paint_us == 0 ||
                now - v->last_paint_us >= (long long)target_ms * 1000)
            {
                int sw = (v->surf_width  > 0) ? v->surf_width  : v->width;
                int sh = (v->surf_height > 0) ? v->surf_height : v->height;
                mark_dirty(v, 0, 0, sw, sh);
                flush_dirty(v);
                v->last_paint_us = now;
            }
        }
        else if (v->has_dirty && (v->last_paint_us == 0 ||
                                  now - v->last_paint_us
                                      >= (long long)target_ms * 1000))
        {
            flush_dirty(v);
            v->last_paint_us = now;
        }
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

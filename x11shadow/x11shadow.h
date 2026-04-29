/**
 * xrdp X11 shadow backend — attaches to a live :N display via Xlib,
 * scrapes pixels with XShm + XDamage, injects input via XTest.
 * One persistent session shared between local console and RDP.
 */
#ifndef X11SHADOW_H
#define X11SHADOW_H

#include "arch.h"
#include "parse.h"
#include "os_calls.h"
#include "defines.h"

#include <X11/Xlib.h>
#include <X11/extensions/XShm.h>
#include <X11/extensions/Xdamage.h>

#define CURRENT_MOD_VER 4

struct source_info;
struct monitor_info;

/* Layout MUST match the leading section of struct mod / struct vnc — xrdp  */
/* fills in the server_* function pointers via offsets defined in xup.h /   */
/* vnc.h. We mirror that contract here.                                     */
struct x11sh
{
    int size;
    int version;
    /* client functions */
    int (*mod_start)(struct x11sh *v, int w, int h, int bpp);
    int (*mod_connect)(struct x11sh *v);
    int (*mod_event)(struct x11sh *v, int msg, long p1, long p2,
                     long p3, long p4);
    int (*mod_signal)(struct x11sh *v);
    int (*mod_end)(struct x11sh *v);
    int (*mod_set_param)(struct x11sh *v, const char *name, const char *value);
    int (*mod_session_change)(struct x11sh *v, int, int);
    int (*mod_get_wait_objs)(struct x11sh *v, tbus *r, int *rc,
                             tbus *w, int *wc, int *t);
    int (*mod_check_wait_objs)(struct x11sh *v);
    int (*mod_frame_ack)(struct x11sh *v, int flags, int frame_id);
    int (*mod_suppress_output)(struct x11sh *v, int sup,
                               int l, int t, int r, int b);
    int (*mod_server_monitor_resize)(struct x11sh *v, int w, int h, int n,
                                     const struct monitor_info *m, int *p);
    int (*mod_server_monitor_full_invalidate)(struct x11sh *v, int w, int h);
    int (*mod_server_version_message)(struct x11sh *v);
    tintptr mod_dumby[100 - 14];
    /* server functions (filled by xrdp before mod_init returns) */
    /* Slot indices MUST match xrdp_types.h::struct xrdp_mod. Don't reorder.*/
    int (*server_begin_update)(struct x11sh *v);                      /* 1 */
    int (*server_end_update)(struct x11sh *v);                        /* 2 */
    int (*server_fill_rect)(struct x11sh *v, int x, int y, int cx, int cy);
    int (*server_screen_blt)(struct x11sh *v, int x, int y, int cx, int cy,
                             int sx, int sy);
    int (*server_paint_rect)(struct x11sh *v, int x, int y, int cx, int cy,
                             char *data, int width, int height,
                             int srcx, int srcy);                     /* 5 */
    int (*server_set_cursor)(struct x11sh *v, int x, int y,
                             char *data, char *mask);
    int (*server_palette)(struct x11sh *v, int *palette);
    int (*server_msg)(struct x11sh *v, const char *msg, int code);
    int (*server_is_term)(void);                                      /* 9 */
    int (*server_set_clip)(struct x11sh *v, int x, int y, int cx, int cy);
    int (*server_reset_clip)(struct x11sh *v);
    int (*server_set_fgcolor)(struct x11sh *v, int fgcolor);
    int (*server_set_bgcolor)(struct x11sh *v, int bgcolor);
    int (*server_set_opcode)(struct x11sh *v, int opcode);
    int (*server_set_mixmode)(struct x11sh *v, int mixmode);
    int (*server_set_brush)(struct x11sh *v, int x_origin, int y_origin,
                            int style, char *pattern);
    int (*server_set_pen)(struct x11sh *v, int style, int width);
    int (*server_draw_line)(struct x11sh *v, int x1, int y1, int x2, int y2);
    int (*server_add_char)(struct x11sh *v, int font, int character,
                           int offset, int baseline,
                           int width, int height, char *data);
    int (*server_draw_text)(struct x11sh *v, int font,
                            int flags, int mixmode, int clip_left, int clip_top,
                            int clip_right, int clip_bottom,
                            int box_left, int box_top,
                            int box_right, int box_bottom,
                            int x, int y, char *data, int data_len);
    int (*client_monitor_resize)(struct x11sh *v, int width, int height,
                                 int num_monitors,
                                 const struct monitor_info *monitors);
    int (*server_monitor_resize_done)(struct x11sh *v);
    int (*server_get_channel_count)(struct x11sh *v);
    int (*server_query_channel)(struct x11sh *v, int index,
                                char *channel_name, int *channel_flags);
    int (*server_get_channel_id)(struct x11sh *v, const char *name);
    int (*server_send_to_channel)(struct x11sh *v, int channel_id,
                                  char *data, int data_len,
                                  int total_data_len, int flags);
    int (*server_bell_trigger)(struct x11sh *v);
    int (*server_chansrv_in_use)(struct x11sh *v);                    /* 28 */
    int (*server_create_os_surface)(struct x11sh *v, int rdpindex,
                                    int width, int height);
    int (*server_switch_os_surface)(struct x11sh *v, int rdpindex);
    int (*server_delete_os_surface)(struct x11sh *v, int rdpindex);
    int (*server_paint_rect_os)(struct x11sh *v, int x, int y,
                                int cx, int cy,
                                int rdpindex, int srcx, int srcy);
    int (*server_set_hints)(struct x11sh *v, int hints, int mask);
    int (*server_window_new_update)(struct x11sh *v, int window_id,
                                    void *window_state, int flags);
    int (*server_window_delete)(struct x11sh *v, int window_id);
    int (*server_window_icon)(struct x11sh *v,
                              int window_id, int cache_entry, int cache_id,
                              void *icon_info, int flags);
    int (*server_window_cached_icon)(struct x11sh *v, int window_id,
                                     int cache_entry, int cache_id, int flags);
    int (*server_notify_new_update)(struct x11sh *v, int window_id,
                                    int notify_id, void *notify_state,
                                    int flags);
    int (*server_notify_delete)(struct x11sh *v, int window_id,
                                int notify_id);
    int (*server_monitored_desktop)(struct x11sh *v, void *mdo, int flags);
    int (*server_set_cursor_ex)(struct x11sh *v, int x, int y,
                                char *data, char *mask, int bpp);
    int (*server_add_char_alpha)(struct x11sh *v, int font, int character,
                                 int offset, int baseline,
                                 int width, int height, char *data);
    int (*server_create_os_surface_bpp)(struct x11sh *v, int rdpindex,
                                        int width, int height, int bpp);
    int (*server_paint_rect_bpp)(struct x11sh *v, int x, int y,
                                 int cx, int cy, char *data,
                                 int width, int height,
                                 int srcx, int srcy, int bpp);
    int (*server_composite)(struct x11sh *v, int srcidx, int srcformat,
                            int srcwidth, int srcrepeat, int *srctransform,
                            int mskflags, int mskidx, int mskformat,
                            int mskwidth, int mskrepeat, int op,
                            int srcx, int srcy, int mskx, int msky,
                            int dstx, int dsty, int width, int height,
                            int dstformat);                          /* 45 */
    /* THIS is the GFX-aware paint we actually need for H.264 sessions    */
    int (*server_paint_rects)(struct x11sh *v,
                              int num_drects, short *drects,
                              int num_crects, short *crects,
                              char *data, int width, int height,
                              int flags, int frame_id);              /* 46 */
    int (*server_session_info)(struct x11sh *v, const char *data,
                               int data_bytes);
    int (*server_set_pointer_large)(struct x11sh *v, int x, int y,
                                    char *data, char *mask, int bpp,
                                    int width, int height);
    int (*server_paint_rects_ex)(struct x11sh *v,
                                 int num_drects, short *drects,
                                 int num_crects, short *crects,
                                 char *data, int left, int top,
                                 int width, int height,
                                 int flags, int frame_id,
                                 void *shmem_ptr, int shmem_bytes); /* 49 */
    int (*server_egfx_cmd)(struct x11sh *v,
                           char *cmd, int cmd_bytes,
                           char *data, int data_bytes);
    tintptr server_dumby[100 - 50];
    /* common */
    tintptr handle;
    tintptr wm;
    tintptr painter;
    struct source_info *si;
    /* mod data — anything from here on is private to this module. xrdp     */
    /* never reads past handle/wm/painter/si, so layout is ours.            */
    char display_name[64];
    Display *dpy;
    int screen;
    Window root;
    int width;        /* X server :0 screen size                          */
    int height;
    int surf_width;   /* RDP client surface size (often larger)            */
    int surf_height;
    int depth;
    int bpp;
    /* MIT-SHM image of the full root window */
    XShmSegmentInfo shm;
    XImage *img;
    int shm_attached;
    /* damage */
    Damage damage;
    int damage_event_base;
    int damage_error_base;
    int xtest_present;
    /* connection params (set via mod_set_param before mod_connect)        */
    char ip[256];
    char port[256];
    char username[256];
    char password[256];
    /* coalescing */
    int dirty_x1, dirty_y1, dirty_x2, dirty_y2;
    int has_dirty;
    int needs_initial_paint;
    long long last_paint_us;
    unsigned int frame_id_counter;
    unsigned int last_acked_frame_id;
    /* RGB scratch row buffer (used to swizzle BGRA→needed) */
    char *row_buf;
    int row_buf_size;
    /* Full-screen NV12 buffer for GFX H.264 path */
    unsigned char *nv12_buf;
    int nv12_buf_size;
    /* XRandr state for native resize (no scaling when :0 == surface) */
    int randr_present;
    int randr_event_base;
    int randr_error_base;
};

#endif /* X11SHADOW_H */

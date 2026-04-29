/* Encoder debug overlay — draws live profiler stats into the NV12 frame.   */
/* Toggle with SIGUSR2 to xrdp process. Independent of profiler logging.    */
#ifndef _XRDP_ENCODER_OVERLAY_H
#define _XRDP_ENCODER_OVERLAY_H

int  xrdp_overlay_enabled(void);
void xrdp_overlay_toggle(void);

/* Update the live (per-frame) stats. Cheap, no qsort, called from the      */
/* encoder thread on every encoded frame.                                   */
void xrdp_overlay_update_stats(long long encode_us, long long ack_us,
                               long long inter_us, int in_flight,
                               int out_bytes);

/* Geometry telemetry. Each setter is single-writer; readers (the overlay
 * draw call) tolerate slightly stale values, no locking needed. */
void xrdp_overlay_set_source_size(int w, int h);    /* :0 X server size   */
void xrdp_overlay_set_encoder_size(int w, int h);   /* H.264 i_width/i_h  */
void xrdp_overlay_set_pointer(int x, int y);        /* in :0 source space */

/* Draw current stats text onto the Y plane of an NV12 buffer at the top    */
/* left. Width is the Y-plane stride (image width in pixels). Returns the   */
/* bounding rect via rx/ry/rw/rh so the caller can mark it dirty.           */
void xrdp_overlay_draw_nv12(unsigned char *y_plane, int width, int height,
                            int *rx, int *ry, int *rw, int *rh);

#endif

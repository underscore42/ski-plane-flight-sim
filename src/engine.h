/* engine.h - flat-shaded polygon engine for the NGPC (Studio So Not Kansai)
 *
 * Shared by Bush Pilot and Tamaki Drive ("in the long tradition of PSX
 * racing games that all use the same engine").
 *
 * The screen is a 160 x 80 viewport made of 200 tiles in tile RAM, drawn as
 * a 2bpp framebuffer.  Two banks: one is shown while the other is drawn,
 * swapped by rewriting the scroll-plane map in V-blank.  Rows 10-18 of the
 * map are free for the game's HUD.
 *
 * A second target can be a block of sprite tiles: draw one model (the
 * player's plane or car) into it and it overlays the scene with its own
 * sprite palette and a see-through colour 0.
 *
 * Fixed point: angles are u16 (65536 = 360 deg), matrices and directions
 * Q14, camera-space coordinates s16 world units, screen coordinates in
 * quarter pixels.
 */
#ifndef ENGINE_H
#define ENGINE_H
#include "ngpc.h"
#ifndef COST
#define COST(n)                /* PC sim: clock estimate; nothing on hardware */
#endif

#define VP_W   160
#define VP_H   80
#define VP_TW  20
#define VP_TH  10
#define NEAR_Z 16
#define MAXV   12        /* vertices in a polygon after clipping */

typedef struct { s16 x, y, z; s16 sx, sy; } VX;

/* camera: world position and world->camera matrix (rows right, up, forward) */
extern s32 cam_x, cam_z;
extern s16 cam_y;
extern s16 cm[9];
extern u8  eng_hz;            /* screen row of the optical centre */
extern u8  eng_f;             /* focal length, pixels (KT table is built for it) */

/* per-frame counters, for the FPS/CPU readout and the PC sim */
extern u16 st_poly, st_span;
extern u8  eng_sort;
extern u8  eng_mode;          /* 0 FILL, 1 WIRE, 2 EDGE, 3 XFRM: profiling, see engine.c */          /* 1: eng_model depth-sorts its faces (non-convex models) */
extern u8  box_c0, box_c1, box_r0, box_r1;   /* cells shown with palette + 4; box_c0 = 255 for none */

s16  isin(u16 a);
s16  icos(u16 a);
s32  sar32(s32 v, u8 n);
s32  mul(s16 a, s16 b);                     /* 16 x 16 -> 32, signed */
u16  iatan2(s32 dx, s32 dz);                /* bearing of (dx, dz), 0 = +z */
u32  idist(s32 dx, s32 dz);                 /* approx length */

void eng_init(u16 tile_a, u16 tile_b, const u8 *row_pal, const u16 *tile_tab);
void eng_begin(void);
u8   eng_back(void);                        /* which bank is being drawn (0/1) */
void eng_target_sprite(u16 tile0, u8 tw, u8 th, s16 x, s16 y);  /* draw into sprite tiles; x,y = block on screen */
void eng_target_main(void);
void eng_clear_target(void);                       /* point drawing at the back bank */
void eng_clear(void);                       /* back bank to colour 0 */
void eng_sky_ground(u8 sky, u8 ground);     /* horizon fill from cm[] (rolls) */
void eng_present(void);                     /* call in V-blank: show the back bank */

void eng_xform(VX *v, s32 wx, s16 wy, s32 wz);   /* world -> camera -> screen */
void eng_project(VX *v);
u8   eng_poly(VX **p, u8 n, u8 col, u8 cull);    /* returns 1 if drawn */
void eng_span(u8 y, s16 x0, s16 x1, u8 col);

/* models: vertices/faces from the game's data.  rot is model->world (Q14,
   columns right, up, forward); colour >= 4 maps through cmap[col - 4] */
typedef struct { s16 x, y, z; } EMV;
typedef struct { u8 col; u8 n; u8 v[4]; } EMF;
void eng_model(const EMV *v, u8 nv, const EMF *f, u8 nf,
               s32 wx, s16 wy, s32 wz, const s16 *rot, const u8 *cmap);
void rot_yaw(s16 *r, u16 yaw);
void mat_mul(s16 *out, const s16 *a, const s16 *b);   /* out = a * b */
void eng_model_cells(u8 nv, u8 *c0, u8 *r0, u8 *c1, u8 *r1);
s16  eng_camz(s32 wx, s16 wy, s32 wz);               /* camera-space z only */

#endif

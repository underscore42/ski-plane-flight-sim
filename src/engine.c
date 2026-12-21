/* engine.c - flat-shaded polygon engine (Studio So Not Kansai)
 *
 * Pipeline: world -> camera (3x3 Q14 matrix) -> clip at NEAR_Z ->
 * perspective via a reciprocal table (no division) -> edge walk into
 * per-row left/right limits -> packed-2bpp span fill straight into the
 * back bank of tile RAM.  Painter's order is the caller's job.
 *
 * cc900 rules kept: C89, no signed / or %, signed shifts via sar32(),
 * signed 32-bit products via Multiply32bit (mul()), u8 maths widened
 * before it can go negative.
 */
#include "ngpc.h"
#include "library.h"
#include "engine.h"
#include "eng_tab.h"

#define TRAM      ((u16 *)0xA000)
#define MAP1      ((u16 *)0x9000)

s32 cam_x, cam_z;
s16 cam_y;
s16 cm[9];
u8  eng_hz;                           /* set by the game before eng_init() */
u8  eng_f;
u16 st_poly, st_span;
u8  box_c0, box_c1, box_r0, box_r1;   /* box_c0 = 255 (none) in eng_init() */   /* cells shown with palette + 4 */

static u16 tile_base[2];
static u8  back;
static u16 *fb;                       /* back bank, tile 0 word 0 */
static u16 *tg;                       /* current target */
static u8  tg_tw, tg_w, tg_h;
static s16 tg_ox, tg_oy;             /* target origin on screen, quarter pixels */
static const u8 *rpal;
static s32 xl[VP_H], xr[VP_H];
static VX clipv[MAXV];
static VX *cp[MAXV];

static const u16 LM[8] = { 0xFFFF, 0x3FFF, 0x0FFF, 0x03FF, 0x00FF, 0x003F, 0x000F, 0x0003 };
static const u16 RM[8] = { 0xC000, 0xF000, 0xFC00, 0xFF00, 0xFFC0, 0xFFF0, 0xFFFC, 0xFFFF };
static const u16 CW[4] = { 0x0000, 0x5555, 0xAAAA, 0xFFFF };

/* ---- maths ------------------------------------------------------------ */
s16 isin(u16 a) { return SIN[a >> 6]; }
s16 icos(u16 a) { return SIN[(u16)(a + 16384U) >> 6]; }

s32 sar32(s32 v, u8 n) {
    u32 m;
    COST(60);
    if (v >= 0) { m = (u32)v; return (s32)(m >> n); }
    m = (u32)(0 - v);
    return (s32)(0 - (s32)(m >> n));
}

s32 mul(s16 a, s16 b) { return Multiply32bit((s32)a, (s32)b); }

static s32 absl(s32 v) { if (v < 0) return 0 - v; return v; }

u32 idist(s32 dx, s32 dz) {
    u32 a, b;
    a = (u32)absl(dx); b = (u32)absl(dz);
    if (a < b) { u32 t; t = a; a = b; b = t; }
    return a + (b >> 1) - (b >> 3);          /* within ~3% */
}

/* bearing of (dx, dz): 0 = +z, clockwise towards +x */
u16 iatan2(s32 dx, s32 dz) {
    u32 ax, az, r;
    u16 a;
    ax = (u32)absl(dx); az = (u32)absl(dz);
    if (ax == 0 && az == 0) return 0;
    while (ax > 0xFFFFUL || az > 0xFFFFUL) { ax >>= 1; az >>= 1; }
    if (ax <= az) { r = (ax << 8) / az; a = ATN[(u16)r]; }
    else { r = (az << 8) / ax; a = (u16)(16384U - ATN[(u16)r]); }
    /* a is the angle from +z towards +x in the first quadrant */
    if (dz < 0) a = (u16)(32768U - a);
    if (dx < 0) a = (u16)(0 - a);
    return a;
}

void rot_yaw(s16 *r, u16 yaw) {
    s16 c, s;
    c = icos(yaw); s = isin(yaw);
    r[0] = c;  r[1] = 0;     r[2] = s;
    r[3] = 0;  r[4] = 16384; r[5] = 0;
    r[6] = (s16)(0 - s); r[7] = 0; r[8] = c;
}

void mat_mul(s16 *o, const s16 *a, const s16 *b) {
    u8 i, j;
    for (i = 0; i < 3; i++)
        for (j = 0; j < 3; j++)
            o[i * 3 + j] = (s16)sar32(mul(a[i * 3], b[j]) + mul(a[i * 3 + 1], b[3 + j]) + mul(a[i * 3 + 2], b[6 + j]), 14);
}

/* ---- banks -------------------------------------------------------------- */
/* draw mode, for profiling (cycled in flight with B + Option):
   0 FILL  everything, as normal
   1 WIRE  polygon outlines only: edges walked, 2 pixels a row plus top and bottom rows
   2 EDGE  edges walked, nothing written
   3 XFRM  transform, project, clip and cull only: no edge walk, no pixels */
u8 eng_mode;

void eng_init(u16 tile_a, u16 tile_b, const u8 *row_pal, const u16 *unused) {
    (void)unused;
    box_c0 = 255;
    eng_mode = 0;
    tile_base[0] = tile_a; tile_base[1] = tile_b;
    rpal = row_pal;
    back = 1;
    fb = TRAM + (u16)(tile_base[back] << 3);
    eng_clear();
    back = 0;
    fb = TRAM + (u16)(tile_base[back] << 3);
    eng_clear();
    eng_present();
}

void eng_target_main(void) {
    tg = fb; tg_tw = VP_TW; tg_w = VP_W; tg_h = VP_H; tg_ox = 0; tg_oy = 0;
}

u8 eng_back(void) { return back; }

void eng_begin(void) {
    fb = TRAM + (u16)(tile_base[back] << 3);
    st_poly = 0; st_span = 0;
    eng_target_main();
}

void eng_target_sprite(u16 tile0, u8 tw, u8 th, s16 x, s16 y) {
    tg = TRAM + (u16)(tile0 << 3);
    tg_tw = tw; tg_w = (u8)(tw << 3); tg_h = (u8)(th << 3);
    tg_ox = (s16)(x * 4); tg_oy = (s16)(y * 4);
}

void eng_clear_target(void) {
    u32 *p;
    u16 n;
    p = (u32 *)tg;
    n = (u16)((u16)tg_tw * (u16)(tg_h >> 3) * 4);
    while (n--) *p++ = 0;
}

void eng_clear(void) {
    u32 *p;
    u16 n;
    p = (u32 *)fb;
    for (n = 0; n < VP_TW * VP_TH * 4; n++) *p++ = 0;
}


void eng_present(void) {
    u16 *m;
    u16 t, e;
    u8 r, c;
    COST(220 * 35);
    t = tile_base[back];
    for (r = 0; r < VP_TH; r++) {
        m = MAP1 + (u16)r * 32;
        e = (u16)(t | ((u16)rpal[r] << 9));
        for (c = 0; c < VP_TW; c++) {
            if (r >= box_r0 && r <= box_r1 && c >= box_c0 && c <= box_c1) *m++ = (u16)(e + (4 << 9));
            else *m++ = e;
            e++;
        }
        t = (u16)(t + VP_TW);
    }
    back = (u8)(back ^ 1);
}

/* ---- spans -------------------------------------------------------------- */
void eng_span(u8 y, s16 x0, s16 x1, u8 col) {
    u16 *p;
    u16 cw, m;
    u8 c0, c1, c;
    if (x0 < 0) x0 = 0;
    if (x1 > (s16)tg_w - 1) x1 = (s16)(tg_w - 1);
    if (x0 > x1) return;
    st_span++;
    COST(240 + 30 * ((x1 >> 3) - (x0 >> 3)));
    cw = CW[col];
    c0 = (u8)((u8)x0 >> 3); c1 = (u8)((u8)x1 >> 3);
    p = tg + (u16)((u16)(y >> 3) * (u16)tg_tw * 8U) + (y & 7) + ((u16)c0 << 3);
    if (c0 == c1) {
        m = (u16)(LM[x0 & 7] & RM[x1 & 7]);
        *p = (u16)((*p & (u16)~m) | (cw & m));
        return;
    }
    m = LM[x0 & 7];
    *p = (u16)((*p & (u16)~m) | (cw & m));
    p += 8;
    for (c = (u8)(c0 + 1); c < c1; c++) { *p = cw; p += 8; }
    m = RM[x1 & 7];
    *p = (u16)((*p & (u16)~m) | (cw & m));
}

/* sky above the horizon, ground below, from the camera's world-up row:
   a pixel at (X, Y') = (x - 80, hz - y) looks along world-y
   cm[1]*X + cm[4]*Y' + cm[7]*F ; below 0 is ground */
void eng_sky_ground(u8 sky, u8 ground) {
    s32 a, b, v0, v1, xs;
    s16 yy;
    u8 y;
    a = cm[1];
    for (y = 0; y < VP_H; y++) {
        COST(220);
        yy = (s16)((s16)eng_hz - (s16)y);
        b = mul(cm[4], yy) + mul(cm[7], (s16)eng_f);
        v0 = b - a * 80L;                     /* X = -80 */
        v1 = b + a * 79L;                     /* X = 79 */
        if (v0 >= 0 && v1 >= 0) { eng_span(y, 0, VP_W - 1, sky); continue; }
        if (v0 < 0 && v1 < 0) { eng_span(y, 0, VP_W - 1, ground); continue; }
        /* split: X* = -b / a */
        if (a > 0) xs = (s32)((u32)absl(b) / (u32)a); else xs = (s32)((u32)absl(b) / (u32)(0 - a));
        if ((b < 0) != (a < 0)) xs = 0 - xs;
        xs = 0 - xs;
        xs += 80;
        if (xs < 0) xs = 0;
        if (xs > VP_W) xs = VP_W;
        if (v0 < 0) {   /* ground on the left */
            eng_span(y, 0, (s16)(xs - 1), ground);
            eng_span(y, (s16)xs, VP_W - 1, sky);
        } else {
            eng_span(y, 0, (s16)(xs - 1), sky);
            eng_span(y, (s16)xs, VP_W - 1, ground);
        }
    }
}

/* ---- transform and projection ------------------------------------------- */
void eng_project(VX *v) {
    u16 z, k;
    u8 s;
    s32 t;
    if (v->z < NEAR_Z) return;
    COST(160);
    z = (u16)v->z; s = 0;
    while (z >= 256) { z >>= 1; s++; }
    k = KT[z];
    t = sar32(mul(v->x, (s16)k), (u8)(10 + s));
    t += (s32)VP_W * 2 - tg_ox;
    if (t > 30000) t = 30000;
    if (t < -30000) t = -30000;
    v->sx = (s16)t;
    t = sar32(mul(v->y, (s16)k), (u8)(10 + s));
    t = (s32)eng_hz * 4 - t - tg_oy;
    if (t > 30000) t = 30000;
    if (t < -30000) t = -30000;
    v->sy = (s16)t;
}

void eng_xform(VX *v, s32 wx, s16 wy, s32 wz) {
    s16 dx, dy, dz;
    dx = (s16)(wx - cam_x); dy = (s16)(wy - cam_y); dz = (s16)(wz - cam_z);
    v->x = (s16)sar32(mul(cm[0], dx) + mul(cm[1], dy) + mul(cm[2], dz), 14);
    v->y = (s16)sar32(mul(cm[3], dx) + mul(cm[4], dy) + mul(cm[5], dz), 14);
    v->z = (s16)sar32(mul(cm[6], dx) + mul(cm[7], dy) + mul(cm[8], dz), 14);
    eng_project(v);
}

s16 eng_camz(s32 wx, s16 wy, s32 wz) {
    s16 dx, dy, dz;
    dx = (s16)(wx - cam_x); dy = (s16)(wy - cam_y); dz = (s16)(wz - cam_z);
    return (s16)sar32(mul(cm[6], dx) + mul(cm[7], dy) + mul(cm[8], dz), 14);
}

/* ---- polygons ------------------------------------------------------------ */
/* ceil(v/4), floor(v/4) for signed v without signed shifts */
static s16 ceil4(s32 v) { return (s16)((s32)((u32)(v + 0x40000L + 3) >> 2) - 0x10000L); }
static s16 floor4(s32 v) { return (s16)((s32)((u32)(v + 0x40000L) >> 2) - 0x10000L); }

static void edge(const VX *a, const VX *b, s16 r0, s16 r1) {
    const VX *t;
    s32 dx, slope, x;
    u16 dy;
    s16 rs, re, r;
    if (a->sy == b->sy) return;
    if (a->sy > b->sy) { t = a; a = b; b = t; }
    /* rows whose centre (r*4+2) is in [a->sy, b->sy) */
    rs = ceil4((s32)a->sy - 2);
    re = floor4((s32)b->sy - 3);
    if (rs < r0) rs = r0;
    if (re > r1) re = r1;
    if (rs > re) return;
    COST(450 + 70 * (re - rs + 1));
    dy = (u16)(b->sy - a->sy);
    dx = (s32)b->sx - (s32)a->sx;
    if (dx >= 0) slope = (s32)(((u32)dx << 8) / dy);
    else slope = 0 - (s32)(((u32)(0 - dx) << 8) / dy);
    x = (s32)a->sx * 256L + Multiply32bit(slope, (s32)(rs * 4 + 2 - a->sy));
    slope = slope * 4L;
    for (r = rs; r <= re; r++) {
        if (x < xl[r]) xl[r] = x;
        if (x > xr[r]) xr[r] = x;
        x += slope;
    }
}

#define XB 0x4000000L     /* bias so the pixel conversion stays unsigned */

u8 eng_poly(VX **p, u8 n, u8 col, u8 cull) {
    VX **v;
    u8 i, j, m, behind;
    s16 ymin, ymax, r0, r1, r;
    s32 ar;
    s16 c0, c1;
    behind = 0;
    for (i = 0; i < n; i++) if (p[i]->z < NEAR_Z) behind++;
    if (behind == n) return 0;
    v = p; m = n;
    if (behind) {
        /* clip against z = NEAR_Z */
        m = 0;
        for (i = 0; i < n; i++) {
            VX *a, *b;
            u8 ain, bin;
            a = p[i];
            if ((u8)(i + 1) == n) b = p[0]; else b = p[i + 1];
            ain = (u8)(a->z >= NEAR_Z); bin = (u8)(b->z >= NEAR_Z);
            if (ain) cp[m++] = a;
            if (ain != bin && m < MAXV) {
                u16 num, den, t;
                VX *c;
                c = &clipv[m];
                if (ain) { num = (u16)(a->z - NEAR_Z); den = (u16)(a->z - b->z); }
                else     { num = (u16)(NEAR_Z - a->z); den = (u16)(b->z - a->z); }
                COST(400);
                t = (u16)(((u32)num << 14) / den);
                c->x = (s16)(a->x + (s16)sar32(mul((s16)(b->x - a->x), (s16)t), 14));
                c->y = (s16)(a->y + (s16)sar32(mul((s16)(b->y - a->y), (s16)t), 14));
                c->z = NEAR_Z;
                eng_project(c);
                cp[m++] = c;
            }
        }
        if (m < 3) return 0;
        v = cp;
    }
    /* off-screen and facing tests (pixels, to keep the products in range) */
    ymin = v[0]->sy; ymax = ymin;
    c0 = v[0]->sx; c1 = c0;
    for (i = 1; i < m; i++) {
        if (v[i]->sy < ymin) ymin = v[i]->sy;
        if (v[i]->sy > ymax) ymax = v[i]->sy;
        if (v[i]->sx < c0) c0 = v[i]->sx;
        if (v[i]->sx > c1) c1 = v[i]->sx;
    }
    if (ymax < 0 || ymin >= (s16)tg_h * 4 || c1 < 0 || c0 >= (s16)tg_w * 4) return 0;
    if (cull) {
        s16 x0, y0, x1, y1, x2, y2;
        x0 = (s16)(v[0]->sx >> 2); y0 = (s16)(v[0]->sy >> 2);
        x1 = (s16)(v[1]->sx >> 2); y1 = (s16)(v[1]->sy >> 2);
        x2 = (s16)(v[2]->sx >> 2); y2 = (s16)(v[2]->sy >> 2);
        ar = mul((s16)(x1 - x0), (s16)(y2 - y0)) - mul((s16)(y1 - y0), (s16)(x2 - x0));
        if (ar == 0 && m > 3) {
            x2 = (s16)(v[3]->sx >> 2); y2 = (s16)(v[3]->sy >> 2);
            ar = mul((s16)(x1 - x0), (s16)(y2 - y0)) - mul((s16)(y1 - y0), (s16)(x2 - x0));
        }
        if (ar <= 0) return 0;
    }
    if (eng_mode == 3) { st_poly++; return 1; }
    r0 = ceil4((s32)ymin - 2);
    if (r0 < 0) r0 = 0;
    r1 = floor4((s32)ymax - 3);
    if (r1 > (s16)tg_h - 1) r1 = (s16)(tg_h - 1);
    if (r0 > r1) return 0;
    for (r = r0; r <= r1; r++) { xl[r] = 0x7FFFFFFFL; xr[r] = -0x7FFFFFFFL; }
    for (i = 0; i < m; i++) {
        j = (u8)(i + 1); if (j == m) j = 0;
        edge(v[i], v[j], r0, r1);
    }
    st_poly++;
    COST(500 + 120 * m + 60 * (r1 - r0 + 1));
    for (r = r0; r <= r1; r++) {
        s32 a, b;
        if (xl[r] > xr[r]) continue;
        a = xl[r]; b = xr[r];
        if (a < -0x3000000L) a = -0x3000000L;
        if (b > 0x3000000L) b = 0x3000000L;
        /* first column with centre >= a, last with centre < b (centre = c*4+2 qpx) */
        c0 = (s16)((s32)((u32)(a - 512 + XB + 1023) >> 10) - (XB >> 10));
        c1 = (s16)((s32)((u32)(b - 512 + XB + 1023) >> 10) - (XB >> 10) - 1);
        if (c0 > c1) continue;
        if (eng_mode == 0 || (eng_mode == 1 && (r == r0 || r == r1))) eng_span((u8)r, c0, c1, col);
        else if (eng_mode == 1) {
            eng_span((u8)r, c0, c0, col);
            if (c1 != c0) eng_span((u8)r, c1, c1, col);
        }
    }
    return 1;
}

/* ---- models ---------------------------------------------------------------- */
static VX mv[104];
static VX *fp[4];
static u8 fo[64];
static s16 fz[64];
u8 eng_sort;

void eng_model(const EMV *vt, u8 nv, const EMF *f, u8 nf,
               s32 wx, s16 wy, s32 wz, const s16 *rot, const u8 *cmap) {
    s16 c[9], dx, dy, dz;
    s16 ox, oy, oz;
    u8 i, k, col;
    VX *q;
    dx = (s16)(wx - cam_x); dy = (s16)(wy - cam_y); dz = (s16)(wz - cam_z);
    oz = (s16)sar32(mul(cm[6], dx) + mul(cm[7], dy) + mul(cm[8], dz), 14);
    if (oz < -600) return;
    ox = (s16)sar32(mul(cm[0], dx) + mul(cm[1], dy) + mul(cm[2], dz), 14);
    oy = (s16)sar32(mul(cm[3], dx) + mul(cm[4], dy) + mul(cm[5], dz), 14);
    /* rough frustum: well outside the sides or above/below */
    if (ox > oz + oz + 900 || ox < (s16)(0 - oz - oz - 900)) return;
    if (rot) mat_mul(c, cm, rot);
    else { for (i = 0; i < 9; i++) c[i] = cm[i]; }
    if (nv > 104) nv = 104;
    for (i = 0; i < nv; i++) {
        q = &mv[i];
        q->x = (s16)(ox + (s16)sar32(mul(c[0], vt[i].x) + mul(c[1], vt[i].y) + mul(c[2], vt[i].z), 14));
        q->y = (s16)(oy + (s16)sar32(mul(c[3], vt[i].x) + mul(c[4], vt[i].y) + mul(c[5], vt[i].z), 14));
        q->z = (s16)(oz + (s16)sar32(mul(c[6], vt[i].x) + mul(c[7], vt[i].y) + mul(c[8], vt[i].z), 14));
        eng_project(q);
    }
    if (eng_sort && nf <= 64) {
        /* farthest face first (sum of vertex z), insertion sort */
        u8 n, j, t;
        s16 zs, zt;
        n = 0;
        for (i = 0; i < nf; i++) {
            zs = 0;
            for (k = 0; k < f[i].n; k++) zs = (s16)(zs + (mv[f[i].v[k]].z >> 2));
            if (f[i].n == 3) zs = (s16)(zs + (zs >> 2) + (zs >> 4) + (zs >> 6));     /* ~ x4/3 */
            j = n;
            while (j > 0 && fz[j - 1] < zs) { fo[j] = fo[j - 1]; fz[j] = fz[j - 1]; j--; }
            fo[j] = i; fz[j] = zs; n++;
        }
        for (j = 0; j < n; j++) {
            t = fo[j];
            for (k = 0; k < f[t].n; k++) fp[k] = &mv[f[t].v[k]];
            col = f[t].col;
            if (col >= 4) { if (cmap) col = cmap[col - 4]; else col = 3; }
            eng_poly(fp, f[t].n, col, 1);
        }
        (void)zt;
        return;
    }
    for (i = 0; i < nf; i++) {
        for (k = 0; k < f[i].n; k++) fp[k] = &mv[f[i].v[k]];
        col = f[i].col;
        if (col >= 4) { if (cmap) col = cmap[col - 4]; else col = 3; }
        eng_poly(fp, f[i].n, col, 1);
    }
}

/* screen cells covered by the last model drawn (for a palette box) */
void eng_model_cells(u8 nv, u8 *c0, u8 *r0, u8 *c1, u8 *r1) {
    s16 x0, x1, y0, y1;
    u8 i, any;
    x0 = 32767; y0 = 32767; x1 = -32767; y1 = -32767; any = 0;
    for (i = 0; i < nv && i < 104; i++) {
        if (mv[i].z < NEAR_Z) continue;
        any = 1;
        if (mv[i].sx < x0) x0 = mv[i].sx;
        if (mv[i].sx > x1) x1 = mv[i].sx;
        if (mv[i].sy < y0) y0 = mv[i].sy;
        if (mv[i].sy > y1) y1 = mv[i].sy;
    }
    if (!any || x1 < 0 || y1 < 0 || x0 >= VP_W * 4 || y0 >= VP_H * 4) { *c0 = 255; return; }
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > VP_W * 4 - 1) x1 = VP_W * 4 - 1;
    if (y1 > VP_H * 4 - 1) y1 = VP_H * 4 - 1;
    *c0 = (u8)((u16)x0 >> 5); *c1 = (u8)((u16)x1 >> 5);
    *r0 = (u8)((u16)y0 >> 5); *r1 = (u8)((u16)y1 >> 5);
}

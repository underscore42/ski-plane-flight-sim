/* main.c - SKI PLANE for the Neo Geo Pocket Color (Studio So Not Kansai)
 *
 * A polygon flight demo: a red-and-white ski plane out of a valley
 * aerodrome under Aoraki/Mount Cook (look and feel, not survey data).
 * Take off, land uphill on the Tasman Glacier, take off downhill, round
 * the summit, land back at the aerodrome.
 *
 * Controls: A throttle up, B throttle down (and brakes on the ground),
 *           Left/Right roll (steer on the ground), Down pull up, Up push
 *           down, Option chase/cockpit view.
 *
 * Engine: engine.c (shared with Tamaki Drive).  Terrain is drawn as a
 * coarse 1 km grid out to ~5 km, then the 512 m grid near the plane, both
 * farthest-cell first from a baked order table, objects after their cell.
 */

#define CARTHDR_IMPL
#include "carthdr.h"
#include "ngpc.h"
#include "library.h"
#include "fly_data.h"
#include "engine.h"
#include "sound.h"

#define TRAM      ((u16 *)0xA000)
#define MAP1      ((u16 *)0x9000)
#define MAP2      ((u16 *)0x9800)
#define PAL1      ((u16 *)0x8280)
#define PAL2      ((u16 *)0x8300)
#define R_BGPAL   (*(u16 *)0x83E0)
#define R_BGCTL   (*(volatile u8 *)0x8118)

#define UI_BASE   1
#define FB_A      64           /* 200 tiles */
#define FB_B      264          /* 200 tiles */
#define SPR_A     464          /* 24 tiles: the plane, 6 x 4 sprites */
#define SPR_B     488
#define SPR_TW    6
#define SPR_TH    4
#define SPR_RAM   ((u8 *)0x8800)
#define SPR_COL   ((u8 *)0x8C00)
#define SPR_PAL   ((u16 *)0x8200)
#define PAL_HUD   8
#define PAL_HUDY  9

#define RF        4            /* fine radius, cells */
#define RCO       5            /* coarse radius, coarse cells */
#define WF        (2 * RF + 2)
#define WC        (2 * RCO + 2)
#define GEAR      9            /* skis below the centre, units */
#define STALL     5600         /* Q12 units/frame, ~21 m/s */
#define ROTATE    6400
#define TOP_THR   64

/* ---- state ---------------------------------------------------------------- */
static s32 px, py, pz;               /* Q12 units */
static s16 ax[3], ay[3], az[3];       /* plane right, up, forward (world, Q14) */
static s16 cf[3], cu[3], cr[3];       /* chase camera axes */
static u16 sp;                        /* Q12 units/frame along forward */
static s16 sink;                      /* extra vertical, Q12/frame */
static u8  thr, ground, view, crashed, stage, done_flag, title, refuel_t;
static u16 crash_t, msg_t, stop_t;
static u32 flight_fr, best_fr;
static const char * const DRAW_NAME[4] = { "FILL", "WIRE", "EDGE", "XFRM" };
static u8  fps, frames, vb_acc;
static u16 last_touch;               /* fpm at the last touchdown */
static u16 fuel;                     /* 0..FUEL_FULL */
static u8  pivot_t;                  /* frames of automatic pivot left */
static u16 gnd_hd;                   /* heading while on the ground (kept, not re-derived) */
#define FUEL_FULL 60000U

static const u8 row_pal[VP_TH] = { 0, 0, 1, 1, 2, 2, 3, 3, 3, 3 };
static u8 sbank, spr_on, spr_show;
static s16 spr_x, spr_y;
static u8 char_tile[64];

/* baked traversal orders: offsets sorted farthest first */
static s8 ford[(2 * RF + 1) * (2 * RF + 1)][2];
static u8 nford;
static s8 cord[(2 * RCO + 1) * (2 * RCO + 1)][2];
static u8 ncord;

static VX fv[WF * WF];
static u8 fstamp[WF * WF];
static VX cvx[WC * WC];
static u8 cstamp[WC * WC];
static u8 stamp;

/* ---- helpers ---------------------------------------------------------------- */
static s16 absv(s16 v) { if (v < 0) return (s16)(0 - v); return v; }
static u8 strlen_u(const char *t) { u8 n; n = 0; while (t[n]) n++; return n; }

static s16 ground_h(s32 x, s32 z) {
    u16 cx, cz, fx, fz, k;
    s16 h00, h10, h01, h11;
    s32 h;
    if (x < 0 || z < 0 || x >= (s32)NC * CELL || z >= (s32)NC * CELL) return 0;
    cx = (u16)((u32)x >> CELL_SH); cz = (u16)((u32)z >> CELL_SH);
    fx = (u16)((u16)x & (CELL - 1)); fz = (u16)((u16)z & (CELL - 1));
    k = (u16)(cz * (NC + 1) + cx);
    h00 = HMAP[k]; h10 = HMAP[k + 1]; h01 = HMAP[k + NC + 1]; h11 = HMAP[k + NC + 2];
    if (fx > fz) h = (s32)h00 + sar32(mul((s16)(h10 - h00), (s16)fx) + mul((s16)(h11 - h10), (s16)fz), CELL_SH);
    else h = (s32)h00 + sar32(mul((s16)(h11 - h01), (s16)fx) + mul((s16)(h01 - h00), (s16)fz), CELL_SH);
    return (s16)h;
}

/* is (x, z) inside site s's rectangle (with a margin)? */
static u8 in_site(u8 s, s32 x, s32 z) {
    s16 dx, dz, lx, lz, c, n;
    const SITE *S;
    S = &sites[s];
    if (x < (s32)S->x - 4000 || x > (s32)S->x + 4000 || z < (s32)S->z - 4000 || z > (s32)S->z + 4000) return 0;
    dx = (s16)(x - (s32)S->x); dz = (s16)(z - (s32)S->z);
    c = icos(S->h); n = isin(S->h);
    lz = (s16)sar32(mul(dx, n) + mul(dz, c), 14);
    lx = (s16)sar32(mul(dx, c) - mul(dz, n), 14);
    return (u8)(absv(lz) < (s16)(S->len >> 1) + 80 && absv(lx) < (s16)(S->wid >> 1) + 60);
}

static void norm3(s16 *v) {
    s32 l2;
    s16 k;
    l2 = mul(v[0], v[0]) + mul(v[1], v[1]) + mul(v[2], v[2]);          /* Q28 */
    k = (s16)sar32(0x30000000L - l2, 15);                            /* ~1/len, Q14 */
    v[0] = (s16)sar32(mul(v[0], k), 14);
    v[1] = (s16)sar32(mul(v[1], k), 14);
    v[2] = (s16)sar32(mul(v[2], k), 14);
}
static s32 dot3(const s16 *a, const s16 *b) { return mul(a[0], b[0]) + mul(a[1], b[1]) + mul(a[2], b[2]); }
static void cross3(s16 *o, const s16 *a, const s16 *b) {   /* o = a x b */
    o[0] = (s16)sar32(mul(a[1], b[2]) - mul(a[2], b[1]), 14);
    o[1] = (s16)sar32(mul(a[2], b[0]) - mul(a[0], b[2]), 14);
    o[2] = (s16)sar32(mul(a[0], b[1]) - mul(a[1], b[0]), 14);
}
/* make up orthogonal to forward, right = up x forward */
static void ortho(s16 *r, s16 *u, s16 *f) {
    s32 d;
    s16 k;
    norm3(f); norm3(f);
    d = dot3(f, u);
    k = (s16)sar32(d, 14);
    u[0] = (s16)(u[0] - (s16)sar32(mul(f[0], k), 14));
    u[1] = (s16)(u[1] - (s16)sar32(mul(f[1], k), 14));
    u[2] = (s16)(u[2] - (s16)sar32(mul(f[2], k), 14));
    norm3(u); norm3(u);
    cross3(r, u, f);
}
/* rotate a and b in their plane: a' = a c + b s, b' = b c - a s */
static void rot2(s16 *a, s16 *b, u16 ang) {
    s16 c, s, t0, t1, t2;
    c = icos(ang); s = isin(ang);
    t0 = (s16)sar32(mul(a[0], c) + mul(b[0], s), 14);
    t1 = (s16)sar32(mul(a[1], c) + mul(b[1], s), 14);
    t2 = (s16)sar32(mul(a[2], c) + mul(b[2], s), 14);
    b[0] = (s16)sar32(mul(b[0], c) - mul(a[0], s), 14);
    b[1] = (s16)sar32(mul(b[1], c) - mul(a[1], s), 14);
    b[2] = (s16)sar32(mul(b[2], c) - mul(a[2], s), 14);
    a[0] = t0; a[1] = t1; a[2] = t2;
}
/* yaw every axis about world up */
static void yaw_world(s16 *v, u16 ang) {
    s16 c, s, x;
    c = icos(ang); s = isin(ang);
    x = (s16)sar32(mul(v[0], c) + mul(v[2], s), 14);
    v[2] = (s16)sar32(mul(v[2], c) - mul(v[0], s), 14);
    v[0] = x;
}
static void axes_from(u16 hd, s16 pitch_y) {
    /* level-ish axes on heading hd with forward.y = pitch_y (Q14) */
    s16 h;
    h = (s16)(16384 - (s16)((u16)absv(pitch_y) >> 1));
    az[0] = (s16)sar32(mul(isin(hd), h), 14); az[1] = pitch_y; az[2] = (s16)sar32(mul(icos(hd), h), 14);
    ay[0] = 0; ay[1] = 16384; ay[2] = 0;
    ortho(ax, ay, az);
}

/* ---- text ------------------------------------------------------------------ */
static void put_text(u8 x, u8 y, const char *t, u8 pal) {
    u16 *m;
    m = MAP1 + (u16)y * 32 + x;
    while (*t && x < 20) {
        u8 ch;
        ch = (u8)*t;
        if (ch >= 'a' && ch <= 'z') ch = (u8)(ch - 32);
        *m++ = (u16)((UI_BASE + char_tile[(ch - 32) & 63]) | ((u16)pal << 9));
        t++; x++;
    }
}
static void row_clear(u8 y) { put_text(0, y, "                    ", PAL_HUD); }
static void put_num(char *b, u16 v, u8 w) {
    u8 i;
    for (i = 0; i < w; i++) b[i] = ' ';
    b[w] = 0;
    i = w;
    do { b[--i] = (char)('0' + (u8)(v - (v / 10U) * 10U)); v = (u16)(v / 10U); } while (v && i);
}
static void fmt_time(char *b, u32 fr) {
    u16 s, m;
    s = (u16)(fr / 60UL);
    m = (u16)(s / 60U); s = (u16)(s - m * 60U);
    if (m > 99) m = 99;
    b[0] = (char)('0' + m / 10U); b[1] = (char)('0' + (m - (m / 10U) * 10U));
    b[2] = ':';
    b[3] = (char)('0' + s / 10U); b[4] = (char)('0' + (s - (s / 10U) * 10U));
    b[5] = 0;
}

static const char * const stage_text[] = {
    "TAKE OFF", "LAND ON THE GLACIER", "TAKE OFF DOWNHILL", "ROUND AORAKI", "LAND AT AERODROME", "FLIGHT COMPLETE"
};

static void hud_static(void) {
    u8 x;
    u16 *m;
    m = MAP1 + 10 * 32;
    for (x = 0; x < 20; x++) m[x] = (u16)((UI_BASE + T_RULE) | (PAL_HUD << 9));
    for (x = 11; x < 19; x++) row_clear(x);
}

static void hud(void) {
    char b[24], n[8];
    u16 v;
    s32 alt;
    u8 i, bars;
    s32 tx, tz;
    u16 brg, rel;
    u32 d;
    if (title) return;
    /* speed (kt) and altitude (ft above sea level) */
    v = (u16)(((u32)sp * 29UL) >> 12);          /* Q12 units/frame -> knots */
    put_num(n, v, 3);
    b[0] = 'I'; b[1] = 'A'; b[2] = 'S'; b[3] = ' '; b[4] = n[0]; b[5] = n[1]; b[6] = n[2]; b[7] = 'K'; b[8] = 'T'; b[9] = ' ';
    alt = sar32(py, 12);
    if (alt < 0) alt = 0;
    v = (u16)((((u32)alt * 105UL) >> 7) + (u32)ELEV0_M * 328UL / 100UL);
    put_num(n, v, 5);
    b[10] = n[0]; b[11] = n[1]; b[12] = n[2]; b[13] = n[3]; b[14] = n[4]; b[15] = 'F'; b[16] = 'T'; b[17] = 0;
    put_text(1, 12, b, PAL_HUD);
    /* heading and throttle */
    brg = iatan2(az[0], az[2]);
    put_num(n, (u16)(((u32)brg * 360UL) >> 16), 3);
    if (n[0] == ' ') n[0] = '0';
    if (n[1] == ' ') n[1] = '0';
    b[0] = 'H'; b[1] = 'D'; b[2] = 'G'; b[3] = ' '; b[4] = n[0]; b[5] = n[1]; b[6] = n[2]; b[7] = ' '; b[8] = ' ';
    b[9] = 'T'; b[10] = 'H'; b[11] = 'R'; b[12] = 0;
    put_text(1, 13, b, PAL_HUD);
    bars = (u8)(thr >> 3);
    {
        u16 *m;
        m = MAP1 + 13 * 32 + 14;
        for (i = 0; i < 5; i++) {
            u16 t;
            t = T_BAR0;
            if (i * 2 < bars) { if (i >= 4) t = T_BAR2; else t = T_BAR1; }
            m[i] = (u16)((UI_BASE + t) | (PAL_HUD << 9));
        }
    }
    /* fuel */
    put_text(1, 11, "FUEL", PAL_HUD);
    {
        u16 *mm;
        u8 nb;
        mm = MAP1 + 11 * 32 + 6;
        nb = (u8)((u32)fuel * 12UL / FUEL_FULL);
        if (fuel && nb == 0) nb = 1;
        for (i = 0; i < 12; i++) {
            u16 t;
            t = T_BAR0;
            if (i < nb) { if (nb < 3) t = T_BAR2; else t = T_BAR1; }
            mm[i] = (u16)((UI_BASE + t) | (PAL_HUD << 9));
        }
    }
    /* mission line and target */
    row_clear(14);
    put_text((u8)(10 - (u8)(strlen_u(stage_text[stage]) >> 1)), 14, stage_text[stage], PAL_HUDY);
    row_clear(15);
    if (stage < 5 && stage != 0 && stage != 2) {
        if (stage == 1) { tx = sites[1].x; tz = sites[1].z; }
        else if (stage == 3) { tx = SUMMIT_X; tz = SUMMIT_Z; }
        else { tx = sites[0].x; tz = sites[0].z; }
        tx -= sar32(px, 12); tz -= sar32(pz, 12);
        brg = iatan2(tx, tz);
        d = idist(tx, tz);
        d = (d * 41UL) >> 14;                         /* units (0.25 m) -> 0.1 km */
        if (d > 999) d = 999;
        put_num(n, (u16)d, 3);
        b[0] = 'T'; b[1] = 'G'; b[2] = 'T'; b[3] = ' ';
        b[4] = n[0]; b[5] = n[1]; b[6] = '.'; b[7] = n[2]; b[8] = 'K'; b[9] = 'M'; b[10] = ' '; b[11] = ' ';
        rel = (u16)(brg - iatan2(az[0], az[2]));
        if (rel < 2000U || rel > 63536U) { b[12] = 'A'; b[13] = 'H'; b[14] = 'E'; b[15] = 'A'; b[16] = 'D'; b[17] = 0; }
        else if (rel < 32768U) { b[12] = '>'; b[13] = '>'; b[14] = 0; }
        else { b[12] = '<'; b[13] = '<'; b[14] = 0; }
        put_text(1, 15, b, PAL_HUD);
    }
    /* status */
    row_clear(16);
    if (crashed) put_text(6, 16, "CRASHED!", PAL_HUDY);
    else if (refuel_t) put_text(5, 16, "REFUELLING", PAL_HUD);
    else if (fuel == 0) put_text(5, 16, "FUEL EMPTY", PAL_HUDY);
    else if (msg_t) {
        put_num(n, last_touch, 4);
        put_text(1, 16, "TOUCHDOWN", PAL_HUD);
        put_text(11, 16, n, PAL_HUD);
        put_text(16, 16, "FPM", PAL_HUD);
    } else if (!ground && sp < STALL + 600) put_text(7, 16, "STALL", PAL_HUDY);
    else if (ground && sp == 0) put_text(7, 16, "STOPPED", PAL_HUD);
    /* time and fps */
    fmt_time(n, flight_fr);
    if (eng_mode) put_text(1, 17, DRAW_NAME[eng_mode], PAL_HUDY);   /* draw mode in place of TIME */
    else put_text(1, 17, "TIME", PAL_HUD);
    put_text(6, 17, n, PAL_HUD);
    put_num(n, fps, 2);
    put_text(13, 17, "FPS", PAL_HUD);
    put_text(17, 17, n, PAL_HUD);
}

/* ---- terrain ------------------------------------------------------------------ */
static VX *fine_v(s16 gi, s16 gj, s16 oi, s16 oj) {
    u8 k;
    VX *v;
    k = (u8)((gi - oi) * WF + (gj - oj));
    v = &fv[k];
    if (fstamp[k] != stamp) {
        fstamp[k] = stamp;
        eng_xform(v, (s32)gj << CELL_SH, HMAP[(u16)gi * (NC + 1) + (u16)gj], (s32)gi << CELL_SH);
    }
    return v;
}
static VX *coarse_v(s16 gi, s16 gj, s16 oi, s16 oj) {
    u8 k;
    VX *v;
    k = (u8)((gi - oi) * WC + (gj - oj));
    v = &cvx[k];
    if (cstamp[k] != stamp) {
        cstamp[k] = stamp;
        eng_xform(v, (s32)gj << (CELL_SH + 1), HCOARSE[(u16)gi * (NCC + 1) + (u16)gj], (s32)gi << (CELL_SH + 1));
    }
    return v;
}

/* quick 2D test: is a cell centred at (x, z) of half-size hs in view? */
static u8 cell_vis(s32 x, s32 z, s16 y, s16 hs) {
    s16 dx, dz, dy, cz, cx;
    s32 ddx, ddz;
    ddx = x - cam_x; ddz = z - cam_z;
    if (ddx > 30000 || ddx < -30000 || ddz > 30000 || ddz < -30000) return 0;
    dx = (s16)ddx; dz = (s16)ddz; dy = (s16)(y - cam_y);
    cz = (s16)sar32(mul(cm[6], dx) + mul(cm[7], dy) + mul(cm[8], dz), 14);
    if (cz < (s16)(0 - hs - hs)) return 0;
    cx = (s16)sar32(mul(cm[0], dx) + mul(cm[1], dy) + mul(cm[2], dz), 14);
    if (cz < 0) cz = 0;
    if (cx > cz + (cz >> 1) + hs + hs || cx < (s16)(0 - cz - (cz >> 1) - hs - hs)) return 0;
    return 1;
}

static VX *tp[4];

static void draw_objects(u16 k) {
    u16 i;
    const OBJ *o;
    const MODEL *m;
    s16 r[9];
    for (i = CELL_OBJ[k]; i < CELL_OBJ[k + 1]; i++) {
        o = &objs[i];
        m = &models[o->model];
        rot_yaw(r, o->h);
        eng_model((const EMV *)&mvert[m->v0], m->nv, (const EMF *)&mface[m->f0], m->nf,
                  o->x, o->y, o->z, r, 0);
    }
}

static void draw_terrain(void) {
    s16 ci, cj, oi, oj, gi, gj, i;
    s16 cci, ccj, coi, coj;
    u16 k;
    u8 c;
    stamp++;
    if (stamp == 0) { stamp = 1; for (i = 0; i < WF * WF; i++) fstamp[i] = 0; for (i = 0; i < WC * WC; i++) cstamp[i] = 0; }
    ci = (s16)((u32)cam_z >> CELL_SH); cj = (s16)((u32)cam_x >> CELL_SH);
    if (cam_z < 0) ci = -1;
    if (cam_x < 0) cj = -1;
    cci = (s16)(ci >> 1); ccj = (s16)(cj >> 1);
    if (ci < 0) cci = -1;
    if (cj < 0) ccj = -1;
    /* coarse ring, farthest first; skip cells the fine grid covers */
    coi = (s16)(cci - RCO); coj = (s16)(ccj - RCO);
    for (i = 0; i < ncord; i++) {
        gi = (s16)(cci + cord[i][0]); gj = (s16)(ccj + cord[i][1]);
        if (gi < 0 || gj < 0 || gi >= NCC || gj >= NCC) continue;
        if (absv((s16)(gi * 2 + 1 - ci)) <= RF && absv((s16)(gj * 2 + 1 - cj)) <= RF) continue;
        c = CCOL[(u16)gi * NCC + (u16)gj];
        if (!(c & CF_LAND)) continue;
        if (!cell_vis(((s32)gj << (CELL_SH + 1)) + CELL, ((s32)gi << (CELL_SH + 1)) + CELL,
                      HCOARSE[(u16)gi * (NCC + 1) + (u16)gj], CELL)) continue;
        tp[0] = coarse_v(gi, gj, coi, coj);
        tp[1] = coarse_v((s16)(gi + 1), (s16)(gj + 1), coi, coj);
        tp[2] = coarse_v(gi, (s16)(gj + 1), coi, coj);
        eng_poly(tp, 3, (u8)(c & 3), 1);
        tp[1] = coarse_v((s16)(gi + 1), gj, coi, coj);
        tp[2] = coarse_v((s16)(gi + 1), (s16)(gj + 1), coi, coj);
        eng_poly(tp, 3, (u8)((c >> 2) & 3), 1);
    }
    /* fine grid near the camera */
    oi = (s16)(ci - RF); oj = (s16)(cj - RF);
    for (i = 0; i < nford; i++) {
        gi = (s16)(ci + ford[i][0]); gj = (s16)(cj + ford[i][1]);
        if (gi < 0 || gj < 0 || gi >= NC || gj >= NC) continue;
        k = (u16)((u16)gi * NC + (u16)gj);
        c = FCOL[k];
        if (!(c & (CF_LAND | CF_OBJ))) continue;
        if (!cell_vis(((s32)gj << CELL_SH) + (CELL >> 1), ((s32)gi << CELL_SH) + (CELL >> 1),
                      HMAP[(u16)gi * (NC + 1) + (u16)gj], CELL >> 1)) continue;
        if (c & CF_LAND) {
            tp[0] = fine_v(gi, gj, oi, oj);
            tp[1] = fine_v((s16)(gi + 1), (s16)(gj + 1), oi, oj);
            tp[2] = fine_v(gi, (s16)(gj + 1), oi, oj);
            eng_poly(tp, 3, (u8)(c & 3), 1);
            tp[1] = fine_v((s16)(gi + 1), gj, oi, oj);
            tp[2] = fine_v((s16)(gi + 1), (s16)(gj + 1), oi, oj);
            eng_poly(tp, 3, (u8)((c >> 2) & 3), 1);
        }
        if (c & CF_OBJ) draw_objects(k);
    }
}

/* ---- cameras and the scene ------------------------------------------------------ */
static void set_cam(const s16 *r, const s16 *u, const s16 *f) {
    cm[0] = r[0]; cm[1] = r[1]; cm[2] = r[2];
    cm[3] = u[0]; cm[4] = u[1]; cm[5] = u[2];
    cm[6] = f[0]; cm[7] = f[1]; cm[8] = f[2];
}

/* in V-blank: show the sprite bank just drawn, where it was drawn */
static void sprites_present(void) {
    u8 i, r, c;
    s16 x, y;
    u16 t;
    u8 *q;
    t = SPR_A;
    if (sbank) t = SPR_B;
    for (i = 0; i < SPR_TW * SPR_TH; i++) {
        q = SPR_RAM + (u16)i * 4;
        r = (u8)(i / 6U); c = (u8)(i - r * 6U);
        x = (s16)(spr_x + (s16)(c << 3)); y = (s16)(spr_y + (s16)(r << 3));
        if (!spr_on || x <= -8 || x >= VP_W || y <= -8 || y >= VP_H) { q[1] = 0; continue; }
        q[0] = (u8)(t + i);
        q[1] = (u8)(0x18 | (u8)((u16)(t + i) >> 8));
        q[2] = (u8)x; q[3] = (u8)y;
        SPR_COL[i] = 0;
    }
    if (spr_on) sbank = (u8)(sbank ^ 1);
}

/* ---- the map (view 2) --------------------------------------------------------------
   North up, 80 x 80 pixels for the 16 km square, in the middle of the
   viewport.  Static: drawn once into each bank; only the arrow moves. */
#define MAP_X0 40
static u8 map_drawn;                 /* bit per bank */

static u8 map_col(u16 x, u16 z) {
    u16 k;
    u8 c;
    k = (u16)((z >> CELL_SH) * NC + (x >> CELL_SH));
    c = FCOL[k];
    if (!(c & CF_LAND)) return 1;
    return (u8)(c & 3);
}

static void map_mark(s16 cx, s16 cy, u8 col) {
    u8 r;
    for (r = 0; r < 3; r++) eng_span((u8)(cy - 1 + r), (s16)(cx - 1), (s16)(cx + 1), col);
}

static void draw_map(void) {
    u8 r, c, col, run;
    s16 x0;
    u16 wx, wz;
    eng_clear();
    for (r = 0; r < 80; r++) {
        wz = (u16)((u32)(79 - r) * 65536UL / 80UL + 400U);
        x0 = 0; run = 255;
        for (c = 0; c < 80; c++) {
            wx = (u16)((u32)c * 65536UL / 80UL + 400U);
            col = map_col(wx, wz);
            if (col != run) {
                if (run != 255) eng_span(r, (s16)(MAP_X0 + x0), (s16)(MAP_X0 + c - 1), run);
                run = col; x0 = c;
            }
        }
        eng_span(r, (s16)(MAP_X0 + x0), (s16)(MAP_X0 + 79), run);
    }
    /* aerodrome, glacier zone, summit */
    map_mark((s16)(MAP_X0 + (s16)(((u32)sites[0].x * 5UL) >> 12)), (s16)(79 - (s16)(((u32)sites[0].z * 5UL) >> 12)), 3);
    map_mark((s16)(MAP_X0 + (s16)(((u32)sites[1].x * 5UL) >> 12)), (s16)(79 - (s16)(((u32)sites[1].z * 5UL) >> 12)), 3);
    map_mark((s16)(MAP_X0 + (s16)(((u32)SUMMIT_X * 5UL) >> 12)), (s16)(79 - (s16)(((u32)SUMMIT_Z * 5UL) >> 12)), 3);
    /* north mark top left of the map */
    eng_span(1, MAP_X0 - 6, MAP_X0 - 4, 2);
    eng_span(2, MAP_X0 - 6, MAP_X0 - 4, 2);
}

/* the plane: a small red arrow in the sprite block, pointing along the heading */
static void map_arrow(void) {
    static VX a[3];
    VX *p[3];
    s16 mx, my, s, c;
    u16 hd;
    u8 i;
    mx = (s16)(MAP_X0 + (s16)(((u32)sar32(px, 12) * 5UL) >> 12));
    my = (s16)(79 - (s16)(((u32)sar32(pz, 12) * 5UL) >> 12));
    spr_x = (s16)(mx - SPR_TW * 4); spr_y = (s16)(my - SPR_TH * 4);
    hd = iatan2(az[0], az[2]);
    s = isin(hd); c = icos(hd);
    /* block-local quarter pixels; centre (24, 16) px; screen y grows south */
    a[0].sx = (s16)(96 + (s16)sar32(mul(s, 22), 14));  a[0].sy = (s16)(64 - (s16)sar32(mul(c, 22), 14));
    a[1].sx = (s16)(96 + (s16)sar32(mul(c, 12) - mul(s, 14), 14)); a[1].sy = (s16)(64 + (s16)sar32(mul(s, 12) + mul(c, 14), 14));
    a[2].sx = (s16)(96 + (s16)sar32(mul((s16)(0 - c), 12) - mul(s, 14), 14)); a[2].sy = (s16)(64 + (s16)sar32(mul((s16)(0 - s), 12) + mul(c, 14), 14));
    for (i = 0; i < 3; i++) { a[i].z = 100; p[i] = &a[i]; }
    if (sbank) eng_target_sprite(SPR_B, SPR_TW, SPR_TH, spr_x, spr_y);
    else eng_target_sprite(SPR_A, SPR_TW, SPR_TH, spr_x, spr_y);
    eng_clear_target();
    eng_poly(p, 3, 3, 0);
    eng_target_main();
    spr_on = 1;
}

static u8 cur_bank(void);

static void render(void) {
    s16 rot[9];
    s32 x, z;
    s16 y, gh;
    const MODEL *m;
    x = sar32(px, 12); z = sar32(pz, 12); y = (s16)sar32(py, 12);
    if (view == 2 && !title) {
        eng_begin();
        if (!(map_drawn & (u8)(1 << cur_bank()))) { draw_map(); map_drawn |= (u8)(1 << cur_bank()); }
        box_c0 = 255;
        map_arrow();
        return;
    }
    if (view == 0 || title) {
        set_cam(cr, cu, cf);
        cam_x = x - sar32(mul(cf[0], 110), 14) + sar32(mul(cu[0], 28), 14);
        cam_z = z - sar32(mul(cf[2], 110), 14) + sar32(mul(cu[2], 28), 14);
        cam_y = (s16)(y - (s16)sar32(mul(cf[1], 110), 14) + (s16)sar32(mul(cu[1], 28), 14));
        gh = ground_h(cam_x, cam_z);
        if (cam_y < gh + 6) cam_y = (s16)(gh + 6);
    } else {
        set_cam(ax, ay, az);
        cam_x = x + sar32(mul(ay[0], 4), 14);
        cam_z = z + sar32(mul(ay[2], 4), 14);
        cam_y = (s16)(y + (s16)sar32(mul(ay[1], 4), 14));
    }
    eng_begin();
    eng_sky_ground(0, 1);
    draw_terrain();
    box_c0 = 255;
    if (view == 0 || title) {
        gh = ground_h(x, z);
        if (y - gh < 1200 && !crashed) {
            m = &models[M_SHADOW];
            rot_yaw(rot, iatan2(az[0], az[2]));
            eng_model((const EMV *)&mvert[m->v0], m->nv, (const EMF *)&mface[m->f0], m->nf, x, (s16)(gh + 2), z, rot, 0);
        }
        spr_on = 0;
        if (!crashed || (crash_t & 4)) {
            VX c;
            eng_xform(&c, x, y, z);
            if (c.z >= NEAR_Z) {
                spr_x = (s16)((c.sx >> 2) - SPR_TW * 4);
                spr_y = (s16)((c.sy >> 2) - SPR_TH * 4);
                rot[0] = ax[0]; rot[1] = ay[0]; rot[2] = az[0];
                rot[3] = ax[1]; rot[4] = ay[1]; rot[5] = az[1];
                rot[6] = ax[2]; rot[7] = ay[2]; rot[8] = az[2];
                m = &models[M_PLANE];
                if (sbank) eng_target_sprite(SPR_B, SPR_TW, SPR_TH, spr_x, spr_y);
                else eng_target_sprite(SPR_A, SPR_TW, SPR_TH, spr_x, spr_y);
                eng_clear_target();
                eng_sort = 1;
                eng_model((const EMV *)&mvert[m->v0], m->nv, (const EMF *)&mface[m->f0], m->nf, x, y, z, rot, 0);
                eng_sort = 0;
                eng_target_main();
                spr_on = 1;
            }
        }
    } else {
        spr_on = 0;
        /* cockpit: a small sight in the middle */
        eng_span((u8)(eng_hz), 72, 76, 3);
        eng_span((u8)(eng_hz), 84, 88, 3);
        eng_span((u8)(eng_hz + 1), 79, 81, 3);
    }
}

/* ---- flight ----------------------------------------------------------------------- */
static void reset_at(u8 site) {
    const SITE *S;
    s32 bx, bz;
    S = &sites[site];
    /* start at the low end of the strip, facing along it (uphill on the glacier) */
    bx = (s32)S->x - sar32(mul(isin(S->h), (s16)(S->len >> 1)), 14) + sar32(mul(isin(S->h), 120), 14);
    bz = (s32)S->z - sar32(mul(icos(S->h), (s16)(S->len >> 1)), 14) + sar32(mul(icos(S->h), 120), 14);
    if (site == 1) {          /* glacier: face downhill for the take-off */
        bx = (s32)S->x + sar32(mul(isin(S->h), (s16)(S->len >> 1) - 200), 14);
        bz = (s32)S->z + sar32(mul(icos(S->h), (s16)(S->len >> 1) - 200), 14);
        gnd_hd = (u16)(S->h + 32768U);
    } else gnd_hd = S->h;
    axes_from(gnd_hd, 0);
    px = bx << 12; pz = bz << 12;
    py = ((s32)ground_h(bx, bz) + GEAR) << 12;
    sp = 0; sink = 0; thr = 0; ground = 1; crashed = 0;
    if (site == 0) fuel = FUEL_FULL;
    cf[0] = az[0]; cf[1] = az[1]; cf[2] = az[2];
    cu[0] = 0; cu[1] = 16384; cu[2] = 0;
    ortho(cr, cu, cf);
}

static void crash(void) {
    crashed = 1; crash_t = 150; sp = 0;
    sfx(SFX_MINEHIT);
}

/* on the ground: sit on the slope along the heading */
static void ground_frame(u8 pad) {
    s32 x, z;
    s16 h0, h1, slope;
    u16 hd;
    x = sar32(px, 12); z = sar32(pz, 12);
    hd = gnd_hd;
    /* skis steer by prop wash and rolling speed: stopped at idle, no turn */
    {
        u16 turn;
        turn = (u16)((u16)(thr << 1) + (sp >> 7));
        if (turn > 150) turn = 150;
        if (pad & J_LEFT) hd = (u16)(hd - turn);
        if (pad & J_RIGHT) hd = (u16)(hd + turn);
        /* the glacier pivot: swing round to face downhill, 512 a frame */
        if (pivot_t) { hd = (u16)(hd + 512U); pivot_t--; }
        gnd_hd = hd;
    }
    h0 = ground_h(x, z);
    h1 = ground_h(x + sar32(mul(isin(hd), 64), 14), z + sar32(mul(icos(hd), 64), 14));
    slope = (s16)((s16)(h1 - h0) << 8);          /* rise over 64 -> Q14 */
    if (slope > 6000) slope = 6000;
    if (slope < -6000) slope = -6000;
    axes_from(hd, slope);
    py = ((s32)h0 + GEAR) << 12;
    sink = 0;
}

static void land_check(s16 h) {
    s32 vy;
    s16 slope_ok;
    u8 site;
    /* vertical speed: forward.y * sp + sink (Q12/frame) */
    vy = sar32(mul(az[1], (s16)(sp >> 2)), 12) + sink;
    if (vy < 0) last_touch = (u16)(((u32)(0 - vy) * 2950UL) >> 12);   /* -> ft/min */
    else last_touch = 0;
    site = (u8)(in_site(0, sar32(px, 12), sar32(pz, 12)) || in_site(1, sar32(px, 12), sar32(pz, 12)));
    slope_ok = (s16)(absv((s16)(ground_h(sar32(px, 12) + 64, sar32(pz, 12)) - h)) < 20 &&
                     absv((s16)(ground_h(sar32(px, 12), sar32(pz, 12) + 64) - h)) < 20);
    if (vy < -900 || sp > 11500 || absv(ax[1]) > 3400 || az[1] < -2600 || (!site && !slope_ok)) { crash(); return; }
    ground = 1; msg_t = 120;
    gnd_hd = iatan2(az[0], az[2]);
    sfx(SFX_BUMP);
}

static void fly_frame(u8 pad) {
    s16 h;
    u16 yaw;
    s32 vx, vz, vy;
    u16 rr, pr;
    if (crashed) {
        if (crash_t) crash_t--;
        if (crash_t == 0) { if (stage >= 2 && stage <= 3) reset_at(1); else reset_at(0); }
        return;
    }
    if (pad & J_A) { if (thr < TOP_THR) thr++; }
    if (pad & J_B) { if (thr) thr--; }
    /* fuel: burns with throttle; empty means gliding */
    if (thr) {
        u16 burn;
        burn = (u16)((u16)(thr + 8U) >> 4);
        if (fuel > burn) fuel = (u16)(fuel - burn); else { fuel = 0; thr = 0; }
    }
    /* refuel: only stopped at the aerodrome */
    if (ground && sp == 0 && thr == 0 && fuel < FUEL_FULL && in_site(0, sar32(px, 12), sar32(pz, 12))) {
        if (fuel < FUEL_FULL - 150U) fuel = (u16)(fuel + 150U); else fuel = FUEL_FULL;
        refuel_t = 2;
    }
    if (refuel_t) refuel_t--;
    if (ground) {
        ground_frame(pad);
        /* lift off: enough speed and back on the stick */
        if ((pad & J_DOWN) && sp > ROTATE) {
            ground = 0;
            rot2(az, ay, 900);
            py += 4L << 12;
        }
    } else {
        /* controls: roll about forward, pitch about right */
        rr = 0; pr = 0;
        if (pad & J_LEFT) rr = (u16)(0 - 170U);
        if (pad & J_RIGHT) rr = 170U;
        if (pad & J_DOWN) pr = 105U;
        if (pad & J_UP) pr = (u16)(0 - 105U);
        if (rr) rot2(ax, ay, (u16)(0 - rr));        /* right wing down for + */
        if (pr) rot2(az, ay, pr);                   /* nose up for + */
        /* bank turns the plane (coordinated): rate ~ g sin(bank) / v */
        if (sp > 1000) {
            s32 w;
            w = (s32)(0 - ax[1]) * 7L;
            if (w >= 0) yaw = (u16)((u32)w / ((u32)sp >> 4));
            else yaw = (u16)(0 - (u16)((u32)(0 - w) / ((u32)sp >> 4)));
            yaw_world(ax, yaw); yaw_world(ay, yaw); yaw_world(az, yaw);
        }
        /* below the stall the nose drops and the plane sinks */
        if (sp < STALL) {
            rot2(az, ay, (u16)(0 - (u16)((STALL - sp) >> 5)));
            sink = (s16)(sink - 24);
        } else sink = (s16)(sink - (sink >> 3));
        if (sink < -1200) sink = -1200;
        ortho(ax, ay, az);
    }
    /* speed: thrust, drag, gravity along the path, ground friction */
    {
        s32 s;
        u16 q;
        s = sp;
        /* thrust up to ~2.8 m/s/s, drag ~ v squared: tops out near 110 kt */
        s += (s32)(thr >> 2);
        if (thr) s++;
        q = (u16)(sp >> 7);
        s -= (s32)(((u32)q * q) >> 10);
        s -= sar32(mul(az[1], 45), 14);
        if (ground) { s -= 6; if ((pad & J_B) && thr == 0) s -= 24; }
        if (s < 0) s = 0;
        if (ground && thr == 0 && s < 200) s = 0;
        if (s > 30000) s = 30000;
        sp = (u16)s;
    }
    vx = sar32(mul(az[0], (s16)(sp >> 1)), 13);
    vy = sar32(mul(az[1], (s16)(sp >> 1)), 13) + sink;
    vz = sar32(mul(az[2], (s16)(sp >> 1)), 13);
    px += vx; pz += vz;
    if (!ground) py += vy;
    if (px < 0) px = 0;
    if (pz < 0) pz = 0;
    if (px > ((s32)NC * CELL - 1) << 12) px = ((s32)NC * CELL - 1) << 12;
    if (pz > ((s32)NC * CELL - 1) << 12) pz = ((s32)NC * CELL - 1) << 12;
    h = ground_h(sar32(px, 12), sar32(pz, 12));
    if (!ground && sar32(py, 12) - GEAR <= h) {
        py = ((s32)h + GEAR) << 12;
        land_check(h);
    }
    if (py > (s32)16000 << 12) py = (s32)16000 << 12;
    if (msg_t) msg_t--;
}

static void mission(void) {
    s32 x, z, y;
    x = sar32(px, 12); z = sar32(pz, 12); y = sar32(py, 12);
    if (crashed || stage >= 5) return;
    if (stage == 0 || stage == 2) {
        if (!ground && y - ground_h(x, z) > 200) { stage++; sfx(SFX_LAP); }
    } else if (stage == 1 || stage == 4) {
        if (ground && sp == 0 && in_site((u8)(stage == 1), x, z)) {
            stop_t++;
            if (stop_t > 30) {
                stop_t = 0;
                if (stage == 1) pivot_t = 64;        /* 64 x 512 = half a turn */
                if (stage == 1) stage = 2; else stage = 5;
                if (stage == 5) {
                    sfx(SFX_FINISH);
                    if (best_fr == 0 || flight_fr < best_fr) best_fr = flight_fr;
                } else sfx(SFX_LAP);
            }
        } else stop_t = 0;
    } else if (stage == 3) {
        if (idist(x - SUMMIT_X, z - SUMMIT_Z) < 4000 && y > SUMMIT_Y - 1800) { stage = 4; sfx(SFX_LAP); }
    }
}

static void chase_cam(void) {
    u8 i;
    for (i = 0; i < 3; i++) {
        cf[i] = (s16)(cf[i] + (s16)((s16)(az[i] - cf[i]) >> 3));
        cu[i] = (s16)(cu[i] + (s16)((s16)(ay[i] - cu[i]) >> 4));
    }
    /* keep the chase camera from turning upside down with the plane */
    if (cu[1] < 4000) cu[1] = 4000;
    ortho(cr, cu, cf);
}

/* ---- setup -------------------------------------------------------------------------- */
static void build_orders(void) {
    s16 r, i, j, k;
    u8 n;
    /* farthest first: walk rings from the outside in */
    n = 0;
    for (r = RF; r >= 0; r--)
        for (i = (s16)(0 - r); i <= r; i++)
            for (j = (s16)(0 - r); j <= r; j++) {
                k = absv(i);
                if (absv(j) > k) k = absv(j);
                if (k != r) continue;
                ford[n][0] = (s8)i; ford[n][1] = (s8)j; n++;
            }
    nford = n;
    n = 0;
    for (r = RCO; r >= 0; r--)
        for (i = (s16)(0 - r); i <= r; i++)
            for (j = (s16)(0 - r); j <= r; j++) {
                k = absv(i);
                if (absv(j) > k) k = absv(j);
                if (k != r) continue;
                cord[n][0] = (s8)i; cord[n][1] = (s8)j; n++;
            }
    ncord = n;
}

static void set_pal(u16 *base, u8 p, u16 c0, u16 c1, u16 c2, u16 c3) {
    u16 *q;
    q = base + (u16)p * 4;
    q[0] = c0; q[1] = c1; q[2] = c2; q[3] = c3;
}

static void load_gfx(void) {
    u8 i;
    u16 k;
    static const u16 sky[4] = { 0x0D97, 0x0EA8, 0x0EB9, 0x0FCB };
    const char *fc;
    InstallTileSetAt((const unsigned short (*)[8])ui_tiles, (u16)(N_UI * 8), UI_BASE);
    for (k = 0; k < 8; k++) TRAM[k] = 0;            /* tile 0 blank */
    for (i = 0; i < 4; i++) {
        set_pal(PAL1, i, sky[i], 0x0388, 0x0FFE, 0x0445);   /* sky, tussock, snow, rock */
        set_pal(PAL2, i, sky[i], sky[i], sky[i], sky[i]);
    }
    set_pal(PAL1, PAL_HUD, 0x0211, 0x0211, 0x0EEE, 0x003E);
    set_pal(PAL1, PAL_HUDY, 0x0211, 0x0211, 0x00EF, 0x003E);
    set_pal(SPR_PAL, 0, 0, 0x0222, 0x0BBB, 0x002E);         /* the plane: dark, off-white (reads on snow), red */
    R_BGPAL = sky[3];
    R_BGCTL = 0x80;
    /* plane 2 behind the viewport: solid sky bands, in case colour 0 is see-through */
    for (i = 0; i < 32; i++)
        for (k = 0; k < 32; k++)
            if (i < VP_TH) MAP2[(u16)i * 32 + k] = (u16)((UI_BASE + T_SOLID) | ((u16)row_pal[i] << 9));
            else MAP2[(u16)i * 32 + k] = 0;
    fc = FONT_CHARS;
    for (i = 0; fc[i]; i++) if (fc[i] == ' ') k = i;
    for (i = 0; i < 64; i++) char_tile[i] = (u8)k;
    for (i = 0; fc[i]; i++) char_tile[((u8)fc[i] - 32) & 63] = i;
}

static void title_text(void) {
    u8 y;
    for (y = 11; y < 19; y++) row_clear(y);
    put_text(5, 12, "SKI PLANE", PAL_HUDY);
    put_text(0, 13, "STUDIO SO NOT KANSAI", PAL_HUD);
    put_text(1, 15, "A/B THROTTLE", PAL_HUD);
    put_text(1, 16, "PAD FLY OPTION VIEW", PAL_HUD);
    if (best_fr) {
        char n[8];
        fmt_time(n, best_fr);
        put_text(1, 17, "BEST", PAL_HUD);
        put_text(6, 17, n, PAL_HUD);
    }
    put_text(6, 18, "PRESS A", PAL_HUDY);
}

static u8 cur_bank(void) { return eng_back(); }

static void start_flight(void) {
    title = 0; stage = 0; flight_fr = 0; view = 0; msg_t = 0;
    reset_at(0);
    hud_static();
}

void main(void) {
    u8 pad, prev, press, vb, now, el, i;
    u16 tframe;
    InitNGPC();
    SysSetSystemFont();
    ClearScreen(SCR_1_PLANE);
    ClearScreen(SCR_2_PLANE);
    load_gfx();
    sound_init();
    build_orders();
    eng_hz = 40; eng_f = F_LEN;
    eng_init(FB_A, FB_B, row_pal, 0);
    best_fr = 0;
    title = 1; tframe = 0;
    reset_at(0);
    hud_static();
    title_text();
    prev = 0; frames = 0; vb_acc = 0; fps = 0;
    vb = VBCounter;
    while (1) {
        render();
        /* show it at the next V-blank */
        while (VBCounter == vb) ;
        now = VBCounter;
        eng_present();
        sprites_present();
        sfx_flush();
        el = (u8)(now - vb);
        vb = now;
        if (el > 30) el = 30;          /* catch up fully: a slow frame must not slow the physics */
        frames++; vb_acc = (u8)(vb_acc + el);
        if (vb_acc >= 60) { fps = frames; frames = 0; vb_acc = (u8)(vb_acc - 60); }

        pad = JOYPAD;
        press = (u8)(pad & (u8)~prev);
        prev = pad;
        if (title) {
            /* slow orbit of the parked plane */
            tframe = (u16)(tframe + el);
            yaw_world(cf, (u16)(el * 60U)); yaw_world(cu, (u16)(el * 60U));
            ortho(cr, cu, cf);
            if (press & J_A) { sfx(SFX_OK); start_flight(); }
            continue;
        }
        if (press & J_OPTION) {
            if (pad & J_B) {
                /* B + Option: cycle the draw mode (profiling) */
                eng_mode = (u8)((eng_mode + 1) & 3);
            } else {
                view++;
                if (view > 2) view = 0;
                map_drawn = 0;             /* the 3D views overwrite both banks */
            }
            sfx(SFX_MOVE);
        }
        for (i = 0; i < el; i++) {
            fly_frame(pad);
            mission();
            if (stage < 5) flight_fr++;
        }
        chase_cam();
        hud();
        if (stage == 5 && (press & J_A)) { title = 1; reset_at(0); hud_static(); title_text(); }
    }
}

/* sim-only: appended to main.c */
int dbg_verbose = 0;
u8 dbg_title(void) { return title; }
u8 dbg_stage(void) { return stage; }
u8 dbg_ground(void) { return ground; }
u8 dbg_crashed(void) { return crashed; }
u16 dbg_sp(void) { return sp; }
u8 dbg_fps(void) { return fps; }
void dbg_state(char *b) {
    sprintf(b, "fuel%5u v%u st%u gnd%u crash%u sp%5u (%3u kt) thr%2u pos %6d %6d %6d (agl %5d) fwd %6d %6d %6d up.y %6d polys %u spans %u",
            fuel, view, stage, ground, crashed, sp, (unsigned)((sp * 29U) >> 12), thr, (int)(px >> 12), (int)(py >> 12), (int)(pz >> 12),
            (int)(py >> 12) - ground_h(px >> 12, pz >> 12), az[0], az[1], az[2], ay[1], st_poly, st_span);
}
/* teleport for screenshots: heading/pitch in degrees, flying */
void dbg_place(int x, int y, int z, int hd, int pitch, int roll, int v) {
    u16 h = (u16)(hd * 65536 / 360);
    title = 0; crashed = 0; ground = 0; view = (u8)v; map_drawn = 0;
    px = (s32)x << 12; py = (s32)y << 12; pz = (s32)z << 12;
    axes_from(h, isin((u16)(pitch * 65536 / 360)));
    if (roll) { rot2(ax, ay, (u16)(0 - (u16)(roll * 65536 / 360))); ortho(ax, ay, az); }
    sp = (u16)(getenv("SP") ? atoi(getenv("SP")) : 14000); thr = 40;
    cf[0] = az[0]; cf[1] = az[1]; cf[2] = az[2]; cu[0] = ay[0]; cu[1] = ay[1]; cu[2] = ay[2];
    if (cu[1] < 4000) cu[1] = 4000;
    ortho(cr, cu, cf);
    hud_static();
}
void dbg_place_site(int s) { title = 0; reset_at((u8)s); hud_static(); }
void dbg_set_stage(int s) { stage = (u8)s; }
void dbg_speed(int s) { sp = (u16)s; }

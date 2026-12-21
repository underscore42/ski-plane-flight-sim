/* scenario: SHOTS="x,y,z,hd,pitch,roll,view;..." renders each placement.
   PLAN="frames:buttons;..." drives the real controls from the title (buttons: A B U D L R O). */
#include "shim/library.h"
#include <string.h>
extern void dbg_state(char *b); extern void dbg_place(int,int,int,int,int,int,int); extern void dbg_place_site(int);
extern u8 dbg_title(void); extern u8 dbg_fps(void); extern void dbg_set_stage(int);
int scenario_end = 100000;
static int shots[64][7], nshots, shot_i = -1, shot_at, want = -1;
static int plan_f[256], plan_b[256], nplan, plan_i, plan_t0;
static int every;
static int env(const char *n, int d) { const char *e = getenv(n); return e ? atoi(e) : d; }
static void init(void) {
    static int done; char b[4096], *t, *u;
    if (done) return; done = 1;
    every = env("EVERY", 0);
    if (getenv("SHOTS")) { strcpy(b, getenv("SHOTS"));
        for (t = strtok_r(b, ";", &u); t; t = strtok_r(0, ";", &u)) { int *s = shots[nshots++]; sscanf(t, "%d,%d,%d,%d,%d,%d,%d", s, s+1, s+2, s+3, s+4, s+5, s+6); } }
    if (getenv("PLAN")) { strcpy(b, getenv("PLAN"));
        for (t = strtok_r(b, ";", &u); t; t = strtok_r(0, ";", &u)) { char bb[16] = ""; int k = 0; sscanf(t, "%d:%15s", &plan_f[nplan], bb);
            for (; bb[k]; k++) plan_b[nplan] |= bb[k]=='A'?J_A:bb[k]=='B'?J_B:bb[k]=='U'?J_UP:bb[k]=='D'?J_DOWN:bb[k]=='L'?J_LEFT:bb[k]=='R'?J_RIGHT:bb[k]=='O'?J_OPTION:0;
            nplan++; } }
}
int scenario_frame(int vb) { return vb == want || (every && vb % every == 0); }
extern u8 eng_mode;
void scenario_tick(int vb) {
    char b[512];
    init();
    if (getenv("DRAWMODE")) eng_mode = (u8)atoi(getenv("DRAWMODE"));
    if (nshots) {
        if (shot_i < 0 && vb > 20) { shot_i = 0; shot_at = vb; }
        if (shot_i >= 0 && vb == shot_at) { int *s = shots[shot_i]; if (s[6] >= 10) dbg_place_site(s[6] - 10); else { dbg_place(s[0], s[1], s[2], s[3], s[4], s[5], s[6]); if (env("SPEED", 0)) { extern void dbg_speed(int); dbg_speed(env("SPEED", 0)); } } want = vb + env("WAIT", 40); }
        if (shot_i >= 0 && vb == want) { dbg_state(b); printf("shot %d vb %d fps %u: %s\n", shot_i, vb, dbg_fps(), b);
            shot_i++; if (shot_i >= nshots) scenario_end = vb + 1; else shot_at = vb + 1; }
    }
    if (nplan && vb == 36 && env("SITE", -1) >= 0) dbg_place_site(env("SITE", 0));
    if (nplan && vb == 36 && getenv("PLACE")) { int p[6] = {0}; sscanf(getenv("PLACE"), "%d,%d,%d,%d,%d,%d", p, p+1, p+2, p+3, p+4, p+5); dbg_place(p[0], p[1], p[2], p[3], p[4], 0, p[5]); dbg_set_stage(1); }
    if (nplan && vb % env("LOGN", 60) == 0 && env("LOG", 1)) { dbg_state(b); printf("vb %5d fps %2u %s\n", vb, dbg_fps(), b); }
}
int script_pad(int vb) {
    int f;
    if (!nplan) return 0;
    if (vb < 30) return 0;
    if (vb < 34) return J_A;                       /* leave the title */
    f = vb - 34;
    while (plan_i < nplan && f - plan_t0 >= plan_f[plan_i]) { plan_t0 += plan_f[plan_i]; plan_i++; }
    if (plan_i >= nplan) { if (scenario_end > vb + 1) scenario_end = vb + 1; return 0; }
    return plan_b[plan_i];
}

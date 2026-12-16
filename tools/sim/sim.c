/* sim.c - PC harness for the polygon engine games.
 * The real game C runs natively with its register/VRAM addresses remapped
 * into R[].  Time is modelled: every costly operation adds an estimated
 * TLCS-900H clock count, and VBCounter ticks every 102400 clocks (6.144 MHz
 * / 60).  The estimates are rough; real hardware has the last word.
 * Frames are rendered from R[] the way the K2GE composes them. */
#include "shim/library.h"
#include <string.h>

u8 R[0x10000] __attribute__((aligned(4)));
u8 sim_joy;
long long sim_cycles;
int played[40];
static int vbn;

/* cost table (clocks) */
void sim_cost(int n) { sim_cycles += n; }
void InitNGPC(void){} void SysSetSystemFont(void){} void ClearScreen(u8 p){ (void)p; }
void InstallTileSetAt(const unsigned short T[][8], u16 L, u16 O){
    u16 n = (u16)(L / 8);
    if (O + n > 512) { printf("TILE OVERFLOW %u+%u\n", O, n); exit(1); }
    memcpy(R + 0xA000 + O * 16, T, n * 16);
}
void SetColors(u8 a,u8 b,u16 c,u16 d,u16 e){ (void)a;(void)b;(void)c;(void)d;(void)e; }
void SetBackgroundColour(u16 c){ (void)c; }
void WaitVsync(void){}
void PutTile(u8 a,u8 b,u8 c,u8 d,u16 e){ (void)a;(void)b;(void)c;(void)d;(void)e; }
s32 Multiply32bit(s32 a, s32 b){ sim_cycles += 80; return a * b; }
void InstallSoundDriver(void){}
void InstallSounds(const SOUNDEFFECT S[], u8 N){ (void)S; (void)N; }
void PlaySound(u8 n){ if (n < 40) played[n]++; }

static u8 img[152][160][3];
static void c4(u16 c, u8 *o){ o[0] = (u8)((c & 15) * 17); o[1] = (u8)(((c >> 4) & 15) * 17); o[2] = (u8)(((c >> 8) & 15) * 17); }
static int tpix(u16 tile, int x, int y){ u16 w = *(u16 *)(R + 0xA000 + (tile & 511) * 16 + y * 2); return (w >> (14 - 2 * x)) & 3; }
static int plane_px(int base, int pbase, int px, int py, u16 *col){
    u16 e = *(u16 *)(R + base + (((py >> 3) & 31) * 32 + ((px >> 3) & 31)) * 2);
    int v = tpix((u16)(e & 511), px & 7, py & 7);
    if (!v) return 0;
    *col = *(u16 *)(R + pbase + ((e >> 9) & 15) * 8 + v * 2);
    return 1;
}
void render(const char *path){
    int l, x; u16 c; FILE *f;
    for (l = 0; l < 152; l++)
        for (x = 0; x < 160; x++) {
            u8 *o = img[l][x];
            c4(*(u16 *)(R + 0x83E0), o);
            if (plane_px(0x9800, 0x8300, (x + R[0x8034]) & 255, (l + R[0x8035]) & 255, &c)) c4(c, o);
            if (plane_px(0x9000, 0x8280, (x + R[0x8032]) & 255, (l + R[0x8033]) & 255, &c)) c4(c, o);
        }
    { int n, dx, dy;
      for (n = 63; n >= 0; n--) {
        int b1 = R[0x8801 + n * 4], tile, sx, sy, pal;
        if ((b1 & 0x18) == 0) continue;
        tile = R[0x8800 + n * 4] | ((b1 & 1) << 8); sx = R[0x8802 + n * 4]; sy = R[0x8803 + n * 4]; pal = R[0x8C00 + n] & 15;
        for (dy = 0; dy < 8; dy++) for (dx = 0; dx < 8; dx++) {
            int X = (sx + dx) & 255, Y = (sy + dy) & 255, v;
            if (X >= 160 || Y >= 152) continue;
            v = tpix((u16)tile, (b1 & 0x80) ? 7 - dx : dx, (b1 & 0x40) ? 7 - dy : dy);
            if (v) c4(*(u16 *)(R + 0x8200 + pal * 8 + v * 2), img[Y][X]);
        } } }
    f = fopen(path, "wb"); fprintf(f, "P6 160 152 255\n"); fwrite(img, 1, sizeof img, f); fclose(f);
}

extern int script_pad(int vb);
extern int scenario_frame(int vb);
extern void scenario_tick(int vb);
extern int scenario_end;

u8 sim_vb(void){
    int now;
    sim_cycles += 40;
    now = (int)(sim_cycles / 102400);
    while (vbn < now) {
        char p[64];
        vbn++;
        if (scenario_frame(vbn)) { sprintf(p, "out/f%05d.ppm", vbn); render(p); }
        scenario_tick(vbn);
        sim_joy = (u8)script_pad(vbn);
        if (vbn >= scenario_end) {
            int i;
            printf("SOUNDS:");
            for (i = 1; i < 20; i++) if (played[i]) printf(" %d:%d", i, played[i]);
            printf("\n");
            exit(0);
        }
    }
    return (u8)now;
}

// marscore: grid router core for mars.
//
// Negotiated-congestion (PathFinder) maze routing on an octilinear grid with
// through vias, differential pairs routed as one centreline object, neck-down
// zones, and accordion length tuning. Inputs are written by mars/prep.py;
// see docs/design.md for the file formats and the algorithm.
//
// usage: marscore route DIR [-i ITERS] [-s SEED]
//        marscore tune  DIR            (reads DIR/paths.txt and DIR/targets.txt)
//
// Copyright (c) 2026 Lone Dynamics Corporation. All rights reserved.
// Released under the Lone Dynamics Open License; see LICENSE.md.

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MAXC 16
#define MAXZ 8
#define MAXL 16

static int NX, NY, NL, NZ, FL;
static double RES, X0, Y0;
static size_t NC2;                       // NX*NY
static uint16_t *D1, *D2, *EDGE;         // [FL][NY][NX], [NY][NX]
static int32_t *O1;
static uint8_t *NOGO, *ZONE;
static double EDGE_CLR, HOLE_CLR, HOLE_CU;

typedef struct {
    int pair, lmask;
    double vr, vdr, vr1, vdr1, viacost, hw0;
    double lcost[MAXL];
    double hw[MAXZ], clr[MAXZ];
    double mgap, pps[MAXL];
} Class;
static double XSP[MAXC][MAXC];          // extra spacing between classes (outside zones)
static Class C[MAXC];
static int NCL;

typedef struct { int l, x, y; } Pt;
typedef struct {
    int dmask, vmask, centre, mid, ncell, nvp;
    int *cell, vp[2];
} Term;
typedef struct {
    int id, cls, nterm; char name[128];
    Term *t;
    Pt *path; int plen;           // pieces separated by l == -9
    int ok, imp0, imp1;           // implicit end vias (pairs at via-in-pad balls)
    double crit;
} Net;
static Net *N; static int NN;

static int VIASTRAIGHT = 0;
#define CI(x, y) ((size_t)(y) * NX + (x))
#define LI(l, x, y) ((size_t)(l) * NC2 + CI(x, y))

static void die(const char *m) { fprintf(stderr, "marscore: %s\n", m); exit(1); }
static void *xcalloc(size_t n, size_t s) { void *p = calloc(n, s); if (!p) die("out of memory"); return p; }

// ---------------------------------------------------------------- input
static void *readbin(const char *dir, const char *nm, size_t n, size_t sz) {
    char fn[1024]; snprintf(fn, sizeof fn, "%s/%s", dir, nm);
    FILE *f = fopen(fn, "rb"); if (!f) { fprintf(stderr, "cannot open %s\n", fn); exit(1); }
    void *p = xcalloc(n, sz);
    if (fread(p, sz, n, f) != n) { fprintf(stderr, "short read %s\n", fn); exit(1); }
    fclose(f); return p;
}

static void load(const char *dir) {
    char fn[1024]; FILE *f;
    snprintf(fn, sizeof fn, "%s/grid.txt", dir); f = fopen(fn, "r"); if (!f) die("no grid.txt");
    if (fscanf(f, "%d %d %d %lf %lf %lf %d", &NX, &NY, &NL, &RES, &X0, &Y0, &NZ) != 7) die("bad grid.txt");
    fclose(f);
    if (NL > MAXL || NZ + 1 > MAXZ) die("too many layers or zones");
    NC2 = (size_t)NX * NY; FL = NL + 2;
    D1 = readbin(dir, "d1.bin", FL * NC2, 2); D2 = readbin(dir, "d2.bin", FL * NC2, 2);
    O1 = readbin(dir, "o1.bin", FL * NC2, 4); EDGE = readbin(dir, "edge.bin", NC2, 2);
    NOGO = readbin(dir, "nogo.bin", NC2, 1); ZONE = readbin(dir, "zone.bin", NC2, 1);
    snprintf(fn, sizeof fn, "%s/classes.txt", dir); f = fopen(fn, "r"); if (!f) die("no classes.txt");
    if (fscanf(f, "%d %lf %lf %lf", &NCL, &EDGE_CLR, &HOLE_CLR, &HOLE_CU) != 4 || NCL > MAXC) die("bad classes.txt");
    for (int c = 0; c < NCL; c++) {
        Class *k = &C[c];
        if (fscanf(f, "%d %d %lf %lf %lf %lf %lf %lf", &k->pair, &k->lmask, &k->vr, &k->vdr, &k->vr1, &k->vdr1, &k->viacost, &k->hw0) != 8) die("bad class line");
        for (int l = 0; l < NL; l++) if (fscanf(f, "%lf", &k->lcost[l]) != 1) die("bad layer cost");
        char bar[4]; if (fscanf(f, "%3s", bar) != 1) die("bad class separator");
        for (int z = 0; z <= NZ; z++) if (fscanf(f, "%lf %lf", &k->hw[z], &k->clr[z]) != 2) die("bad zone rule");
        if (fscanf(f, "%3s %lf", bar, &k->mgap) != 2) die("bad meander gap");
    }
    for (int a = 0; a < NCL; a++) for (int b = 0; b < NCL; b++) if (fscanf(f, "%lf", &XSP[a][b]) != 1) die("bad spacing matrix");
    fclose(f);
    snprintf(fn, sizeof fn, "%s/delay.txt", dir); f = fopen(fn, "r");
    for (int c = 0; c < NCL; c++) for (int l = 0; l < NL; l++) {
        C[c].pps[l] = 1.0;
        if (f && fscanf(f, "%lf", &C[c].pps[l]) != 1) die("bad delay.txt");
    }
    if (f) fclose(f);
    snprintf(fn, sizeof fn, "%s/nets.txt", dir); f = fopen(fn, "r"); if (!f) die("no nets.txt");
    if (fscanf(f, "%d", &NN) != 1) die("bad nets.txt");
    N = xcalloc(NN, sizeof(Net));
    for (int i = 0; i < NN; i++) {
        Net *n = &N[i];
        if (fscanf(f, "%d %d %d %127s", &n->id, &n->cls, &n->nterm, n->name) != 4) die("bad net line");
        n->t = xcalloc(n->nterm, sizeof(Term));
        for (int t = 0; t < n->nterm; t++) {
            Term *T = &n->t[t];
            if (fscanf(f, "%d %d %d %d %d %d", &T->dmask, &T->vmask, &T->centre, &T->mid, &T->ncell, &T->nvp) != 6) die("bad terminal");
            T->cell = xcalloc(T->ncell, sizeof(int));
            for (int q = 0; q < T->ncell; q++) if (fscanf(f, "%d", &T->cell[q]) != 1) die("bad cell");
            for (int q = 0; q < T->nvp; q++) if (fscanf(f, "%d", &T->vp[q]) != 1) die("bad via pos");
        }
    }
    fclose(f);
}

// ---------------------------------------------------------------- static legality
static inline double eff(int fl, size_t c, int id) {   // mm to nearest copper not owned by id
    size_t i = (size_t)fl * NC2 + c;
    return (O1[i] == id ? D2[i] : D1[i]) * 1e-3;
}
static inline int zone_at(size_t c) { int z = ZONE[c]; return z <= NZ ? z : 0; }

static inline int track_static(const Net *n, int l, int x, int y) {
    if (x < 1 || y < 1 || x >= NX - 1 || y >= NY - 1) return 0;
    const Class *k = &C[n->cls];
    if (!(k->lmask >> l & 1)) return 0;
    size_t c = CI(x, y);
    if (NOGO[c] >> l & 1) return 0;
    int z = zone_at(c);
    double hw = k->hw[z];
    if (eff(l, c, n->id) < hw + k->clr[z] - 1e-4) return 0;
    if (EDGE[c] * 1e-3 < hw + EDGE_CLR - 1e-4) return 0;
    if (eff(NL + 1, c, n->id) < hw + HOLE_CU - 1e-4) return 0;
    return 1;
}
static inline int via_static_r(const Net *n, int x, int y, double vr, double vdr) {
    if (x < 2 || y < 2 || x >= NX - 2 || y >= NY - 2) return 0;
    const Class *k = &C[n->cls];
    size_t c = CI(x, y);
    if (NOGO[c] & 0x80) return 0;
    int z = zone_at(c);
    if (eff(NL, c, n->id) < vr + k->clr[z] - 1e-4) return 0;
    if (eff(NL + 1, c, n->id) < vdr + HOLE_CLR - 1e-4) return 0;
    if (EDGE[c] * 1e-3 < vr + EDGE_CLR - 1e-4) return 0;
    return 1;
}
static inline int via_static(const Net *n, int x, int y) { return via_static_r(n, x, y, C[n->cls].vr, C[n->cls].vdr); }

// ---------------------------------------------------------------- occupancy (other routed objects)
typedef struct { int n; int16_t *dx, *dy; } Disk;
static Disk mkdisk(double r) {
    Disk d; int R = (int)ceil(r / RES + 1e-9); d.n = 0;
    d.dx = xcalloc((2 * R + 1) * (2 * R + 1), 2); d.dy = xcalloc((2 * R + 1) * (2 * R + 1), 2);
    for (int j = -R; j <= R; j++) for (int i = -R; i <= R; i++)
        if (hypot(i, j) * RES < r - 1e-6) { d.dx[d.n] = i; d.dy[d.n] = j; d.n++; }
    return d;
}
// [a][c][z]: object of class a seen by class c in zone z
static Disk DTT[MAXC][MAXC][MAXZ], DTV[MAXC][MAXC][MAXZ], DVT[MAXC][MAXC][MAXZ], DVV[MAXC][MAXC][MAXZ];
static Disk DVT1[MAXC][MAXC][MAXZ], DVV1[MAXC][MAXC][MAXZ];
static int16_t *OT[MAXC], *OV[MAXC];    // OT[c]: [NL][NY][NX] track keep-out count seen by class c; OV[c]: via
static float *HIST, *HISTV;
static int *USED;                         // classes in use

static void mkdisks(void) {
    for (int a = 0; a < NCL; a++) for (int c = 0; c < NCL; c++) for (int z = 0; z <= NZ; z++) {
        double cl = fmax(C[a].clr[z], C[c].clr[z]);
        if (z == 0) cl = fmax(cl, XSP[a][c]);
        DTT[a][c][z] = mkdisk(C[a].hw[z] + C[c].hw[z] + cl);
        DTV[a][c][z] = mkdisk(fmax(C[a].hw[z] + C[c].vr + cl, C[a].hw[z] + C[c].vdr + HOLE_CU));
        DVT[a][c][z] = mkdisk(fmax(C[a].vr + C[c].hw[z] + cl, C[a].vdr + C[c].hw[z] + HOLE_CU));
        DVV[a][c][z] = mkdisk(fmax(C[a].vr + C[c].vr + cl, C[a].vdr + C[c].vdr + HOLE_CLR));
        DVT1[a][c][z] = mkdisk(fmax(C[a].vr1 + C[c].hw[z] + cl, C[a].vdr1 + C[c].hw[z] + HOLE_CU));
        DVV1[a][c][z] = mkdisk(fmax(C[a].vr1 + C[c].vr + cl, C[a].vdr1 + C[c].vdr + HOLE_CLR));
    }
}
static void dstamp(int16_t *a, const Disk *d, int x, int y, int s) {
    for (int q = 0; q < d->n; q++) {
        int xx = x + d->dx[q], yy = y + d->dy[q];
        if (xx < 0 || yy < 0 || xx >= NX || yy >= NY) continue;
        a[CI(xx, yy)] += s;
    }
}
static inline int isvia(const Pt *p, int k, int L) {
    return k + 1 < L && p[k].l >= 0 && p[k + 1].l >= 0 && p[k + 1].x == p[k].x && p[k + 1].y == p[k].y && p[k + 1].l != p[k].l;
}
static void stamp_via(int a, int x, int y, int s, int single) {
    int z = zone_at(CI(x, y));
    for (int c = 0; c < NCL; c++) {
        if (!USED[c]) continue;
        const Disk *vt = single ? &DVT1[a][c][z] : &DVT[a][c][z], *vv = single ? &DVV1[a][c][z] : &DVV[a][c][z];
        for (int l = 0; l < NL; l++) dstamp(OT[c] + (size_t)l * NC2, vt, x, y, s);
        dstamp(OV[c], vv, x, y, s);
    }
}
static void stamp(Net *n, int s) {
    int a = n->cls;
    for (int k = 0; k < n->plen; k++) {
        Pt p = n->path[k]; if (p.l < 0) continue;
        int z = zone_at(CI(p.x, p.y));
        for (int c = 0; c < NCL; c++) {
            if (!USED[c]) continue;
            dstamp(OT[c] + (size_t)p.l * NC2, &DTT[a][c][z], p.x, p.y, s);
            dstamp(OV[c], &DTV[a][c][z], p.x, p.y, s);
        }
        if (isvia(n->path, k, n->plen)) stamp_via(a, p.x, p.y, s, 0);
    }
    // pair ends: the two fan-in stubs from the launch cell to the pads (or via-in-pad balls)
    if (C[a].pair && n->plen) {
        for (int e = 0; e < 2; e++) {
            Term *T = &n->t[e ? n->nterm - 1 : 0]; Pt q = e ? n->path[n->plen - 1] : n->path[0];
            int px = T->centre % NX, py = T->centre / NX, mx = T->mid % NX, my = T->mid / NX;
            int ends[2][2] = {{px, py}, {2 * mx - px, 2 * my - py}};
            for (int k = 0; k < 2; k++) {
                int steps = abs(ends[k][0] - q.x) > abs(ends[k][1] - q.y) ? abs(ends[k][0] - q.x) : abs(ends[k][1] - q.y);
                for (int st = 1; st <= steps; st++) {
                    int x = q.x + (int)lround((double)(ends[k][0] - q.x) * st / steps), y = q.y + (int)lround((double)(ends[k][1] - q.y) * st / steps);
                    int z = zone_at(CI(x, y));
                    for (int c = 0; c < NCL; c++) if (USED[c]) { dstamp(OT[c] + (size_t)q.l * NC2, &DTT[a][c][z], x, y, s); dstamp(OV[c], &DTV[a][c][z], x, y, s); }
                }
            }
        }
    }
    // implicit vias at via-in-pad ends (pairs)
    if (n->imp0) for (int q = 0; q < n->t[0].nvp; q++) stamp_via(a, n->t[0].vp[q] % NX, n->t[0].vp[q] / NX, s, 1);
    if (n->imp1) { Term *T = &n->t[n->nterm - 1]; for (int q = 0; q < T->nvp; q++) stamp_via(a, T->vp[q] % NX, T->vp[q] / NX, s, 1); }
}

// ---------------------------------------------------------------- costs
static double PRES = 0.5, HINC = 0.4, VIA_MM = 1.5, VIA_BASE, HW_ = 1.15;
static inline double cell_cost(const Net *n, int l, size_t c) {
    size_t i = (size_t)l * NC2 + c;
    return C[n->cls].lcost[l] * (1.0 + HIST[i]) * (1.0 + PRES * OT[n->cls][i]);
}
static inline double via_cost(const Net *n, size_t c) {
    return VIA_BASE * C[n->cls].viacost * (1.0 + HISTV[c]) * (1.0 + PRES * OV[n->cls][c]);
}

// ---------------------------------------------------------------- A*
typedef struct { float f; uint32_t i; } HE;
static HE *heap; static size_t hn, hcap;
static void hpush(float f, uint32_t i) {
    if (hn == hcap) { hcap = hcap ? hcap * 2 : 1 << 16; heap = realloc(heap, hcap * sizeof(HE)); if (!heap) die("oom heap"); }
    size_t k = hn++;
    while (k) { size_t p = (k - 1) / 2; if (heap[p].f <= f) break; heap[k] = heap[p]; k = p; }
    heap[k].f = f; heap[k].i = i;
}
static HE hpop(void) {
    HE top = heap[0], last = heap[--hn]; size_t k = 0;
    while (1) { size_t c = 2 * k + 1; if (c >= hn) break; if (c + 1 < hn && heap[c + 1].f < heap[c].f) c++; if (heap[c].f >= last.f) break; heap[k] = heap[c]; k = c; }
    heap[k] = last; return top;
}
static float *G; static int32_t *PAR; static uint32_t *VIS, GEN; static uint32_t *TGT, TGEN;
static const int DX8[8] = {1, -1, 0, 0, 1, 1, -1, -1}, DY8[8] = {0, 0, 1, -1, 1, -1, 1, -1};
static int TX, TY;
static inline float heur(int x, int y) {
    int dx = abs(x - TX), dy = abs(y - TY), mn = dx < dy ? dx : dy, mx = dx < dy ? dy : dx;
    return (float)((mn * 1.41421356 + (mx - mn)) * HW_);
}
static inline void unidx(size_t i, int *l, int *x, int *y) { *l = (int)(i / NC2); size_t r = i % NC2; *y = (int)(r / NX); *x = (int)(r % NX); }

// pair side check: P must be on the same side of the centreline at both ends. The travel
// direction at an end is taken along the line from the pads' midpoint to the launch cell
// (outward at the start, inward at the end), which is how the emitter fans out to the pads.
static Net *CURP; static int PSIDE_ON = 0;
static int side_at(int t, int x, int y, int outward) {
    Term *T = &CURP->t[t];
    double mx = T->mid % NX, my = T->mid / NX, dx = x - mx, dy = y - my;
    if (!outward) { dx = -dx; dy = -dy; }
    double px = T->centre % NX - x, py = T->centre / NX - y;
    double s = dx * py - dy * px; return s > 1e-9 ? 1 : (s < -1e-9 ? -1 : 0);
}
static int dir_ok(int t, int x, int y, int dx, int dy, int outward) {
    // the step at an end may not turn more than 90 degrees away from the pads' normal
    Term *T = &CURP->t[t];
    double nx = x - T->mid % NX, ny = y - T->mid / NX;
    if (!outward) { nx = -nx; ny = -ny; }
    return dx * nx + dy * ny > 0;
}
static int pair_arrive_ok(size_t i, int tterm) {
    int l, x, y; unidx(i, &l, &x, &y);
    size_t a = i, second = i; while (PAR[a] >= 0) { second = a; a = (size_t)PAR[a]; }
    int fl, fx, fy; unidx(a, &fl, &fx, &fy);
    if (PAR[i] >= 0) {
        int pl, px, py; unidx((size_t)PAR[i], &pl, &px, &py);
        if (pl == l && !dir_ok(tterm, x, y, x - px, y - py, 0)) return 0;
        int sl, sx, sy; unidx(second, &sl, &sx, &sy);
        if (sl == fl && !dir_ok(0, fx, fy, sx - fx, sy - fy, 1)) return 0;
    }
    int s0 = side_at(0, fx, fy, 1), s1 = side_at(tterm, x, y, 0);
    if (s0 == 0 || s1 == 0) return 1;
    return s0 == s1;
}

static int VIASTRAIGHT;   // pairs: cells of straight run required before and after a via
// direction of the last k same-layer steps if they are all equal, else 0 (dx,dy in *ox,*oy)
static int straight_in(size_t i, int k, int *ox, int *oy) {
    int dx0 = 9, dy0 = 9; size_t ci = i;
    for (int b = 0; b < k; b++) {
        if (PAR[ci] < 0) return 0;
        size_t pi = (size_t)PAR[ci]; if (pi / NC2 != ci / NC2) return 0;
        int l1, x1, y1, l0, x0, y0; unidx(ci, &l1, &x1, &y1); unidx(pi, &l0, &x0, &y0);
        int dx = x1 - x0, dy = y1 - y0;
        if (dx0 == 9) { dx0 = dx; dy0 = dy; } else if (dx != dx0 || dy != dy0) return 0;
        ci = pi;
    }
    *ox = dx0; *oy = dy0; return 1;
}
// after a pair via, the first VIASTRAIGHT steps must keep the direction the via was entered with
static int after_via_ok(size_t i, int d) {
    size_t ci = i;
    for (int b = 0; b < VIASTRAIGHT && PAR[ci] >= 0; b++) {
        size_t pi = (size_t)PAR[ci];
        if (pi / NC2 != ci / NC2) {                    // ci is a via landing; pi the via start
            int dx, dy; if (!straight_in(pi, 1, &dx, &dy)) return 1;
            return DX8[d] == dx && DY8[d] == dy;
        }
        ci = pi;
    }
    return 1;
}
static int TURNBACK = 0;   // pairs: steps that may not point against the new step
static int turn_ok(size_t i, int d) {
    size_t ci = i; int cl, cx, cy; unidx(ci, &cl, &cx, &cy);
    for (int back = 0; back < TURNBACK && PAR[ci] >= 0; back++) {
        size_t pi = (size_t)PAR[ci]; int pl, px, py; unidx(pi, &pl, &px, &py);
        int ax = cx - px, ay = cy - py;
        if (ax == 0 && ay == 0) { ci = pi; back--; continue; }
        if (ax * DX8[d] + ay * DY8[d] < 0) return 0;
        ci = pi; cx = px; cy = py;
    }
    return 1;
}

static long astar(Net *n, Pt *src, int ns, int tterm, int bx0, int by0, int bx1, int by1) {
    GEN++; hn = 0;
    for (int k = 0; k < ns; k++) {
        size_t i = LI(src[k].l, src[k].x, src[k].y);
        G[i] = 0; VIS[i] = GEN; PAR[i] = -1; hpush(heur(src[k].x, src[k].y), (uint32_t)i);
    }
    int ispair = C[n->cls].pair;
    while (hn) {
        if (hn > 40000000) { hn = 0; return -1; }
        HE e = hpop(); size_t i = e.i; int l, x, y; unidx(i, &l, &x, &y);
        float gi = G[i];
        if (e.f > gi + heur(x, y) + 1e-3f) continue;
        if (TGT[i] == TGEN) {
            if (!ispair || !PSIDE_ON || pair_arrive_ok(i, tterm)) return (long)i;
            continue;
        }
        size_t c = CI(x, y);
        for (int d = 0; d < 8; d++) {
            int nx = x + DX8[d], ny = y + DY8[d];
            if (nx < bx0 || ny < by0 || nx > bx1 || ny > by1) continue;
            if (!track_static(n, l, nx, ny)) continue;
            if (d >= 4 && (!track_static(n, l, x + DX8[d], y) || !track_static(n, l, x, y + DY8[d]))) continue;
            if (ispair && TURNBACK && !turn_ok(i, d)) continue;
            if (ispair && VIASTRAIGHT && !after_via_ok(i, d)) continue;
            size_t j = LI(l, nx, ny);
            float ng = gi + (float)((d >= 4 ? 1.41421356 : 1.0) * cell_cost(n, l, CI(nx, ny)));
            if (VIS[j] != GEN || ng < G[j]) { VIS[j] = GEN; G[j] = ng; PAR[j] = (int32_t)i; hpush(ng + heur(nx, ny), (uint32_t)j); }
        }
        if (PAR[i] >= 0 && (size_t)PAR[i] / NC2 != (size_t)l) continue;   // no via straight after a via
        int sdx, sdy;
        if (ispair && VIASTRAIGHT && !straight_in(i, VIASTRAIGHT, &sdx, &sdy)) continue;
        if (via_static(n, x, y)) {
            float vc = (float)via_cost(n, c);
            for (int l2 = 0; l2 < NL; l2++) {
                if (l2 == l || !track_static(n, l2, x, y)) continue;
                size_t j = LI(l2, x, y); float ng = gi + vc;
                if (VIS[j] != GEN || ng < G[j]) { VIS[j] = GEN; G[j] = ng; PAR[j] = (int32_t)i; hpush(ng + heur(x, y), (uint32_t)j); }
            }
        }
    }
    return -1;
}

// ---------------------------------------------------------------- pull-tight smoothing
static int seg_ok(Net *n, int l, int x0, int y0, int x1, int y1) {
    int dx = (x1 > x0) - (x1 < x0), dy = (y1 > y0) - (y1 < y0), x = x0, y = y0;
    while (x != x1 || y != y1) {
        int px = x, py = y; if (x != x1) x += dx; if (y != y1) y += dy;
        if (!track_static(n, l, x, y) || OT[n->cls][LI(l, x, y)] > 0) return 0;
        if (px != x && py != y && (!track_static(n, l, x, py) || !track_static(n, l, px, y))) return 0;
    }
    return 1;
}
static int oct_ok(Net *n, int l, Pt a, Pt b, Pt *mid) {
    int dx = b.x - a.x, dy = b.y - a.y, adx = abs(dx), ady = abs(dy), sx = dx > 0 ? 1 : -1, sy = dy > 0 ? 1 : -1;
    if (dx == 0 || dy == 0 || adx == ady) { mid->l = -1; return seg_ok(n, l, a.x, a.y, b.x, b.y); }
    int m = adx < ady ? adx : ady;
    Pt m1 = {l, a.x + sx * m, a.y + sy * m};
    if (seg_ok(n, l, a.x, a.y, m1.x, m1.y) && seg_ok(n, l, m1.x, m1.y, b.x, b.y)) { *mid = m1; return 1; }
    Pt m2 = {l, b.x - sx * m, b.y - sy * m};
    if (seg_ok(n, l, a.x, a.y, m2.x, m2.y) && seg_ok(n, l, m2.x, m2.y, b.x, b.y)) { *mid = m2; return 1; }
    return 0;
}
static void raster(Pt a, Pt b, Pt *out, int *no) {
    int dx = (b.x > a.x) - (b.x < a.x), dy = (b.y > a.y) - (b.y < a.y), x = a.x, y = a.y;
    while (x != b.x || y != b.y) { if (x != b.x) x += dx; if (y != b.y) y += dy; out[(*no)++] = (Pt){a.l, x, y}; }
}
static void smooth_piece(Net *n, Pt **pp, int *pl) {
    Pt *p = *pp; int L = *pl; if (L < 3) return;
    Pt *out = xcalloc((size_t)L * 4 + 16, sizeof(Pt)); int no = 0, i = 0; out[no++] = p[0];
    int keep = C[n->cls].pair ? 2 : 0;     // pairs: keep the first/last cells (departure/arrival direction)
    // pairs: the straight runs into and out of vias stay as routed
    uint8_t *prot = xcalloc(L + 1, 1);
    if (C[n->cls].pair) for (int k = 0; k + 1 < L; k++) if (p[k].l != p[k + 1].l)
        for (int q = k - VIASTRAIGHT; q <= k + 1 + VIASTRAIGHT; q++) if (q >= 0 && q < L) prot[q] = 1;
    while (i < L - 1) {
        if (p[i + 1].l != p[i].l || i < keep || i >= L - 1 - keep || prot[i]) { out[no++] = p[i + 1]; i++; continue; }
        int re = i; while (re + 1 < L - keep && p[re + 1].l == p[i].l && !prot[re + 1]) re++;
        int best = i + 1; Pt bm = {-1, 0, 0};
        for (int j = (re < i + 400 ? re : i + 400); j > i + 1; j--) { Pt m; if (oct_ok(n, p[i].l, p[i], p[j], &m)) { best = j; bm = m; break; } }
        if (best == i + 1) out[no++] = p[i + 1];
        else { if (bm.l >= 0) { raster(p[i], bm, out, &no); raster(bm, p[best], out, &no); } else raster(p[i], p[best], out, &no); }
        i = best;
    }
    free(prot); free(p); *pp = out; *pl = no;
}

// ---------------------------------------------------------------- route one object
static int MARGIN_CELLS;
static int term_cells_src(Net *n, int t, Pt *out, int with_v) {
    Term *T = &n->t[t]; int k = 0;
    int m = T->dmask | (with_v ? T->vmask : 0);
    for (int q = 0; q < T->ncell; q++) for (int l = 0; l < NL; l++)
        if (m >> l & 1) { int x = T->cell[q] % NX, y = T->cell[q] / NX; if (track_static(n, l, x, y)) out[k++] = (Pt){l, x, y}; }
    return k;
}
static int vp_ok(Net *n, Term *T) {
    for (int q = 0; q < T->nvp; q++) if (!via_static_r(n, T->vp[q] % NX, T->vp[q] / NX, C[n->cls].vr1, C[n->cls].vdr1)) return 0;
    return T->nvp > 0;
}

static int route_obj(Net *n, int wide) {
    int bx0 = NX, by0 = NY, bx1 = 0, by1 = 0;
    for (int t = 0; t < n->nterm; t++) for (int q = 0; q < n->t[t].ncell; q++) {
        int x = n->t[t].cell[q] % NX, y = n->t[t].cell[q] / NX;
        if (x < bx0) bx0 = x;
        if (x > bx1) bx1 = x;
        if (y < by0) by0 = y;
        if (y > by1) by1 = y;
    }
    int m = wide ? NX + NY : MARGIN_CELLS;
    bx0 -= m; by0 -= m; bx1 += m; by1 += m;
    if (bx0 < 1) bx0 = 1;
    if (by0 < 1) by0 = 1;
    if (bx1 > NX - 2) bx1 = NX - 2;
    if (by1 > NY - 2) by1 = NY - 2;
    int ispair = C[n->cls].pair;
    int v0 = ispair && vp_ok(n, &n->t[0]), v1 = ispair && vp_ok(n, &n->t[n->nterm - 1]);
    size_t cap = 1 << 16; Pt *tree = xcalloc(cap, sizeof(Pt)); int tl = 0;
    Pt *full = xcalloc(cap, sizeof(Pt)); int fl = 0;
    int ns = term_cells_src(n, 0, tree, v0);
    if (!ns) { free(tree); free(full); return 0; }
    tl = ns;
    CURP = n; PSIDE_ON = ispair && n->nterm == 2;
    int *done = xcalloc(n->nterm, sizeof(int)); done[0] = 1;
    for (int it = 1; it < n->nterm; it++) {
        // next terminal: nearest (centre) to terminal 0's centre among the rest
        int best = -1; double bd = 1e30;
        for (int t = 1; t < n->nterm; t++) if (!done[t]) {
            double d = hypot(n->t[t].centre % NX - n->t[0].centre % NX, n->t[t].centre / NX - n->t[0].centre / NX);
            if (d < bd) { bd = d; best = t; }
        }
        int t = best; done[t] = 1;
        TGEN++; Term *T = &n->t[t];
        int vm = (t == n->nterm - 1 && v1) ? T->vmask : 0;
        for (int q = 0; q < T->ncell; q++) for (int l = 0; l < NL; l++)
            if ((T->dmask | vm) >> l & 1) TGT[LI(l, T->cell[q] % NX, T->cell[q] / NX)] = TGEN;
        TX = T->centre % NX; TY = T->centre / NX;
        long hit = astar(n, tree, tl, t, bx0, by0, bx1, by1);
        if (hit < 0) { free(tree); free(full); free(done); return 0; }
        int sl = 0; for (long i = hit; i >= 0; i = PAR[i]) sl++;
        if ((size_t)(fl + sl + 2) > cap || (size_t)(tl + sl) > cap) {
            while ((size_t)(fl + sl + 2) > cap || (size_t)(tl + sl) > cap) cap *= 2;
            tree = realloc(tree, cap * sizeof(Pt)); full = realloc(full, cap * sizeof(Pt)); if (!tree || !full) die("oom path");
        }
        Pt *seg = xcalloc(sl, sizeof(Pt)); int q = sl;
        for (long i = hit; i >= 0; i = PAR[i]) { int l, x, y; unidx((size_t)i, &l, &x, &y); seg[--q] = (Pt){l, x, y}; }
        if (fl) full[fl++] = (Pt){-9, 0, 0};
        for (int k = 0; k < sl; k++) { full[fl++] = seg[k]; tree[tl++] = seg[k]; }
        free(seg);
    }
    free(tree); free(done);
    // smooth each piece
    Pt *res = xcalloc((size_t)fl * 4 + 64, sizeof(Pt)); int rl = 0, st = 0;
    for (int k = 0; k <= fl; k++) if (k == fl || full[k].l == -9) {
        int L = k - st; Pt *pc = xcalloc(L + 1, sizeof(Pt)); memcpy(pc, full + st, sizeof(Pt) * L);
        smooth_piece(n, &pc, &L);
        if (rl) res[rl++] = (Pt){-9, 0, 0};
        res = realloc(res, sizeof(Pt) * (rl + L + (size_t)fl * 4 + 64));
        memcpy(res + rl, pc, sizeof(Pt) * L); rl += L; free(pc); st = k + 1;
    }
    free(full);
    free(n->path); n->path = res; n->plen = rl;
    // implicit end vias (pair ends reached on a via-in-pad layer)
    n->imp0 = n->imp1 = 0;
    if (ispair && rl) {
        if (!(n->t[0].dmask >> res[0].l & 1)) n->imp0 = 1;
        if (!(n->t[n->nterm - 1].dmask >> res[rl - 1].l & 1)) n->imp1 = 1;
    }
    return 1;
}

static int conflicts(Net *n, int bump) {
    int c = 0;
    for (int k = 0; k < n->plen; k++) {
        Pt p = n->path[k]; if (p.l < 0) continue;
        size_t i = LI(p.l, p.x, p.y);
        if (OT[n->cls][i] > 0) { c++; if (bump) HIST[i] += (float)HINC; }
        if (isvia(n->path, k, n->plen) && OV[n->cls][CI(p.x, p.y)] > 0) { c++; if (bump) HISTV[CI(p.x, p.y)] += (float)HINC; }
    }
    return c;
}
static int conflicts_self_excluded(Net *n, int bump) {
    stamp(n, -1); int c = conflicts(n, bump); stamp(n, +1); return c;
}

static double path_len(Net *n) {
    double L = 0;
    for (int k = 0; k + 1 < n->plen; k++) {
        Pt a = n->path[k], b = n->path[k + 1];
        if (a.l < 0 || b.l < 0 || a.l != b.l) continue;
        L += hypot(b.x - a.x, b.y - a.y) * RES;
    }
    return L;
}
static int nvias(Net *n) { int v = 0; for (int k = 0; k < n->plen; k++) v += isvia(n->path, k, n->plen); return v + n->imp0 * 2 + n->imp1 * 2; }

// ---------------------------------------------------------------- output / input of paths
static void write_paths(const char *dir) {
    char fn[1024]; snprintf(fn, sizeof fn, "%s/paths.txt", dir); FILE *f = fopen(fn, "w"); if (!f) die("cannot write paths");
    for (int i = 0; i < NN; i++) {
        Net *n = &N[i]; fprintf(f, "%d %d %d %d %d\n", n->id, n->ok, n->plen, n->imp0, n->imp1);
        for (int k = 0; k < n->plen; k++) fprintf(f, "%d %d %d\n", n->path[k].l, n->path[k].x, n->path[k].y);
    }
    fclose(f);
}
static void read_paths(const char *dir) {
    char fn[1024]; snprintf(fn, sizeof fn, "%s/paths.txt", dir); FILE *f = fopen(fn, "r"); if (!f) die("no paths.txt");
    int id, ok, pl, i0, i1;
    while (fscanf(f, "%d %d %d %d %d", &id, &ok, &pl, &i0, &i1) == 5) {
        Net *n = NULL; for (int i = 0; i < NN; i++) if (N[i].id == id) n = &N[i];
        if (!n) die("paths.txt names an unknown net");
        n->ok = ok; n->plen = pl; n->imp0 = i0; n->imp1 = i1; n->path = xcalloc(pl + 1, sizeof(Pt));
        for (int k = 0; k < pl; k++) if (fscanf(f, "%d %d %d", &n->path[k].l, &n->path[k].x, &n->path[k].y) != 3) die("bad paths.txt");
    }
    fclose(f);
}
static void write_report(const char *dir, const char *phase) {
    char fn[1024]; snprintf(fn, sizeof fn, "%s/report_%s.txt", dir, phase); FILE *f = fopen(fn, "w"); if (!f) die("cannot write report");
    for (int i = 0; i < NN; i++) {
        Net *n = &N[i];
        fprintf(f, "%d %s ok=%d len=%.4f vias=%d conflicts=%d\n", n->id, n->name, n->ok, path_len(n), nvias(n), n->ok ? conflicts_self_excluded(n, 0) : -1);
    }
    fclose(f);
}

static void alloc_work(void) {
    USED = xcalloc(NCL, sizeof(int)); for (int i = 0; i < NN; i++) USED[N[i].cls] = 1;
    for (int c = 0; c < NCL; c++) if (USED[c]) { OT[c] = xcalloc((size_t)NL * NC2, 2); OV[c] = xcalloc(NC2, 2); }
    HIST = xcalloc((size_t)NL * NC2, 4); HISTV = xcalloc(NC2, 4);
    G = xcalloc((size_t)NL * NC2, 4); PAR = xcalloc((size_t)NL * NC2, 4); VIS = xcalloc((size_t)NL * NC2, 4); TGT = xcalloc((size_t)NL * NC2, 4);
    mkdisks();
    MARGIN_CELLS = (int)(8.0 / RES);
    VIA_BASE = VIA_MM / RES;
}

// ---------------------------------------------------------------- route phase
static int cmp_crit(const void *a, const void *b) {
    const Net *x = *(Net *const *)a, *y = *(Net *const *)b;
    return (x->crit < y->crit) - (x->crit > y->crit);
}
static void route_phase(const char *dir, int iters, unsigned seed) {
    srand(seed);
    Net **ord = xcalloc(NN, sizeof(Net *));
    for (int i = 0; i < NN; i++) {
        Net *n = &N[i]; ord[i] = n;
        double span = 0; for (int t = 1; t < n->nterm; t++) span += hypot(n->t[t].centre % NX - n->t[0].centre % NX, n->t[t].centre / NX - n->t[0].centre / NX);
        n->crit = (C[n->cls].pair ? 1e6 : 0) + span;
    }
    qsort(ord, NN, sizeof(Net *), cmp_crit);
    TURNBACK = 0;
    int best = 1 << 30;
    uint8_t *dead = xcalloc(NN, 1);          // objects with no legal route at all: skipped after the first try
    Pt **bestp = xcalloc(NN, sizeof(Pt *)); int *bestl = xcalloc(NN, sizeof(int)), *besti = xcalloc(NN * 3, sizeof(int));
    for (int it = 0; it < iters; it++) {
        PRES = 0.5 * pow(1.35, it);
        int rerouted = 0, failed = 0;
        for (int k = 0; k < NN; k++) {
            Net *n = ord[k];
            if (it > 0 && n->ok && conflicts_self_excluded(n, 0) == 0) continue;
            if (dead[n - N]) continue;
            if (n->plen) stamp(n, -1);
            TURNBACK = C[n->cls].pair ? (int)ceil(2.0 * C[n->cls].hw[0] / RES) : 0;
            VIASTRAIGHT = C[n->cls].pair ? (int)ceil(C[n->cls].vr / RES) + 1 : 0;
            int ok = route_obj(n, 0);
            if (!ok) ok = route_obj(n, 1);
            n->ok = ok; rerouted++;
            if (ok) stamp(n, +1); else { failed++; dead[n - N] = 1; free(n->path); n->path = NULL; n->plen = 0;
                fprintf(stderr, "  no legal route for %s\n", n->name); }
        }
        int tot = 0, bad = 0;
        for (int k = 0; k < NN; k++) { Net *n = &N[k]; if (!n->ok) continue; int c = conflicts_self_excluded(n, 1); tot += c; bad += c > 0; }
        fprintf(stderr, "iter %2d: rerouted %3d, failed %d, objects in conflict %3d (%d cells)\n", it, rerouted, failed, bad, tot);
        if (bad && bad <= 12) {
            fprintf(stderr, "  in conflict:");
            for (int k = 0; k < NN; k++) if (N[k].ok && conflicts_self_excluded(&N[k], 0)) fprintf(stderr, " %s", N[k].name);
            fprintf(stderr, "\n");
        }
        if (tot < best) {          // keep the best state seen
            best = tot;
            for (int k = 0; k < NN; k++) {
                free(bestp[k]); bestp[k] = NULL; bestl[k] = N[k].plen;
                if (N[k].plen) { bestp[k] = xcalloc(N[k].plen, sizeof(Pt)); memcpy(bestp[k], N[k].path, sizeof(Pt) * N[k].plen); }
                besti[3 * k] = N[k].ok; besti[3 * k + 1] = N[k].imp0; besti[3 * k + 2] = N[k].imp1;
            }
        }
        if (tot == 0) break;
        // shuffle the order of the conflicting objects a little so ties break differently
        for (int k = NN - 1; k > 0; k--) if (rand() % 4 == 0) { int j = rand() % (k + 1); if (C[ord[j]->cls].pair == C[ord[k]->cls].pair) { Net *t = ord[k]; ord[k] = ord[j]; ord[j] = t; } }
    }
    free(ord);
    // restore the best state
    for (int k = 0; k < NN; k++) if (N[k].plen) stamp(&N[k], -1);
    for (int k = 0; k < NN; k++) {
        free(N[k].path); N[k].path = bestp[k]; N[k].plen = bestl[k];
        N[k].ok = besti[3 * k]; N[k].imp0 = besti[3 * k + 1]; N[k].imp1 = besti[3 * k + 2];
        if (N[k].plen) stamp(&N[k], +1);
    }
    fprintf(stderr, "best state: %d conflict cells\n", best);
    free(dead); free(bestl); free(besti); free(bestp);
    write_paths(dir); write_report(dir, "route");
}

// ---------------------------------------------------------------- tune phase (accordion meanders)
static int own_far(Net *n, Pt p, int lo, int hi, int mind2) {
    for (int q = 0; q < n->plen; q++) {
        if (q >= lo && q <= hi) continue;
        Pt r = n->path[q]; if (r.l != p.l) continue;
        int dx = r.x - p.x, dy = r.y - p.y; if (dx * dx + dy * dy < mind2) return 0;
    }
    return 1;
}
static int TUNE_PS = 0;
static double add_meander(Net *n, double need, double maxadd) {
    const Class *k = &C[n->cls];
    int pitch = (int)ceil((2 * k->hw[0] + k->mgap) / RES + 0.5);
    if (pitch < 2) pitch = 2;
    int mind2 = (pitch - 1) * (pitch - 1);
    // smallest tooth height: pairs need room for concentric fillets on both corners of a tooth side
    int amin = k->pair ? (int)ceil(2.0 * k->hw[0] / RES) : 2;
    int bi = -1, bj = -1, bs = 0, bk = 0, bA = 0; double bg = 0;
    for (int i = 0; i + 1 < n->plen;) {
        Pt a = n->path[i], b = n->path[i + 1];
        if (a.l < 0 || b.l != a.l || (a.x == b.x && a.y == b.y)) { i++; continue; }
        int dx = b.x - a.x, dy = b.y - a.y, j = i + 1;
        while (j + 1 < n->plen && n->path[j + 1].l == a.l && n->path[j + 1].x - n->path[j].x == dx && n->path[j + 1].y - n->path[j].y == dy) j++;
        int run = j - i; double dn = ((dx && dy) ? 1.41421356 : 1.0) * (TUNE_PS ? k->pps[a.l] : 1.0);   // gain per cell, mm or ps
        int skip = 0;
        // leave the first and last pitch of the run alone (corners)
        if (!skip && run >= 4 * pitch) {
            for (int side = -1; side <= 1; side += 2) {
                int nx = -dy * side, ny = dx * side;
                int kmax = (run - 2 * pitch) / (2 * pitch);
                for (int kk = 1; kk <= kmax; kk++) {
                    int A = (int)ceil(need / (2.0 * kk * RES * dn)); if (A < amin) A = amin;
                    if (2.0 * kk * A * RES * dn > maxadd) { A = (int)floor(maxadd / (2.0 * kk * RES * dn)); if (A < amin) continue; }
                    if (A > 40 * pitch) continue;
                    double gain = 2.0 * kk * A * RES * dn;
                    int s0 = (run - 2 * kk * pitch) / 2, okc = 1;
                    for (int t = 0; t < kk && okc; t++) {
                        int st = s0 + t * 2 * pitch; Pt base = n->path[i + st];
                        for (int h = 1; h <= A && okc; h++) for (int w = 0; w <= pitch && okc; w++) {
                            if (h < A && w > 0 && w < pitch) continue;   // tooth outline: two legs and the top
                            Pt p = {a.l, base.x + nx * h + dx * w, base.y + ny * h + dy * w};
                            if (!track_static(n, p.l, p.x, p.y) || OT[n->cls][LI(p.l, p.x, p.y)] > 0) okc = 0;
                            else if (dx && dy && (!track_static(n, p.l, p.x + 1, p.y) || !track_static(n, p.l, p.x, p.y + 1))) okc = 0;
                            else if (!own_far(n, p, i - pitch, j + pitch, mind2)) okc = 0;
                        }
                    }
                    if (!okc) continue;
                    if (bi < 0 || fabs(need - gain) < fabs(need - bg)) { bi = i; bj = j; bs = side; bk = kk; bA = A; bg = gain; }
                    break;
                }
            }
        }
        i = j > i ? j : i + 1;
    }
    if (bi < 0) return 0;
    Pt a = n->path[bi], b = n->path[bi + 1]; int dx = b.x - a.x, dy = b.y - a.y, nx = -dy * bs, ny = dx * bs;
    int run = bj - bi, s0 = (run - 2 * bk * pitch) / 2;
    Pt *np = xcalloc((size_t)n->plen + 4 * bk * (bA + pitch) + 16, sizeof(Pt)); int nl = 0, pos = 0;
    for (int q = 0; q <= bi; q++) np[nl++] = n->path[q];
    for (int t = 0; t < bk; t++) {
        int st = s0 + t * 2 * pitch;
        while (pos < st) { pos++; np[nl++] = n->path[bi + pos]; }
        Pt base = n->path[bi + st];
        for (int h = 1; h <= bA; h++) np[nl++] = (Pt){a.l, base.x + nx * h, base.y + ny * h};
        for (int w = 1; w <= pitch; w++) np[nl++] = (Pt){a.l, base.x + nx * bA + dx * w, base.y + ny * bA + dy * w};
        for (int h = bA - 1; h >= 0; h--) np[nl++] = (Pt){a.l, base.x + dx * pitch + nx * h, base.y + dy * pitch + ny * h};
        pos = st + pitch;
    }
    while (bi + pos < n->plen - 1) { pos++; np[nl++] = n->path[bi + pos]; }
    free(n->path); n->path = np; n->plen = nl;
    return bg;
}
static void tune_phase(const char *dir) {
    read_paths(dir);
    for (int i = 0; i < NN; i++) if (N[i].ok) stamp(&N[i], +1);
    char fn[1024]; snprintf(fn, sizeof fn, "%s/targets.txt", dir); FILE *f = fopen(fn, "r"); if (!f) die("no targets.txt");
    int id, unit; double lo, hi; int tuned = 0, short_ = 0;
    while (fscanf(f, "%d %lf %lf %d", &id, &lo, &hi, &unit) == 4) {
        TUNE_PS = unit == 1;
        Net *n = NULL; for (int i = 0; i < NN; i++) if (N[i].id == id) n = &N[i];
        if (!n || !n->ok || lo <= 0) continue;
        stamp(n, -1);
        double added = 0;
        for (int guard = 0; guard < 64 && added < lo - 1e-6; guard++) {
            double g = add_meander(n, lo - added, hi - added);
            if (g <= 0) break;
            added += g;
        }
        stamp(n, +1);
        tuned++; if (added < lo - 1e-6) { short_++; fprintf(stderr, "tune: %s short by %.2f %s\n", n->name, lo - added, TUNE_PS ? "ps" : "mm"); }
    }
    fclose(f);
    fprintf(stderr, "tuned %d objects, %d still short\n", tuned, short_);
    write_paths(dir); write_report(dir, "tune");
}

int main(int argc, char **argv) {
    if (argc < 3) { fprintf(stderr, "usage: marscore route|tune DIR [-i ITERS] [-s SEED]\n"); return 2; }
    int iters = 60; unsigned seed = 1;
    for (int a = 3; a + 1 < argc; a += 2) {
        if (!strcmp(argv[a], "-i")) iters = atoi(argv[a + 1]);
        else if (!strcmp(argv[a], "-s")) seed = (unsigned)atoi(argv[a + 1]);
        else { fprintf(stderr, "unknown option %s\n", argv[a]); return 2; }
    }
    load(argv[2]); alloc_work();
    if (!strcmp(argv[1], "route")) route_phase(argv[2], iters, seed);
    else if (!strcmp(argv[1], "tune")) tune_phase(argv[2]);
    else { fprintf(stderr, "unknown command %s\n", argv[1]); return 2; }
    return 0;
}

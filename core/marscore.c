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
// Copyright (C) 2026 by Lone Dynamics Corporation
// SPDX-License-Identifier: 0BSD

#include <math.h>
#include <time.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

#define MAXC 16
#define MAXZ 8
#define MAXL 16

static int NX, NY, NL, NZ, FL;
static double RES, X0, Y0;
static size_t NC2;                       // NX*NY
static uint16_t *D1, *D2, *EDGE;         // [FL][NY][NX], [NY][NX]
static int32_t *O1;
static uint8_t *NOGO, *ZONE;
static uint8_t *PAIRNOGO;      // pairnogo.bin (optional): bit l = no pair centreline on layer l (escape room of pads routed later)
static double VIA_VCLR;        // via to via copper clearance wherever the vias are (0: class and zone clearances)
static double EDGE_CLR, HOLE_CLR, HOLE_CU, VIA_TCLR;   // VIA_TCLR: via to track clearance (0: class clearances)

typedef struct {
    int pair, lmask;
    double vr, vdr, vr1, vdr1, viacost, hw0;
    double lcost[MAXL];
    double hw[MAXZ], clr[MAXZ];
    double mgap, pps[MAXL];
    double poff;                  // pairs: track offset from the centreline (mm)
} Class;
static double SKEWMAX = 1e9;     // mm of P/N skew a split end may leave
static double XSP[MAXC][MAXC];          // extra spacing between classes (outside zones)
static int SOFTSP = 0;                  // 1: spacing rules are a cost (NEAR maps), not a keep-out
static double SPW = 0.6;                // cost weight per neighbour inside the spacing band
static Class C[MAXC];
static int NCL;

typedef struct { int l, x, y; } Pt;
typedef struct {
    int dmask, vmask, centre, mid, ncell, nvp, split, loose;   // split: pair end whose two tracks find their own way to the pads (side-agnostic); loose: its stubs are evened out later (no skew limit here)
    int *cell, vp[2];
} Term;
typedef struct {
    int id, cls, nterm; char name[128];
    int nav; int av[24][4];        // disks (x, y, r in cells, layer mask or 0 for all) this object's tracks stay out of
    int own;                      // owner id of this object's static copper (alias.txt: several objects of one net)
    int st;                       // how many times this object's path is stamped into the occupancy maps
    Term *t;
    Pt *path; int plen;           // pieces separated by l == -9
    int ok, imp0, imp1;           // implicit end vias (pairs at via-in-pad balls)
    double crit;
} Net;
static Net *N; static int NN;

static int VIASTRAIGHT = 0;
static int TUNE_PS, SOFT;
static int NOMEANDER = 0;   // -nomeander: length steps only straighten members that are too long
static int LCLEAN = 0;   // -lclean M: settle mode, a length change is kept only if the state settles again within M passes
static double *CORR;           // [NN][2]: emitted minus grid estimate (mm, ps), from the last emission
static double *PSCALE;         // per object: factor on the present-congestion cost (straightening long nets)
static double *PBASE;          // its resting value: priority (prio.txt) times the length criticality
static double est(int i, int unit);
#define CI(x, y) ((size_t)(y) * NX + (x))
#define LI(l, x, y) ((size_t)(l) * NC2 + CI(x, y))

static void mark_zone_edges(void);
static int8_t *VOFF;           // voff.bin (optional): [flag, dx, dy in microns] per cell: a via there sits off the cell centre (pad centre)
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
    mark_zone_edges();
    { char fn[1024]; snprintf(fn, sizeof fn, "%s/voff.bin", dir); FILE *vf = fopen(fn, "rb");
      if (vf && getenv("MARS_NOVOFF")) { fclose(vf); vf = NULL; }
      if (vf) { VOFF = xcalloc(3 * NC2, 1); if (fread(VOFF, 1, 3 * NC2, vf) != 3 * NC2) die("short voff.bin"); fclose(vf); } }
    { char fn[1024]; snprintf(fn, sizeof fn, "%s/pairnogo.bin", dir); FILE *pf = fopen(fn, "rb");
      if (pf) { PAIRNOGO = xcalloc(NC2, 1); if (fread(PAIRNOGO, 1, NC2, pf) != NC2) die("short pairnogo.bin"); fclose(pf); } }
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
    if (fscanf(f, "%d %lf", &SOFTSP, &SPW) != 2) { SOFTSP = 0; }
    for (int c = 0; c < NCL; c++) if (fscanf(f, "%lf", &C[c].poff) != 1) C[c].poff = 0;
    if (fscanf(f, "%lf", &SKEWMAX) != 1) SKEWMAX = 1e9;
    if (fscanf(f, "%lf", &VIA_TCLR) != 1) VIA_TCLR = 0;
    if (fscanf(f, "%lf", &VIA_VCLR) != 1) VIA_VCLR = 0;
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
        n->own = n->id;
        n->t = xcalloc(n->nterm, sizeof(Term));
        for (int t = 0; t < n->nterm; t++) {
            Term *T = &n->t[t];
            if (fscanf(f, "%d %d %d %d %d %d", &T->dmask, &T->vmask, &T->centre, &T->mid, &T->ncell, &T->nvp) != 6) die("bad terminal");
            T->split = T->dmask >> 30 & 1; T->loose = T->dmask >> 29 & 1; T->dmask &= ~(3 << 29);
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
// Occupancy halos are sized by the zone of the stamping cell, as if the neighbour were in the same
// zone. Just inside a zone's edge the neighbour may be outside, on the wider rules: there the
// default (outside) rules are stamped.
static uint8_t *ZEDGE;         // 1: within 5 cells of the zone's edge (tracks); 2: within 9 (a via's halo reaches further)
static void mark_zone_edges(void) {
    const int R = 9;
    ZEDGE = xcalloc(NC2, 1);
    for (int y = 0; y < NY; y++) for (int x = 0; x < NX; x++) {
        int z = zone_at(CI(x, y)); if (!z) continue;
        int best = 99;
        for (int dy = -R; dy <= R; dy++) for (int dx = -R; dx <= R; dx++) {
            int xx = x + dx, yy = y + dy; if (xx < 0 || yy < 0 || xx >= NX || yy >= NY) continue;
            if (zone_at(CI(xx, yy)) != z) { int d = abs(dx) > abs(dy) ? abs(dx) : abs(dy); if (d < best) best = d; }
        }
        ZEDGE[CI(x, y)] = best <= 5 ? 1 : best <= R ? 2 : 0;
    }
}
static inline int zone_stamp(size_t c) { int z = zone_at(c); return (z && ZEDGE && ZEDGE[c] == 1) ? 0 : z; }
static inline int zone_stamp_via(size_t c) { int z = zone_at(c); return (z && ZEDGE && ZEDGE[c]) ? 0 : z; }

// track_static's answer does not change while one object is being routed, and the search asks
// for the same cell many times: remembered per cell, tagged with a number that changes whenever
// the object, its avoid discs or the fixed copper it may see changes
static uint32_t *TSM = NULL, TSGEN = 1;
static const Net *TSNET = NULL; static int TSNAV = -1;
static inline int track_static0(const Net *n, int l, int x, int y);
static inline int track_static(const Net *n, int l, int x, int y) {
    if (x < 1 || y < 1 || x >= NX - 1 || y >= NY - 1) return 0;
    if (!TSM) return track_static0(n, l, x, y);
    if (n != TSNET || n->nav != TSNAV) { TSNET = n; TSNAV = n->nav; TSGEN++; }
    uint32_t *m = &TSM[(size_t)l * NX * NY + CI(x, y)];
    if ((*m >> 1) == TSGEN) return *m & 1;
    int r = track_static0(n, l, x, y);
    *m = TSGEN << 1 | (uint32_t)r;
    return r;
}
static inline int track_static0(const Net *n, int l, int x, int y) {
    const Class *k = &C[n->cls];
    if (!(k->lmask >> l & 1)) return 0;
    size_t c = CI(x, y);
    if (NOGO[c] >> l & 1) return 0;
    if (PAIRNOGO && k->pair && (PAIRNOGO[c] >> l & 1)) return 0;
    for (int a = 0; a < n->nav; a++) {
        int ax = x - n->av[a][0], ay = y - n->av[a][1];
        if (n->av[a][3] && !(n->av[a][3] >> l & 1)) continue;
        if (ax * ax + ay * ay < n->av[a][2] * n->av[a][2]) return 0;
    }
    int z = zone_at(c);
    double hw = k->hw[z];
    if (eff(l, c, n->own) < hw + k->clr[z] - 1e-4) return 0;
    if (EDGE[c] * 1e-3 < hw + EDGE_CLR - 1e-4) return 0;
    if (eff(NL + 1, c, n->own) < hw + HOLE_CU - 1e-4) return 0;
    return 1;
}
static inline int via_static_r(const Net *n, int x, int y, double vr, double vdr) {
    if (x < 2 || y < 2 || x >= NX - 2 || y >= NY - 2) return 0;
    const Class *k = &C[n->cls];
    size_t c = CI(x, y);
    if (NOGO[c] & 0x80) return 0;
    int z = zone_at(c);
    // ring to copper by the clearance, and drill to copper by the copper-to-hole rule (a neck-down
    // zone's smaller clearance must not bring a drill closer to a static track than hole_clearance)
    if (eff(NL, c, n->own) < fmax(vr + fmax(k->clr[z], VIA_TCLR), vdr + HOLE_CU) - 1e-4) return 0;
    if (eff(NL + 1, c, n->own) < vdr + HOLE_CLR - 1e-4) return 0;
    if (EDGE[c] * 1e-3 < vr + EDGE_CLR - 1e-4) return 0;
    return 1;
}
static inline int via_static(const Net *n, int x, int y) { return via_static_r(n, x, y, C[n->cls].vr, C[n->cls].vdr); }

// ---------------------------------------------------------------- occupancy (other routed objects)
typedef struct { int n; int16_t *dx, *dy; double r; } Disk;
static Disk mkdisk(double r) {
    Disk d; int R = (int)ceil(r / RES + 1e-9); d.n = 0; d.r = r;
    d.dx = xcalloc((2 * R + 1) * (2 * R + 1), 2); d.dy = xcalloc((2 * R + 1) * (2 * R + 1), 2);
    for (int j = -R; j <= R; j++) for (int i = -R; i <= R; i++)
        if (hypot(i, j) * RES < r - 1e-6) { d.dx[d.n] = i; d.dy[d.n] = j; d.n++; }
    return d;
}
// [a][c][z]: object of class a seen by class c in zone z
static Disk DTT[MAXC][MAXC][MAXZ], DTV[MAXC][MAXC][MAXZ], DVT[MAXC][MAXC][MAXZ], DVV[MAXC][MAXC][MAXZ];
// The same for a cell on a diagonal step. Between two cells of a diagonal the track passes half a
// cell diagonal from either: a neighbour whose cells are all r away can be sqrt(r^2 - res^2/2)
// from the copper (two parallel diagonals 7 cells apart came out at 0.0975 for 0.100). Only cells
// straight across the diagonal are affected, so the disc grows only there: [0] for a step along
// (1,1), [1] along (1,-1).
static Disk DTTd[2][MAXC][MAXC][MAXZ], DTVd[2][MAXC][MAXC][MAXZ];
#define DIAGR(r) sqrt((r) * (r) + RES * RES / 2)
static Disk mkdiskd(double r, int dir) {
    double r2 = DIAGR(r);
    Disk d; int R = (int)ceil(r2 / RES + 1e-9); d.n = 0; d.r = r;
    d.dx = xcalloc((2 * R + 1) * (2 * R + 1), 2); d.dy = xcalloc((2 * R + 1) * (2 * R + 1), 2);
    for (int j = -R; j <= R; j++) for (int i = -R; i <= R; i++) {
        double h = hypot(i, j) * RES;
        int across = abs(dir == 0 ? i + j : i - j) <= 1;
        if (h < r - 1e-6 || (across && h < r2 - 1e-6)) { d.dx[d.n] = i; d.dy[d.n] = j; d.n++; }
    }
    return d;
}
static int DIAGSAFE = 0;        // MARS_DIAGSAFE=1: forbid it in the core. Off: it costs a channel where tracks are packed at the rule; the emitter moves such diagonals apart by the missing microns instead
static double VIA_EPS = 0.001;  // added to the track-to-via distance (MARS_VIAEPS, mm): rounding a corner next to a via at exactly the rule brings the copper a few microns closer
static Disk DVT1[MAXC][MAXC][MAXZ], DVV1[MAXC][MAXC][MAXZ], DSP[MAXC][MAXC][MAXZ];
static int16_t *NEAR[MAXC];            // soft spacing: how many other objects run within the spacing band
static int16_t *OT[MAXC], *OV[MAXC];
static uint8_t *LOCKOCC;                  // cells under locked objects (tuned): soft meanders may not take them
static uint8_t *LOCKED;                   // per object: never rerouted in a resumed route    // OT[c]: [NL][NY][NX] track keep-out count seen by class c; OV[c]: via
static float *HIST, *HISTV;
static int *USED;                         // classes in use

static void mkdisks(void) {
    for (int a = 0; a < NCL; a++) for (int c = 0; c < NCL; c++) for (int z = 0; z <= NZ; z++) {
        double cl = fmax(C[a].clr[z], C[c].clr[z]);
        if (z == 0 && !SOFTSP) cl = fmax(cl, XSP[a][c]);
        DSP[a][c][z] = mkdisk(z == 0 && SOFTSP && XSP[a][c] > cl ? C[a].hw[z] + C[c].hw[z] + XSP[a][c] : 0.0);
        DTT[a][c][z] = mkdisk(C[a].hw[z] + C[c].hw[z] + cl);
        for (int q = 0; q < 2; q++) DTTd[q][a][c][z] = mkdiskd(C[a].hw[z] + C[c].hw[z] + cl, q);
        double vcl = fmax(cl, VIA_TCLR) + VIA_EPS;   // track against via (a micron in hand: rounding a corner next to a via at exactly the rule brings the copper closer)
        DTV[a][c][z] = mkdisk(fmax(C[a].hw[z] + C[c].vr + vcl, C[a].hw[z] + C[c].vdr + HOLE_CU));
        for (int q = 0; q < 2; q++) DTVd[q][a][c][z] = mkdiskd(fmax(C[a].hw[z] + C[c].vr + vcl, C[a].hw[z] + C[c].vdr + HOLE_CU), q);
        DVT[a][c][z] = mkdisk(fmax(C[a].vr + C[c].hw[z] + vcl, C[a].vdr + C[c].hw[z] + HOLE_CU));
        DVV[a][c][z] = mkdisk(fmax(C[a].vr + C[c].vr + fmax(cl, VIA_VCLR), C[a].vdr + C[c].vdr + HOLE_CLR));
        DVT1[a][c][z] = mkdisk(fmax(C[a].vr1 + C[c].hw[z] + vcl, C[a].vdr1 + C[c].hw[z] + HOLE_CU));
        DVV1[a][c][z] = mkdisk(fmax(C[a].vr1 + C[c].vr + fmax(cl, VIA_VCLR), C[a].vdr1 + C[c].vdr + HOLE_CLR));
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
// a disc of radius r (mm) around a point (ox, oy) mm off the cell centre
static void dstamp_off(int16_t *a, double r, int x, int y, double ox, double oy, int s) {
    int R = (int)ceil((r + 0.05) / RES);
    for (int j = -R; j <= R; j++) for (int i = -R; i <= R; i++) {
        int xx = x + i, yy = y + j;
        if (xx < 0 || yy < 0 || xx >= NX || yy >= NY) continue;
        if (hypot(i * RES - ox, j * RES - oy) < r - 1e-6) a[CI(xx, yy)] += s;
    }
}
// A via's halo by the rules where the other object would be: a track outside a neck-down zone
// is wider and keeps more clearance than one inside, whichever side the via is on.
static void dstamp_zone(int16_t *a, const Disk *dz, int x, int y, double ox, double oy, int s) {
    double rmax = 0; for (int z = 0; z <= NZ; z++) if (dz[z].r > rmax) rmax = dz[z].r;
    int R = (int)ceil((rmax + 0.05) / RES);
    for (int j = -R; j <= R; j++) for (int i = -R; i <= R; i++) {
        int xx = x + i, yy = y + j;
        if (xx < 0 || yy < 0 || xx >= NX || yy >= NY) continue;
        if (hypot(i * RES - ox, j * RES - oy) < dz[zone_at(CI(xx, yy))].r - 1e-6) a[CI(xx, yy)] += s;
    }
}
static void stamp_via(int a, int x, int y, int s, int single) {
    static int vz = -1; if (vz < 0) vz = getenv("MARS_VIAZONE") ? atoi(getenv("MARS_VIAZONE")) : 1;
    if (NZ > 0 && vz) {
        size_t ci = CI(x, y);
        int off = VOFF && VOFF[ci];
        double ox = off ? VOFF[NC2 + ci] * 1e-3 : 0, oy = off ? VOFF[2 * NC2 + ci] * 1e-3 : 0;
        for (int c = 0; c < NCL; c++) {
            if (!USED[c]) continue;
            const Disk *vt = single ? DVT1[a][c] : DVT[a][c], *vv = single ? DVV1[a][c] : DVV[a][c];
            for (int l = 0; l < NL; l++) dstamp_zone(OT[c] + (size_t)l * NC2, vt, x, y, ox, oy, s);
            dstamp_zone(OV[c], vv, x, y, ox, oy, s);
        }
        return;
    }
    int z = zone_stamp(CI(x, y));
    size_t ci = CI(x, y);
    int off = VOFF && VOFF[ci];
    double ox = off ? VOFF[NC2 + ci] * 1e-3 : 0, oy = off ? VOFF[2 * NC2 + ci] * 1e-3 : 0;
    for (int c = 0; c < NCL; c++) {
        if (!USED[c]) continue;
        const Disk *vt = single ? &DVT1[a][c][z] : &DVT[a][c][z], *vv = single ? &DVV1[a][c][z] : &DVV[a][c][z];
        if (off) {       // a via in a pad sits on the pad's centre
            for (int l = 0; l < NL; l++) dstamp_off(OT[c] + (size_t)l * NC2, vt->r, x, y, ox, oy, s);
            dstamp_off(OV[c], vv->r, x, y, ox, oy, s);
            continue;
        }
        for (int l = 0; l < NL; l++) dstamp(OT[c] + (size_t)l * NC2, vt, x, y, s);
        dstamp(OV[c], vv, x, y, s);
    }
}
static void stamp(Net *n, int s) {
    int a = n->cls;
    n->st += s;
    for (int k = 0; k < n->plen; k++) {
        Pt p = n->path[k]; if (p.l < 0) continue;
        int z = zone_stamp(CI(p.x, p.y));
        // on a diagonal step (to the cell before or after, same layer)?
        int dg = 0;      // 1: along (1,1), 2: along (1,-1)
        if (DIAGSAFE) for (int q = k - 1; q <= k + 1; q += 2) if (q >= 0 && q < n->plen && n->path[q].l == p.l &&
            n->path[q].x != p.x && n->path[q].y != p.y) { dg = ((n->path[q].x - p.x) * (n->path[q].y - p.y) > 0) ? 1 : 2; break; }
        for (int c = 0; c < NCL; c++) {
            if (!USED[c]) continue;
            dstamp(OT[c] + (size_t)p.l * NC2, dg ? &DTTd[dg - 1][a][c][z] : &DTT[a][c][z], p.x, p.y, s);
            if (SOFTSP && DSP[a][c][z].n) dstamp(NEAR[c] + (size_t)p.l * NC2, &DSP[a][c][z], p.x, p.y, s);
            dstamp(OV[c], dg ? &DTVd[dg - 1][a][c][z] : &DTV[a][c][z], p.x, p.y, s);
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
                    int z = zone_stamp(CI(x, y));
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
// (the cap keeps the costs inside single-precision floats on long runs)
static double PRES_GROW = 1.35, PRES_MAX = 1e6;   // present-cost schedule (MARS_PRES_GROW, MARS_PRES_MAX)
static double PRES = 0.5, HINC = 0.4, VIA_MM = 1.5, VIA_BASE, HW_ = 1.0;   // the estimate of the way left never exceeds it: with more weight cells are searched again and again
// bundle corridors (corridor.bin, bundles.txt): per layer-cell the bundle whose corridor it is
// (1..254), 255 = free for everyone (breakout areas), 0 = no corridor. An object of bundle b pays
// KOUT outside its corridor and KOTHER inside another bundle's; objects without a bundle pay KNB
// inside any corridor.
static uint8_t *CORMAP; static uint8_t *BUNDLE; static double KOUT = 3.0, KOTHER = 8.0, KNB = 2.0;
static inline double corridor_cost(const Net *n, size_t i) {
    if (!CORMAP) return 1.0;
    uint8_t o = CORMAP[i], b = BUNDLE[n - N];
    if (o == 255) return 1.0;
    if (!b) return o ? KNB : 1.0;
    if (o == b) return 1.0;
    return o ? KOTHER : KOUT;
}
static inline double cell_cost(const Net *n, int l, size_t c) {
    size_t i = (size_t)l * NC2 + c;
    double nearc = SOFTSP ? 1.0 + SPW * NEAR[n->cls][i] : 1.0;
    return C[n->cls].lcost[l] * nearc * corridor_cost(n, i) * (1.0 + HIST[i]) * (1.0 + PRES * PSCALE[n - N] * OT[n->cls][i]);
}
static inline double via_cost(const Net *n, size_t c) {
    return VIA_BASE * C[n->cls].viacost * (1.0 + HISTV[c]) * (1.0 + PRES * PSCALE[n - N] * OV[n->cls][c]);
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
static uint32_t *VBAN, VBGEN;   // pairs: via cells banned for this object (self-clearance retries)
static uint32_t *CLOSED;   // expanded in this search: never reopened (path-dependent pair rules stay valid)
// length budget of the object being routed: way beyond it costs like crossing other objects, so an
// object at the top of its length window stays in conflict (and the ones with room move) instead
// of settling into a detour it cannot afford
// The bottom of the window works the same way at the far end: arriving short costs like the
// conflicts it would take to make room later, so a short object takes the longer way (another
// layer, the far side of a pad) while the board is still being negotiated.
static float *GLEN; static double BUDGET = 0, BUDGET_LO = 0, OVERW = 2.0; static int BUD_UNIT = 0;
static double *LAGR, LAGR_NOW = 1.0;   // per object: grows each pass the object ends outside its window (like history for cells)
static double *BUD, *BUDLO; static int *BUDU;      // per object: top and bottom of its window (as est() counts), unit
static double VIA_PS_;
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
    if (T->split) return 0;
    double mx = T->mid % NX, my = T->mid / NX, dx = x - mx, dy = y - my;
    if (!outward) { dx = -dx; dy = -dy; }
    double px = T->centre % NX - x, py = T->centre / NX - y;
    double s = dx * py - dy * px; return s > 1e-9 ? 1 : (s < -1e-9 ? -1 : 0);
}
static int dir_ok(int t, int x, int y, int dx, int dy, int outward) {
    // the step at an end may not turn more than 90 degrees away from the pads' normal
    Term *T = &CURP->t[t];
    if (T->split) return 1;      // gates are chosen by reachability from both pads; any direction
    double nx = x - T->mid % NX, ny = y - T->mid / NX;
    if (!outward) { nx = -nx; ny = -ny; }
    return dx * nx + dy * ny > 0;
}
// split end: P and N fan to their own pads from the offset points. The fans must not cross,
// and the skew they leave together with the body's concentric corners must stay small.
static int seg_cross(double ax, double ay, double bx, double by, double cx, double cy, double dx, double dy) {
    double d1 = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax), d2 = (bx - ax) * (dy - ay) - (by - ay) * (dx - ax);
    double d3 = (dx - cx) * (ay - cy) - (dy - cy) * (ax - cx), d4 = (dx - cx) * (by - cy) - (dy - cy) * (bx - cx);
    return ((d1 > 0) != (d2 > 0)) && ((d3 > 0) != (d4 > 0));
}
// track from (px,py) to its pad (qx,qy) and the partner's from (nx,ny) to (mx,my); both arrive
// travelling along (ux,uy): do they cross each other or the other's incoming track?
static int fans_cross(double px, double py, double qx, double qy, double nx, double ny, double mx, double my, double ux, double uy) {
    double L = 1.5;
    if (seg_cross(px, py, qx, qy, nx, ny, mx, my)) return 1;
    if (seg_cross(px, py, qx, qy, nx - ux * L, ny - uy * L, nx, ny)) return 1;
    if (seg_cross(nx, ny, mx, my, px - ux * L, py - uy * L, px, py)) return 1;
    return 0;
}
static int split_arrive_ok(size_t i, int tterm, int s0) {
    int l, x, y; unidx(i, &l, &x, &y);
    // walk back: last direction and the signed sum of turns (radians)
    double turn = 0, turn_after = 0; int ldx = 0, ldy = 0, pdx = 0, pdy = 0, hasvia = 0;
    size_t ci = i;
    while (PAR[ci] >= 0) {
        size_t pi = (size_t)PAR[ci]; int pl, px, py, cl, cx, cy; unidx(pi, &pl, &px, &py); unidx(ci, &cl, &cx, &cy);
        ci = pi;
        if (cx == px && cy == py) { if (!hasvia) turn_after = turn; hasvia = 1; continue; }   // via
        int dx = cx - px, dy = cy - py;
        if (!ldx && !ldy) { ldx = dx; ldy = dy; }
        if (pdx || pdy) {
            // turn from (dx,dy) (earlier step) to (pdx,pdy) (later step)
            double a = atan2((double)pdy, (double)pdx) - atan2((double)dy, (double)dx);
            while (a > M_PI) a -= 2 * M_PI;
            while (a < -M_PI) a += 2 * M_PI;
            turn += a;
        }
        pdx = dx; pdy = dy;
    }
    if (!ldx && !ldy) return 1;
    double o = C[CURP->cls].poff, ul = hypot(ldx, ldy), ux = ldx / ul, uy = ldy / ul;
    // the emitter's side convention: left(u) = (uy, -ux) in the y-down plane, and P sits at
    // +s*left(u)*o with s = -side_at(); a turn towards left has a negative angle here and puts
    // the left track inside
    int se = -s0;
    double lx = uy, ly = -ux;
    double dbody = se * 2.0 * o * turn;              // P minus N (mm)
    s0 = se;
    Term *T = &CURP->t[tterm];
    double X = x * RES, Y = y * RES;
    double Px = X + lx * o * s0, Py = Y + ly * o * s0, Nx = X - lx * o * s0, Ny = Y - ly * o * s0;
    double bpx = (T->centre % NX) * RES, bpy = (T->centre / NX) * RES;
    double bnx = (2 * (T->mid % NX) - T->centre % NX) * RES, bny = (2 * (T->mid / NX) - T->centre / NX) * RES;
    double fp = hypot(Px - bpx, Py - bpy), fn = hypot(Nx - bnx, Ny - bny);
    // the fans (taken straight) must not cross each other or the partner's incoming track
    int crossed = fans_cross(Px, Py, bpx, bpy, Nx, Ny, bnx, bny, ux, uy);
    if (!crossed) return T->loose || fabs(dbody + fp - fn) <= SKEWMAX;
    if (!hasvia || fans_cross(Nx, Ny, bpx, bpy, Px, Py, bnx, bny, ux, uy)) return 0;
    // the last via swaps P and N (a swap via costs no skew); corners after it count the other way
    double db2 = se * 2.0 * o * (turn - turn_after) - se * 2.0 * o * turn_after;
    double fp2 = hypot(Nx - bpx, Ny - bpy), fn2 = hypot(Px - bnx, Py - bny);   // P now on the other side
    return T->loose || fabs(db2 + fp2 - fn2) <= SKEWMAX;
}
// both ends split (gates with stubs): P may run on either side, but on the same side at both
// ends. At least one of the two sides must let the stubs (taken straight, as fans) reach their
// pads at both ends without crossing; the emitter then takes that side. (Without this the trunk
// could end where one stub had to cross the other: no route for it on one layer.)
// does the fan a->b cross the track that runs through the cells c[0..n-1] (shifted by (ox, oy) mm)?
static int fan_hits_track(double ax, double ay, double bx, double by, const int *cx, const int *cy, int n, double ox, double oy) {
    for (int k = 0; k + 1 < n; k++)
        if (seg_cross(ax, ay, bx, by, cx[k] * RES + ox, cy[k] * RES + oy, cx[k + 1] * RES + ox, cy[k + 1] * RES + oy)) return 1;
    return 0;
}
static int BOTHSPLIT = 0;
#define BSK 32        // cells of track behind a gate that count (1.5 mm at 0.05)
static int both_split_ok(size_t i, int tterm) {
    // the last and the first BSK cells of the way (without via steps), each from the gate inwards
    static int ex[BSK], ey[BSK], sx_[BSK], sy_[BSK]; int en = 0, sn = 0;
    static int *all_x = NULL, *all_y = NULL; static int cap = 0; int an = 0;
    for (size_t ci = i;; ci = (size_t)PAR[ci]) {
        int l, x, y; unidx(ci, &l, &x, &y);
        if (!an || all_x[an - 1] != x || all_y[an - 1] != y) {
            if (an == cap) { cap = cap ? cap * 2 : 4096; all_x = realloc(all_x, sizeof(int) * cap); all_y = realloc(all_y, sizeof(int) * cap); if (!all_x || !all_y) die("oom"); }
            all_x[an] = x; all_y[an] = y; an++;
        }
        if (PAR[ci] < 0) break;
    }
    if (an < 2) return 1;
    for (int k = 0; k < an && en < BSK; k++) { ex[en] = all_x[k]; ey[en] = all_y[k]; en++; }
    for (int k = an - 1; k >= 0 && sn < BSK; k--) { sx_[sn] = all_x[k]; sy_[sn] = all_y[k]; sn++; }
    double o = C[CURP->cls].poff;
    double edx = ex[0] - ex[1], edy = ey[0] - ey[1], el = hypot(edx, edy), eux = edx / el, euy = edy / el;       // travel direction at the end
    double sdx = sx_[1] - sx_[0], sdy = sy_[1] - sy_[0], sl = hypot(sdx, sdy), sux = sdx / sl, suy = sdy / sl;   // and at the start
    Term *T0 = &CURP->t[0], *T1 = &CURP->t[tterm];
    double X1 = ex[0] * RES, Y1 = ey[0] * RES, X0 = sx_[0] * RES, Y0 = sy_[0] * RES;
    double p1x = (T1->centre % NX) * RES, p1y = (T1->centre / NX) * RES, n1x = (2 * (T1->mid % NX) - T1->centre % NX) * RES, n1y = (2 * (T1->mid / NX) - T1->centre / NX) * RES;
    double p0x = (T0->centre % NX) * RES, p0y = (T0->centre / NX) * RES, n0x = (2 * (T0->mid % NX) - T0->centre % NX) * RES, n0y = (2 * (T0->mid / NX) - T0->centre / NX) * RES;
    for (int h = -1; h <= 1; h += 2) {
        // P sits at +h * left(u) * o, left(u) = (uy, -ux), the emitter's convention
        double ax = euy * o * h, ay = -eux * o * h, bx = suy * o * h, by = -sux * o * h;
        if (seg_cross(X1 + ax, Y1 + ay, p1x, p1y, X1 - ax, Y1 - ay, n1x, n1y)) continue;
        if (fan_hits_track(X1 + ax, Y1 + ay, p1x, p1y, ex, ey, en, -ax, -ay)) continue;     // P's stub over N's track
        if (fan_hits_track(X1 - ax, Y1 - ay, n1x, n1y, ex, ey, en, ax, ay)) continue;
        if (seg_cross(X0 + bx, Y0 + by, p0x, p0y, X0 - bx, Y0 - by, n0x, n0y)) continue;
        if (fan_hits_track(X0 + bx, Y0 + by, p0x, p0y, sx_, sy_, sn, -bx, -by)) continue;
        if (fan_hits_track(X0 - bx, Y0 - by, n0x, n0y, sx_, sy_, sn, bx, by)) continue;
        return 1;
    }
    return 0;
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
    // both ends free: the emitter picks the side that suits the stubs. (MARS_BOTHSPLIT=1: only arrivals
    // whose stubs, taken straight, do not cross at either end. Too strict where stubs can change
    // layer at a via in a pad, and the search keeps no direction, so it often finds no way at all.)
    if (CURP->t[0].split && CURP->t[tterm].split) return BOTHSPLIT ? both_split_ok(i, tterm) : 1;
    if (CURP->t[0].split && second != a) {
        // a free start: P runs on the side its pad is on, seen along the first step
        int sl, sx, sy; unidx(second, &sl, &sx, &sy);
        Term *T0 = &CURP->t[0];
        double ddx = sx - fx, ddy = sy - fy, ppx = T0->centre % NX - T0->mid % NX, ppy = T0->centre / NX - T0->mid / NX;
        double cr = ddx * ppy - ddy * ppx; s0 = cr > 1e-9 ? 1 : (cr < -1e-9 ? -1 : 0);
    }
    if (CURP->t[tterm].split && s0 != 0) return split_arrive_ok(i, tterm, s0);
    if (s0 == 0 || s1 == 0) return 1;
    if (s0 == s1) return 1;
    // P and N on opposite sides at the two ends: one of the vias becomes a swap via
    for (size_t ci = i; PAR[ci] >= 0; ci = (size_t)PAR[ci])
        if ((size_t)PAR[ci] % NC2 == ci % NC2) return 1;
    return 0;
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
static int TURNBACK_VIA = 0;   // ... and from a pair via on: the turn must clear the vias too
static int turn_ok(size_t i, int d) {
    size_t ci = i; int cl, cx, cy; unidx(ci, &cl, &cx, &cy);
    int win = TURNBACK;
    for (int back = 0; back < win && PAR[ci] >= 0; back++) {
        size_t pi = (size_t)PAR[ci]; int pl, px, py; unidx(pi, &pl, &px, &py);
        int ax = cx - px, ay = cy - py;
        if (ax == 0 && ay == 0) { ci = pi; back--; if (TURNBACK_VIA > win) win = TURNBACK_VIA; continue; }
        if (ax * DX8[d] + ay * DY8[d] < 0) return 0;
        ci = pi; cx = px; cy = py;
    }
    return 1;
}

static double POPS = 0;       // cells taken off the search heap (for the time report of each pass)
static double now_s(void) { struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts); return ts.tv_sec + ts.tv_nsec * 1e-9; }
static long astar(Net *n, Pt *src, int ns, int tterm, int bx0, int by0, int bx1, int by1) {
    GEN++; hn = 0;
    for (int k = 0; k < ns; k++) {
        size_t i = LI(src[k].l, src[k].x, src[k].y);
        G[i] = 0; VIS[i] = GEN; PAR[i] = -1; hpush(heur(src[k].x, src[k].y), (uint32_t)i);
        GLEN[i] = 0;
    }
    int ispair = C[n->cls].pair;
    const double bud = BUDGET, blo = BUDGET_LO, overc = OVERW * LAGR_NOW * (1.0 + PRES);
    const int lenon = bud > 0 || blo > 0;
    while (hn) {
        if (hn > 40000000) { hn = 0; return -1; }
        HE e = hpop(); size_t i = e.i; int l, x, y; unidx(i, &l, &x, &y);
        POPS++;
        float gi = G[i];
        if (e.f > gi + heur(x, y) + 1e-3f) continue;
        if (ispair && CLOSED[i] == GEN) continue;
        if (TGT[i] == TGEN) {
            // a pair may not arrive within the straight run out of a via (a swap via needs it)
            int fresh = 0;
            if (ispair && VIASTRAIGHT) {
                size_t ci = i;
                for (int b = 0; b < VIASTRAIGHT && PAR[ci] >= 0; b++) {
                    size_t pi = (size_t)PAR[ci];
                    if (pi % NC2 == ci % NC2) { fresh = 1; break; }
                    ci = pi;
                }
            }
            if (!fresh && (!ispair || !PSIDE_ON || pair_arrive_ok(i, tterm))) return (long)i;
            // a pair's arrival is judged by the way it came (direction, side). Turned away, the
            // cell is open again for an arrival from another neighbour (it is never expanded)
            if (ispair) VIS[i] = 0;
            continue;
        }
        CLOSED[i] = GEN;
        size_t c = CI(x, y);
        for (int d = 0; d < 8; d++) {
            int nx = x + DX8[d], ny = y + DY8[d];
            if (nx < bx0 || ny < by0 || nx > bx1 || ny > by1) continue;
            if (!track_static(n, l, nx, ny)) continue;
            if (d >= 4 && (!track_static(n, l, x + DX8[d], y) || !track_static(n, l, x, y + DY8[d]))) continue;
            if (ispair && TURNBACK && !turn_ok(i, d)) continue;
            if (ispair && VIASTRAIGHT && !after_via_ok(i, d)) continue;
            size_t j = LI(l, nx, ny);
            if (ispair && CLOSED[j] == GEN) continue;
            float ng = gi + (float)((d >= 4 ? 1.41421356 : 1.0) * cell_cost(n, l, CI(nx, ny)));
            if (ispair && PAR[i] >= 0 && (size_t)PAR[i] / NC2 == (size_t)l) {
                // pairs: every change of direction costs, so grid jogs that cannot take
                // concentric arcs are avoided where a straight line fits
                int pl_, px_, py_; unidx((size_t)PAR[i], &pl_, &px_, &py_);
                if (x - px_ != DX8[d] || y - py_ != DY8[d]) ng += 1.5f;
            }
            float nl = 0;
            if (lenon) {
                double per = RES * (BUD_UNIT ? C[n->cls].pps[l] : 1.0);
                nl = GLEN[i] + (float)((d >= 4 ? 1.41421356 : 1.0) * per);
                if (bud > 0 && nl > bud) ng += (float)(overc * C[n->cls].lcost[l] * (nl - fmax(GLEN[i], bud)) / per);
                if (blo > 0 && nl < blo && TGT[j] == TGEN) ng += (float)(overc * C[n->cls].lcost[l] * (blo - nl) / per);
            }
            if (VIS[j] != GEN || ng < G[j]) { VIS[j] = GEN; G[j] = ng; GLEN[j] = nl; PAR[j] = (int32_t)i; hpush(ng + heur(nx, ny), (uint32_t)j); }
        }
        if (PAR[i] >= 0 && (size_t)PAR[i] / NC2 != (size_t)l) continue;   // no via straight after a via
        int sdx, sdy;
        if (ispair && VIASTRAIGHT && !straight_in(i, VIASTRAIGHT, &sdx, &sdy)) continue;
        if (via_static(n, x, y) && !(VBAN && VBAN[c] == VBGEN)) {
            float vc = (float)via_cost(n, c);
            for (int l2 = 0; l2 < NL; l2++) {
                if (l2 == l || !track_static(n, l2, x, y)) continue;
                size_t j = LI(l2, x, y); if (ispair && CLOSED[j] == GEN) continue;
                float ng = gi + vc, nl = 0;
                if (lenon) {
                    nl = GLEN[i] + (float)(BUD_UNIT ? VIA_PS_ : 0.0);
                    if (blo > 0 && nl < blo && TGT[j] == TGEN) ng += (float)(overc * (blo - nl) / (RES * C[n->cls].pps[l]));
                    if (bud > 0 && nl > bud) ng += (float)(overc * (nl - fmax(GLEN[i], bud)) / (RES * C[n->cls].pps[l]));
                }
                if (VIS[j] != GEN || ng < G[j]) { VIS[j] = GEN; G[j] = ng; GLEN[j] = nl; PAR[j] = (int32_t)i; hpush(ng + heur(x, y), (uint32_t)j); }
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
// Junctions of a multi-terminal object: every piece after the first starts on a cell of the
// pieces before it. Smoothing must not cut those cells out of the earlier pieces, or the later
// piece is left starting next to copper that has moved away (a track short of its via).
static Pt *JN; static int JNn;
static void smooth_piece(Net *n, Pt **pp, int *pl) {
    Pt *p = *pp; int L = *pl; if (L < 3) return;
    Pt *out = xcalloc((size_t)L * 4 + 16, sizeof(Pt)); int no = 0, i = 0; out[no++] = p[0];
    int keep = C[n->cls].pair ? 2 : 0;     // pairs: keep the first/last cells (departure/arrival direction)
    // pairs: the straight runs into and out of vias stay as routed
    uint8_t *prot = xcalloc(L + 1, 1);
    if (C[n->cls].pair) for (int k = 0; k + 1 < L; k++) if (p[k].l != p[k + 1].l)
        for (int q = k - VIASTRAIGHT; q <= k + 1 + VIASTRAIGHT; q++) if (q >= 0 && q < L) prot[q] = 1;
    for (int k = 0; k < L; k++) for (int q = 0; q < JNn; q++)
        if (p[k].x == JN[q].x && p[k].y == JN[q].y) { prot[k] = 1; break; }   // any layer: a via site too
    while (i < L - 1) {
        if (p[i + 1].l != p[i].l || i < keep || i >= L - 1 - keep || prot[i]) { out[no++] = p[i + 1]; i++; continue; }
        int re = i; while (re + 1 < L - keep && p[re + 1].l == p[i].l && !prot[re + 1]) re++;
        int best = i + 1; Pt bm = {-1, 0, 0};
        for (int j = (re < i + 400 ? re : i + 400); j > i + 1; j--) {
            Pt m; if (!oct_ok(n, p[i].l, p[i], p[j], &m)) continue;
            if (C[n->cls].pair) {
                // pairs: a shortcut may not turn back more than 90 degrees (concentric arcs need room)
                Pt f = m.l >= 0 ? m : p[j], g0 = m.l >= 0 ? m : p[i];
                int fx = (f.x > p[i].x) - (f.x < p[i].x), fy = (f.y > p[i].y) - (f.y < p[i].y);
                int lx = (p[j].x > g0.x) - (p[j].x < g0.x), ly = (p[j].y > g0.y) - (p[j].y < g0.y);
                // against every step within TURNBACK cells before the shortcut and after it
                int bad = 0;
                for (int q = no - 1, cnt = 0; q >= 1 && cnt < TURNBACK && out[q - 1].l == out[q].l; q--) {
                    int ix = (out[q].x > out[q - 1].x) - (out[q].x < out[q - 1].x), iy = (out[q].y > out[q - 1].y) - (out[q].y < out[q - 1].y);
                    cnt += abs(out[q].x - out[q - 1].x) > abs(out[q].y - out[q - 1].y) ? abs(out[q].x - out[q - 1].x) : abs(out[q].y - out[q - 1].y);
                    if (ix * fx + iy * fy < 0) { bad = 1; break; }
                }
                for (int q = j, cnt = 0; !bad && q + 1 < L && cnt < TURNBACK && p[q + 1].l == p[q].l; q++, cnt++) {
                    int ox = (p[q + 1].x > p[q].x) - (p[q + 1].x < p[q].x), oy = (p[q + 1].y > p[q].y) - (p[q + 1].y < p[q].y);
                    if (lx * ox + ly * oy < 0) bad = 1;
                }
                if (bad) continue;
            }
            best = j; bm = m; break;
        }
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

static int route_obj1(Net *n, int wide) {
    TSGEN++;                                   // its avoid discs may have changed in place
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
    // the start cell of every piece but the first is a junction on the pieces before it
    JNn = 0; JN = xcalloc(n->nterm + 1, sizeof(Pt));
    for (int k = 1; k < fl; k++) if (full[k - 1].l == -9 && full[k].l >= 0) JN[JNn++] = full[k];
    // smooth each piece
    Pt *res = xcalloc((size_t)fl * 4 + 64, sizeof(Pt)); int rl = 0, st = 0;
    for (int k = 0; k <= fl; k++) if (k == fl || full[k].l == -9) {
        int L = k - st; Pt *pc = xcalloc(L + 1, sizeof(Pt)); memcpy(pc, full + st, sizeof(Pt) * L);
        smooth_piece(n, &pc, &L);
        if (rl) res[rl++] = (Pt){-9, 0, 0};
        res = realloc(res, sizeof(Pt) * (rl + L + (size_t)fl * 4 + 64));
        memcpy(res + rl, pc, sizeof(Pt) * L); rl += L; free(pc); st = k + 1;
    }
    free(full); free(JN); JN = NULL; JNn = 0;
    free(n->path); n->path = res; n->plen = rl;
    // implicit end vias (pair ends reached on a via-in-pad layer)
    n->imp0 = n->imp1 = 0;
    if (ispair && rl) {
        if (!(n->t[0].dmask >> res[0].l & 1)) n->imp0 = 1;
        if (!(n->t[n->nterm - 1].dmask >> res[rl - 1].l & 1)) n->imp1 = 1;
    }
    return 1;
}

// pairs: a pair must keep clear of its own vias, which the occupancy maps do not see (same owner)
static int self_bad_via(Net *n) {
    if (!C[n->cls].pair) return -1;
    const Class *k = &C[n->cls];
    double need = (k->vr + k->hw[0] + k->clr[0]) / RES;
    // walked distance along the path (cells); copper within 'need' of a via counts only if the
    // path walked well past that distance to get there (it came back: a loop round its own via)
    double *cum = xcalloc(n->plen + 1, sizeof(double));
    for (int q = 1; q < n->plen; q++) {
        Pt a = n->path[q - 1], b = n->path[q];
        cum[q] = cum[q - 1] + ((a.l < 0 || b.l < 0) ? 0 : hypot(b.x - a.x, b.y - a.y));
    }
    int res = -1;
    for (int v = 0; v < n->plen && res < 0; v++) {
        if (!isvia(n->path, v, n->plen)) continue;
        Pt a = n->path[v];
        for (int q = 0; q < n->plen; q++) {
            Pt b = n->path[q]; if (b.l < 0) continue;
            if (fabs(cum[q] - cum[v]) < 1.5 * need) continue;
            if (hypot(b.x - a.x, b.y - a.y) < need - 1e-6) { res = (int)CI(a.x, a.y); break; }
        }
    }
    free(cum);
    return res;
}
static int route_obj1s(Net *n, int wide);
static int sib_out(Net *n, int *idx);
static void sib_in(int *idx, int m);
static int route_obj(Net *n, int wide) {
    int *idx = xcalloc(NN + 1, sizeof(int));
    int m = sib_out(n, idx);
    int ok = route_obj1s(n, wide);
    if (!ok && C[n->cls].pair && (BUDGET > 0 || BUDGET_LO > 0)) {
        // a pair's search with a length window can run into the search limit on a large board:
        // better a pair of the wrong length (meanders and the length passes follow) than none
        static int told = 0;
        if (!told++) fprintf(stderr, "    %s: no route found inside its length window, routed without the window (reported once)\n", n->name);
        BUDGET = 0; BUDGET_LO = 0;
        ok = route_obj1s(n, wide);
    }
    sib_in(idx, m); free(idx);
    return ok;
}
static int route_obj1s(Net *n, int wide) {
    VBGEN++;
    for (int tries = 0; tries < 24; tries++) {
        int ok = route_obj1(n, wide);
        if (!ok) return 0;
        int bad = self_bad_via(n);
        if (bad < 0) return 1;
        // try again with the via elsewhere: ban via sites around the bad one
        int bx = bad % NX, by = bad / NX, R = (int)ceil((C[n->cls].vr + C[n->cls].hw[0] + C[n->cls].clr[0]) / RES);
        for (int dy = -R; dy <= R; dy++) for (int dx = -R; dx <= R; dx++) {
            int xx = bx + dx, yy = by + dy;
            if (xx >= 0 && yy >= 0 && xx < NX && yy < NY && dx * dx + dy * dy <= R * R) VBAN[CI(xx, yy)] = VBGEN;
        }
    }
    return route_obj1(n, wide) && self_bad_via(n) < 0;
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
// Objects of one net (a `complete` class splits a net into several objects that share an owner)
// are not rivals: take the stamped ones out of the occupancy maps while one of them is routed or
// its conflicts are counted, and put them back afterwards. Returns how many were taken out.
static int sib_out(Net *n, int *idx) {
    int m = 0;
    for (int k = 0; k < NN; k++)
        if (&N[k] != n && N[k].own == n->own && N[k].st > 0 && N[k].plen) { stamp(&N[k], -1); idx[m++] = k; }
    return m;
}
static void sib_in(int *idx, int m) { for (int i = 0; i < m; i++) stamp(&N[idx[i]], +1); }
static int conflicts_self_excluded(Net *n, int bump) {
    int *idx = xcalloc(NN + 1, sizeof(int));
    stamp(n, -1); int m = sib_out(n, idx);
    int c = conflicts(n, bump);
    sib_in(idx, m); stamp(n, +1); free(idx);
    return c;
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
static int REC = 0, RECN = 0;   // -rec: keep every iteration's paths in <dir>/rec/ (for animations)
static void write_paths_fn(const char *fn);
// the state as it is now, for whoever stops a long run or wants to look at it: DIR/checkpoint.txt
// has the format of paths.txt and is replaced atomically
static const char *CKDIR = NULL;
static void checkpoint(int conflicts, int outside) {
    if (!CKDIR) return;
    char fn[1024], tmp[1040];
    snprintf(fn, sizeof fn, "%s/checkpoint.txt", CKDIR); snprintf(tmp, sizeof tmp, "%s.tmp", fn);
    write_paths_fn(tmp); rename(tmp, fn);
    snprintf(fn, sizeof fn, "%s/progress.txt", CKDIR);
    FILE *pf = fopen(fn, "a");
    if (pf) { fprintf(pf, "checkpoint: %d conflict cells, %d outside length windows\n", conflicts, outside); fclose(pf); }
}
static void write_paths(const char *dir) {
    char fn[1024]; snprintf(fn, sizeof fn, "%s/paths.txt", dir); write_paths_fn(fn);
}
static void record_paths(const char *dir) {
    if (!REC) return;
    char fn[1024]; snprintf(fn, sizeof fn, "%s/rec", dir); mkdir(fn, 0755);
    struct stat st;
    do snprintf(fn, sizeof fn, "%s/rec/%05d.txt", dir, RECN++); while (stat(fn, &st) == 0);   // later runs append
    write_paths_fn(fn);
}
static void write_paths_fn(const char *fn) {
    FILE *f = fopen(fn, "w"); if (!f) die("cannot write paths");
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
        fprintf(f, "%d %s ok=%d len=%.4f vias=%d conflicts=%d est=%.4f,%.4f\n", n->id, n->name, n->ok ? 1 : 0, path_len(n), nvias(n),
                n->ok ? conflicts_self_excluded(n, 0) : -1, n->ok ? est(i, 0) - CORR[2 * i] : 0, n->ok ? est(i, 1) - CORR[2 * i + 1] : 0);
    }
    fclose(f);
}

static void alloc_work(void) {
    USED = xcalloc(NCL, sizeof(int)); for (int i = 0; i < NN; i++) USED[N[i].cls] = 1;
    for (int c = 0; c < NCL; c++) if (USED[c]) { OT[c] = xcalloc((size_t)NL * NC2, 2); OV[c] = xcalloc(NC2, 2); }
    HIST = xcalloc((size_t)NL * NC2, 4); HISTV = xcalloc(NC2, 4);
    LOCKOCC = xcalloc((size_t)NL * NC2, 1); LOCKED = xcalloc(NN, 1);
    CORR = xcalloc(2 * NN, sizeof(double)); PSCALE = xcalloc(NN, sizeof(double));
    PBASE = xcalloc(NN, sizeof(double));
    for (int i = 0; i < NN; i++) PSCALE[i] = PBASE[i] = 1.0;
    GLEN = xcalloc((size_t)NL * NC2, 4);
    G = xcalloc((size_t)NL * NC2, 4); PAR = xcalloc((size_t)NL * NC2, 4); VIS = xcalloc((size_t)NL * NC2, 4); TGT = xcalloc((size_t)NL * NC2, 4); VBAN = xcalloc(NC2, 4); CLOSED = xcalloc((size_t)NL * NC2, 4);
    mkdisks();
    if (SOFTSP) for (int c = 0; c < NCL; c++) if (USED[c]) NEAR[c] = xcalloc((size_t)NL * NC2, 2);
    MARGIN_CELLS = (int)(8.0 / RES);
    VIA_BASE = VIA_MM / RES;
}

// ---------------------------------------------------------------- route phase
static double add_meander(Net *n, double need, double maxadd);
static int conflicts_self_excluded(Net *n, int bump);
// ---------------------------------------------------------------- length / delay groups inside negotiation
typedef struct { int unit, ref, n, *mem; double tol, offset, fixed; } Grp;
static Grp *GR; static int NG; static double VIA_PS = 0;
static int net_index(int id) { for (int i = 0; i < NN; i++) if (N[i].id == id) return i; return -1; }
static void read_prio(const char *dir) {
    // prio.txt: id scale. Scale < 1: the object gives less weight to present congestion, so
    // others make way for it (pair stubs, which must stay short)
    char fn[1024]; snprintf(fn, sizeof fn, "%s/prio.txt", dir); FILE *f = fopen(fn, "r"); if (!f) return;
    int id; double sc; while (fscanf(f, "%d %lf", &id, &sc) == 2) { int i = net_index(id); if (i >= 0) PSCALE[i] = PBASE[i] = sc; }
    fclose(f);
}
static void read_avoid(const char *dir) {
    char fn[1024]; snprintf(fn, sizeof fn, "%s/avoid.txt", dir); FILE *f = fopen(fn, "r"); if (!f) return;
    char line[256];
    while (fgets(line, sizeof line, f)) {       // id x y r [layer mask]
        int id, x, y, r, m = 0;
        if (sscanf(line, "%d %d %d %d %d", &id, &x, &y, &r, &m) < 4) continue;
        int i = net_index(id); if (i < 0 || N[i].nav >= 24) continue;
        N[i].av[N[i].nav][0] = x; N[i].av[N[i].nav][1] = y; N[i].av[N[i].nav][2] = r; N[i].av[N[i].nav][3] = m; N[i].nav++;
    }
    fclose(f);
}
static void read_alias(const char *dir) {
    char fn[1024]; snprintf(fn, sizeof fn, "%s/alias.txt", dir); FILE *f = fopen(fn, "r"); if (!f) return;
    int id, own; while (fscanf(f, "%d %d", &id, &own) == 2) { int i = net_index(id); if (i >= 0) N[i].own = own; }
    fclose(f);
}
static void read_corridors(const char *dir) {
    char fn[1024]; snprintf(fn, sizeof fn, "%s/bundles.txt", dir); FILE *f = fopen(fn, "r"); if (!f) return;
    int nb;
    if (fscanf(f, "%d %lf %lf %lf", &nb, &KOUT, &KOTHER, &KNB) != 4) die("bad bundles.txt");
    BUNDLE = xcalloc(NN, 1);
    int id, b;
    while (fscanf(f, "%d %d", &id, &b) == 2) { int i = net_index(id); if (i >= 0) BUNDLE[i] = (uint8_t)b; }
    fclose(f);
    snprintf(fn, sizeof fn, "%s/corridor.bin", dir); f = fopen(fn, "rb"); if (!f) die("bundles.txt without corridor.bin");
    CORMAP = xcalloc((size_t)NL * NC2, 1);
    if (fread(CORMAP, 1, (size_t)NL * NC2, f) != (size_t)NL * NC2) die("short corridor.bin");
    fclose(f);
    fprintf(stderr, "  corridors: %d bundles (outside x%.1f, other bundle x%.1f, no bundle x%.1f)\n", nb, KOUT, KOTHER, KNB);
}
static void read_groups(const char *dir) {
    char fn[1024]; snprintf(fn, sizeof fn, "%s/groups.txt", dir); FILE *f = fopen(fn, "r"); if (!f) return;
    if (fscanf(f, "%d %lf", &NG, &VIA_PS) != 2) die("bad groups.txt");
    GR = xcalloc(NG, sizeof(Grp));
    for (int g = 0; g < NG; g++) {
        Grp *G_ = &GR[g]; int rid;
        if (fscanf(f, "%d %lf %lf %d %lf %d", &G_->unit, &G_->tol, &G_->offset, &rid, &G_->fixed, &G_->n) != 6) die("bad group");
        G_->ref = rid >= 0 ? net_index(rid) : -1;
        G_->mem = xcalloc(G_->n, sizeof(int));
        for (int k = 0; k < G_->n; k++) { int id; if (fscanf(f, "%d", &id) != 1) die("bad group member"); G_->mem[k] = net_index(id); }
    }
    fclose(f);
    snprintf(fn, sizeof fn, "%s/corr.txt", dir); f = fopen(fn, "r");
    if (f) { int id; double a, b; while (fscanf(f, "%d %lf %lf", &id, &a, &b) == 3) { int i = net_index(id); if (i >= 0) { CORR[2 * i] = a; CORR[2 * i + 1] = b; } } fclose(f); }
}
static double est(int i, int unit) {
    Net *n = &N[i]; double L = 0;
    for (int k = 0; k + 1 < n->plen; k++) {
        Pt a = n->path[k], b = n->path[k + 1];
        if (a.l < 0 || b.l < 0 || a.l != b.l) continue;
        L += hypot(b.x - a.x, b.y - a.y) * RES * (unit ? C[n->cls].pps[a.l] : 1.0);
    }
    if (unit) L += nvias(n) * VIA_PS;
    return L + CORR[2 * i + unit];
}
// one length step of the negotiation: meanders for short members, straightening for long ones.
// Returns the number of members outside their windows.
static void obj_setup(Net *n);
// A net that has to be longer and has no straight run for a meander: route it again around a
// disc placed on the middle of its way, sized by what is missing. Ignores the other nets (they
// make way afterwards). The object is unstamped on entry and on return.
static int detour(int i, int unit, double lo_ok, double hi_ok, double tm, int modes) {
    Net *n = &N[i]; if (n->nav >= 24 || n->plen < 8) return 0;
    double e0 = est(i, unit), mm0 = est(i, 0); if (mm0 <= 0 || e0 <= 0) return 0;
    double per = e0 / mm0;
    int nfree = 0, mid = n->plen / 2;
    for (int q = 0; q < n->plen; q++) if (n->path[q].l >= 0 && !ZONE[CI(n->path[q].x, n->path[q].y)]) nfree++;
    if (nfree) { int want = nfree / 2, c = 0; for (int q = 0; q < n->plen; q++) if (n->path[q].l >= 0 && !ZONE[CI(n->path[q].x, n->path[q].y)] && c++ == want) { mid = q; break; } }
    Pt c = n->path[mid];
    Pt *old = n->path; int oldl = n->plen, i0 = n->imp0, i1 = n->imp1, a = n->nav, okk = 0; double ps0 = PSCALE[i];
    double pres0 = PRES;
    // first a way that crosses nobody (free room, or another layer: nothing has to move for it);
    // only then one that may cross other objects at the price of a few cells of way
    for (int mode = 0; mode < 2 && !okk; mode++) {
        if (!(modes >> mode & 1)) continue;
        // the disc has to leave both ends free: no wider than a good part of the way itself
        double span = hypot(n->path[0].x - n->path[n->plen - 1].x, n->path[0].y - n->path[n->plen - 1].y);
        double r = fmin(fmax(4.0, (tm - e0) / per / 1.14 / RES), fmax(4.0, 0.4 * span));
        for (int t = 0; t < 10 && !okk && r >= 3; t++) {
            n->av[a][0] = c.x; n->av[a][1] = c.y; n->av[a][2] = (int)(r + 0.5); n->av[a][3] = 0; n->nav = a + 1;
            n->path = NULL; n->plen = 0; obj_setup(n);
            BUDGET = 0; BUDGET_LO = 0;
            if (mode == 0) { PSCALE[i] = 1.0; PRES = 1e9; } else { PRES = pres0; PSCALE[i] = 3.0 / fmax(PRES, 1e-9); }
            int ok = route_obj(n, 0);
            PRES = pres0;
            double e = ok ? est(i, unit) : -1;
            if (getenv("MARS_DETOUR_DEBUG")) fprintf(stderr, "    detour %s mode %d r %.1f: ok %d, %.1f (want %.1f..%.1f, was %.1f), conflicts %d\n", n->name, mode, r, ok, e, lo_ok, hi_ok, e0, ok ? conflicts(n, 0) : -1);
            if (ok && e >= lo_ok && e <= hi_ok && (mode == 1 || conflicts(n, 0) == 0)) { okk = 1; break; }
            free(n->path); n->path = NULL; n->plen = 0;
            r *= (!ok || e > hi_ok) ? 0.8 : 1.3;
        }
    }
    PSCALE[i] = ps0;
    if (okk) { free(old); n->ok = 1; return 1; }
    n->path = old; n->plen = oldl; n->imp0 = i0; n->imp1 = i1; n->nav = a;
    return 0;
}
static int BRK_WAIT = 40;
static int UNTANGLE = 16;       // orders tried per radius when a knot is undone (MARS_UNTANGLE; 0: off)       // passes a neighbourhood rip-up gets to pay off before it is undone
static double LFILL = 0;        // members may end this many tolerances below their window: meanders after routing fill that in
static int LS_ONLY = -1;        // length_step acts on this object only (-1: all)
static int LS_NOLONG = 0;       // length_step leaves members that are too long alone
static double LS_EXCESS, LS_ADDED;   // sum of distances outside the windows (in tolerances); length added
static int *LS_BAD, LS_NBAD;    // objects outside their windows (filled when counting)
static uint8_t *HOLD;           // 1: not rerouted (its length was just set); 2: rerouted once, then held
static int length_step(int soft, int verbose, int count_only) {
    int bad = 0;
    if (!LS_BAD) LS_BAD = xcalloc(NN + 1, sizeof(int));
    if (count_only) { LS_EXCESS = 0; LS_NBAD = 0; } else LS_ADDED = 0;
    if (!BUD) { BUD = xcalloc(NN, sizeof(double)); BUDLO = xcalloc(NN, sizeof(double)); BUDU = xcalloc(NN, sizeof(int)); }
    for (int g = 0; g < NG; g++) {
        Grp *G_ = &GR[g]; double tgt, mx = -1e30;
        for (int k = 0; k < G_->n; k++) if (G_->mem[k] >= 0 && G_->mem[k] != G_->ref && N[G_->mem[k]].ok) { double e = est(G_->mem[k], G_->unit); if (e > mx) mx = e; }
        if (mx < -1e29) continue;
        int refneed = 0;
        if (G_->fixed > -1e8) tgt = G_->fixed + G_->offset;
        else if (G_->ref >= 0 && N[G_->ref].ok) {
            tgt = est(G_->ref, G_->unit) + G_->offset;
            if (mx > tgt + 0.8 * G_->tol) { tgt = mx - 0.5 * G_->tol; refneed = 1; }   // lengthen the reference
        } else tgt = mx;
        double lo = tgt - G_->tol * (1 + LFILL), hi = tgt + G_->tol;
        for (int k = -1; k < G_->n; k++) {
            int i = k < 0 ? (refneed ? G_->ref : -1) : G_->mem[k];
            if (i < 0 || (k >= 0 && i == G_->ref) || !N[i].ok) continue;
            Net *n = &N[i]; double e = est(i, G_->unit);
            double wlo = k < 0 ? tgt - G_->offset - 0.25 * G_->tol : lo, whi = k < 0 ? tgt - G_->offset + 0.25 * G_->tol : hi;
            if (k >= 0) { BUD[i] = whi; BUDLO[i] = wlo; BUDU[i] = G_->unit; }
            if (e >= wlo && e <= whi) { if (!count_only) PSCALE[i] = PBASE[i]; continue; }
            bad++;
            if (count_only) { LS_EXCESS += (e > whi ? e - whi : wlo - e) / fmax(G_->tol, 1e-9); LS_BAD[LS_NBAD++] = i; continue; }
            if (LS_ONLY >= 0 && i != LS_ONLY) continue;
            if (e > whi) {   // too long: reroute straighter, others make way
                if (LS_NOLONG) continue;
                PSCALE[i] = e > whi + G_->tol ? 0.0 : 0.15; n->ok = 2;
                if (LS_ONLY >= 0) { HOLD[i] = 2; LS_ADDED = 1; }
                continue;
            }
            if (NOMEANDER) continue;                                        // straighten only: meanders come after routing
            if (conflicts_self_excluded(n, 0)) continue;                    // will be rerouted anyway
            stamp(n, -1);
            TUNE_PS = G_->unit;
            double want = (wlo + 0.6 * (whi - wlo)) - e, maxadd = whi - 0.1 * (whi - wlo) - e, added = 0;
            // far too short: room in proportion to the need (cells of meander it takes)
            double per_cell = RES * (G_->unit ? C[n->cls].pps[0] : 1.0);
            SOFT = soft;
            if (soft && want > 2 * G_->tol) SOFT = (int)fmax(soft, 1.5 * want / per_cell);
            if (LS_ONLY >= 0) {     // a way round that crosses nobody beats a meander that does
                double w = whi - wlo;
                if (detour(i, G_->unit, wlo + 0.05 * w, whi - 0.1 * w, wlo + 0.25 * w, 1)) { added = est(i, G_->unit) - e; want = 0; }
            }
            for (int guard = 0; guard < 16 && added < want - 1e-6; guard++) { double gg = add_meander(n, want - added, maxadd - added); if (gg <= 0) break; added += gg; }
            if (LS_ONLY >= 0 && want > 0 && e + added < wlo) {      // no room for meanders: a routed detour instead
                double w = whi - wlo;
                if (detour(i, G_->unit, wlo + 0.05 * w, whi - 0.1 * w, wlo + 0.25 * w, 2)) added = est(i, G_->unit) - e;
            }
            stamp(n, +1);
            LS_ADDED += added;
            if (LS_ONLY >= 0 && added > 0) HOLD[i] = 1;
            if (verbose && added < want - 1e-6) fprintf(stderr, "    %s short by %.1f\n", n->name, want - added);
        }
    }
    return bad;
}

// per-object search settings: a pair's U-turn legs keep its clearance, its vias get a straight
// run in and out (long enough for a swap via)
static int PAIRBUD = 1;          // length windows in the search for pairs as well (MARS_PAIRBUD=0: single nets only). A pair that finds no route with its window is routed without it (route_obj)
static void obj_setup(Net *n) {
    TURNBACK = C[n->cls].pair ? (int)ceil((2.0 * C[n->cls].hw[0] + C[n->cls].clr[0]) / RES) + 1 : 0;
    TURNBACK_VIA = C[n->cls].pair ? (int)ceil((C[n->cls].vr + C[n->cls].hw[0] + C[n->cls].clr[0]) / RES) + 1 : 0;
    VIASTRAIGHT = C[n->cls].pair ? (int)ceil((C[n->cls].vr + 0.35) / RES) + 1 : 0;
    int i = (int)(n - N);
    BUDGET = 0; BUDGET_LO = 0;
    // pairs too: a strobe that is routed first and direct ends up far shorter than the data nets it
    // is the reference for, and a pair has little room for meanders afterwards
    if (BUD && OVERW > 0 && BUD[i] > 0 && n->nterm == 2 && (!C[n->cls].pair || PAIRBUD)) {
        BUD_UNIT = BUDU[i]; BUDGET = BUD[i] - CORR[2 * i + BUD_UNIT]; VIA_PS_ = VIA_PS;
        BUDGET_LO = BUDLO[i] - CORR[2 * i + BUD_UNIT];
        LAGR_NOW = LAGR ? LAGR[i] : 1.0;
        if (BUDGET < 0) BUDGET = 0;
        if (BUDGET_LO < 0) BUDGET_LO = 0;
    }
}
static double KICK_PRES = 40.0;   // present cost right after a length change in settle mode
static int STALL_N = 4;          // passes with the same few objects in conflict before the neighbourhood is ripped up (0: never)
// A few objects stay in conflict pass after pass: each has no free way while the others around
// them, which are not in conflict, never move. Take up everything near the conflict, route the
// stuck objects first on the cleared ground, then the neighbours around them.
// A knot: a few objects that cross each other pass after pass, each way blocked by settled
// neighbours. Take up the stuck objects and everything within rad_mm of their conflicts, and route
// them one after the other as hard obstacles to each other (no crossing allowed at any price), in
// a random order; try other orders until one leaves no conflict. The board is changed only if an
// order works. Returns the number of objects rerouted, 0 if no order was found.
static int untangle(const uint8_t *stuck, double rad_mm, int resume, int tries) {
    int R = (int)ceil(rad_mm / RES), nc = 0, cap = 256;
    int *cx = xcalloc(cap, sizeof(int)), *cy = xcalloc(cap, sizeof(int));
    for (int k = 0; k < NN; k++) {
        Net *n = &N[k]; if (!stuck[k]) continue;
        stamp(n, -1);
        for (int q = 0; q < n->plen; q++) {
            Pt p = n->path[q]; if (p.l < 0) continue;
            if (OT[n->cls][LI(p.l, p.x, p.y)] > 0 || (isvia(n->path, q, n->plen) && OV[n->cls][CI(p.x, p.y)] > 0)) {
                if (nc == cap) { cap *= 2; cx = realloc(cx, cap * sizeof(int)); cy = realloc(cy, cap * sizeof(int)); }
                cx[nc] = p.x; cy[nc++] = p.y;
            }
        }
        stamp(n, +1);
    }
    int *set = xcalloc(NN, sizeof(int)), ns = 0;
    for (int k = 0; k < NN; k++) {
        Net *m = &N[k]; int in = stuck[k] && m->plen;
        if (!in && m->ok && m->plen && !C[m->cls].pair && !(resume && LOCKED[k]) && !(HOLD && HOLD[k]))
            for (int q = 0; q < m->plen && !in; q++) {
                Pt p = m->path[q];
                for (int c = 0; c < nc; c++) { int dx = p.x - cx[c], dy = p.y - cy[c]; if (dx * dx + dy * dy <= R * R) { in = 1; break; } }
            }
        if (in) set[ns++] = k;
    }
    free(cx); free(cy);
    Pt **sp = xcalloc(ns, sizeof(Pt *)); int *sl = xcalloc(ns, sizeof(int)), *si = xcalloc(ns * 3, sizeof(int));
    for (int q = 0; q < ns; q++) {
        Net *n = &N[set[q]]; sl[q] = n->plen; sp[q] = xcalloc(n->plen + 1, sizeof(Pt)); memcpy(sp[q], n->path, sizeof(Pt) * n->plen);
        si[3 * q] = n->ok; si[3 * q + 1] = n->imp0; si[3 * q + 2] = n->imp1;
    }
    double pres0 = PRES; int found = 0;
    for (int t = 0; t < tries && !found; t++) {
        for (int q = 0; q < ns; q++) if (N[set[q]].plen) stamp(&N[set[q]], -1);
        for (int q = ns - 1; q > 0; q--) {           // another order (the saved copies move with it)
            int j = rand() % (q + 1), a = set[q]; set[q] = set[j]; set[j] = a;
            Pt *b = sp[q]; sp[q] = sp[j]; sp[j] = b; a = sl[q]; sl[q] = sl[j]; sl[j] = a;
            for (int c = 0; c < 3; c++) { a = si[3 * q + c]; si[3 * q + c] = si[3 * j + c]; si[3 * j + c] = a; }
        }
        PRES = 1e12;
        int bad = 0;
        for (int q = 0; q < ns; q++) {
            Net *n = &N[set[q]];
            free(n->path); n->path = NULL; n->plen = 0;
            obj_setup(n);
            int ok = !bad && route_obj(n, 0);
            if (ok && conflicts(n, 0) > 0) ok = 0;          // it could only be had by crossing
            if (!ok) { bad = 1; free(n->path); n->path = NULL; n->plen = 0; continue; }
            n->ok = 1; stamp(n, +1);
        }
        PRES = pres0;
        if (!bad) { found = 1; break; }
        // put the board back as it was
        for (int q = 0; q < ns; q++) { Net *n = &N[set[q]]; if (n->plen && n->st > 0) stamp(n, -1); }
        for (int q = 0; q < ns; q++) {
            Net *n = &N[set[q]]; free(n->path);
            n->plen = sl[q]; n->path = xcalloc(sl[q] + 1, sizeof(Pt)); memcpy(n->path, sp[q], sizeof(Pt) * sl[q]);
            n->ok = si[3 * q]; n->imp0 = si[3 * q + 1]; n->imp1 = si[3 * q + 2];
            if (n->plen) stamp(n, +1);
        }
    }
    for (int q = 0; q < ns; q++) free(sp[q]);
    free(sp); free(sl); free(si); free(set);
    return found ? ns : 0;
}
static int break_stall(const uint8_t *stuck, double rad_mm, int resume, int whole) {
    int R = (int)ceil(rad_mm / RES), nc = 0, cap = 256, moved = 0;
    int *cx = xcalloc(cap, sizeof(int)), *cy = xcalloc(cap, sizeof(int));
    for (int k = 0; k < NN; k++) {
        Net *n = &N[k]; if (!stuck[k]) continue;
        stamp(n, -1);
        for (int q = 0; q < n->plen; q++) {
            Pt p = n->path[q]; if (p.l < 0) continue;
            if ((whole && q % 4 == 0) || OT[n->cls][LI(p.l, p.x, p.y)] > 0 || (isvia(n->path, q, n->plen) && OV[n->cls][CI(p.x, p.y)] > 0)) {
                if (nc == cap) { cap *= 2; cx = realloc(cx, cap * sizeof(int)); cy = realloc(cy, cap * sizeof(int)); }
                cx[nc] = p.x; cy[nc++] = p.y;
            }
        }
        stamp(n, +1);
    }
    uint8_t *near = xcalloc(NN, 1);
    for (int k = 0; k < NN; k++) {
        Net *m = &N[k];
        if (stuck[k] || !m->ok || C[m->cls].pair || (resume && LOCKED[k]) || (HOLD && HOLD[k])) continue;
        for (int q = 0; q < m->plen && !near[k]; q++) {
            Pt p = m->path[q];
            for (int c = 0; c < nc; c++) { int dx = p.x - cx[c], dy = p.y - cy[c]; if (dx * dx + dy * dy <= R * R) { near[k] = 1; break; } }
        }
    }
    for (int k = 0; k < NN; k++) if ((near[k] || stuck[k]) && N[k].plen) stamp(&N[k], -1);
    // in a different order every time: the order decides who gets which way, and a knot that one
    // order cannot undo another often can
    int *ord = xcalloc(NN, sizeof(int));
    for (int k = 0; k < NN; k++) ord[k] = k;
    for (int k = NN - 1; k > 0; k--) { int j = rand() % (k + 1), t = ord[k]; ord[k] = ord[j]; ord[j] = t; }
    for (int pass = 0; pass < 2; pass++)
        for (int kk = 0; kk < NN; kk++) {
            int k = ord[kk];
            if (!(pass ? near[k] : stuck[k])) continue;
            if (HOLD && HOLD[k] == 1) { if (N[k].plen) stamp(&N[k], +1); continue; }
            Net *n = &N[k]; Pt *old = n->path; int oldl = n->plen;
            n->path = NULL; n->plen = 0;
            obj_setup(n);
            int ok = route_obj(n, 0); if (!ok) ok = route_obj(n, 1);
            if (ok) { free(old); n->ok = 1; }
            else { free(n->path); n->path = old; n->plen = oldl; }       // keep the old way
            if (n->plen) stamp(n, +1);
            moved++;
        }
    free(near); free(cx); free(cy); free(ord);
    return moved;
}

static void snap_save(Pt **bp, int *bl, int *bi) {
    for (int k = 0; k < NN; k++) {
        free(bp[k]); bp[k] = NULL; bl[k] = N[k].plen;
        if (N[k].plen) { bp[k] = xcalloc(N[k].plen, sizeof(Pt)); memcpy(bp[k], N[k].path, sizeof(Pt) * N[k].plen); }
        bi[3 * k] = N[k].ok ? 1 : 0; bi[3 * k + 1] = N[k].imp0; bi[3 * k + 2] = N[k].imp1;
    }
}
static void snap_restore(Pt **bp, int *bl, int *bi) {      // the snapshot stays valid
    for (int k = 0; k < NN; k++) if (N[k].plen) stamp(&N[k], -1);
    for (int k = 0; k < NN; k++) {
        free(N[k].path); N[k].path = NULL; N[k].plen = bl[k];
        if (bl[k]) { N[k].path = xcalloc(bl[k], sizeof(Pt)); memcpy(N[k].path, bp[k], sizeof(Pt) * bl[k]); }
        N[k].ok = bi[3 * k]; N[k].imp0 = bi[3 * k + 1]; N[k].imp1 = bi[3 * k + 2];
        if (N[k].plen) stamp(&N[k], +1);
    }
}

// On a conflict-free state: route each single object again with everything else as it lies.
// The new way is kept when it is free of conflicts and shorter, and the lengths as a whole are
// no worse. Detours left over from the negotiation go; nothing else moves.
// Length criticality, as in timing-driven negotiation: an object whose shortest possible way
// already nearly fills its length window cannot afford a detour, so it weighs congestion less
// and the objects with slack are the ones that move. Set once, from the shortest ways on the
// board without the other objects, so it does not swing with the state.
static int CRIT = 1, DISCS = 1; static double CRIT_EXP = 1.0;   // DISCS: a sized detour disc from the start for objects far below their window (for every short object the board did not settle)
static void set_criticality(const char *dir) {
    if (!NG || !CRIT) return;
    double pres0 = PRES; PRES = 0.0;
    double *lm = xcalloc(2 * NN, sizeof(double)), *span = xcalloc(NN, sizeof(double));
    int *midx = xcalloc(NN, sizeof(int)), *midy = xcalloc(NN, sizeof(int)), *midl = xcalloc(NN, sizeof(int));
    for (int i = 0; i < NN; i++) {
        Net *n = &N[i]; int ok0 = n->ok, i0 = n->imp0, i1 = n->imp1;
        if (n->plen) { lm[2 * i] = est(i, 0); lm[2 * i + 1] = est(i, 1); continue; }   // kept or locked copper
        obj_setup(n);
        if (route_obj(n, 0)) {
            lm[2 * i] = est(i, 0); lm[2 * i + 1] = est(i, 1);
            // middle of the shortest way (outside pad fields if any of it is) and its span
            int nfree = 0, mid = n->plen / 2;
            for (int q = 0; q < n->plen; q++) if (n->path[q].l >= 0 && !ZONE[CI(n->path[q].x, n->path[q].y)]) nfree++;
            if (nfree) { int want = nfree / 2, c = 0; for (int q = 0; q < n->plen; q++) if (n->path[q].l >= 0 && !ZONE[CI(n->path[q].x, n->path[q].y)] && c++ == want) { mid = q; break; } }
            midx[i] = n->path[mid].x; midy[i] = n->path[mid].y; midl[i] = n->path[mid].l;
            span[i] = hypot(n->path[0].x - n->path[n->plen - 1].x, n->path[0].y - n->path[n->plen - 1].y);
        }
        free(n->path); n->path = NULL; n->plen = 0; n->ok = ok0; n->imp0 = i0; n->imp1 = i1;
    }
    int ncrit = 0, ndisc = 0;
    for (int g = 0; g < NG; g++) {
        Grp *G_ = &GR[g]; double tgt = -1e30, mx = -1e30;
        for (int k = 0; k < G_->n; k++) if (lm[2 * G_->mem[k] + G_->unit] > mx) mx = lm[2 * G_->mem[k] + G_->unit];
        if (G_->fixed > -1e8) tgt = G_->fixed + G_->offset;
        else if (G_->ref >= 0 && lm[2 * G_->ref + G_->unit] > 0) tgt = fmax(lm[2 * G_->ref + G_->unit] + G_->offset, mx - G_->tol);
        else tgt = mx;
        double lo = tgt - G_->tol * (1 + LFILL), hi = tgt + G_->tol;
        for (int k = 0; k < G_->n; k++) {
            int i = G_->mem[k]; double L = lm[2 * i + G_->unit];
            if (L <= 0 || i == G_->ref) continue;
            // Shortest way below the window: a meander needs room that a short hop between two
            // pad fields does not have, and the search alone cannot make a way longer. Such an
            // object gets one disc on the middle of its shortest way, the smallest that brings
            // it into the window on the empty board. It then negotiates like any other object.
            Net *n = &N[i];
            if (DISCS && L < lo && n->nterm == 2 && !C[n->cls].pair && n->nav < 24 && span[i] > 8 && !n->plen) {
                // On all layers the disc makes the way go round. If the hop is too short for
                // that (the disc may not swallow the ends), a disc on the pads' layer alone
                // sends it under: two vias and a stretch on another layer.
                int a = n->nav, ok0 = n->ok, i0 = n->imp0, i1 = n->imp1;
                double w = hi - lo, want = lo + 0.15 * w, top = hi - 0.1 * w;
                double best_r = -1, best_e = -1; int best_m = 0;
                for (int pass = 0; pass < 2 && !(best_e >= want); pass++) {
                    int mask = pass ? (1 << midl[i]) : 0;
                    // (the layer disc may cover the pads: the way then starts with a via in the pad)
                    double rlo = 3, rhi = fmax(4.0, (pass ? 1.5 : 0.45) * span[i]);
                    for (int t = 0; t < 8; t++) {
                        double r = t == 0 ? rhi : 0.5 * (rlo + rhi);
                        n->av[a][0] = midx[i]; n->av[a][1] = midy[i]; n->av[a][2] = (int)(r + 0.5); n->av[a][3] = mask; n->nav = a + 1;
                        obj_setup(n); BUDGET = 0; BUDGET_LO = 0;
                        int ok = route_obj(n, 0); double e = ok ? est(i, G_->unit) : -1;
                        free(n->path); n->path = NULL; n->plen = 0; n->ok = ok0; n->imp0 = i0; n->imp1 = i1;
                        if (getenv("MARS_CRIT_DEBUG")) fprintf(stderr, "      %s disc r %.1f cells, mask %d: ok %d, %.1f\n", n->name, r, mask, ok, e);
                        // the least that reaches the window; failing that, the most there is
                        if (ok && e <= top && ((e >= want && (best_e < want || e < best_e)) || (best_e < want && e > best_e))) { best_e = e; best_r = r; best_m = mask; }
                        if (!ok || e >= want) rhi = r; else rlo = r;
                        if (rhi - rlo < 1.0) break;
                    }
                }
                if (best_e >= L + 0.5 * (lo - L)) {      // into the window, or at least most of the way there
                    n->av[a][0] = midx[i]; n->av[a][1] = midy[i]; n->av[a][2] = (int)(best_r + 0.5); n->av[a][3] = best_m; n->nav = a + 1; ndisc++;
                    {   // kept for the passes that resume this run
                        char fn[1024]; snprintf(fn, sizeof fn, "%s/avoid.txt", dir); FILE *af = fopen(fn, "a");
                        if (af) { fprintf(af, "%d %d %d %d %d\n", n->id, n->av[a][0], n->av[a][1], n->av[a][2], best_m); fclose(af); }
                    }
                    if (getenv("MARS_CRIT_DEBUG")) fprintf(stderr, "    disc for %s: %.2f mm%s (shortest %.1f -> %.1f, window from %.1f)\n", n->name, best_r * RES, best_m ? " on the pad layer" : "", L, best_e, lo);
                } else n->nav = a;
            }
            // room for detours: the slack to the top of the window against the object's own length
            double f = (hi - L) / (0.5 * L); f = f < 0.05 ? 0.05 : f > 1 ? 1 : f;
            f = pow(f, CRIT_EXP); if (f < 0.02) f = 0.02;
            (void)lo;
            if (f < 1.0) { PBASE[i] *= f; PSCALE[i] = PBASE[i]; ncrit += f < 0.5; }
            if (getenv("MARS_CRIT_DEBUG")) fprintf(stderr, "    crit %s: shortest %.1f, window %.1f..%.1f, weight %.2f\n", N[i].name, L, lo, hi, PBASE[i]);
        }
    }
    fprintf(stderr, "  length criticality: %d objects have little room for detours; %d short ones get a detour disc\n", ncrit, ndisc);
    free(lm); free(span); free(midx); free(midy); free(midl); PRES = pres0;
}
static long length_score(void) { int lb = NG ? length_step(0, 0, 1) : 0; return (long)lb * 1000000L + (long)(LS_EXCESS * 1000.0); }
static int polish(int resume) {
    int changed = 0; double pres0 = PRES;
    PRES = 1e12;
    for (int round = 0; round < 4; round++) {
        int ch = 0;
        for (int k = 0; k < NN; k++) {
            Net *n = &N[k];
            if (!n->ok || !n->plen || C[n->cls].pair || (resume && LOCKED[k])) continue;
            long sc0 = length_score(); double e0 = est(k, 0);
            Pt *old = n->path; int oldl = n->plen, i0 = n->imp0, i1 = n->imp1;
            stamp(n, -1); n->path = NULL; n->plen = 0;
            obj_setup(n);
            int ok = route_obj(n, 0), keep = 0;
            if (ok && conflicts(n, 0) == 0) {
                stamp(n, +1);
                long sc1 = length_score();
                keep = est(k, 0) < e0 - 2 * RES && sc1 <= sc0;
                stamp(n, -1);
            }
            if (keep) { free(old); ch++; }
            else { free(n->path); n->path = old; n->plen = oldl; n->imp0 = i0; n->imp1 = i1; }
            n->ok = 1; stamp(n, +1);
        }
        changed += ch;
        if (!ch) break;
    }
    PRES = pres0;
    return changed;
}

static int cmp_crit(const void *a, const void *b) {
    const Net *x = *(Net *const *)a, *y = *(Net *const *)b;
    return (x->crit < y->crit) - (x->crit > y->crit);
}
static void read_locked(const char *dir) {
    char fn[1024]; snprintf(fn, sizeof fn, "%s/locked.txt", dir); FILE *f = fopen(fn, "r"); if (!f) return;
    int id; while (fscanf(f, "%d", &id) == 1) for (int i = 0; i < NN; i++) if (N[i].id == id) LOCKED[i] = 1;
    fclose(f);
}
static int SOFTCELLS = 400;
static void route_phase(const char *dir, int iters, unsigned seed, int resume) {
    srand(seed);
    read_groups(dir); read_corridors(dir); read_alias(dir); read_prio(dir); read_avoid(dir);
    if (resume) {       // continue from paths.txt: only objects in conflict are rerouted, locked ones never
        read_paths(dir); read_locked(dir);
        // an object whose path no longer ends on its terminals (terminal cells withdrawn by the
        // emitter, e.g. a split pair end it could not fan out) is routed again
        for (int i = 0; i < NN; i++) {
            Net *n = &N[i]; if (!n->ok || n->plen < 1 || n->nterm != 2) continue;
            for (int e = 0; e < 2; e++) {
                Pt q = e ? n->path[n->plen - 1] : n->path[0]; Term *T = &n->t[e ? 1 : 0]; int found = 0;
                for (int k = 0; k < T->ncell && !found; k++) found = T->cell[k] == (int)CI(q.x, q.y);
                if (!found) { free(n->path); n->path = NULL; n->plen = 0; n->ok = 0; break; }
            }
        }
        {   // redo.txt: objects to route again whatever their state
            char fn[1024]; snprintf(fn, sizeof fn, "%s/redo.txt", dir); FILE *rf = fopen(fn, "r");
            if (rf) { int id; while (fscanf(rf, "%d", &id) == 1) { int i = net_index(id); if (i >= 0) { free(N[i].path); N[i].path = NULL; N[i].plen = 0; N[i].ok = 0; } } fclose(rf); }
        }
        for (int i = 0; i < NN; i++) if (N[i].ok) stamp(&N[i], +1);
    }
    if (getenv("MARS_PRES_GROW")) PRES_GROW = atof(getenv("MARS_PRES_GROW"));
    if (getenv("MARS_PRES_MAX")) PRES_MAX = atof(getenv("MARS_PRES_MAX"));
    if (getenv("MARS_HINC")) HINC = atof(getenv("MARS_HINC"));
    if (getenv("MARS_HW")) HW_ = atof(getenv("MARS_HW"));
    if (getenv("MARS_UNTANGLE")) UNTANGLE = atoi(getenv("MARS_UNTANGLE"));
    if (getenv("MARS_DIAGSAFE")) DIAGSAFE = atoi(getenv("MARS_DIAGSAFE"));
    if (getenv("MARS_VIAEPS")) VIA_EPS = atof(getenv("MARS_VIAEPS"));
    if (getenv("MARS_BOTHSPLIT")) BOTHSPLIT = atoi(getenv("MARS_BOTHSPLIT"));
    if (getenv("MARS_PAIRBUD")) PAIRBUD = atoi(getenv("MARS_PAIRBUD"));
    if (!getenv("MARS_NOMEMO")) TSM = xcalloc((size_t)NL * NX * NY, sizeof(uint32_t));
    Net **ord = xcalloc(NN, sizeof(Net *));
    for (int i = 0; i < NN; i++) {
        Net *n = &N[i]; ord[i] = n;
        double span = 0; for (int t = 1; t < n->nterm; t++) span += hypot(n->t[t].centre % NX - n->t[0].centre % NX, n->t[t].centre / NX - n->t[0].centre / NX);
        n->crit = (C[n->cls].pair ? 1e6 : 0) + span;
    }
    qsort(ord, NN, sizeof(Net *), cmp_crit);
    TURNBACK = 0;
    int best = 1 << 30, stall = 0, kick_it = 0;
    double kick_base = KICK_PRES;
    // settle mode (-lclean M): lengths change one object at a time, from a conflict-free state,
    // and a change is kept only if the state settles again within M passes with a better score
    long clean_best = -1; int trial = -1, trial_left = 0, fails = 0, rr = 0, trial_nav0 = 0, polished = 0, trial_tot = 0, trial_since = 0;
    Pt **cleanp = xcalloc(NN, sizeof(Pt *)); int *cleanl = xcalloc(NN, sizeof(int)), *cleani = xcalloc(NN * 3, sizeof(int));
    // the state before the neighbourhood of a stuck conflict was taken up: put back if that made
    // things worse and they did not recover (on a large board a rip-up can undo a hundred passes)
    Pt **brkp = xcalloc(NN, sizeof(Pt *)); int *brkl = xcalloc(NN, sizeof(int)), *brki = xcalloc(NN * 3, sizeof(int));
    int brk_it = -1, brk_tot = 0, brk_min = 0, brk_failed = 0;
    if (!HOLD) HOLD = xcalloc(NN, 1);
    int *shorttry = xcalloc(NN, sizeof(int)); uint8_t *lfreeze = xcalloc(NN, 1); unsigned long last_sig = 0; double stall_rad = 1.0;
    if (getenv("MARS_STALL")) STALL_N = atoi(getenv("MARS_STALL"));
    if (getenv("MARS_CRIT")) CRIT = atoi(getenv("MARS_CRIT"));
    if (getenv("MARS_CRIT_EXP")) CRIT_EXP = atof(getenv("MARS_CRIT_EXP"));
    if (getenv("MARS_DISCS")) DISCS = atoi(getenv("MARS_DISCS"));
    if (getenv("MARS_OVERW")) OVERW = atof(getenv("MARS_OVERW"));
    double t_pass = now_s();
    if (!resume) { set_criticality(dir); fprintf(stderr, "first look at every object alone: %.0f s, %.0f M cells searched\n", now_s() - t_pass, POPS * 1e-6); }
    t_pass = now_s(); POPS = 0;
    if (getenv("MARS_KICK_PRES")) KICK_PRES = atof(getenv("MARS_KICK_PRES"));
    int *dead = xcalloc(NN, sizeof(int));          // objects with no legal route at all: skipped after the first try
    Pt **bestp = xcalloc(NN, sizeof(Pt *)); int *bestl = xcalloc(NN, sizeof(int)), *besti = xcalloc(NN * 3, sizeof(int));
    CKDIR = dir;
    if (resume && NG && LCLEAN) {
        // a correction pass starts from a finished board. If that board is free of conflicts it is
        // the state to fall back to: a pass that never settles again must not make things worse
        int t0 = 0;
        for (int k = 0; k < NN; k++) if (N[k].ok) t0 += conflicts_self_excluded(&N[k], 0);
        if (t0 == 0) { clean_best = length_score(); snap_save(cleanp, cleanl, cleani); }
    }
    for (int it = 0; it < iters; it++) {
        // the present cost grows with the passes since the last length step: after lengths
        // change on a settled state the objects have to be able to trade places again
        PRES = fmin(PRES_MAX, (kick_it > 0 ? kick_base : resume ? 2.0 : 0.5) * pow(PRES_GROW, it - kick_it));
        int rerouted = 0, failed = 0;
        for (int k = 0; k < NN; k++) {
            Net *n = ord[k];
            // an object below its length window is routed again (a few times), so that the
            // floor in the search can send it a longer way while the others still move
            int ni = (int)(n - N);
            int isshort = it > 0 && trial < 0 && !(LCLEAN && clean_best >= 0) && n->ok == 1 && BUD && BUDLO[ni] > 0 && shorttry[ni] < 12 && !lfreeze[ni] && n->nterm == 2 &&
                          !C[n->cls].pair && n->plen && est(ni, BUDU[ni]) < BUDLO[ni];   // (not pairs: tried, and a pair sent round again and again ended with worse stubs)
            if ((it > 0 || resume) && n->ok == 1 && !isshort && conflicts_self_excluded(n, 0) == 0) continue;
            // an object without a legal route is tried again every few passes: what blocked it
            // (another pair's via, say) may have moved
            if (dead[n - N] && (it - dead[n - N] + 1) % 5 == 0) dead[n - N] = 0;
            if (dead[n - N] || (resume && LOCKED[n - N] && n->ok)) continue;
            if (HOLD[n - N] == 1) continue;
            if (HOLD[n - N] == 2) HOLD[n - N] = 1;
            if (isshort) shorttry[ni]++;
            if (n->plen) stamp(n, -1);
            // a U-turn's legs must keep the pair's clearance; near a pair via, the via's
            obj_setup(n);
            int ok = route_obj(n, 0);
            if (!ok) ok = route_obj(n, 1);

            n->ok = ok; rerouted++;
            if (REC > 1) record_paths(dir);   // every object, for animations
            if (ok) stamp(n, +1); else { failed++; dead[n - N] = it + 1; free(n->path); n->path = NULL; n->plen = 0;
                fprintf(stderr, "  no legal route for %s", n->name);
                fprintf(stderr, " (legal start cells per end:");
                for (int t = 0; t < n->nterm; t++) {
                    Pt *tmp = xcalloc((size_t)n->t[t].ncell * NL + 1, sizeof(Pt));
                    fprintf(stderr, " %d", term_cells_src(n, t, tmp, 1)); free(tmp);
                }
                fprintf(stderr, ")");
                fprintf(stderr, "\n"); }
        }
        int tot = 0, bad = 0;
        int unrouted = 0;
        for (int k = 0; k < NN; k++) { Net *n = &N[k]; if (!n->ok) { unrouted++; continue; } int c = conflicts_self_excluded(n, 1); tot += c; bad += c > 0; }
        // an object without a route is worse than any conflict: a state that lost one must never
        // count as settled, or as the best
        tot += 2000 * unrouted; bad += unrouted; failed = unrouted;
        fprintf(stderr, "iter %2d: rerouted %3d, failed %d, objects in conflict %3d (%d cells)   [%.0f s, %.0f M cells searched]\n", it, rerouted, failed, bad, tot, now_s() - t_pass, POPS * 1e-6);
        t_pass = now_s(); POPS = 0;
        record_paths(dir);
        {   // progress for whoever watches a long run (stderr is only read at the end)
            char fn[1024]; snprintf(fn, sizeof fn, "%s/progress.txt", dir);
            FILE *pf = fopen(fn, "a");
            if (pf) { fprintf(pf, "%s iter %d: conflict objects %d (%d cells), failed %d\n", resume ? "resume" : "route", it, bad, tot, failed); fclose(pf); }
        }
        if (bad && bad <= 12) {
            fprintf(stderr, "  in conflict:");
            for (int k = 0; k < NN; k++) if (N[k].ok && conflicts_self_excluded(&N[k], 0)) fprintf(stderr, " %s", N[k].name);
            fprintf(stderr, "\n");
        }
        if (brk_it >= 0) {
            if (tot < brk_min) brk_min = tot;
            if (brk_min < brk_tot) brk_it = -1;                      // the rip-up paid off
            else if (it - brk_it >= BRK_WAIT) {
                snap_restore(brkp, brkl, brki); brk_it = -1; brk_failed = 1; stall = 0; last_sig = 0;
                fprintf(stderr, "         the rip-up did not help within %d passes (%d cells before, %d at best since): board from before it put back\n", BRK_WAIT, brk_tot, brk_min);
                continue;
            }
        }
        {   // the same few objects in conflict, pass after pass: rip up their neighbourhood
            unsigned long sig = 0; for (int k = 0; k < NN; k++) if (N[k].ok && conflicts_self_excluded(&N[k], 0)) sig = sig * 1000003UL + (unsigned long)k + 1;
            stall = (bad > 0 && bad <= 6 && sig && sig == last_sig) ? stall + 1 : 0; last_sig = sig;   // (sig 0: nothing crosses, only objects without a route)
            if (STALL_N && stall >= STALL_N && it < iters - 1 && trial < 0) {
                uint8_t *st = xcalloc(NN, 1);
                int gave = 0;
                for (int k = 0; k < NN; k++) {
                    st[k] = N[k].ok && conflicts_self_excluded(&N[k], 0) > 0;
                    // a stuck object that is insisting on its length window: the window is not
                    // to be had here by insisting. It stops weighing its length (the length
                    // trials on the settled state can still get it).
                    // (only after taking up the neighbourhood has been tried once in this stall)
                    if ((stall_rad > 1.0 || brk_failed) && st[k] && LAGR && LAGR[k] > 1.0) { LAGR[k] = 1.0; lfreeze[k] = 1; gave++; }
                }
                int un = 0;
                if (!gave && UNTANGLE) for (double ur = 0.6; ur <= 2.5 && !un; ur *= 1.6) un = untangle(st, ur, resume, UNTANGLE);
                if (un) { fprintf(stderr, "         stalled: knot undone, %d objects routed again in another order\n", un); brk_failed = 0; }
                else if (gave) fprintf(stderr, "         stalled: %d objects stop insisting on their length\n", gave);
                else if (brk_failed) { brk_failed = 0; }   // a rip-up was just undone here: wait for the next stall (then wider, in another order)
                else {
                    snap_save(brkp, brkl, brki); brk_it = it; brk_tot = tot; brk_min = 1 << 30;
                    int mv = break_stall(st, stall_rad, resume, 0);
                    // the objects taken up negotiate their places afresh: with the congestion cost
                    // at its cap, whoever is routed first keeps its way and the order never changes
                    kick_it = it + 1; kick_base = 1.0;
                    fprintf(stderr, "         stalled: took up %d objects within %.1f mm of the conflict and routed them again\n", mv, stall_rad);
                    stall_rad = fmin(4.0, stall_rad * 1.5);
                }
                free(st);
                stall = 0;
                if (trial >= 0) trial_left += 8;
                tot = 0; bad = 0;
                for (int k = 0; k < NN; k++) { Net *n = &N[k]; if (!n->ok) { tot += 2000; bad++; continue; } int c = conflicts_self_excluded(n, 0); tot += c; bad += c > 0; }   // (an object without a route still counts)
            }
        }
        int lbad = NG ? length_step(0, 0, 1) : 0;      // lengths of this (rerouted) state
        if (NG && trial < 0) {     // objects still outside their windows weigh their length more next pass
            if (!LAGR) { LAGR = xcalloc(NN, sizeof(double)); for (int i = 0; i < NN; i++) LAGR[i] = 1.0; }
            uint8_t *out = xcalloc(NN, 1);
            for (int q = 0; q < LS_NBAD; q++) out[LS_BAD[q]] = 1;
            for (int i = 0; i < NN; i++) LAGR[i] = lfreeze[i] ? 1.0 : out[i] ? fmin(1e4, LAGR[i] * 1.3) : fmax(1.0, LAGR[i] * 0.97);
            free(out);
        }
        int score = tot * 1000 + lbad;
        if (score < best) {          // keep the best state seen (conflicts first, then lengths)
            best = score;
            for (int k = 0; k < NN; k++) {
                free(bestp[k]); bestp[k] = NULL; bestl[k] = N[k].plen;
                if (N[k].plen) { bestp[k] = xcalloc(N[k].plen, sizeof(Pt)); memcpy(bestp[k], N[k].path, sizeof(Pt) * N[k].plen); }
                besti[3 * k] = N[k].ok ? 1 : 0; besti[3 * k + 1] = N[k].imp0; besti[3 * k + 2] = N[k].imp1;
            }
            if (!(NG && LCLEAN && clean_best >= 0)) checkpoint(tot, lbad);   // settle mode: only accepted states, below
        }
        if (tot == 0 && lbad == 0) {     // done; in settle mode this state is the one to keep
            if (NG && LCLEAN) { clean_best = 0; snap_save(cleanp, cleanl, cleani); }
            checkpoint(0, 0);
            break;
        }
        if (tot == 0) stall_rad = 1.0;      // each stall starts small again
        if (NG && LCLEAN) {
            int pick = 0, accepted = 0;
            if (tot == 0) {
                long sc = (long)lbad * 1000000L + (long)(LS_EXCESS * 1000.0);
                if (clean_best < 0 || sc < clean_best) {
                    if (trial >= 0) fprintf(stderr, "         length: %s kept (%d outside)\n", N[trial].name, lbad);
                    clean_best = sc; snap_save(cleanp, cleanl, cleani); checkpoint(0, length_step(0, 0, 1)); fails = 0; accepted = 1;
                } else if (trial >= 0) { snap_restore(cleanp, cleanl, cleani); fails++; }
                pick = 1;
            } else if (trial >= 0 && (tot < trial_tot ? (trial_tot = tot, trial_since = 0) : ++trial_since, --trial_left <= 0 || trial_since >= 6)) {
                snap_restore(cleanp, cleanl, cleani); fails++; pick = 1;
            }
            if (pick) {
                if (trial >= 0) {
                    for (int i = 0; i < NN; i++) { PSCALE[i] = PBASE[i]; HOLD[i] = 0; }
                    if (!accepted) N[trial].nav = trial_nav0;      // a rejected detour's disc goes
                    trial = -1;
                }
                if (accepted || !polished) {   // straighten what the negotiation left bent
                    polished = 1;
                    int pc = polish(resume);
                    if (pc) {
                        long sc = length_score();
                        fprintf(stderr, "         polish: %d objects shortened (%d outside)\n", pc, (int)(sc / 1000000L));
                        if (sc <= clean_best) { clean_best = sc; snap_save(cleanp, cleanl, cleani); checkpoint(0, length_step(0, 0, 1)); }
                        else snap_restore(cleanp, cleanl, cleani);
                    }
                }
                // meanders where there is free room: these cost nobody anything
                LS_NOLONG = 1; int soft0 = SOFT; length_step(0, 0, 0); LS_NOLONG = 0; SOFT = soft0;
                int lb = length_step(0, 0, 1);
                {   int t2 = 0; for (int k = 0; k < NN; k++) if (N[k].ok) t2 += conflicts_self_excluded(&N[k], 0);
                    long sc = (long)lb * 1000000L + (long)(LS_EXCESS * 1000.0);
                    if (t2 == 0 && sc < clean_best) { clean_best = sc; snap_save(cleanp, cleanl, cleani); checkpoint(0, length_step(0, 0, 1)); snap_save(bestp, bestl, besti); best = lb; fails = 0; }
                    else if (t2 || sc > clean_best) { snap_restore(cleanp, cleanl, cleani); lb = length_step(0, 0, 1); }
                }
                if (lb == 0) break;
                if (fails >= 2 * LS_NBAD + 2) { fprintf(stderr, "         length: no further change settles; %d outside\n", lb); break; }
                // one object outside its window: set its length, hold it, let the others make way
                for (int tries = 0; tries < LS_NBAD && trial < 0; tries++) {
                    int cand = LS_BAD[rr++ % LS_NBAD];
                    trial_nav0 = N[cand].nav;
                    int toolong = BUD && BUD[cand] > 0 && est(cand, BUDU[cand]) > BUD[cand];
                    if (toolong && ((rr - 1) / LS_NBAD) % 2 == 1) {
                        // second kind of trial for an object that is too long: take it up together
                        // with everything along its way, route it first on the cleared ground,
                        // then the neighbours around it; it is then held while the rest settles
                        uint8_t *st = xcalloc(NN, 1); st[cand] = 1;
                        break_stall(st, 1.5, resume, 1); free(st);
                        HOLD[cand] = 1; LS_ADDED = 1;
                    } else {
                    LS_ONLY = cand; length_step(SOFTCELLS, 0, 0); LS_ONLY = -1;
                    }
                    if (LS_ADDED > 0) { trial = cand; trial_left = LCLEAN; kick_it = it + 1; kick_base = KICK_PRES; stall_rad = 1.0; trial_tot = 1 << 30; trial_since = 0; }
                    else { fails++; N[cand].nav = trial_nav0; }
                    length_step(0, 0, 1);
                }
                if (trial < 0) { fprintf(stderr, "         length: nothing left to try; %d outside\n", lb); break; }
                fprintf(stderr, "         length: trying %s (%d outside)\n", N[trial].name, lb);
            }
        }
        int lstep = NG && !LCLEAN && (it >= 2 || resume) && tot < 40 * NN;
        if (NOMEANDER && !resume && it >= iters / 2) {
            // straighten only: in the second half the negotiation settles without length pressure
            if (it == iters / 2) { for (int i = 0; i < NN; i++) PSCALE[i] = PBASE[i]; }
            lstep = 0;
        }
        if (lstep) {
            // soft meanders take less room from others as the negotiation goes on
            int soft = (int)(SOFTCELLS * fmax(0.15, 1.0 - (double)it / iters));
            int lb = length_step(soft, it == iters - 1, 0);
            int t2 = 0; for (int k = 0; k < NN; k++) if (N[k].ok) t2 += conflicts_self_excluded(&N[k], 0);
            fprintf(stderr, "         length: %d outside their windows (meanders up to %d shared cells) -> %d conflict cells\n", lb, soft, t2);
        }
        // shuffle the order of the conflicting objects a little so ties break differently
        for (int k = NN - 1; k > 0; k--) if (rand() % 4 == 0) { int j = rand() % (k + 1); if (C[ord[j]->cls].pair == C[ord[k]->cls].pair) { Net *t = ord[k]; ord[k] = ord[j]; ord[j] = t; } }
    }
    free(ord);
    if (clean_best >= 0) {      // settle mode: the best settled state
        snap_save(bestp, bestl, besti); snap_restore(cleanp, cleanl, cleani); snap_save(bestp, bestl, besti);
        best = (int)(clean_best / 1000000L);
    }
    for (int i = 0; i < NN; i++) HOLD[i] = 0;
    // restore the best state
    for (int k = 0; k < NN; k++) if (N[k].plen) stamp(&N[k], -1);
    for (int k = 0; k < NN; k++) {
        free(N[k].path); N[k].path = bestp[k]; N[k].plen = bestl[k];
        N[k].ok = besti[3 * k]; N[k].imp0 = besti[3 * k + 1]; N[k].imp1 = besti[3 * k + 2];
        if (N[k].plen) stamp(&N[k], +1);
    }
    int lost = 0; for (int k = 0; k < NN; k++) if (!N[k].ok) lost++;
    fprintf(stderr, "best state: %d conflict cells, %d outside length windows, %d without a route\n", best / 1000 - 2000 * lost, best % 1000, lost);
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
static double add_meander(Net *n, double need, double maxadd) {
    const Class *k = &C[n->cls];
    int pitch = (int)ceil((2 * k->hw[0] + k->mgap) / RES + 0.5);
    if (pitch < 2) pitch = 2;
    int mind2 = (pitch - 1) * (pitch - 1);
    // smallest tooth height: pairs need room for concentric fillets on both corners of a tooth side
    int amin = k->pair ? (int)ceil(2.0 * k->hw[0] / RES) : 2;
    int bi = -1, bj = -1, bs = 0, bk = 0, bA = 0; double bg = 0, bscore = 1e30;
    for (int i = 0; i + 1 < n->plen;) {
        Pt a = n->path[i], b = n->path[i + 1];
        if (a.l < 0 || b.l != a.l || (a.x == b.x && a.y == b.y)) { i++; continue; }
        int dx = b.x - a.x, dy = b.y - a.y, j = i + 1;
        while (j + 1 < n->plen && n->path[j + 1].l == a.l && n->path[j + 1].x - n->path[j].x == dx && n->path[j + 1].y - n->path[j].y == dy) j++;
        int run = j - i; double dn = ((dx && dy) ? 1.41421356 : 1.0) * (TUNE_PS ? k->pps[a.l] : 1.0);   // gain per cell, mm or ps
        int skip = 0;
        // leave the first and last pitch of the run alone (corners)
        if (!skip && run >= 3 * pitch) {
            for (int side = -1; side <= 1; side += 2) {
                int nx = -dy * side, ny = dx * side;
                int kmax = (run - pitch) / (2 * pitch);            // one tooth fits a run of 3 pitches
                for (int kk = 1; kk <= kmax; kk++) {
                    int A = (int)ceil(need / (2.0 * kk * RES * dn)); if (A < amin) A = amin;
                    if (2.0 * kk * A * RES * dn > maxadd) { A = (int)floor(maxadd / (2.0 * kk * RES * dn)); if (A < amin) continue; }
                    if (A > 40 * pitch) continue;
                    double gain = 2.0 * kk * A * RES * dn;
                    int s0 = (run - 2 * kk * pitch) / 2, okc = 1, occ = 0;
                    for (int t = 0; t < kk && okc; t++) {
                        int st = s0 + t * 2 * pitch; Pt base = n->path[i + st];
                        for (int h = 1; h <= A && okc; h++) for (int w = 0; w <= pitch && okc; w++) {
                            if (h < A && w > 0 && w < pitch) continue;   // tooth outline: two legs and the top
                            Pt p = {a.l, base.x + nx * h + dx * w, base.y + ny * h + dy * w};
                            if (!track_static(n, p.l, p.x, p.y)) okc = 0;
                            else if (OT[n->cls][LI(p.l, p.x, p.y)] > 0 && !(SOFT && !LOCKOCC[LI(p.l, p.x, p.y)]) ) okc = 0;
                            else if (OT[n->cls][LI(p.l, p.x, p.y)] > 0 && ++occ > SOFT) okc = 0;
                            else if (dx && dy && (!track_static(n, p.l, p.x + 1, p.y) || !track_static(n, p.l, p.x, p.y + 1))) okc = 0;
                            else if (!own_far(n, p, i - pitch, j + pitch, mind2)) okc = 0;
                        }
                    }
                    if (!okc) continue;
                    // prefer a close fit, then fewer cells taken from other objects (soft mode)
                    double score = fabs(need - gain) + 3.0 * occ * RES * (TUNE_PS ? k->pps[a.l] : 1.0);
                    if (bi < 0 || score < bscore) { bi = i; bj = j; bs = side; bk = kk; bA = A; bg = gain; bscore = score; }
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
static void mark_locked_cells(Net *n) {
    // the keep-out around a locked object (as seen by its own class): soft meanders stay out of it
    for (int k = 0; k < n->plen; k++) {
        Pt p = n->path[k]; if (p.l < 0) continue;
        const Disk *d = &DTT[n->cls][n->cls][zone_at(CI(p.x, p.y))];
        for (int q = 0; q < d->n; q++) {
            int xx = p.x + d->dx[q], yy = p.y + d->dy[q];
            if (xx >= 0 && yy >= 0 && xx < NX && yy < NY) LOCKOCC[LI(p.l, xx, yy)] = 1;
        }
    }
}
static void tune_phase(const char *dir, int soft) {
    read_paths(dir); read_locked(dir);
    SOFT = soft;
    for (int i = 0; i < NN; i++) if (N[i].ok) { stamp(&N[i], +1); if (LOCKED[i]) mark_locked_cells(&N[i]); }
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
        mark_locked_cells(n);          // later meanders in this pass leave it alone
        tuned++; if (added < lo - 1e-6) { short_++; fprintf(stderr, "tune: %s short by %.2f %s\n", n->name, lo - added, TUNE_PS ? "ps" : "mm"); }
    }
    fclose(f);
    fprintf(stderr, "tuned %d objects, %d still short\n", tuned, short_);
    write_paths(dir); write_report(dir, "tune");
}

int main(int argc, char **argv) {
    if (argc < 3) { fprintf(stderr, "usage: marscore route DIR [-i ITERS] [-s SEED] [-r]\n       marscore tune DIR [-soft MAXCELLS]\n"); return 2; }
    int iters = 60, resume = 0, soft = 0; unsigned seed = 1;
    for (int a = 3; a < argc; a++) {
        if (!strcmp(argv[a], "-r")) { resume = 1; continue; }
        if (!strcmp(argv[a], "-rec")) { REC = 1; continue; }
        if (!strcmp(argv[a], "-recall")) { REC = 2; continue; }
        if (!strcmp(argv[a], "-lclean") && a + 1 < argc) { LCLEAN = atoi(argv[++a]); continue; }
        if (!strcmp(argv[a], "-fill") && a + 1 < argc) { LFILL = atof(argv[++a]); continue; }
        if (!strcmp(argv[a], "-nomeander")) { NOMEANDER = 1; continue; }
        if (a + 1 >= argc) { fprintf(stderr, "option %s needs a value\n", argv[a]); return 2; }
        if (!strcmp(argv[a], "-i")) iters = atoi(argv[++a]);
        else if (!strcmp(argv[a], "-s")) seed = (unsigned)atoi(argv[++a]);
        else if (!strcmp(argv[a], "-soft")) soft = SOFTCELLS = atoi(argv[++a]);
        else { fprintf(stderr, "unknown option %s\n", argv[a]); return 2; }
    }
    load(argv[2]); alloc_work();
    if (!strcmp(argv[1], "route")) route_phase(argv[2], iters, seed, resume);
    else if (!strcmp(argv[1], "tune")) tune_phase(argv[2], soft);
    else { fprintf(stderr, "unknown command %s\n", argv[1]); return 2; }
    return 0;
}

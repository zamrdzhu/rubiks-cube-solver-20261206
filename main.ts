// Rubik's Cube solver — Herbert Kociemba's two-phase algorithm, implemented from scratch.
//
// One run answers a whole set of 10 cubes: it reads /input/<id>/cube.txt (a 54-letter
// facelet string, Kociemba order, faces U R F D L B) and writes /output/<id>/solution.txt
// (moves separated by spaces, half-turn metric). Node 22, no installs, no network.
//
// How it works
// -----------
// The cube is a cubie model (corner/edge permutations + orientations), derived below
// from the cube's 3D geometry: every facelet has a 3D position and an outward normal,
// and a face turn is a quarter rotation of its layer. The six basic moves are read off
// that geometry, so nothing here is copied from another solver's tables.
//
// The search is the two-phase algorithm. Phase 1 drives the cube into the subgroup
// G1 = <U, D, R2, F2, L2, B2> (all corners and edges oriented, slice edges in the
// slice); phase 2 solves inside G1. Both phases are iterative-deepening depth-first
// searches (IDA*) guided by admissible pruning tables built at startup:
//   phase 1: (twist, slice) and (flip, slice)
//   phase 2: (URFtoDLF, slice, corner parity) and (URtoDF, slice, corner parity)
// The search keeps the shortest solution it finds inside a fixed node budget, so the
// run is deterministic: it counts search nodes, never the clock. The same search is
// run with three choices of which faces are U/D (the cube re-oriented), and the
// shortest solution over the three wins.
//
// Budget: NODES_PER_AXIS search nodes per cube per orientation. The whole set stays
// far inside the 60 s wall on one CPU because the node count, not the clock, bounds
// the work.
//
// SPDX-License-Identifier: MIT

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ------------------------------------------------------------------ geometry

const FACES = 'URFDLB';

// 3D position of facelet (face, row, col), row-major as seen from outside the cube
// with U up: F at the bottom of U's picture, F at the top of D's.
function faceletPos(face, r, c) {
  if (face === 'U') return [c - 1, 1, 1 - r];
  if (face === 'D') return [c - 1, -1, r - 1];
  if (face === 'F') return [c - 1, 1 - r, -1];
  if (face === 'B') return [1 - c, 1 - r, 1];
  if (face === 'R') return [1, 1 - r, c - 1];
  return [-1, 1 - r, 1 - c]; // L
}
const NORM = { U: [0, 1, 0], D: [0, -1, 0], F: [0, 0, -1], B: [0, 0, 1], R: [1, 0, 0], L: [-1, 0, 0] };

// Quarter rotations, right-hand rule about the +axis: +90 maps y->z, z->-y (about x), etc.
const rotXP = (v) => [v[0], -v[2], v[1]];
const rotXM = (v) => [v[0], v[2], -v[1]];
const rotYP = (v) => [v[2], v[1], -v[0]];
const rotYM = (v) => [-v[2], v[1], v[0]];
const rotZP = (v) => [-v[1], v[0], v[2]];
const rotZM = (v) => [v[1], -v[0], v[2]];

// A face turn, clockwise as seen looking at the face, is +90 degrees about its
// outward normal (a positive rotation about an axis reads clockwise from its tip
// in the view that puts the other faces round it). [rotation, layer test]
const TURNS = {
  U: [rotYP, (p) => p[1] === 1],
  D: [rotYM, (p) => p[1] === -1],
  R: [rotXP, (p) => p[0] === 1],
  L: [rotXM, (p) => p[0] === -1],
  F: [rotZM, (p) => p[2] === -1],
  B: [rotZP, (p) => p[2] === 1],
};

// Every facelet: its 3D position, its outward normal, its index in the string.
const FACELETS = [];
for (let f = 0; f < 6; f++) {
  for (let r = 0; r < 3; r++) {
    for (let c = 0; c < 3; c++) {
      FACELETS.push({ pos: faceletPos(FACES[f], r, c), n: NORM[FACES[f]], idx: 9 * f + 3 * r + c });
    }
  }
}
const faceletKey = (p, n) => p.join(',') + '|' + n.join(',');
const FACELET_BY_KEY = new Map(FACELETS.map((o) => [faceletKey(o.pos, o.n), o.idx]));

// The facelet permutation of one clockwise face turn: perm[dest] = source facelet.
function turnPerm(face) {
  const [rot, inLayer] = TURNS[face];
  const perm = new Array(54);
  for (let j = 0; j < 54; j++) {
    const o = FACELETS[j];
    if (!inLayer(o.pos)) { perm[j] = j; continue; }
    perm[FACELET_BY_KEY.get(faceletKey(rot(o.pos), rot(o.n)))] = j;
  }
  return perm;
}
const applyPerm = (s, perm) => { let out = ''; for (let i = 0; i < 54; i++) out += s[perm[i]]; return out; };

// ------------------------------------------------------------------ cubies

// Corner home positions, in the order URF UFL ULB UBR DFR DLF DBL DRB.
const CORNER_POS = [[1, 1, -1], [-1, 1, -1], [-1, 1, 1], [1, 1, 1], [1, -1, -1], [-1, -1, -1], [-1, -1, 1], [1, -1, 1]];
// Edge home positions, in the order UR UF UL UB DR DF DL DB FR FL BL BR.
const EDGE_POS = [[1, 1, 0], [0, 1, -1], [-1, 1, 0], [0, 1, 1], [1, -1, 0], [0, -1, -1], [-1, -1, 0], [0, -1, 1], [1, 0, -1], [-1, 0, -1], [-1, 0, 1], [1, 0, 1]];

// For a corner position, its three facelets in clockwise order as seen from outside
// the corner: [U/D facelet, then the other two]. The cyclic direction of [Y, Z, X]
// flips with the sign of x*y*z, so corners with a positive product take [Y, X, Z];
// without this the colour cycle of a twisted corner reads backwards and a valid
// cube is rejected. For an edge, [primary facelet, other] where the primary facelet is
// the U/D one for the eight U/D edges and the F/B one for the four slice edges.
function cornerFacelets(pos) {
  const at = (n) => FACELET_BY_KEY.get(faceletKey(pos, n));
  const y = at([0, Math.sign(pos[1]), 0]);
  const z = at([0, 0, Math.sign(pos[2])]);
  const x = at([Math.sign(pos[0]), 0, 0]);
  return Math.sign(pos[0]) * Math.sign(pos[1]) * Math.sign(pos[2]) < 0 ? [y, z, x] : [y, x, z];
}
function edgeFacelets(pos) {
  const at = (n) => FACELET_BY_KEY.get(faceletKey(pos, n));
  if (pos[1] !== 0) return [at([0, Math.sign(pos[1]), 0]), at([Math.sign(pos[0]), 0, Math.sign(pos[2])])];
  return [at([0, 0, Math.sign(pos[2])]), at([Math.sign(pos[0]), 0, 0])];
}
const CORNER_FL = CORNER_POS.map(cornerFacelets);
const EDGE_FL = EDGE_POS.map(edgeFacelets);

// A corner cubie's colours in solved order, read off its home position's facelets
// in the clockwise order above: [primary (U/D), second, third].
const CORNER_COLOURS = CORNER_POS.map((_, i) => CORNER_FL[i].map((fl) => FACES[(fl / 9) | 0]));
// An edge cubie's colours in solved order, read off its home position's facelets:
// [primary colour (U/D, or F/B for a slice edge), other colour].
const EDGE_COLOURS = EDGE_POS.map((_, i) => EDGE_FL[i].map((fl) => FACES[(fl / 9) | 0]));
// Cubie lookup by colour set.
const CORNER_BY_COLOURS = new Map(CORNER_COLOURS.map((t, i) => [[...t].sort().join(''), i]));
const EDGE_BY_COLOURS = new Map(EDGE_COLOURS.map((t, i) => [[...t].sort().join(''), i]));

function solvedCube() {
  return { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
}

/** The cube a 54-letter facelet string names, or null when it names none. */
function fromFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = solvedCube();
  const seenC = new Set();
  for (let i = 0; i < 8; i++) {
    const fl = CORNER_FL[i];
    const cols = [s[fl[0]], s[fl[1]], s[fl[2]]];
    const id = CORNER_BY_COLOURS.get([...cols].sort().join(''));
    if (id === undefined || seenC.has(id)) return null;
    seenC.add(id);
    const primary = CORNER_COLOURS[id][0];
    const co = cols.indexOf(primary);
    if (co < 0) return null;
    // The other two colours must follow in cyclic order.
    if (cols[(co + 1) % 3] !== CORNER_COLOURS[id][1] || cols[(co + 2) % 3] !== CORNER_COLOURS[id][2]) return null;
    c.cp[i] = id;
    c.co[i] = co;
  }
  const seenE = new Set();
  for (let i = 0; i < 12; i++) {
    const fl = EDGE_FL[i];
    const cols = [s[fl[0]], s[fl[1]]];
    const id = EDGE_BY_COLOURS.get([...cols].sort().join(''));
    if (id === undefined || seenE.has(id)) return null;
    seenE.add(id);
    c.ep[i] = id;
    c.eo[i] = cols[0] === EDGE_COLOURS[id][0] ? 0 : 1;
  }
  if (toFacelets(c) !== s) return null;
  return c;
}

/** The 54-letter facelet string of a cubie cube. */
function toFacelets(c) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) {
    const fl = CORNER_FL[i];
    const t = CORNER_COLOURS[c.cp[i]];
    const co = c.co[i];
    for (let k = 0; k < 3; k++) out[fl[(co + k) % 3]] = t[k];
  }
  for (let i = 0; i < 12; i++) {
    const fl = EDGE_FL[i];
    const t = EDGE_COLOURS[c.ep[i]];
    out[fl[0]] = c.eo[i] === 0 ? t[0] : t[1];
    out[fl[1]] = c.eo[i] === 0 ? t[1] : t[0];
  }
  return out.join('');
}

function isSolved(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

// Multiply a cube by a move (both in cubie form): this * move.
function applyMove(c, m) {
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    const from = m.cp[i];
    cp[i] = c.cp[from];
    co[i] = (c.co[from] + m.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    const from = m.ep[i];
    ep[i] = c.ep[from];
    eo[i] = (c.eo[from] + m.eo[i]) % 2;
  }
  c.cp = cp; c.co = co; c.ep = ep; c.eo = eo;
  return c;
}

// The six basic face turns as cubie moves, read off the 3D geometry.
const BASIC = FACES.split('').map((f) => fromFacelets(applyPerm('UUUUUUUUURRRRRRRRRFFFFFFFFFDDDDDDDDDLLLLLLLLLBBBBBBBBB', turnPerm(f))));

// Move numbers: face * 3 + power (0 quarter, 1 half, 2 counter-quarter).
const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];
function applyMoveNumber(c, m) {
  const times = (m % 3) + 1;
  const b = BASIC[(m / 3) | 0];
  for (let k = 0; k < times; k++) applyMove(c, b);
  return c;
}

// ------------------------------------------------------------------ combinatorics

const Cnk = (n, k) => {
  if (!(n >= k) || k < 0) return 0;
  if (k > n / 2) k = n - k;
  let s = 1;
  for (let i = n, j = 1; i !== n - k; i--, j++) { s *= i; s /= j; }
  return s;
};
const fact = (n) => { let r = 1; for (let i = 2; i <= n; i++) r *= i; return r; };

// Index of a subset permutation: which positions the tracked cubies occupy (the
// combinadic, sum of C(position, rank)) times k!, plus their order (Lehmer code).
function subsetIndex(perm, tracked) {
  const k = tracked.length;
  const inSet = new Set(tracked);
  const positions = [];
  const order = [];
  for (let p = 0; p < perm.length; p++) {
    if (inSet.has(perm[p])) { positions.push(p); order.push(perm[p]); }
  }
  let comb = 0;
  for (let i = 0; i < k; i++) comb += Cnk(positions[i], i + 1);
  let pi = 0;
  const avail = [...tracked];
  for (let i = 0; i < k; i++) {
    const idx = avail.indexOf(order[i]);
    pi = pi * (k - i) + idx;
    avail.splice(idx, 1);
  }
  return comb * fact(k) + pi;
}

// Inverse of subsetIndex: writes the permutation into `perm` (untracked cubies fill
// the remaining positions in increasing order, which leaves a valid cube).
function subsetSet(perm, tracked, index) {
  const k = tracked.length;
  const n = perm.length;
  const fk = fact(k);
  let comb = (index / fk) | 0;
  let pi = index % fk;
  const pos = new Array(k);
  let rem = comb;
  for (let i = k - 1; i >= 0; i--) {
    let p = i;
    while (Cnk(p + 1, i + 1) <= rem) p++;
    pos[i] = p;
    rem -= Cnk(p, i + 1);
  }
  const avail = [...tracked];
  const order = new Array(k);
  for (let i = 0; i < k; i++) {
    const f = fact(k - 1 - i);
    const idx = (pi / f) | 0;
    pi %= f;
    order[i] = avail[idx];
    avail.splice(idx, 1);
  }
  const used = new Set(pos);
  const untracked = [];
  for (let id = 0; id < n; id++) if (!tracked.includes(id)) untracked.push(id);
  let u = 0;
  for (let p = 0; p < n; p++) {
    if (!used.has(p)) perm[p] = untracked[u++];
  }
  for (let i = 0; i < k; i++) perm[pos[i]] = order[i];
  return perm;
}

// ------------------------------------------------------------------ coordinates

const twistOf = (c) => { let v = 0; for (let i = 0; i < 7; i++) v = 3 * v + c.co[i]; return v; };
const setTwist = (c, v) => {
  let s = 0;
  for (let i = 6; i >= 0; i--) { c.co[i] = v % 3; s += c.co[i]; v = (v / 3) | 0; }
  c.co[7] = (3 - (s % 3)) % 3;
};
const flipOf = (c) => { let v = 0; for (let i = 0; i < 11; i++) v = 2 * v + c.eo[i]; return v; };
const setFlip = (c, v) => {
  let s = 0;
  for (let i = 10; i >= 0; i--) { c.eo[i] = v % 2; s += c.eo[i]; v = (v / 2) | 0; }
  c.eo[11] = (2 - (s % 2)) % 2;
};
// The four slice edges (FR FL BL BR) among the twelve edge positions: 495 * 24.
const frtobrOf = (c) => subsetIndex(c.ep, [8, 9, 10, 11]);
const setFRtoBR = (c, v) => subsetSet(c.ep, [8, 9, 10, 11], v);
// The six URF..DLF corners among the eight corner positions: 28 * 720.
const urftodlfOf = (c) => subsetIndex(c.cp, [0, 1, 2, 3, 4, 5]);
const setURFtoDLF = (c, v) => subsetSet(c.cp, [0, 1, 2, 3, 4, 5], v);
// The six UR..DF edges among the eight non-slice edge positions: 28 * 720. This
// coordinate is only defined inside G1 (outside it some of the six sit in the
// slice), so its move table is built over phase-2 moves only, from G1 states.
const nonslice = (c) => [c.ep[0], c.ep[1], c.ep[2], c.ep[3], c.ep[4], c.ep[5], c.ep[6], c.ep[7]];
const urtodfOf = (c) => subsetIndex(nonslice(c), [0, 1, 2, 3, 4, 5]);
const setURtoDF = (c, v) => {
  const a = nonslice(c);
  subsetSet(a, [0, 1, 2, 3, 4, 5], v);
  for (let i = 0; i < 8; i++) c.ep[i] = a[i];
};
// The three UR, UF, UL edges among the twelve edge positions: 220 * 6. Together
// with UBtoDF these carry the same six edges, and both are defined everywhere, so
// phase 1 tracks these two and merges them into URtoDF at the G1 boundary.
const urtoulOf = (c) => subsetIndex(c.ep, [0, 1, 2]);
const setURtoUL = (c, v) => subsetSet(c.ep, [0, 1, 2], v);
const ubtodfOf = (c) => subsetIndex(c.ep, [3, 4, 5]);
const setUBtoDF = (c, v) => subsetSet(c.ep, [3, 4, 5], v);
const parityOf = (c) => {
  let s = 0;
  for (let i = 7; i >= 1; i--) for (let j = i - 1; j >= 0; j--) if (c.cp[j] > c.cp[i]) s++;
  return s % 2;
};

// ------------------------------------------------------------------ tables

const N_TWIST = 2187;
const N_FLIP = 2048;
const N_FRTOBR = 11880;
const N_SLICE = 495;
const N_SLICE2 = 24;
const N_URFTODLF = 20160;
const N_URTODF = 20160;
const N_URTOUL = 1320;
const N_UBTODF = 1320;

// Move table for one coordinate: table[value * 18 + move] = value after the move.
// `moves` lists the moves to record (all 18 by default); a coordinate that is only
// defined inside G1 passes phase 2's moves, and the other columns stay zero.
function buildMoveTable(size, get, set, moves = null) {
  const tab = new Int32Array(size * 18);
  const wanted = new Uint8Array(18).fill(1);
  if (moves) {
    wanted.fill(0);
    for (const m of moves) wanted[m] = 1;
  }
  for (let i = 0; i < size; i++) {
    const c = solvedCube();
    set(c, i);
    for (let f = 0; f < 6; f++) {
      for (let k = 0; k < 3; k++) {
        applyMove(c, BASIC[f]);
        if (wanted[f * 3 + k]) tab[i * 18 + f * 3 + k] = get(c);
      }
      applyMove(c, BASIC[f]); // fourth turn restores the set state
    }
  }
  return tab;
}

// Breadth-first pruning table: tab[state] = distance from the solved state.
// `start` is the solved state's index (0 for most coordinates, but a solved cube's
// slice coordinate is G1_SLICE, not 0, so phase 1's tables start there).
function buildPruning(size, moves, next, start = 0) {
  const tab = new Uint8Array(size).fill(255);
  tab[start] = 0;
  const q = new Int32Array(size);
  let qh = 0;
  let qt = 0;
  q[qt++] = start;
  while (qh < qt) {
    const i = q[qh++];
    const d = tab[i] + 1;
    for (let a = 0; a < moves.length; a++) {
      const j = next(i, moves[a]);
      if (tab[j] === 255) { tab[j] = d; q[qt++] = j; }
    }
  }
  return tab;
}

let T = null;
function initTables() {
  if (T) return T;
  const twist = buildMoveTable(N_TWIST, twistOf, setTwist);
  const flip = buildMoveTable(N_FLIP, flipOf, setFlip);
  const frtobr = buildMoveTable(N_FRTOBR, frtobrOf, setFRtoBR);
  const urftodlf = buildMoveTable(N_URFTODLF, urftodlfOf, setURFtoDLF);
  const urtoul = buildMoveTable(N_URTOUL, urtoulOf, setURtoUL);
  const ubtodf = buildMoveTable(N_UBTODF, ubtodfOf, setUBtoDF);
  // Phase 2's moves, needed below for the URtoDF table.
  const moves2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
  const urtodf = buildMoveTable(N_URTODF, urtodfOf, setURtoDF, moves2);
  // The slice an FRtoBR coordinate lands in after a move depends only on the slice,
  // so precompute the slice transition once (sub-permutation 0 as representative).
  const sliceTrans = new Int32Array(N_SLICE * 18);
  for (let s = 0; s < N_SLICE; s++) {
    for (let m = 0; m < 18; m++) sliceTrans[s * 18 + m] = (frtobr[s * 24 * 18 + m] / N_SLICE2) | 0;
  }
  // Inside G1 the slice edges sit in the slice positions, whose combination index
  // is 494 (positions 8, 9, 10, 11); the sub-permutation (0..23) then transitions
  // on its own under phase-2 moves, so precompute it from that representative.
  const G1_SLICE = Cnk(8, 1) + Cnk(9, 2) + Cnk(10, 3) + Cnk(11, 4); // 494
  const subTrans = new Int32Array(N_SLICE2 * 18);
  for (let s = 0; s < N_SLICE2; s++) {
    for (let m = 0; m < 18; m++) subTrans[s * 18 + m] = frtobr[(G1_SLICE * N_SLICE2 + s) * 18 + m] - G1_SLICE * N_SLICE2;
  }
  const all18 = Array.from({ length: 18 }, (_, m) => m);
  // A quarter turn flips corner parity, a half turn does not.
  const parityAfter = (par, m) => par ^ (m % 3 === 1 ? 0 : 1);
  const sliceTwist = buildPruning(N_SLICE * N_TWIST, all18, (i, m) => {
    const slice = i % N_SLICE;
    const tw = (i / N_SLICE) | 0;
    return twist[tw * 18 + m] * N_SLICE + sliceTrans[slice * 18 + m];
  }, G1_SLICE);
  const sliceFlip = buildPruning(N_SLICE * N_FLIP, all18, (i, m) => {
    const slice = i % N_SLICE;
    const fl = (i / N_SLICE) | 0;
    return flip[fl * 18 + m] * N_SLICE + sliceTrans[slice * 18 + m];
  }, G1_SLICE);
  const sliceUrfParity = buildPruning(N_SLICE2 * N_URFTODLF * 2, moves2, (i, m) => {
    const par = i % 2;
    const sub = ((i / 2) | 0) % N_SLICE2;
    const urf = (i / 2 / N_SLICE2) | 0;
    return (urftodlf[urf * 18 + m] * N_SLICE2 + subTrans[sub * 18 + m]) * 2 + parityAfter(par, m);
  });
  const sliceUrtdfParity = buildPruning(N_SLICE2 * N_URTODF * 2, moves2, (i, m) => {
    const par = i % 2;
    const sub = ((i / 2) | 0) % N_SLICE2;
    const ud = (i / 2 / N_SLICE2) | 0;
    return (urtodf[ud * 18 + m] * N_SLICE2 + subTrans[sub * 18 + m]) * 2 + parityAfter(par, m);
  });
  T = { twist, flip, frtobr, urftodlf, urtodf, urtoul, ubtodf, subTrans, sliceTwist, sliceFlip, sliceUrfParity, sliceUrtdfParity, moves2 };
  return T;
}

// ------------------------------------------------------------------ search

// Phase 2's moves, and the moves allowed after a move of a given face (no face twice
// running; opposite faces only in the order U D, R L, F B).
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;
const NEXT1 = Array.from({ length: 7 }, (_, last) => {
  const out = [];
  for (let face = 0; face < 6; face++) {
    if (last === 6 || (face !== last && face !== last - 3)) {
      for (let p = 0; p < 3; p++) out.push(face * 3 + p);
    }
  }
  return Int8Array.from(out);
});
const NEXT2 = Array.from({ length: 7 }, (_, last) =>
  Int8Array.from(MOVES2.filter((m) => last === 6 || (((m / 3) | 0) !== last && ((m / 3) | 0) !== last - 3))),
);

/**
 * The URtoDF coordinate of a G1 cube from the two halves phase 1 tracks: URtoUL
 * (edges UR, UF, UL) and UBtoDF (edges UB, DR, DF). The six edges sit in the eight
 * non-slice slots, so the two halves rebuild the same eight-slot array the direct
 * coordinate reads.
 */
function mergeURtoDF(urtoul, ubtodf) {
  const a = new Array(12);
  subsetSet(a, [0, 1, 2], urtoul);
  const b = new Array(12);
  subsetSet(b, [3, 4, 5], ubtodf);
  const e8 = new Array(8);
  const rest = [6, 7]; // DL, DB fill the two non-slice slots the six leave empty
  let r = 0;
  for (let p = 0; p < 8; p++) {
    if (a[p] < 3) e8[p] = a[p];
    else if (b[p] >= 3 && b[p] < 6) e8[p] = b[p];
    else e8[p] = rest[r++];
  }
  return subsetIndex(e8, [0, 1, 2, 3, 4, 5]);
}

/**
 * The shortest solution of `cube` found within `budget` search nodes (or the first
 * one, when `first` is set). Returns an array of move numbers, or null.
 */
function solveCube(cube, budget, first = false) {
  const t = initTables();
  const flip0 = flipOf(cube);
  const twist0 = twistOf(cube);
  const frtobr0 = frtobrOf(cube);
  const urftodlf0 = urftodlfOf(cube);
  const urtoul0 = urtoulOf(cube);
  const ubtodf0 = ubtodfOf(cube);
  const parity0 = parityOf(cube);
  const path = new Int8Array(64);
  let best = null;
  let bestLen = 23; // one past the longest answer we will accept
  let spent = 0;
  let stop = false;

  const dist1 = (fl, tw, sl) => Math.max(t.sliceFlip[fl * N_SLICE + sl], t.sliceTwist[tw * N_SLICE + sl]);
  const dist2 = (ud, urf, sub, par) =>
    Math.max(t.sliceUrtdfParity[(ud * N_SLICE2 + sub) * 2 + par], t.sliceUrfParity[(urf * N_SLICE2 + sub) * 2 + par]);

  function phase2(depth, togo, ud, urf, sub, par, last) {
    if (++spent > budget) { stop = true; return false; }
    if (togo === 0) return ud === 0 && urf === 0 && sub === 0 && par === 0;
    if (dist2(ud, urf, sub, par) > togo) return false;
    const next = NEXT2[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      if (phase2(depth + 1, togo - 1, t.urtodf[ud * 18 + m], t.urftodlf[urf * 18 + m], t.subTrans[sub * 18 + m], par ^ (m % 3 === 1 ? 0 : 1), (m / 3) | 0)) return true;
      if (stop) return false;
    }
    return false;
  }

  function startPhase2(d1, urf, fr, par, ud, last) {
    const sub = fr % N_SLICE2;
    const d2min = dist2(ud, urf, sub, par);
    for (let d2 = d2min; d1 + d2 < bestLen; d2++) {
      if (phase2(d1, d2, ud, urf, sub, par, last)) {
        best = Array.from(path.subarray(0, d1 + d2));
        bestLen = d1 + d2;
        if (first) stop = true;
        return;
      }
      if (stop) return;
    }
  }

  function phase1(depth, togo, fl, tw, fr, urf, ul, ub, par, last) {
    if (++spent > budget) { stop = true; return; }
    if (togo === 0) {
      if (dist1(fl, tw, (fr / N_SLICE2) | 0) === 0 && (depth === 0 || !IN_MOVES2[path[depth - 1]])) {
        startPhase2(depth, urf, fr, par, mergeURtoDF(ul, ub), last);
      }
      return;
    }
    if (dist1(fl, tw, (fr / N_SLICE2) | 0) > togo) return;
    const next = NEXT1[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      phase1(depth + 1, togo - 1, t.flip[fl * 18 + m], t.twist[tw * 18 + m], t.frtobr[fr * 18 + m], t.urftodlf[urf * 18 + m], t.urtoul[ul * 18 + m], t.ubtodf[ub * 18 + m], par ^ (m % 3 === 1 ? 0 : 1), (m / 3) | 0);
      if (stop) return;
    }
  }

  for (let d1 = 0; d1 < bestLen && !stop; d1++) {
    phase1(0, d1, flip0, twist0, frtobr0, urftodlf0, urtoul0, ubtodf0, parity0, 6);
  }
  return best;
}

// ------------------------------------------------------------------ re-orientation

// Quarter rotations about the +x / +z axes (see geometry above).
function wholeCubeRotation(axis) {
  return axis === 'x' ? rotXP : rotZP;
}
function wholeCubeRotationInverse(axis) {
  return axis === 'x' ? rotXM : rotZM;
}

// Re-orient the cube by a whole-cube rotation: facelets move AND colours rename
// (the centres move with the faces, so the colour that was F becomes U, and so on).
// Returns the new facelet string and the inverse colour map (new face -> old face)
// for mapping solution moves back.
function relabel(str, axis) {
  const rot = wholeCubeRotation(axis);
  const invRot = wholeCubeRotationInverse(axis);
  const rename = {};
  for (const f of FACES) {
    const nn = rot(NORM[f]);
    rename[f] = Object.keys(NORM).find((k) => NORM[k].join() === nn.join());
  }
  const inv = {};
  for (const k of Object.keys(rename)) inv[rename[k]] = k;
  let out = '';
  for (let i = 0; i < 54; i++) {
    const o = FACELETS[i];
    const j = FACELET_BY_KEY.get(faceletKey(invRot(o.pos), invRot(o.n)));
    out += rename[str[j]];
  }
  return { str: out, inv };
}

// ------------------------------------------------------------------ driver

const NODES_PER_AXIS = 7000000;
// The three choices of U/D axis: as given, old F/B as U/D, old R/L as U/D.
const AXES = [null, 'x', 'z'];

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

initTables();
for (const id of readdirSync(I).sort()) {
  const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
  let bestMoves = null;
  let bestLen = Infinity;
  for (const axis of AXES) {
    let str = facelets;
    let inv = null;
    if (axis) {
      const r = relabel(facelets, axis);
      str = r.str;
      inv = r.inv;
    }
    const cube = fromFacelets(str);
    if (cube === null) throw new Error(`${id}/cube.txt names no cube`);
    let moves = solveCube(cube, NODES_PER_AXIS);
    if (moves === null) moves = solveCube(cube, 50000000, true); // fallback: first solution, bounded
    if (moves !== null) {
      const back = inv ? moves.map((m) => FACES.indexOf(inv[FACES[(m / 3) | 0]]) * 3 + (m % 3)) : moves;
      if (back.length < bestLen) { bestLen = back.length; bestMoves = back; }
    }
  }
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), (bestMoves ?? []).map(moveName).join(' ') + '\n');
}

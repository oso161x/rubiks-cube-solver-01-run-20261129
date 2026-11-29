// Rubik's Cube solver — my own implementation of Kociemba's two-phase algorithm.
//
// One program answers a set of 10 scrambled cubes in a single run:
//   node main.ts            (reads /input/<id>/cube.txt, writes /output/<id>/solution.txt)
//   MAKEFUN_INPUT_DIR / MAKEFUN_OUTPUT_DIR override the two directories (local runs).
//
// How it works (all derived here from first principles, no copied solver code):
//  1. The six face turns are derived from a 3D coordinate model of the 54 facelets:
//     each facelet has a position and an outward normal; a clockwise turn rotates
//     its layer -90 degrees about the face normal. Applying that permutation to a
//     solved cube yields each turn as a cubie permutation + orientation change.
//  2. The cube is tracked in six coordinates (Kociemba's): corner twist (2187),
//     edge flip (2048), middle-slice positions (495), corner permutation (40320),
//     UD-edge permutation (40320), middle-edge permutation (24). Move tables for
//     all 18 moves are computed from the cubie moves at startup.
//  3. Five pruning tables are built by breadth-first search at startup:
//     flip x slice, twist x slice and flip x twist (phase 1), corner-perm
//     x mid-edge and edge-perm x mid-edge (phase 2). Each is an admissible
//     distance lower bound; phase 1 takes the max of its three.
//  4. Search is iterative-deepening A* (IDA*): phase 1 reduces the cube to the
//     subgroup G1 (all corners/edges oriented, middle edges in the middle layer),
//     phase 2 finishes inside G1 with half-turns only on R/L/F/B. Every budget
//     is a count of search nodes, never the wall clock, so two runs of the same
//     set write byte-identical output. A first solution (<= 22 moves) is found
//     quickly, then the remaining node budget is spent trying shorter targets.
//
// No dependencies, no network, no clock reads, no randomness. Deterministic.

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------------------
// 1. Facelet geometry -> the six basic face turns as cubie moves
// ---------------------------------------------------------------------------

// Faces in Kociemba order: U R F D L B. A facelet index is face*9 + row*3 + col,
// rows/cols as the face is seen from outside with U up (F at the bottom of U's
// picture, F at the top of D's).
const FACE_OF = 'URFDLB';

// 3D position [x, y, z] of facelet (face, row, col), each coordinate in {-1, 0, 1}.
function faceletPos(face, row, col) {
  switch (face) {
    case 0: return [col - 1, 1, row - 1];       // U: row 0 is the B side
    case 1: return [1, 1 - row, 1 - col];       // R: col 0 is the F side
    case 2: return [col - 1, 1 - row, 1];      // F
    case 3: return [col - 1, -1, 1 - row];      // D: row 0 is the F side
    case 4: return [-1, 1 - row, col - 1];      // L: col 0 is the B side
    case 5: return [1 - col, 1 - row, -1];      // B: col 0 is the R side
    default: throw new Error('bad face');
  }
}
// Outward normal of a facelet on `face`.
function faceNormal(face) {
  return [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]][face];
}

// Rotate vector v by -90 degrees about axis a (a unit vector along +-x/y/z):
// clockwise as seen from the tip of a. With (a, b, c) right-handed, b -> -c, c -> b.
function rotMinus90(v, a) {
  const ax = Math.abs(a[0]), ay = Math.abs(a[1]), az = Math.abs(a[2]);
  // pick b: a unit vector perpendicular to a; c = a x b.
  let b;
  if (ax === 1) b = [0, 1, 0]; else if (ay === 1) b = [0, 0, 1]; else b = [1, 0, 0];
  const c = [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const dotB = v[0] * b[0] + v[1] * b[1] + v[2] * b[2];
  const dotC = v[0] * c[0] + v[1] * c[1] + v[2] * c[2];
  const dotA = v[0] * a[0] + v[1] * a[1] + v[2] * a[2];
  // v = dotA*a + dotB*b + dotC*c  ->  dotA*a - dotB*c + dotC*b
  return [
    dotA * a[0] - dotB * c[0] + dotC * b[0],
    dotA * a[1] - dotB * c[1] + dotC * b[1],
    dotA * a[2] - dotB * c[2] + dotC * b[2],
  ];
}

// Index of the facelet at position p with normal n (p, n arrays of -1/0/1).
const posIndex = new Map();
for (let f = 0; f < 6; f++) {
  for (let r = 0; r < 3; r++) {
    for (let c = 0; c < 3; c++) {
      posIndex.set(faceletPos(f, r, c).join(',') + '|' + faceNormal(f).join(','), f * 9 + r * 3 + c);
    }
  }
}

// perm[f][i] = where the sticker at facelet i goes under a clockwise turn of face f.
function faceletPerm(face) {
  const n = faceNormal(face);
  const perm = new Array(54);
  for (let i = 0; i < 54; i++) {
    const f = Math.floor(i / 9), rc = i % 9, r = Math.floor(rc / 3), c = rc % 3;
    const p = faceletPos(f, r, c);
    const layer = p[0] * n[0] + p[1] * n[1] + p[2] * n[2];
    if (layer === 1) {
      const p2 = rotMinus90(p, n);
      const n2 = rotMinus90(faceNormal(f), n);
      perm[i] = posIndex.get(p2.join(',') + '|' + n2.join(','));
    } else {
      perm[i] = i;
    }
  }
  return perm;
}

// Corner slots URF UFL ULB UBR DFR DLF DBL DRB, each as [U/D facelet, ...].
// (facelet numbers 1..9 per face, row-major as in the net diagram.)
const fl = (face, n) => FACE_OF.indexOf(face) * 9 + n - 1;
const CORNER_FACELET = [
  [fl('U', 9), fl('R', 1), fl('F', 3)], [fl('U', 7), fl('F', 1), fl('L', 3)],
  [fl('U', 1), fl('L', 1), fl('B', 3)], [fl('U', 3), fl('B', 1), fl('R', 3)],
  [fl('D', 3), fl('F', 9), fl('R', 7)], [fl('D', 1), fl('L', 9), fl('F', 7)],
  [fl('D', 7), fl('B', 9), fl('L', 7)], [fl('D', 9), fl('R', 9), fl('B', 7)],
];
const EDGE_FACELET = [
  [fl('U', 6), fl('R', 2)], [fl('U', 8), fl('F', 2)], [fl('U', 4), fl('L', 2)],
  [fl('U', 2), fl('B', 2)], [fl('D', 6), fl('R', 8)], [fl('D', 2), fl('F', 8)],
  [fl('D', 4), fl('L', 8)], [fl('D', 8), fl('B', 8)], [fl('F', 6), fl('R', 4)],
  [fl('F', 4), fl('L', 6)], [fl('B', 6), fl('L', 4)], [fl('B', 4), fl('R', 6)],
];

// Cubie identity from its colours: a corner's three face-colours, an edge's two.
// Orientation: index of the U/D colour in a corner triple; for an edge, 0 when
// the U/D colour (slots 0..7) or F/B colour (slots 8..11) sits on the slot's
// first facelet.
function cornerFromColours(cols) {
  const key = [...cols].sort((a, b) => a - b).join('');
  const map = { '012': 0, '024': 1, '045': 2, '015': 3, '123': 4, '234': 5, '345': 6, '135': 7 };
  // colours use face numbers: U=0,R=1,F=2,D=3,L=4,B=5.
  const id = map[key];
  if (id === undefined) throw new Error('bad corner colours ' + key);
  return id;
}
function edgeFromColours(cols) {
  const key = [...cols].sort((a, b) => a - b).join('');
  const map = {
    '01': 0, '02': 1, '04': 2, '05': 3, '13': 4, '23': 5, '34': 6, '35': 7,
    '12': 8, '24': 9, '45': 10, '15': 11,
  };
  const id = map[key];
  if (id === undefined) throw new Error('bad edge colours ' + key);
  return id;
}

// Derive a basic turn's cubie move by applying its facelet permutation to a
// solved cube and reading off where each cubie went.
function cubieMoveOf(face) {
  const perm = faceletPerm(face);
  // solved colours: facelet i has colour of its own face.
  const after = new Array(54);
  for (let i = 0; i < 54; i++) after[perm[i]] = Math.floor(i / 9);
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let s = 0; s < 8; s++) {
    const t = CORNER_FACELET[s];
    const cols = [after[t[0]], after[t[1]], after[t[2]]];
    cp[s] = cornerFromColours(cols);
    const ud = cols.indexOf(0) >= 0 ? 0 : 3;
    co[s] = cols.indexOf(ud);
  }
  for (let s = 0; s < 12; s++) {
    const t = EDGE_FACELET[s];
    const cols = [after[t[0]], after[t[1]]];
    const id = edgeFromColours(cols);
    ep[s] = id;
    // Orientation: the cubie's own reference colour — U/D for a UD edge,
    // F/B for a middle edge — sits on the slot's first facelet (its U/D
    // facelet for slots 0..7, its F/B facelet for slots 8..11).
    const ref = id < 8 ? (cols[0] === 0 || cols[0] === 3 ? cols[0] : cols[1])
                       : (cols[0] === 2 || cols[0] === 5 ? cols[0] : cols[1]);
    eo[s] = cols[0] === ref ? 0 : 1;
  }
  return { cp, co, ep, eo };
}

// Compose cubie moves: apply a, then b. (new[i] takes the cubie b says, from a.)
function compose(a, b) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    cp[i] = a.cp[b.cp[i]];
    co[i] = (a.co[b.cp[i]] + b.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    ep[i] = a.ep[b.ep[i]];
    eo[i] = (a.eo[b.ep[i]] + b.eo[i]) % 2;
  }
  return { cp, co, ep, eo };
}

const BASIC = [];
for (let f = 0; f < 6; f++) {
  const m1 = cubieMoveOf(f);
  const m2 = compose(m1, m1);
  const m3 = compose(m2, m1);
  BASIC.push(m1, m2, m3);
}
// 18 moves in order U U2 U' R R2 R' F F2 F' D D2 D' L L2 L' B B2 B'.
const MOVE_NAME = ['U', 'U2', "U'", 'R', 'R2', "R'", 'F', 'F2', "F'", 'D', 'D2', "D'", 'L', 'L2', "L'", 'B', 'B2', "B'"];
const MOVE_FACE = BASIC.map((_, i) => Math.floor(i / 3));
// Phase-2 moves (inside G1): U U2 U' D D2 D' R2 L2 F2 B2.
const P2_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];

// ---------------------------------------------------------------------------
// 2. Coordinates and their move tables
// ---------------------------------------------------------------------------

const POW3 = [1, 3, 9, 27, 81, 243, 729];
const POW2 = [1, 2, 4, 8, 16, 32, 64, 128, 256, 512, 1024];
const Cnk = (() => {
  const t = Array.from({ length: 13 }, () => new Array(13).fill(0));
  for (let n = 0; n <= 12; n++) { t[n][0] = t[n][n] = 1; for (let k = 1; k < n; k++) t[n][k] = t[n - 1][k - 1] + t[n - 1][k]; }
  return t;
})();

function twistOf(co) {
  let v = 0;
  for (let i = 0; i < 7; i++) v += co[i] * POW3[6 - i];
  return v;
}
function twistToCo(v) {
  const co = new Array(8).fill(0);
  let s = 0;
  for (let i = 0; i < 7; i++) { co[i] = Math.floor(v / POW3[6 - i]) % 3; s += co[i]; }
  co[7] = (3 - (s % 3)) % 3;
  return co;
}
function flipOf(eo) {
  let v = 0;
  for (let i = 0; i < 11; i++) v += eo[i] * POW2[10 - i];
  return v;
}
function flipToEo(v) {
  const eo = new Array(12).fill(0);
  let s = 0;
  for (let i = 0; i < 11; i++) { eo[i] = Math.floor(v / POW2[10 - i]) % 2; s += eo[i]; }
  eo[11] = s % 2;
  return eo;
}
// Rank of the 4 middle-edge positions (edges 8..11) among the 12 slots, colex
// on the mirrored positions, so the solved cube (middle edges in slots 8..11)
// has coordinate 0 — the phase-1 goal state.
function sliceOf(ep) {
  const pos = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) pos.push(i);
  const r = [11 - pos[3], 11 - pos[2], 11 - pos[1], 11 - pos[0]];
  return Cnk[r[0]][1] + Cnk[r[1]][2] + Cnk[r[2]][3] + Cnk[r[3]][4];
}
function sliceToPos(v) {
  const r = [];
  let k = 4, rest = v;
  for (let n = 11; n >= 0 && k > 0; n--) {
    if (rest >= Cnk[n][k]) { r.push(n); rest -= Cnk[n][k]; k--; }
  }
  r.reverse();
  return [11 - r[3], 11 - r[2], 11 - r[1], 11 - r[0]];
}
function permIndex(p) {
  let v = 0;
  const n = p.length;
  for (let i = 0; i < n; i++) {
    let c = 0;
    for (let j = i + 1; j < n; j++) if (p[j] < p[i]) c++;
    v = v * (n - i) + c;
  }
  return v;
}
function permFromIndex(v, n) {
  const p = new Array(n);
  const avail = Array.from({ length: n }, (_, i) => i);
  for (let i = 0; i < n; i++) {
    const f = factorial(n - 1 - i);
    const k = Math.floor(v / f);
    v %= f;
    p[i] = avail.splice(k, 1)[0];
  }
  return p;
}
function factorial(n) { let f = 1; for (let i = 2; i <= n; i++) f *= i; return f; }

// Apply a cubie move to a corner permutation / edge permutation array.
function applyCp(cp, m) {
  const out = new Array(8);
  for (let i = 0; i < 8; i++) out[i] = cp[m.cp[i]];
  return out;
}
function applyCo(co, m) {
  const out = new Array(8);
  for (let i = 0; i < 8; i++) out[i] = (co[m.cp[i]] + m.co[i]) % 3;
  return out;
}
function applyEo(eo, m) {
  const out = new Array(12);
  for (let i = 0; i < 12; i++) out[i] = (eo[m.ep[i]] + m.eo[i]) % 2;
  return out;
}
function applyEp(ep, m) {
  const out = new Array(12);
  for (let i = 0; i < 12; i++) out[i] = ep[m.ep[i]];
  return out;
}

// Move tables, built once at startup.
const TWIST_MOVE = new Uint16Array(2187 * 18);
const FLIP_MOVE = new Uint16Array(2048 * 18);
const SLICE_MOVE = new Uint16Array(495 * 18);
const CPERM_MOVE = new Uint16Array(40320 * 18);
const EPERM_MOVE = new Uint16Array(40320 * 18);
const MPERM_MOVE = new Uint8Array(24 * 18);
function buildMoveTables() {
  for (let v = 0; v < 2187; v++) {
    const co = twistToCo(v);
    for (let m = 0; m < 18; m++) TWIST_MOVE[v * 18 + m] = twistOf(applyCo(co, BASIC[m]));
  }
  for (let v = 0; v < 2048; v++) {
    const eo = flipToEo(v);
    for (let m = 0; m < 18; m++) FLIP_MOVE[v * 18 + m] = flipOf(applyEo(eo, BASIC[m]));
  }
  for (let v = 0; v < 495; v++) {
    const pos = sliceToPos(v);
    const ep = new Array(12);
    // put middle edges at `pos`, other edges in order in the remaining slots
    let mid = 8, ud = 0;
    for (let i = 0; i < 12; i++) ep[i] = pos.includes(i) ? mid++ : ud++;
    for (let m = 0; m < 18; m++) SLICE_MOVE[v * 18 + m] = sliceOf(applyEp(ep, BASIC[m]));
  }
  for (let v = 0; v < 40320; v++) {
    const cp = permFromIndex(v, 8);
    const co0 = [0, 0, 0, 0, 0, 0, 0, 0];
    for (let m = 0; m < 18; m++) {
      const m1 = BASIC[m];
      const nc = new Array(8);
      for (let i = 0; i < 8; i++) nc[i] = cp[m1.cp[i]];
      CPERM_MOVE[v * 18 + m] = permIndex(nc);
    }
    void co0;
  }
  for (let v = 0; v < 40320; v++) {
    const ep8 = permFromIndex(v, 8);
    const ep = [...ep8, 8, 9, 10, 11];
    for (let m = 0; m < 18; m++) {
      const ne = applyEp(ep, BASIC[m]);
      EPERM_MOVE[v * 18 + m] = permIndex(ne.slice(0, 8));
    }
  }
  for (let v = 0; v < 24; v++) {
    const mp = permFromIndex(v, 4).map((x) => x + 8);
    const ep = [0, 1, 2, 3, 4, 5, 6, 7, ...mp];
    for (let m = 0; m < 18; m++) {
      const ne = applyEp(ep, BASIC[m]);
      MPERM_MOVE[v * 18 + m] = permIndex(ne.slice(8).map((x) => x - 8));
    }
  }
}

// ---------------------------------------------------------------------------
// 3. Pruning tables (breadth-first search at startup)
// ---------------------------------------------------------------------------

const ALL_MOVES = [...Array(18).keys()];

// Breadth-first search over a pair of coordinates (sizeA x sizeB): the
// distance from the solved pair (0, 0) under `moves`, using the two move
// tables. The division decoding a state happens once per state, not per move.
function bfsPair(sizeA, sizeB, moveA, moveB, moves) {
  const size = sizeA * sizeB;
  const table = new Int8Array(size).fill(-1);
  table[0] = 0;
  let frontier = [0];
  let depth = 0;
  while (frontier.length > 0) {
    depth++;
    const next = [];
    for (let i = 0; i < frontier.length; i++) {
      const s = frontier[i];
      const a = Math.floor(s / sizeB), b = s % sizeB;
      const ab = a * 18, bb = b * 18;
      for (let k = 0; k < moves.length; k++) {
        const m = moves[k];
        const t = moveA[ab + m] * sizeB + moveB[bb + m];
        if (table[t] < 0) { table[t] = depth; next.push(t); }
      }
    }
    frontier = next;
  }
  return table;
}

let FLIP_SLICE, TWIST_SLICE, FLIP_TWIST, CPERM_MID, EPERM_MID;
function buildPruneTables() {
  // Phase 1: flip x slice (2048*495), twist x slice (2187*495) and
  // flip x twist (2048*2187), all 18 moves. The three together bound the
  // phase-1 distance from three sides at once.
  FLIP_SLICE = bfsPair(2048, 495, FLIP_MOVE, SLICE_MOVE, ALL_MOVES);
  TWIST_SLICE = bfsPair(2187, 495, TWIST_MOVE, SLICE_MOVE, ALL_MOVES);
  FLIP_TWIST = bfsPair(2048, 2187, FLIP_MOVE, TWIST_MOVE, ALL_MOVES);
  // Phase 2: corner-perm x mid-edge and edge-perm x mid-edge, phase-2 moves.
  CPERM_MID = bfsPair(40320, 24, CPERM_MOVE, MPERM_MOVE, P2_MOVES);
  EPERM_MID = bfsPair(40320, 24, EPERM_MOVE, MPERM_MOVE, P2_MOVES);
}

// ---------------------------------------------------------------------------
// 4. Search: two-phase IDA* with node-count budgets
//
// Outer loop: phase-1 depth d1 grows from 0; at every phase-1 endpoint (cube
// in G1) phase 2 is tried with increasing depth while the total stays below
// the best solution found so far. The loop ends when d1 reaches the best
// length (then the best is proven optimal) or the node budget runs out.
// Phase 1 tracks only three integer coordinates (twist, flip, slice); the
// phase-2 coordinates are recovered at an endpoint by replaying the phase-1
// path from the initial cubie state, so the hot loops allocate nothing.
// Every budget is a count of search nodes, never the wall clock.
// ---------------------------------------------------------------------------

// Shared deterministic budget: counts search nodes; never the clock.
const budget = { nodes: 0, limit: 0 };
function nodesLeft() { return budget.nodes < budget.limit; }

// Moves allowed after a move of face `last` (6 = none): no face twice running,
// opposite faces only in the canonical order U D, R L, F B (an adjacent
// opposite pair commutes, so the other order reaches the same state and the
// canonical one is tried instead).
const NEXT1 = [];
const NEXT2 = [];
for (let last = 0; last <= 6; last++) {
  const a1 = [], a2 = [];
  for (let f = 0; f < 6; f++) {
    if (last !== 6 && (f === last || f === last - 3)) continue;
    for (let p = 0; p < 3; p++) a1.push(f * 3 + p);
  }
  for (const m of P2_MOVES) {
    const f = MOVE_FACE[m];
    if (last !== 6 && (f === last || f === last - 3)) continue;
    a2.push(m);
  }
  NEXT1.push(a1);
  NEXT2.push(a2);
}
const IN_P2 = new Uint8Array(18);
for (const m of P2_MOVES) IN_P2[m] = 1;

// Current solve's state (solving is sequential, one cube at a time).
let curBest = null;     // best move list found so far (move indices)
let curBestLen = 23;    // one past the longest solution still accepted
let curStop = false;    // set when the node budget runs out
let curFirst = false;   // stop after finishing the d1 where a solution first appears
let curFound = false;   // a solution was found in the current d1 iteration
let curCube = null;     // { cp0, ep0 } cubie arrays of the cube being solved
const curPath = new Int8Array(32);

// Phase-2 DFS: plain depth-limited search with the pruning-table heuristic.
// `depth` is the absolute depth in curPath; `togo` moves remain.
function phase2(depth, togo, cp, ep, mp, last) {
  if (!nodesLeft()) { curStop = true; return false; }
  budget.nodes++;
  if (togo === 0) return cp === 0 && ep === 0 && mp === 0;
  if (Math.max(CPERM_MID[cp * 24 + mp], EPERM_MID[ep * 24 + mp]) > togo) return false;
  const next = NEXT2[last];
  for (let k = 0; k < next.length; k++) {
    const m = next[k];
    curPath[depth] = m;
    if (phase2(depth + 1, togo - 1,
      CPERM_MOVE[cp * 18 + m], EPERM_MOVE[ep * 18 + m], MPERM_MOVE[mp * 18 + m],
      MOVE_FACE[m])) return true;
    if (curStop) return false;
  }
  return false;
}

// At a phase-1 endpoint (cube in G1): replay the phase-1 path from the
// initial cubie state to get the phase-2 coordinates, then try phase 2 with
// increasing depth while the total stays below the best solution so far.
function startPhase2(d1) {
  let cp = curCube.cp0.slice();
  let ep = curCube.ep0.slice();
  for (let i = 0; i < d1; i++) {
    const m = BASIC[curPath[i]];
    cp = applyCp(cp, m);
    ep = applyEp(ep, m);
  }
  const cpIdx = permIndex(cp);
  const epIdx = permIndex(ep.slice(0, 8));
  const mpIdx = permIndex(ep.slice(8).map((x) => x - 8));
  const d2min = Math.max(CPERM_MID[cpIdx * 24 + mpIdx], EPERM_MID[epIdx * 24 + mpIdx]);
  const last = d1 === 0 ? 6 : MOVE_FACE[curPath[d1 - 1]];
  for (let d2 = d2min; d1 + d2 < curBestLen; d2++) {
    if (phase2(d1, d2, cpIdx, epIdx, mpIdx, last)) {
      curBest = Array.from(curPath.subarray(0, d1 + d2));
      curBestLen = d1 + d2;
      curFound = true;
      return;
    }
    if (curStop) return;
  }
}

// Phase-1 DFS to exactly `togo` more moves.
function phase1(depth, togo, tw, fl, sl, last) {
  if (!nodesLeft()) { curStop = true; return; }
  budget.nodes++;
  if (togo === 0) {
    // In G1, and the last phase-1 move is not a phase-2 move: had it been,
    // the cube was already in G1 one move earlier, so that split is covered
    // at a smaller d1.
    if (tw === 0 && fl === 0 && sl === 0 && (depth === 0 || !IN_P2[curPath[depth - 1]])) startPhase2(depth);
    return;
  }
  if (Math.max(FLIP_SLICE[fl * 495 + sl], TWIST_SLICE[tw * 495 + sl], FLIP_TWIST[fl * 2187 + tw]) > togo) return;
  const next = NEXT1[last];
  for (let k = 0; k < next.length; k++) {
    const m = next[k];
    curPath[depth] = m;
    phase1(depth + 1, togo - 1,
      TWIST_MOVE[tw * 18 + m], FLIP_MOVE[fl * 18 + m], SLICE_MOVE[sl * 18 + m],
      MOVE_FACE[m]);
    if (curStop) return;
  }
}

// Run (or resume) the d1 loop for one cube. `st` is the cube's persistent
// state { d1, best, bestLen }; `nodeLimit` is how many more nodes this call
// may spend; `stopAtFirst` ends the call after the d1 iteration in which a
// solution first appears (that iteration is finished in full, so no endpoint
// of that depth is left untried). Returns st.best (best move list so far).
function runSolve(cube, st, nodeLimit, stopAtFirst) {
  curCube = cube;
  curBest = st.best;
  curBestLen = st.bestLen;
  curFirst = stopAtFirst;
  curStop = false;
  budget.limit = budget.nodes + nodeLimit;
  while (st.d1 < curBestLen && !curStop) {
    curFound = false;
    phase1(0, st.d1, cube.tw, cube.fl, cube.sl, 6);
    if (curStop) break; // d1 unfinished: resume it on the next call
    st.d1++;
    if (curFirst && curFound) break;
  }
  st.best = curBest;
  st.bestLen = curBestLen;
  return st.best;
}

// ---------------------------------------------------------------------------
// 5. Input parsing and driver
// ---------------------------------------------------------------------------

function cubeFromFacelets(s) {
  const cols = [...s.trim()].map((ch) => FACE_OF.indexOf(ch));
  if (cols.length !== 54 || cols.some((c) => c < 0)) throw new Error('bad cube.txt');
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    const t = CORNER_FACELET[i];
    const c = [cols[t[0]], cols[t[1]], cols[t[2]]];
    cp[i] = cornerFromColours(c);
    const ud = c.indexOf(0) >= 0 ? 0 : 3;
    co[i] = c.indexOf(ud);
  }
  for (let i = 0; i < 12; i++) {
    const t = EDGE_FACELET[i];
    const c = [cols[t[0]], cols[t[1]]];
    const id = edgeFromColours(c);
    ep[i] = id;
    const ref = id < 8 ? (c[0] === 0 || c[0] === 3 ? c[0] : c[1])
                       : (c[0] === 2 || c[0] === 5 ? c[0] : c[1]);
    eo[i] = c[0] === ref ? 0 : 1;
  }
  return { tw: twistOf(co), fl: flipOf(eo), sl: sliceOf(ep), cp0: cp, ep0: ep };
}

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

buildMoveTables();
buildPruneTables();

// Budgets are node counts, shared across the whole set: a quick pass for every
// cube first (so all 10 are always answered), then improvement passes that
// resume each cube's d1 loop where the quick pass left off.
const QUICK_PER_CUBE = 3000000;
const IMPROVE_PER_CUBE = 20000000;

const ids = readdirSync(I).sort();
const cubes = ids.map((id) => ({
  id,
  cube: cubeFromFacelets(readFileSync(join(I, id, 'cube.txt'), 'utf8')),
  st: { d1: 0, best: null, bestLen: 23 },
}));
for (const { cube, st } of cubes) runSolve(cube, st, QUICK_PER_CUBE, true);
// Improvement round: spend the remaining budget cube by cube.
for (const { cube, st } of cubes) {
  if (st.best && st.best.length <= 14) continue; // at par already; nothing to gain
  runSolve(cube, st, IMPROVE_PER_CUBE, false);
}

for (const { id, st } of cubes) {
  const sol = st.best ?? [];
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), sol.map((m) => MOVE_NAME[m]).join(' ') + '\n');
}

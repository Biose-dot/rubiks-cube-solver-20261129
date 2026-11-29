// SPDX-License-Identifier: MIT
// Two-phase Rubik's Cube solver for make.fun's rubiks-cube-solver-01.
//
// Algorithm: Herbert Kociemba's two-phase algorithm (public algorithm, implemented
// here from scratch in this single file; no code is copied from any existing solver).
//   Phase 1 drives the cube into the subgroup G1 = <U, D, R2, L2, F2, B2> using the
//   coordinates corner twist (2187), edge flip (2048) and slice (495), with BFS
//   pruning tables built at run time. Phase 2 solves inside G1 using corner
//   permutation (40320), UD-edge permutation (40320) and middle-edge permutation
//   (24), again with BFS pruning tables. The search is iterative deepening over the
//   phase-1 depth and keeps the shortest solution found within a fixed node budget.
//   Node counts, never the clock, bound the work, so two runs are byte-identical.
//
// Input:  /input/<id>/cube.txt (54-letter Kociemba facelet string, faces U,R,F,D,L,B)
// Output: /output/<id>/solution.txt (moves separated by spaces, half-turn metric)
// Run:    node main.ts   (Node 22+, standard library only, no install step)
// Env:    MAKEFUN_INPUT_DIR / MAKEFUN_OUTPUT_DIR override /input and /output.

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------- cube facts

const FACES = 'URFDLB';

// Corners URF UFL ULB UBR DFR DLF DBL DRB, edges UR UF UL UB DR DF DL DB FR FL BL BR.
// A basic quarter turn is a permutation of the cubies plus an orientation change:
// after the turn, the cubie now at position i came from position cp[i] / ep[i]
// and its orientation grew by co[i] / eo[i].
const BASIC = [
  // U
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  // R
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  // F
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  // D
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  // L
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  // B
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];

// Facelet positions (0..53, faces U,R,F,D,L,B, nine facelets each, row by row)
// of each corner and edge cubie, in the order of CORNER_COLOR / EDGE_COLOR.
const CORNER_FACELET = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const EDGE_FACELET = [
  [5, 10], [7, 19], [3, 37], [1, 46],
  [32, 16], [28, 25], [30, 43], [34, 52],
  [23, 12], [21, 41], [50, 39], [48, 14],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// Moves are numbered face * 3 + power (power 0 a quarter turn, 1 a half, 2 a
// counter-quarter); the 18 moves are the six basic turns applied 1, 2, 3 times.
const moveName = (m: number): string => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// Phase 2 moves only: U, U2, U', R2, F2, D, D2, D', L2, B2.
const G1_MOVES = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const IN_G1 = new Uint8Array(18);
for (const m of G1_MOVES) IN_G1[m] = 1;

// Moves allowed after a move of face `last` (6 = no previous move): never the same
// face twice running, and never a face and its opposite back to back in the reverse
// order — opposite faces only as U D, R L, F B. The two faces of a pair commute, so
// any adjacent opposite pair can be swapped into that one order without changing
// the result; forbidding the reverse order only removes duplicate work, while
// forbidding both orders would lose solutions.
const NEXT1: Int8Array[] = [];
const NEXT2: Int8Array[] = [];
for (let last = 0; last < 7; last++) {
  const ok = (f: number): boolean => last === 6 || (f !== last && (last < 3 || f !== last - 3));
  const a1: number[] = [];
  for (let f = 0; f < 6; f++) {
    if (!ok(f)) continue;
    for (let p = 0; p < 3; p++) a1.push(f * 3 + p);
  }
  NEXT1.push(Int8Array.from(a1));
  NEXT2.push(Int8Array.from(G1_MOVES.filter((m) => ok((m / 3) | 0))));
}

// ---------------------------------------------------------------- cubie state

type CubeState = { cp: number[]; co: number[]; ep: number[]; eo: number[] };

function solvedCube(): CubeState {
  return {
    cp: [0, 1, 2, 3, 4, 5, 6, 7],
    co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11],
    eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  };
}

function resetCube(c: CubeState): void {
  for (let i = 0; i < 8; i++) { c.cp[i] = i; c.co[i] = 0; }
  for (let i = 0; i < 12; i++) { c.ep[i] = i; c.eo[i] = 0; }
}

// Apply basic turn `mv` to `c`, using `s` as scratch space (no allocation).
function applyMoveInPlace(c: CubeState, mv: { cp: number[]; co: number[]; ep: number[]; eo: number[] }, s: CubeState): void {
  for (let i = 0; i < 8; i++) { s.cp[i] = c.cp[mv.cp[i]]; s.co[i] = (c.co[mv.cp[i]] + mv.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { s.ep[i] = c.ep[mv.ep[i]]; s.eo[i] = (c.eo[mv.ep[i]] + mv.eo[i]) % 2; }
  let t: number[];
  t = c.cp; c.cp = s.cp; s.cp = t;
  t = c.co; c.co = s.co; s.co = t;
  t = c.ep; c.ep = s.ep; s.ep = t;
  t = c.eo; c.eo = s.eo; s.eo = t;
}

function toFacelets(c: CubeState): string {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
  for (let i = 0; i < 12; i++) for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
  return out.join('');
}

/** The cube a facelet string names, or null when it names none a cube can be in. */
function parseFacelets(s: string): CubeState | null {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = solvedCube();
  for (let i = 0; i < 8; i++) {
    const fl = CORNER_FACELET[i];
    let ori = 0;
    while (ori < 3 && s[fl[ori]] !== 'U' && s[fl[ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const a = s[fl[ori]];
    const b = s[fl[(ori + 1) % 3]];
    const d = s[fl[(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === a && cc[1] === b && cc[2] === d);
    if (j < 0) return null;
    c.cp[i] = j;
    c.co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const fl = EDGE_FACELET[i];
    const a = s[fl[0]];
    const b = s[fl[1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) {
      j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a);
      o = 1;
    }
    if (j < 0) return null;
    c.ep[i] = j;
    c.eo[i] = o;
  }
  if (toFacelets(c) !== s) return null;
  return c;
}

// ---------------------------------------------------------------- coordinates

const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];

function cnk(n: number, k: number): number {
  if (k < 0 || k > n) return 0;
  let r = 1;
  for (let i = 0; i < k; i++) r = (r * (n - i)) / (i + 1);
  return r;
}

/** Factorial-number-system rank of a permutation (distinct values 0..n-1). */
function permRank(p: number[]): number {
  let r = 0;
  const n = p.length;
  for (let i = 0; i < n; i++) {
    let k = 0;
    for (let j = i + 1; j < n; j++) if (p[j] < p[i]) k++;
    r += k * FACT[n - 1 - i];
  }
  return r;
}

function permUnrank(r: number, n: number, out: number[]): number[] {
  const avail: number[] = [];
  for (let i = 0; i < n; i++) avail.push(i);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const k = (r / f) | 0;
    r %= f;
    out[i] = avail.splice(k, 1)[0];
  }
  return out;
}

/** The k positions (ascending) whose combination rank is `comb`. */
function unrankComb(comb: number, k: number): number[] {
  const pos = new Array(k);
  let r = comb;
  for (let i = k - 1; i >= 0; i--) {
    let p = i;
    while (cnk(p + 1, i + 1) <= r) p++;
    pos[i] = p;
    r -= cnk(p, i + 1);
  }
  return pos;
}

function twistOf(c: CubeState): number {
  let v = 0;
  for (let i = 0; i < 7; i++) v = 3 * v + c.co[i];
  return v;
}

function flipOf(c: CubeState): number {
  let v = 0;
  for (let i = 0; i < 11; i++) v = 2 * v + c.eo[i];
  return v;
}

/** Combination rank (0..494) of the positions holding the middle-slice edges. */
function sliceOf(c: CubeState): number {
  let rank = 0;
  let k = 0;
  for (let pos = 0; pos < 12; pos++) {
    if (c.ep[pos] >= 8) {
      rank += cnk(pos, k + 1);
      k++;
    }
  }
  return rank;
}

function cpOf(c: CubeState): number {
  return permRank(c.cp);
}

/** Permutation rank of the 8 U/D edges among positions 0..7 (G1 states only). */
function ep8Of(c: CubeState): number {
  return permRank(c.ep.slice(0, 8));
}

/** Permutation rank of the 4 middle edges among positions 8..11 (G1 states only). */
function mpOf(c: CubeState): number {
  return permRank(c.ep.slice(8, 12).map((e) => e - 8));
}

/**
 * Rank (0..11879) of a set of four edges `lo..lo+3`: combination rank of their
 * positions times 24 plus the rank of the order they appear in. Well defined
 * for every cube state.
 */
function subsetOf(c: CubeState, lo: number): number {
  const pos: number[] = [];
  const perm: number[] = [];
  for (let p = 0; p < 12; p++) {
    const e = c.ep[p];
    if (e >= lo && e < lo + 4) {
      pos.push(p);
      perm.push(e - lo);
    }
  }
  let comb = 0;
  for (let k = 0; k < 4; k++) comb += cnk(pos[k], k + 1);
  return comb * 24 + permRank(perm);
}

function setTwist(c: CubeState, v: number): void {
  let parity = 0;
  for (let i = 6; i >= 0; i--) {
    const o = v % 3;
    v = (v / 3) | 0;
    c.co[i] = o;
    parity += o;
  }
  c.co[7] = (3 - (parity % 3)) % 3;
}

function setFlip(c: CubeState, v: number): void {
  let parity = 0;
  for (let i = 10; i >= 0; i--) {
    const o = v % 2;
    v = (v / 2) | 0;
    c.eo[i] = o;
    parity += o;
  }
  c.eo[11] = (2 - (parity % 2)) % 2;
}

function setSlice(c: CubeState, v: number): void {
  setSubset(c, 8, v * 24);
}

function setCP(c: CubeState, v: number): void {
  const p = permUnrank(v, 8, [0, 0, 0, 0, 0, 0, 0, 0]);
  for (let i = 0; i < 8; i++) c.cp[i] = p[i];
  for (let i = 0; i < 8; i++) c.co[i] = 0;
}

function setEP8(c: CubeState, v: number): void {
  const p = permUnrank(v, 8, [0, 0, 0, 0, 0, 0, 0, 0]);
  for (let i = 0; i < 8; i++) c.ep[i] = p[i];
  for (let i = 0; i < 4; i++) c.ep[8 + i] = 8 + i;
  for (let i = 0; i < 12; i++) c.eo[i] = 0;
}

function setMP(c: CubeState, v: number): void {
  for (let i = 0; i < 8; i++) c.ep[i] = i;
  const p = permUnrank(v, 4, [0, 0, 0, 0]);
  for (let i = 0; i < 4; i++) c.ep[8 + i] = 8 + p[i];
  for (let i = 0; i < 12; i++) c.eo[i] = 0;
}

/** Put the four edges lo..lo+3 at the positions (and in the order) index `idx` names. */
function setSubset(c: CubeState, lo: number, idx: number): void {
  const comb = (idx / 24) | 0;
  const perm = permUnrank(idx % 24, 4, [0, 0, 0, 0]);
  const pos = unrankComb(comb, 4);
  const rest: number[] = [];
  for (let e = 0; e < 12; e++) if (e < lo || e >= lo + 4) rest.push(e);
  let ri = 0;
  for (let p = 0; p < 12; p++) {
    const k = pos.indexOf(p);
    c.ep[p] = k >= 0 ? lo + perm[k] : rest[ri++];
  }
}

// ---------------------------------------------------------------- tables

// Move tables: table[coord * 18 + move] = the coordinate after the move.
let FLIP_M: Int32Array;
let TWIST_M: Int32Array;
let SLICE_M: Int32Array;
let CP_M: Int32Array;
let EP8_M: Int32Array;
let MP_M: Int32Array;
let A_M: Int32Array; // edges UR,UF,UL,UB among the 12 positions (0..11879)
let B_M: Int32Array; // edges DR,DF,DL,DB among the 12 positions (0..11879)
let C_M: Int32Array; // edges FR,FL,BL,BR among the 12 positions (0..11879)

// Pruning tables: exact distances in the projected spaces, 255 = unreached.
let P_FLIP_SLICE: Uint8Array; // [flip * 495 + slice]
let P_TWIST_SLICE: Uint8Array; // [twist * 495 + slice]
let P_CP_SLICE: Uint8Array; // [cp * 24 + mp], G1 moves only
let P_EP8_SLICE: Uint8Array; // [ep8 * 24 + mp], G1 moves only

const SLICE_SOLVED = 494; // combination rank of positions {8,9,10,11}
const ALL_MOVES = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17];

/** Build a move table by applying the six basic turns to a representative cube. */
function buildMoveTable(size: number, setFn: (c: CubeState, v: number) => void, getFn: (c: CubeState) => number): Int32Array {
  const t = new Int32Array(size * 18);
  const c = solvedCube();
  const s = solvedCube();
  for (let i = 0; i < size; i++) {
    resetCube(c);
    setFn(c, i);
    for (let f = 0; f < 6; f++) {
      for (let p = 0; p < 3; p++) {
        applyMoveInPlace(c, BASIC[f], s);
        t[i * 18 + f * 3 + p] = getFn(c);
      }
      applyMoveInPlace(c, BASIC[f], s); // fourth turn restores the representative
    }
  }
  return t;
}

/** Breadth-first distances from (startA, startB) over `moves`; index = a * sizeB + b. */
function buildPrune(sizeA: number, sizeB: number, moves: number[], tableA: Int32Array, tableB: Int32Array, startA: number, startB: number): Uint8Array {
  const n = sizeA * sizeB;
  const t = new Uint8Array(n).fill(255);
  const q = new Int32Array(n);
  let head = 0;
  let tail = 0;
  const start = startA * sizeB + startB;
  t[start] = 0;
  q[tail++] = start;
  while (head < tail) {
    const s = q[head++];
    const d = t[s];
    const a = (s / sizeB) | 0;
    const b = s % sizeB;
    for (let k = 0; k < moves.length; k++) {
      const m = moves[k];
      const ni = tableA[a * 18 + m] * sizeB + tableB[b * 18 + m];
      if (t[ni] === 255) {
        t[ni] = d + 1;
        q[tail++] = ni;
      }
    }
  }
  return t;
}

function buildTables(): void {
  FLIP_M = buildMoveTable(2048, setFlip, flipOf);
  TWIST_M = buildMoveTable(2187, setTwist, twistOf);
  SLICE_M = buildMoveTable(495, setSlice, sliceOf);
  CP_M = buildMoveTable(40320, setCP, cpOf);
  EP8_M = buildMoveTable(40320, setEP8, ep8Of);
  MP_M = buildMoveTable(24, setMP, mpOf);
  A_M = buildMoveTable(11880, (c, v) => setSubset(c, 0, v), (c) => subsetOf(c, 0));
  B_M = buildMoveTable(11880, (c, v) => setSubset(c, 4, v), (c) => subsetOf(c, 4));
  C_M = buildMoveTable(11880, (c, v) => setSubset(c, 8, v), (c) => subsetOf(c, 8));
  P_FLIP_SLICE = buildPrune(2048, 495, ALL_MOVES, FLIP_M, SLICE_M, 0, SLICE_SOLVED);
  P_TWIST_SLICE = buildPrune(2187, 495, ALL_MOVES, TWIST_M, SLICE_M, 0, SLICE_SOLVED);
  P_CP_SLICE = buildPrune(40320, 24, G1_MOVES, CP_M, MP_M, 0, 0);
  P_EP8_SLICE = buildPrune(40320, 24, G1_MOVES, EP8_M, MP_M, 0, 0);
}

// ---------------------------------------------------------------- the search

// Fixed work per cube, in search nodes. The wall budget is 60 s for the whole
// set; node counts, never the clock, bound the work, so two runs agree exactly.
const NODES_PER_CUBE = 40_000_000;

function solveCube(init: CubeState, nodeBudget: number): { moves: number[] | null; nodes: number } {
  const flip0 = flipOf(init);
  const twist0 = twistOf(init);
  const slice0 = sliceOf(init);
  const cp0 = cpOf(init);
  const a0 = subsetOf(init, 0);
  const b0 = subsetOf(init, 4);
  const c0 = subsetOf(init, 8);

  const path = new Int8Array(40);
  let best: number[] | null = null;
  let bestLen = 23; // one past the longest solution we accept (22)
  let spent = 0;
  let stop = false;

  const dist1 = (flip: number, twist: number, slice: number): number => {
    const a = P_FLIP_SLICE[flip * 495 + slice];
    const b = P_TWIST_SLICE[twist * 495 + slice];
    return a > b ? a : b;
  };
  const dist2 = (cp: number, ep8: number, mp: number): number => {
    const a = P_CP_SLICE[cp * 24 + mp];
    const b = P_EP8_SLICE[ep8 * 24 + mp];
    return a > b ? a : b;
  };

  // The U/D-edge permutation from the two half-coordinates a (edges 0..3) and
  // b (edges 4..7): both halves sit inside positions 0..7 in G1, so together
  // they name the full permutation of the eight edges there.
  const mergeAB = (a: number, b: number): number => {
    const ep8 = [0, 0, 0, 0, 0, 0, 0, 0];
    const posA = unrankComb((a / 24) | 0, 4);
    const permA = permUnrank(a % 24, 4, [0, 0, 0, 0]);
    for (let k = 0; k < 4; k++) ep8[posA[k]] = permA[k];
    const posB = unrankComb((b / 24) | 0, 4);
    const permB = permUnrank(b % 24, 4, [0, 0, 0, 0]);
    for (let k = 0; k < 4; k++) ep8[posB[k]] = 4 + permB[k];
    return permRank(ep8);
  };

  function phase2(depth: number, togo: number, cp: number, ep8: number, mp: number, last: number): boolean {
    if (++spent > nodeBudget) {
      stop = true;
      return false;
    }
    if (togo === 0) return dist2(cp, ep8, mp) === 0;
    if (dist2(cp, ep8, mp) > togo) return false;
    const next = NEXT2[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      if (phase2(depth + 1, togo - 1, CP_M[cp * 18 + m], EP8_M[ep8 * 18 + m], MP_M[mp * 18 + m], (m / 3) | 0)) return true;
      if (stop) return false;
    }
    return false;
  }

  function startPhase2(d1: number): void {
    // Replay the phase-1 path to the phase-2 coordinates (cheap: at most 12 moves).
    let cp = cp0;
    let a = a0;
    let b = b0;
    let c = c0;
    for (let i = 0; i < d1; i++) {
      const m = path[i];
      cp = CP_M[cp * 18 + m];
      a = A_M[a * 18 + m];
      b = B_M[b * 18 + m];
      c = C_M[c * 18 + m];
    }
    const ep8 = mergeAB(a, b);
    const mp = c - SLICE_SOLVED * 24; // in G1 the middle edges sit at positions 8..11
    const last = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
    const d2min = dist2(cp, ep8, mp);
    for (let d2 = d2min; d1 + d2 < bestLen; d2++) {
      if (phase2(d1, d2, cp, ep8, mp, last)) {
        best = Array.from(path.subarray(0, d1 + d2));
        bestLen = d1 + d2;
        return;
      }
      if (stop) return;
    }
  }

  function phase1(depth: number, togo: number, flip: number, twist: number, slice: number, last: number): void {
    if (++spent > nodeBudget) {
      stop = true;
      return;
    }
    if (togo === 0) {
      if (dist1(flip, twist, slice) === 0 && (depth === 0 || !IN_G1[path[depth - 1]])) startPhase2(depth);
      return;
    }
    if (dist1(flip, twist, slice) > togo) return;
    const next = NEXT1[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      phase1(depth + 1, togo - 1, FLIP_M[flip * 18 + m], TWIST_M[twist * 18 + m], SLICE_M[slice * 18 + m], (m / 3) | 0);
      if (stop) return;
    }
  }

  for (let d1 = 0; d1 < bestLen && !stop; d1++) phase1(0, d1, flip0, twist0, slice0, 6);
  return { moves: best, nodes: spent };
}

// ---------------------------------------------------------------- driver

function main(): void {
  buildTables();
  const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
  const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
  for (const id of readdirSync(I).sort()) {
    let text = '';
    try {
      const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
      const cube = parseFacelets(facelets);
      if (cube !== null) {
        const { moves } = solveCube(cube, NODES_PER_CUBE);
        if (moves !== null) text = moves.map(moveName).join(' ');
      }
    } catch {
      // Leave the answer empty: an unsolved cube scores 0 but stays answered.
    }
    mkdirSync(join(O, id), { recursive: true });
    writeFileSync(join(O, id, 'solution.txt'), text + '\n');
  }
}

main();

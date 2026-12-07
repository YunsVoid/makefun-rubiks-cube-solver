// Rubik's Cube solver — Kociemba two-phase search, written from scratch.
//
// Strategy: for each cube, try 6 orientations (3 rotation axes x the cube and its
// inverse), find a first solution of at most 22 moves in each, then keep searching
// for strictly shorter ones while a fixed node budget lasts. Everything is budgeted
// by node counts, never by the clock, so two runs write identical bytes.
//
// Coordinates (all generated at runtime; nothing large is shipped):
//   twist  corner orientation, base 3 over 7 corners            (2187)
//   flip   edge orientation, base 2 over 11 edges               (2048)
//   slice  which 4 of 12 edges are the UD-slice edges + order   (11880)
//   URFtoDLF  corners URF..DLF, position + order               (20160)
//   URtoUL / UBtoDF  edge triples, position + order            (1320 each)
//   URtoDF  edges UR..DF via a 336x336 merge of the two triples (20160)
// Pruning tables (BFS): sliceFlip, sliceTwist (phase 1),
// sliceURFtoDLFParity, sliceURtoDFParity (phase 2).
//
// Node 22 runs this as `node main.ts` (erasable-syntax TypeScript only);
// it uses node:fs / node:path and nothing else.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ------------------------------------------------------------------ cube model
// Faces U R F D L B. Corner slots URF UFL ULB UBR DFR DLF DBL DRB (0..7).
// Edge slots UR UF UL UB DR DF DL DB FR FL BL BR (0..11).
const FACES = 'URFDLB';
// Facelet indices of each corner / edge slot, from the facelet net
// (faces in U,R,F,D,L,B order, nine facelets each, row by row).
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
// The six clockwise quarter turns, derived from the facelet geometry:
// each is { cp, co, ep, eo } with new[slot] = old[entry] (and orientation added).
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // U
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2],
    ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // R
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0],
    ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] }, // F
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // D
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0],
    ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // L
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1],
    ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] }, // B
];
const moveName = (m: number): string => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// A cube as four flat arrays. `cp`/`ep` may hold -1 at untracked slots in the
// partial states the move-table builder uses; the search only uses full states.
interface CubeState { cp: number[]; co: number[]; ep: number[]; eo: number[] }
const solvedState = (): CubeState => ({
  cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
  ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
});
function applyBasic(s: CubeState, b: (typeof BASIC)[number]): void {
  const cp = new Array<number>(8);
  const co = new Array<number>(8);
  for (let to = 0; to < 8; to++) {
    const from = b.cp[to];
    cp[to] = s.cp[from];
    co[to] = (s.co[from] + b.co[to]) % 3;
  }
  const ep = new Array<number>(12);
  const eo = new Array<number>(12);
  for (let to = 0; to < 12; to++) {
    const from = b.ep[to];
    ep[to] = s.ep[from];
    eo[to] = (s.eo[from] + b.eo[to]) % 2;
  }
  s.cp = cp; s.co = co; s.ep = ep; s.eo = eo;
}
/** Applies move number m (face * 3 + power: 0 quarter, 1 half, 2 counter). */
function applyMove(s: CubeState, m: number): void {
  const b = BASIC[(m / 3) | 0];
  const n = (m % 3) + 1;
  for (let k = 0; k < n; k++) applyBasic(s, b);
}
function isSolved(s: CubeState): boolean {
  for (let i = 0; i < 8; i++) if (s.cp[i] !== i || s.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (s.ep[i] !== i || s.eo[i] !== 0) return false;
  return true;
}
/** The cube a 54-letter facelet string names, or null when it names none. */
function fromFacelets(s: string): CubeState | null {
  if (!/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = solvedState();
  const seenC = new Set<number>();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    c.cp[i] = j;
    c.co[i] = ori;
  }
  const seenE = new Set<number>();
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]];
    const b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) {
      j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a);
      o = 1;
    }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    c.ep[i] = j;
    c.eo[i] = o;
  }
  return c;
}
/** The inverse cube: undoing it then this cube is solved. */
function invertState(s: CubeState): CubeState {
  const inv = solvedState();
  for (let i = 0; i < 8; i++) {
    inv.cp[s.cp[i]] = i;
    inv.co[s.cp[i]] = (3 - s.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    inv.ep[s.ep[i]] = i;
    inv.eo[s.ep[i]] = s.eo[i];
  }
  return inv;
}
const invertMove = (m: number): number => ((m / 3) | 0) * 3 + [2, 1, 0][m % 3];
const invertMoves = (ms: number[]): number[] => ms.map(invertMove).reverse();

// ------------------------------------------------------------------ coordinates
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040];
function cnk(n: number, k: number): number {
  if (n < k || k < 0) return 0;
  if (k > n / 2) k = n - k;
  let s = 1;
  for (let i = n, j = 1; i !== n - k; i--, j++) { s *= i; s /= j; }
  return s;
}
/** Colex rank of sorted positions p[0] < ... < p[k-1]: sum of C(p[i], i+1). */
function combRank(p: number[]): number {
  let a = 0;
  for (let i = 0; i < p.length; i++) a += cnk(p[i], i + 1);
  return a;
}
/** Inverse of combRank: the k sorted positions out of n with the given rank. */
function combUnrank(rank: number, k: number, n: number): number[] {
  const p = new Array<number>(k);
  let a = rank;
  for (let i = k; i >= 1; i--) {
    let j = i - 1;
    while (cnk(j + 1, i) <= a) j++;
    p[i - 1] = j;
    a -= cnk(j, i);
  }
  return p;
}
/** Lehmer rank of a permutation of 0..k-1. */
function lehmerRank(seq: number[]): number {
  let r = 0;
  for (let i = 0; i < seq.length; i++) {
    let smaller = 0;
    for (let j = i + 1; j < seq.length; j++) if (seq[j] < seq[i]) smaller++;
    r += smaller * FACT[seq.length - 1 - i];
  }
  return r;
}
/** Inverse of lehmerRank. */
function lehmerUnrank(rank: number, k: number): number[] {
  const pool = Array.from({ length: k }, (_, i) => i);
  const out = new Array<number>(k);
  let r = rank;
  for (let i = 0; i < k; i++) {
    const f = FACT[k - 1 - i];
    const q = (r / f) | 0;
    r -= q * f;
    out[i] = pool.splice(q, 1)[0];
  }
  return out;
}
const twistOf = (s: CubeState): number => {
  let v = 0;
  for (let i = 0; i <= 6; i++) v = 3 * v + s.co[i];
  return v;
};
const flipOf = (s: CubeState): number => {
  let v = 0;
  for (let i = 0; i <= 10; i++) v = 2 * v + s.eo[i];
  return v;
};
function setTwist(s: CubeState, v: number): void {
  let parity = 0;
  for (let i = 6; i >= 0; i--) {
    s.co[i] = v % 3;
    v = (v / 3) | 0;
    parity += s.co[i];
  }
  s.co[7] = (3 - (parity % 3)) % 3;
}
function setFlip(s: CubeState, v: number): void {
  let parity = 0;
  for (let i = 10; i >= 0; i--) {
    s.eo[i] = v % 2;
    v = (v / 2) | 0;
    parity += s.eo[i];
  }
  s.eo[11] = (2 - (parity % 2)) % 2;
}
/**
 * A subset permutation coordinate: the cubies lo..hi, where they sit and in what
 * order. Index = combRank(positions) * (hi-lo+1)! + lehmerRank(order).
 * `slots` is how many positions exist (8 corners, 12 edges). With `mirror`, the
 * positions are ranked from the far end, so the solved configuration — the
 * tracked cubies sitting in the last slots — ranks 0 (that is how the slice
 * coordinate must rank, for the pruning tables' zero state to be solved).
 */
function subsetGet(perm: number[], lo: number, hi: number, slots: number, mirror = false): number {
  const k = hi - lo + 1;
  const pos: number[] = [];
  const seq: number[] = [];
  for (let j = 0; j < slots; j++) {
    if (perm[j] >= lo && perm[j] <= hi) {
      pos.push(j);
      seq.push(perm[j] - lo);
    }
  }
  if (mirror) {
    pos.sort((a, b) => b - a);
    for (let i = 0; i < pos.length; i++) pos[i] = slots - 1 - pos[i];
    pos.sort((a, b) => a - b);
  }
  return combRank(pos) * FACT[k] + lehmerRank(seq);
}
function subsetSet(perm: number[], lo: number, hi: number, slots: number, index: number, mirror = false): void {
  const k = hi - lo + 1;
  const b = index % FACT[k];
  const a = (index / FACT[k]) | 0;
  let pos = combUnrank(a, k, slots);
  if (mirror) {
    pos.sort((x, y) => y - x);
    for (let i = 0; i < pos.length; i++) pos[i] = slots - 1 - pos[i];
    pos.sort((x, y) => x - y);
  }
  const seq = lehmerUnrank(b, k);
  for (let j = 0; j < slots; j++) perm[j] = -1;
  for (let i = 0; i < k; i++) perm[pos[i]] = seq[i] + lo;
}
const cornerParity = (s: CubeState): number => {
  let n = 0;
  for (let i = 7; i >= 1; i--) for (let j = i - 1; j >= 0; j--) if (s.cp[j] > s.cp[i]) n++;
  return n % 2;
};

// ------------------------------------------------------------------ tables
const N_TWIST = 2187;
const N_FLIP = 2048;
const N_SLICE = 495; // C(12,4)
const N_SLICE2 = 24; // 4!
const N_FRTOBR = N_SLICE * N_SLICE2; // 11880
const N_URFTODLF = 20160;
const N_URTOUL = 1320;
const N_UBTODF = 1320;
const N_URTODF = 20160; // edges UR..DF confined to the 8 non-slice slots
const PHASE2_MOVES = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16]; // U U2 U' R2 F2 D D2 D' L2 B2
const P2_SLOT = new Int8Array(18).fill(-1);
for (let i = 0; i < PHASE2_MOVES.length; i++) P2_SLOT[PHASE2_MOVES[i]] = i;
const IN_PHASE2 = new Uint8Array(18);
for (const m of PHASE2_MOVES) IN_PHASE2[m] = 1;
const PARITY_MOVE = [
  [1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1],
  [0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0],
];
// Moves allowed after a move of face f: no face twice running, opposite faces
// only in the order U D, R L, F B (face f's opposite is f-3 for f >= 3).
function nextMoves(last: number, phase2: boolean): number[] {
  const pool = phase2 ? PHASE2_MOVES : [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17];
  const out: number[] = [];
  for (const m of pool) {
    const f = (m / 3) | 0;
    if (last !== 6 && (f === last || f === last - 3)) continue;
    out.push(m);
  }
  return out;
}
const NEXT1: number[][] = [];
const NEXT2: number[][] = [];
for (let last = 0; last <= 6; last++) {
  NEXT1.push(nextMoves(last, false));
  NEXT2.push(nextMoves(last, true));
}

interface Tables {
  twist: Int32Array; flip: Int32Array; frtobr: Int32Array;
  urftodlf: Int32Array; urtoul: Int32Array; ubtodf: Int32Array;
  urtodf: Int32Array; // [20160][10 phase-2 moves]
  merge: Int32Array; // [336][336] -> URtoDF or -1
  sliceFlip: Uint8Array; sliceTwist: Uint8Array;
  sliceUrfParity: Uint8Array; sliceUrParity: Uint8Array;
}

function buildMoveTable(size: number, kind: string, phase2Only: boolean): Int32Array {
  const moves = phase2Only ? PHASE2_MOVES : [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17];
  const table = new Int32Array(size * moves.length);
  const get = (st: CubeState): number => {
    if (kind === 'twist') return twistOf(st);
    if (kind === 'flip') return flipOf(st);
    if (kind === 'frtobr') return subsetGet(st.ep, 8, 11, 12, true);
    if (kind === 'urftodlf') return subsetGet(st.cp, 0, 5, 8);
    if (kind === 'urtoul') return subsetGet(st.ep, 0, 2, 12);
    if (kind === 'ubtodf') return subsetGet(st.ep, 3, 5, 12);
    return subsetGet(st.ep, 0, 5, 12); // urtodf
  };
  const set = (st: CubeState, i: number): void => {
    if (kind === 'twist') { setTwist(st, i); return; }
    if (kind === 'flip') { setFlip(st, i); return; }
    if (kind === 'frtobr') { subsetSet(st.ep, 8, 11, 12, i, true); return; }
    if (kind === 'urftodlf') { subsetSet(st.cp, 0, 5, 8, i); return; }
    if (kind === 'urtoul') { subsetSet(st.ep, 0, 2, 12, i); return; }
    if (kind === 'ubtodf') { subsetSet(st.ep, 3, 5, 12, i); return; }
    subsetSet(st.ep, 0, 5, 12, i); // urtodf
  };
  for (let i = 0; i < size; i++) {
    const base = solvedState();
    set(base, i);
    const cur = { cp: base.cp.slice(), co: base.co.slice(), ep: base.ep.slice(), eo: base.eo.slice() };
    // For each face, quarter, half, counter-quarter are 1, 2, 3 quarter turns
    // applied in a row; a fourth restores the base state for the next face.
    for (let f = 0; f < 6; f++) {
      for (let p = 0; p < 3; p++) {
        applyBasic(cur, BASIC[f]);
        const m = f * 3 + p;
        if (phase2Only) {
          const slot = P2_SLOT[m];
          if (slot >= 0) table[i * moves.length + slot] = get(cur);
        } else {
          table[i * moves.length + m] = get(cur);
        }
      }
      applyBasic(cur, BASIC[f]);
    }
  }
  return table;
}

/** BFS pruning table: distance to 0 over `size` states, `next(state, move)`. */
function pruningTable(size: number, moves: number[], next: (i: number, m: number) => number): Uint8Array {
  const table = new Uint8Array(size).fill(255);
  table[0] = 0;
  const queue = [0];
  let head = 0;
  while (head < queue.length) {
    const i = queue[head++];
    const d = table[i] + 1;
    for (const m of moves) {
      const j = next(i, m);
      if (table[j] === 255) {
        table[j] = d;
        queue.push(j);
      }
    }
  }
  return table;
}

function buildTables(): Tables {
  const twist = buildMoveTable(N_TWIST, 'twist', false);
  const flip = buildMoveTable(N_FLIP, 'flip', false);
  const frtobr = buildMoveTable(N_FRTOBR, 'frtobr', false);
  const urftodlf = buildMoveTable(N_URFTODLF, 'urftodlf', false);
  const urtoul = buildMoveTable(N_URTOUL, 'urtoul', false);
  const ubtodf = buildMoveTable(N_UBTODF, 'ubtodf', false);
  const urtodf = buildMoveTable(N_URTODF, 'urtodf', true);
  // Merge the two edge triples into URtoDF. After phase 1 the UR..DF edges sit
  // in the 8 non-slice slots, so each triple's index is under 336 there.
  const merge = new Int32Array(336 * 336);
  const a = solvedState();
  const b = solvedState();
  for (let x = 0; x < 336; x++) {
    for (let y = 0; y < 336; y++) {
      subsetSet(a.ep, 0, 2, 12, x);
      subsetSet(b.ep, 3, 5, 12, y);
      let v = 0;
      for (let i = 0; i < 8; i++) {
        if (a.ep[i] !== -1) {
          if (b.ep[i] !== -1) { v = -1; break; }
          b.ep[i] = a.ep[i];
        }
      }
      merge[x * 336 + y] = v === -1 ? -1 : subsetGet(b.ep, 0, 5, 12);
    }
  }
  const allMoves = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17];
  // Phase 1: the slice coordinate after a move depends only on which slots hold
  // slice edges, never on their order, so the order part may be fixed at 0.
  const sliceFlip = pruningTable(N_SLICE * N_FLIP, allMoves, (i, m) => {
    const slice = i % N_SLICE;
    const fl = (i / N_SLICE) | 0;
    return flip[fl * 18 + m] * N_SLICE + ((frtobr[slice * 24 * 18 + m] / 24) | 0);
  });
  const sliceTwist = pruningTable(N_SLICE * N_TWIST, allMoves, (i, m) => {
    const slice = i % N_SLICE;
    const tw = (i / N_SLICE) | 0;
    return twist[tw * 18 + m] * N_SLICE + ((frtobr[slice * 24 * 18 + m] / 24) | 0);
  });
  // Phase 2: slice is in place, so the FRtoBR index is just its order part.
  const sliceUrfParity = pruningTable(N_SLICE2 * N_URFTODLF * 2, PHASE2_MOVES, (i, m) => {
    const parity = i % 2;
    const slice2 = ((i / 2) | 0) % N_SLICE2;
    const c = (i / 2 / N_SLICE2) | 0;
    return (urftodlf[c * 18 + m] * N_SLICE2 + frtobr[slice2 * 18 + m]) * 2 + PARITY_MOVE[parity][m];
  });
  const sliceUrParity = pruningTable(N_SLICE2 * N_URTODF * 2, PHASE2_MOVES, (i, m) => {
    const parity = i % 2;
    const slice2 = ((i / 2) | 0) % N_SLICE2;
    const c = (i / 2 / N_SLICE2) | 0;
    const mi = PHASE2_MOVES.indexOf(m);
    return (urtodf[c * 10 + mi] * N_SLICE2 + frtobr[slice2 * 18 + m]) * 2 + PARITY_MOVE[parity][m];
  });
  return { twist, flip, frtobr, urftodlf, urtoul, ubtodf, urtodf, merge, sliceFlip, sliceTwist, sliceUrfParity, sliceUrParity };
}

// ------------------------------------------------------------------ search
interface Solver {
  solve: (cube: CubeState, maxLength: number, nodeLimit: number, first: boolean) => { moves: number[] | null; nodes: number };
}
function makeSolver(T: Tables): Solver {
  const dist1 = (fl: number, tw: number, slice: number): number =>
    Math.max(T.sliceFlip[N_SLICE * fl + slice], T.sliceTwist[N_SLICE * tw + slice]);
  const dist2 = (urtodf: number, urftodlf: number, slice2: number, parity: number): number =>
    Math.max(
      T.sliceUrParity[(N_SLICE2 * urtodf + slice2) * 2 + parity],
      T.sliceUrfParity[(N_SLICE2 * urftodlf + slice2) * 2 + parity],
    );
  function solve(cube: CubeState, maxLength: number, nodeLimit: number, first: boolean): { moves: number[] | null; nodes: number } {
    const flip0 = flipOf(cube);
    const twist0 = twistOf(cube);
    const frtobr0 = subsetGet(cube.ep, 8, 11, 12, true);
    const slice0 = (frtobr0 / 24) | 0;
    const parity0 = cornerParity(cube);
    const urftodlf0 = subsetGet(cube.cp, 0, 5, 8);
    const urtoul0 = subsetGet(cube.ep, 0, 2, 12);
    const ubtodf0 = subsetGet(cube.ep, 3, 5, 12);
    const path = new Int8Array(64);
    let best: number[] | null = null;
    let bestLen = maxLength + 1;
    let spent = 0;
    let stop = false;

    function phase2(depth: number, togo: number, urtodf: number, urftodlf: number, slice2: number, parity: number, last: number): boolean {
      if (++spent > nodeLimit) { stop = true; return false; }
      if (togo === 0) return dist2(urtodf, urftodlf, slice2, parity) === 0;
      if (dist2(urtodf, urftodlf, slice2, parity) > togo) return false;
      const next = NEXT2[last];
      for (let k = 0; k < next.length; k++) {
        const m = next[k];
        path[depth] = m;
        if (phase2(depth + 1, togo - 1, T.urtodf[urtodf * 10 + P2_SLOT[m]], T.urftodlf[urftodlf * 18 + m], T.frtobr[slice2 * 18 + m], PARITY_MOVE[parity][m], (m / 3) | 0)) return true;
        if (stop) return false;
      }
      return false;
    }
    function startPhase2(d1: number): void {
      let urftodlf = urftodlf0;
      let slice2 = frtobr0;
      let parity = parity0;
      let urtoul = urtoul0;
      let ubtodf = ubtodf0;
      for (let i = 0; i < d1; i++) {
        const m = path[i];
        urftodlf = T.urftodlf[urftodlf * 18 + m];
        slice2 = T.frtobr[slice2 * 18 + m];
        parity = PARITY_MOVE[parity][m];
        urtoul = T.urtoul[urtoul * 18 + m];
        ubtodf = T.ubtodf[ubtodf * 18 + m];
      }
      const urtodf = T.merge[urtoul * 336 + ubtodf];
      if (urtodf < 0) return;
      const last = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
      const d2min = dist2(urtodf, urftodlf, slice2, parity);
      for (let d2 = d2min; d1 + d2 < bestLen; d2++) {
        if (phase2(d1, d2, urtodf, urftodlf, slice2, parity, last)) {
          best = Array.from(path.subarray(0, d1 + d2));
          bestLen = d1 + d2;
          if (first) stop = true;
          return;
        }
        if (stop) return;
      }
    }
    function phase1(depth: number, togo: number, fl: number, tw: number, slice: number, last: number): void {
      if (++spent > nodeLimit) { stop = true; return; }
      if (togo === 0) {
        if (dist1(fl, tw, slice) === 0 && (depth === 0 || !IN_PHASE2[path[depth - 1]])) startPhase2(depth);
        return;
      }
      if (dist1(fl, tw, slice) > togo) return;
      const next = NEXT1[last];
      for (let k = 0; k < next.length; k++) {
        const m = next[k];
        path[depth] = m;
        phase1(depth + 1, togo - 1, T.flip[fl * 18 + m], T.twist[tw * 18 + m], (T.frtobr[slice * 24 * 18 + m] / 24) | 0, (m / 3) | 0);
        if (stop) return;
      }
    }
    for (let d1 = 0; d1 < bestLen && !stop; d1++) phase1(0, d1, flip0, twist0, slice0, 6);
    return { moves: best, nodes: Math.min(spent, nodeLimit) };
  }
  return { solve };
}

// ------------------------------------------------------------------ orientations
// Whole-cube rotations as facelet-string rewrites, from 3D geometry:
// a facelet is (2*normal + row/col offsets); rotating the cube permutes positions
// and relabels faces. Verified: a rotated cube parses, solves, and maps back.
const GEO: Record<string, { n: number[]; d: number[]; r: number[] }> = {
  U: { n: [0, 1, 0], d: [0, 0, 1], r: [1, 0, 0] },
  R: { n: [1, 0, 0], d: [0, -1, 0], r: [0, 0, -1] },
  F: { n: [0, 0, 1], d: [0, -1, 0], r: [1, 0, 0] },
  D: { n: [0, -1, 0], d: [0, 0, -1], r: [1, 0, 0] },
  L: { n: [-1, 0, 0], d: [0, -1, 0], r: [0, 0, 1] },
  B: { n: [0, 0, -1], d: [0, -1, 0], r: [-1, 0, 0] },
};
const POS_COORD: number[][] = [];
const COORD_POS = new Map<string, number>();
for (let f = 0; f < 6; f++) {
  const g = GEO[FACES[f]];
  for (let row = 0; row < 3; row++) for (let col = 0; col < 3; col++) {
    const c = [0, 1, 2].map((k) => 2 * g.n[k] + g.d[k] * (row - 1) + g.r[k] * (col - 1));
    const idx = f * 9 + row * 3 + col;
    POS_COORD[idx] = c;
    COORD_POS.set(c.join(','), idx);
  }
}
const matMul = (M: number[][], v: number[]): number[] => [0, 1, 2].map((i) => M[i][0] * v[0] + M[i][1] * v[1] + M[i][2] * v[2]);
const matTranspose = (M: number[][]): number[][] => [0, 1, 2].map((i) => [0, 1, 2].map((j) => M[j][i]));
const faceAtNormal = (v: number[]): string => {
  for (const f of FACES) if (GEO[f].n.join(',') === v.join(',')) return f;
  return '?';
};
interface Rotation { rotStr: (s: string) => string; moveMap: number[] }
function makeRotation(M: number[][]): Rotation {
  const Mi = matTranspose(M);
  const pi: Record<string, string> = {};
  for (const f of FACES) pi[f] = faceAtNormal(matMul(M, GEO[f].n));
  const srcPos = new Array<number>(54);
  for (let p = 0; p < 54; p++) srcPos[p] = COORD_POS.get(matMul(Mi, POS_COORD[p]).join(',')) ?? -1;
  const rotStr = (s: string): string => {
    const a = new Array<string>(54);
    for (let p = 0; p < 54; p++) a[p] = pi[s[srcPos[p]]];
    return a.join('');
  };
  const piInv: Record<string, string> = {};
  for (const f of FACES) piInv[pi[f]] = f;
  const moveMap = new Array<number>(18);
  for (let m = 0; m < 18; m++) {
    const f = FACES[(m / 3) | 0];
    moveMap[m] = FACES.indexOf(piInv[f]) * 3 + (m % 3);
  }
  return { rotStr, moveMap };
}
// The three axes: U/D, B/F (x-rotation), R/L (z-rotation) on top.
const ROTATIONS: Rotation[] = [
  makeRotation([[1, 0, 0], [0, 1, 0], [0, 0, 1]]),
  makeRotation([[1, 0, 0], [0, 0, -1], [0, 1, 0]]),
  makeRotation([[0, -1, 0], [1, 0, 0], [0, 0, 1]]),
];
interface Orientation { cube: CubeState; back: (ms: number[]) => number[] }
function orientationsOf(facelets: string): Orientation[] {
  const out: Orientation[] = [];
  for (const rot of ROTATIONS) {
    const rc = fromFacelets(rot.rotStr(facelets));
    if (rc === null) continue;
    const mm = rot.moveMap;
    out.push({ cube: rc, back: (ms) => ms.map((m) => mm[m]) });
    const inv = invertState(rc);
    out.push({ cube: inv, back: (ms) => invertMoves(ms).map((m) => mm[m]) });
  }
  return out;
}

// ------------------------------------------------------------------ driver
// Budgets are node counts only: the run is fully deterministic.
const TOTAL_NODES = 260_000_000;
const PER_CUBE_CAP = 45_000_000;
const FIRST_PASS_CAP = 8_000_000; // per orientation; a first solution is ~1M
const IMPROVE_FLOOR = 16; // stop shortening at 16 moves
const FRUITLESS_ROUNDS = 2;

function solveCube(solver: Solver, facelets: string, budget: number): { moves: number[]; spent: number } {
  const ors = orientationsOf(facelets);
  const cube = fromFacelets(facelets);
  if (cube === null) return { moves: [], spent: 0 };
  let best: number[] | null = null;
  let bestLen = 99;
  let spent = 0;
  // First pass: a first solution of at most 22 moves in every orientation.
  // Each call is capped so the pass as a whole cannot eat the cube's share.
  for (const o of ors) {
    const cap = Math.min(FIRST_PASS_CAP, Math.max(200_000, budget - spent));
    const r = solver.solve(o.cube, 22, cap, true);
    spent += r.nodes;
    if (r.moves !== null && r.moves.length < bestLen) {
      bestLen = r.moves.length;
      best = o.back(r.moves);
    }
  }
  // If some orientation failed to find one (never seen in practice), escalate.
  if (best === null) {
    for (const o of ors) {
      const r = solver.solve(o.cube, 26, Math.max(1_000_000, budget - spent), true);
      spent += r.nodes;
      if (r.moves !== null && r.moves.length < bestLen) {
        bestLen = r.moves.length;
        best = o.back(r.moves);
      }
      if (best !== null) break;
    }
  }
  // Improvement rounds: shorter and shorter, round-robin over orientations.
  let remaining = budget - spent;
  let fruitless = 0;
  while (remaining > 0 && bestLen > IMPROVE_FLOOR && fruitless < FRUITLESS_ROUNDS) {
    let improved = false;
    for (const o of ors) {
      if (remaining <= 0 || bestLen <= IMPROVE_FLOOR) break;
      const slice = Math.max(200_000, Math.floor(remaining / 3));
      const r = solver.solve(o.cube, bestLen - 1, slice, false);
      spent += r.nodes;
      remaining -= r.nodes;
      if (r.moves !== null && r.moves.length < bestLen) {
        bestLen = r.moves.length;
        best = o.back(r.moves);
        improved = true;
      }
    }
    fruitless = improved ? 0 : fruitless + 1;
  }
  if (best === null) return { moves: [], spent };
  // Safety: replay the solution on the cube before trusting it.
  const check = fromFacelets(facelets);
  if (check === null) return { moves: [], spent };
  for (const m of best) applyMove(check, m);
  return { moves: isSolved(check) ? best : [], spent };
}

function main(): void {
  const inputDir = process.env.MAKEFUN_INPUT_DIR ?? '/input';
  const outputDir = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
  const T = buildTables();
  const solver = makeSolver(T);
  const ids = readdirSync(inputDir).sort();
  let remaining = TOTAL_NODES;
  for (let k = 0; k < ids.length; k++) {
    const id = ids[k];
    const facelets = readFileSync(join(inputDir, id, 'cube.txt'), 'utf8').trim();
    const cubesLeft = ids.length - k;
    const budget = Math.max(0, Math.min(PER_CUBE_CAP, Math.floor(remaining / cubesLeft)));
    const { moves, spent } = solveCube(solver, facelets, budget);
    remaining -= spent;
    mkdirSync(join(outputDir, id), { recursive: true });
    writeFileSync(join(outputDir, id, 'solution.txt'), moves.map(moveName).join(' ') + '\n');
  }
}

main();

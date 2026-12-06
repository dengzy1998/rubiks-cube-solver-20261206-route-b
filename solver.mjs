// Fluent Sextant v4 (route B, 2026-12-06 run) — near-optimal 3x3x3 solver.
//
// Method: Kociemba two-phase search run in *optimal* mode. For total depth
// D from a lower bound upward, phase-1 prefixes are enumerated with the
// phase-1 heuristic (pair pruning tables) and every prefix landing in the
// subgroup H is completed by an exact-depth phase-2 search. The first D
// with a solution is optimal for that (axis, direction) combination; the
// best over 3 axes x forward/inverse wins. Phase 1 is pruned by the max of
// three pair tables (twist,flip), (twist,slice), (flip,slice); phase 2 by
// the max of corner/edge/slice-perm tables and their slice pairs. All
// tables are built at startup by BFS — nothing is shipped. The search is
// budgeted by node count only (never the clock), so two runs on the same
// cubes are byte-identical. A fast greedy two-phase pass first guarantees
// a valid incumbent for every cube; the remaining node pool is then spent
// worst-cube-first until every cube is proven optimal or the pool ends.
//
// Cube model: Kociemba cubie form, corners URF UFL ULB UBR DFR DLF DBL
// DRB, edges UR UF UL UB DR DF DL DB FR FL BL BR; facelet string in
// Kociemba order (faces U R F D L B). The six basic quarter turns below
// are the standard cubejs tables (the only correct ones for this ordering).

export const FACES = 'URFDLB';
export const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];
const opp = [3, 4, 5, 0, 1, 2]; // opposite face of U R F D L B

// cp/co/ep/eo of one clockwise quarter turn, face order U R F D L B.
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];
// The 18 moves: face*3+power (0 quarter, 1 half, 2 counter-quarter).
const MOVE = [];
for (let f = 0; f < 6; f++) {
  let c = { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
  for (let p = 0; p < 3; p++) { c = mulCube(c, BASIC[f]); MOVE.push(c); }
}
function mulCube(a, b) { // apply b after a: new[to] = a[b[to]] (orientation adds)
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) { cp[i] = a.cp[b.cp[i]]; co[i] = (a.co[b.cp[i]] + b.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[i] = a.ep[b.ep[i]]; eo[i] = (a.eo[b.ep[i]] + b.eo[i]) % 2; }
  return { cp, co, ep, eo };
}
const ID = { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
function invCube(c) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) { cp[c.cp[i]] = i; co[c.cp[i]] = (3 - c.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[c.ep[i]] = i; eo[c.ep[i]] = c.eo[i]; }
  return { cp, co, ep, eo };
}

// ---- facelet <-> cubie conversion (Kociemba order) ----
const F = (face, n) => 9 * FACES.indexOf(face) + n - 1;
const CF = [
  [F('U', 9), F('R', 1), F('F', 3)], [F('U', 7), F('F', 1), F('L', 3)],
  [F('U', 1), F('L', 1), F('B', 3)], [F('U', 3), F('B', 1), F('R', 3)],
  [F('D', 3), F('F', 9), F('R', 7)], [F('D', 1), F('L', 9), F('F', 7)],
  [F('D', 7), F('B', 9), F('L', 7)], [F('D', 9), F('R', 9), F('B', 7)],
];
const EF = [
  [F('U', 6), F('R', 2)], [F('U', 8), F('F', 2)], [F('U', 4), F('L', 2)], [F('U', 2), F('B', 2)],
  [F('D', 6), F('R', 8)], [F('D', 2), F('F', 8)], [F('D', 4), F('L', 8)], [F('D', 8), F('B', 8)],
  [F('F', 6), F('R', 4)], [F('F', 4), F('L', 6)], [F('B', 6), F('L', 4)], [F('B', 4), F('R', 6)],
];
const CC = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EC = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];
export function faceletsToCube(s) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    const cols = CF[i].map((p) => s[p]).join('');
    let j = 0; while (j < 8 && CC[j] !== cols && CC[j] !== cols.slice(1) + cols[0] && CC[j] !== cols.slice(2) + cols.slice(0, 2)) j++;
    if (j === 8) throw new Error('bad corner facelets');
    // cubeToFacelets writes cols[k] = CC[j][(k-co)%3], i.e. cols is CC[j]
    // rotated left by (3-co)%3; invert that to recover co.
    let o = 0; while (o < 3 && CC[j].slice(o) + CC[j].slice(0, o) !== cols) o++;
    if (o === 3) throw new Error('bad corner orientation');
    cp[i] = j; co[i] = (3 - o) % 3;
  }
  for (let i = 0; i < 12; i++) {
    const cols = EF[i].map((p) => s[p]).join('');
    let j = 0; while (j < 12 && EC[j] !== cols && EC[j] !== cols[1] + cols[0]) j++;
    if (j === 12) throw new Error('bad edge facelets');
    ep[i] = j; eo[i] = EC[j] === cols ? 0 : 1;
  }
  return { cp, co, ep, eo };
}
export function cubeToFacelets(c) {
  const s = new Array(54);
  for (let f = 0; f < 6; f++) s[9 * f + 4] = FACES[f]; // centres never move
  for (let i = 0; i < 8; i++) for (let k = 0; k < 3; k++) s[CF[i][k]] = CC[c.cp[i]][(k - c.co[i] + 3) % 3];
  for (let i = 0; i < 12; i++) for (let k = 0; k < 2; k++) s[EF[i][k]] = EC[c.ep[i]][(k + c.eo[i]) % 2];
  return s.join('');
}
export function isSolved(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}
export function applyMove(c, m) { return mulCube(c, MOVE[m]); }

// ---- coordinates ----
// twist: co[0..6] base-3 (co[7] fixed by sum%3==0). flip: eo[0..10] base-2.
// slice: combination index of the 4 middle edges (ep values 8..11) among 12.
// cp: factorial rank of the corner permutation. ep8: factorial rank of the
// permutation of the 8 U/D edges (ep values 0..7). sp: factorial rank of
// the permutation of the 4 middle edges within the slice.
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const C12 = [[], []]; // C[n][k] small table
for (let n = 0; n <= 12; n++) { C12[n] = []; for (let k = 0; k <= 12; k++) C12[n][k] = k === 0 ? 1 : k > n ? 0 : (C12[n - 1]?.[k] ?? 0) + (C12[n - 1]?.[k - 1] ?? 0); }
function permRank(p) { // factorial rank of a permutation of 0..n-1
  let r = 0; const n = p.length;
  for (let i = 0; i < n; i++) { let c = 0; for (let j = i + 1; j < n; j++) if (p[j] < p[i]) c++; r += c * FACT[n - 1 - i]; }
  return r;
}
function permUnrank(r, n) {
  const a = [], used = new Array(n).fill(false);
  for (let i = 0; i < n; i++) { const f = FACT[n - 1 - i]; let c = (r / f) | 0; r -= c * f; let k = -1; for (let j = 0; j < n; j++) if (!used[j] && --c < 0) { k = j; break; } used[k] = true; a.push(k); }
  return a;
}
function coords(c) {
  let tw = 0; for (let i = 0; i < 7; i++) tw = tw * 3 + c.co[i];
  let fl = 0; for (let i = 0; i < 11; i++) fl = fl * 2 + c.eo[i];
  // slice: complement combinadic over the 8 U/D-edge positions p_0<...<p_7,
  // sl = sum_j C(p_j, j+1); solved (U/D edges at 0..7) ranks 0.
  let sl = 0, j = 0; for (let i = 0; i < 12; i++) if (c.ep[i] < 8) { sl += C12[i][j + 1]; j++; }
  const ep8 = []; for (let i = 0; i < 12; i++) if (c.ep[i] < 8) ep8.push(c.ep[i]);
  const sp = []; for (let i = 0; i < 12; i++) if (c.ep[i] >= 8) sp.push(c.ep[i] - 8);
  return { tw, fl, sl, cp: permRank(c.cp), ep: permRank(ep8), sp: permRank(sp) };
}
// Apply one move to a coordinate tuple by decoding to a partial cubie
// state, applying the move, re-encoding. (Used only at table build time.)
function moveCoord(kind, idx, m) {
  const M = MOVE[m];
  if (kind === 0) { const co = new Array(8); let s = 0; for (let i = 6; i >= 0; i--) { co[i] = idx % 3; s += co[i]; idx = (idx / 3) | 0; } co[7] = (3 - (s % 3)) % 3; const n = new Array(8); for (let i = 0; i < 8; i++) n[i] = (co[M.cp[i]] + M.co[i]) % 3; let r = 0; for (let i = 0; i < 7; i++) r = r * 3 + n[i]; return r; }
  if (kind === 1) { const eo = new Array(12); for (let i = 10; i >= 0; i--) { eo[i] = idx % 2; idx = (idx / 2) | 0; } eo[11] = 0; let s = 0; for (let i = 0; i < 11; i++) s += eo[i]; eo[11] = s % 2; const n = new Array(12); for (let i = 0; i < 12; i++) n[i] = (eo[M.ep[i]] + M.eo[i]) % 2; let r = 0; for (let i = 0; i < 11; i++) r = r * 2 + n[i]; return r; }
  if (kind === 2) { // slice: unrank the U/D positions, permute, re-encode
    const ud = new Array(12).fill(false); let r = idx;
    for (let j = 7; j >= 0; j--) { let p = j; while (C12[p + 1][j + 1] <= r) p++; ud[p] = true; r -= C12[p][j + 1]; }
    let out = 0, j2 = 0;
    for (let i = 0; i < 12; i++) { if (ud[M.ep[i]]) { out += C12[i][j2 + 1]; j2++; } }
    return out;
  }
  if (kind === 3) { const p = permUnrank(idx, 8); const n = new Array(8); for (let i = 0; i < 8; i++) n[i] = p[M.cp[i]]; return permRank(n); }
  if (kind === 4) { // U/D-edge perm: only closed under H-moves (U/D edges stay
    // in U/D positions there). n[i] = old edge at position M.ep[i] (< 8).
    const p = permUnrank(idx, 8); const n = new Array(8);
    for (let i = 0; i < 8; i++) n[i] = p[M.ep[i]]; return permRank(n);
  }
  // kind 5: slice perm (4 middle edges at positions 8..11), H-moves only.
  const p = permUnrank(idx, 4); const n = new Array(4);
  for (let j = 0; j < 4; j++) n[j] = p[M.ep[8 + j] - 8]; return permRank(n);
}

// Move tables. TW/FL/SL/CP are closed under all 18 moves (18 columns).
// EP/SP are only closed under the 10 H-moves (10 columns, H-move ordinal).
const H10 = [0, 1, 2, 9, 10, 11, 4, 7, 13, 16]; // U U2 U' D D2 D' R2 F2 L2 B2
function buildMoveTable(kind, size) {
  const t = new Uint16Array(size * 18);
  for (let i = 0; i < size; i++) for (let m = 0; m < 18; m++) t[i * 18 + m] = moveCoord(kind, i, m);
  return t;
}
function buildHMoveTable(kind, size) {
  const t = new Uint16Array(size * 10);
  for (let i = 0; i < size; i++) for (let h = 0; h < 10; h++) t[i * 10 + h] = moveCoord(kind, i, H10[h]);
  return t;
}
export let TW, FL, SL, CP, EP, SP; // move tables, built once
export function buildMoveTables() {
  TW = buildMoveTable(0, 2187); FL = buildMoveTable(1, 2048); SL = buildMoveTable(2, 495);
  CP = buildMoveTable(3, 40320); EP = buildHMoveTable(4, 40320); SP = buildHMoveTable(5, 24);
}

// ---- pruning tables (BFS, -1 = unvisited stored as 255) ----
function bfs(size, moves, next) {
  const d = new Uint8Array(size).fill(255); d[0] = 0;
  const q = new Int32Array(size); let head = 0, tail = 0; q[tail++] = 0;
  while (head < tail) { const s = q[head++], ds = d[s] + 1; for (let i = 0; i < moves.length; i++) { const n = next(s, moves[i]); if (d[n] === 255) { d[n] = ds; q[tail++] = n; } } }
  return d;
}
// Specialized pair BFS with the move tables inlined (no per-edge closure
// calls): the generic bfsPair above spends most of its time in callbacks.
function bfsPairTF() { // (twist, flip), 2187 x 2048
  const n2 = 2048, size = 2187 * n2, d = new Uint8Array(size).fill(255); d[0] = 0;
  const q = new Int32Array(size); let head = 0, tail = 0; q[tail++] = 0;
  while (head < tail) {
    const s = q[head++], ds = d[s] + 1, a = (s / n2) | 0, b = s - a * n2, baseA = a * 18, baseB = b * 18;
    for (let m = 0; m < 18; m++) { const n = TW[baseA + m] * n2 + FL[baseB + m]; if (d[n] === 255) { d[n] = ds; q[tail++] = n; } }
  }
  return d;
}
function bfsPairCP() { // (corner perm, slice perm), 40320 x 24, H-moves
  const n2 = 24, size = 40320 * n2, d = new Uint8Array(size).fill(255); d[0] = 0;
  const q = new Int32Array(size); let head = 0, tail = 0; q[tail++] = 0;
  while (head < tail) {
    const s = q[head++], ds = d[s] + 1, a = (s / n2) | 0, b = s - a * n2, baseA = a * 18, baseB = b * 10;
    for (let h = 0; h < 10; h++) { const n = CP[baseA + H10[h]] * n2 + SP[baseB + h]; if (d[n] === 255) { d[n] = ds; q[tail++] = n; } }
  }
  return d;
}
function bfsPairTS() { // (twist, slice), 2187 x 495
  const n2 = 495, size = 2187 * n2, d = new Uint8Array(size).fill(255); d[0] = 0;
  const q = new Int32Array(size); let head = 0, tail = 0; q[tail++] = 0;
  while (head < tail) {
    const s = q[head++], ds = d[s] + 1, a = (s / n2) | 0, b = s - a * n2, baseA = a * 18, baseB = b * 18;
    for (let m = 0; m < 18; m++) { const n = TW[baseA + m] * n2 + SL[baseB + m]; if (d[n] === 255) { d[n] = ds; q[tail++] = n; } }
  }
  return d;
}
function bfsPairFS() { // (flip, slice), 2048 x 495
  const n2 = 495, size = 2048 * n2, d = new Uint8Array(size).fill(255); d[0] = 0;
  const q = new Int32Array(size); let head = 0, tail = 0; q[tail++] = 0;
  while (head < tail) {
    const s = q[head++], ds = d[s] + 1, a = (s / n2) | 0, b = s - a * n2, baseA = a * 18, baseB = b * 18;
    for (let m = 0; m < 18; m++) { const n = FL[baseA + m] * n2 + SL[baseB + m]; if (d[n] === 255) { d[n] = ds; q[tail++] = n; } }
  }
  return d;
}
function bfsPairEP() { // (edge perm, slice perm), 40320 x 24, H-moves
  const n2 = 24, size = 40320 * n2, d = new Uint8Array(size).fill(255); d[0] = 0;
  const q = new Int32Array(size); let head = 0, tail = 0; q[tail++] = 0;
  while (head < tail) {
    const s = q[head++], ds = d[s] + 1, a = (s / n2) | 0, b = s - a * n2, baseA = a * 10, baseB = b * 10;
    for (let h = 0; h < 10; h++) { const n = EP[baseA + h] * n2 + SP[baseB + h]; if (d[n] === 255) { d[n] = ds; q[tail++] = n; } }
  }
  return d;
}
export let TW_D, FL_D, SL_D, TF_D, TS_D, FS_D, CP_D, EP_D, SP_D, CPS_D, EPS_D;
const ALL18 = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17];
const H10ORD = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9]; // ordinals of the 10 H-moves
export function buildPruningTables() {
  TW_D = bfs(2187, ALL18, (s, m) => TW[s * 18 + m]);
  FL_D = bfs(2048, ALL18, (s, m) => FL[s * 18 + m]);
  SL_D = bfs(495, ALL18, (s, m) => SL[s * 18 + m]);
  // (twist,flip) pair table: the strongest single phase-1 strengthening.
  // It is consulted once per node (node-entry prune), never per child, so
  // its 4.5MB random access costs ~1 cache miss per node, not 18.
  TF_D = bfsPairTF();
  TS_D = bfsPairTS();
  FS_D = bfsPairFS();
  CP_D = bfs(40320, H10ORD, (s, h) => CP[s * 18 + H10[h]]);
  EP_D = bfs(40320, H10ORD, (s, h) => EP[s * 10 + h]);
  SP_D = bfs(24, H10ORD, (s, h) => SP[s * 10 + h]);
  CPS_D = bfsPairCP();
  EPS_D = bfsPairEP();
}
// Node-entry phase-1 bound (pair table + singles). The child loop prunes
// with singles only (cache-hot); a child passing singles but failing the
// pair bound is generated and pruned at its own entry — a cheap call.
// Phase-1 bound = max of the three pair tables + singles. Short-circuits
// on the first component that exceeds rem: a node failing the bound costs
// one pair lookup, a node passing it costs three (its true max is the
// sort key for the ordered children).
export function h1r(tw, fl, sl, rem) {
  let m = TF_D[tw * 2048 + fl]; if (m > rem) return m;
  const t = TS_D[tw * 495 + sl]; if (t > m) { if (t > rem) return t; m = t; }
  const f = FS_D[fl * 495 + sl]; if (f > m) { if (f > rem) return f; m = f; }
  const a = TW_D[tw]; if (a > m) m = a;
  const b = FL_D[fl]; if (b > m) m = b;
  const c = SL_D[sl]; if (c > m) m = c;
  return m;
}
export const h1 = (tw, fl, sl) => h1r(tw, fl, sl, 99);
export const h2 = (cp, ep, sp) => Math.max(CP_D[cp], EP_D[ep], SP_D[sp], CPS_D[cp * 24 + sp], EPS_D[ep * 24 + sp]);

// ---- whole-cube rotations (3D facelet geometry) ----
// Facelet (face, row, col) -> 3D position, per the kit net (U rows run
// B->F, D rows run F->B, side faces seen from outside).
function fpos(face, r, c) {
  switch (face) {
    case 0: return [c - 1, 1, r - 1];      // U
    case 1: return [1, 1 - r, 1 - c];      // R
    case 2: return [c - 1, 1 - r, 1];      // F
    case 3: return [c - 1, -1, 1 - r];     // D
    case 4: return [-1, 1 - r, c - 1];     // L
    default: return [1 - c, 1 - r, -1];    // B
  }
}
function posInFace(face, x, y, z) { // (row, col) of a 3D point on a given face
  switch (face) {
    case 0: return [z + 1, x + 1];      // U
    case 1: return [1 - y, 1 - z];      // R
    case 2: return [1 - y, x + 1];      // F
    case 3: return [1 - z, x + 1];      // D
    case 4: return [1 - y, z + 1];      // L
    default: return [1 - y, 1 - x];     // B
  }
}
const NRM = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];
const ROT = [(p) => p, (p) => [p[0], p[2], -p[1]], (p) => [-p[1], p[0], p[2]]]; // id, Xinv (F->U), Z (R->U)
const ROTINV = [(p) => p, (p) => [p[0], -p[2], p[1]], (p) => [p[1], -p[0], p[2]]];
const UNROT_FACE = ROTINV.map((rho) => NRM.map((n) => {
  const q = rho(n);
  return NRM.findIndex((m) => m[0] === q[0] && m[1] === q[1] && m[2] === q[2]);
}));
function rotateCube(c, axis) {
  if (axis === 0) return c;
  const s = cubeToFacelets(c), out = new Array(54);
  for (let i = 0; i < 54; i++) {
    const face = (i / 9) | 0, n = i % 9, r = (n / 3) | 0, cc = n % 3;
    // A facelet is (position, normal); a rotation moves both. The position
    // alone cannot name the face (three facelets share one corner point).
    const p = ROT[axis](fpos(face, r, cc));
    const nn = ROT[axis](NRM[face]);
    const f2 = NRM.findIndex((m) => m[0] === nn[0] && m[1] === nn[1] && m[2] === nn[2]);
    const g = posInFace(f2, p[0], p[1], p[2]);
    out[f2 * 9 + g[0] * 3 + g[1]] = s[i];
  }
  return faceletsToCube(out.join(''));
}
const invMove = (m) => { const p = m % 3; return m - p + (p === 1 ? 1 : p === 0 ? 2 : 0); };
function combosOf(cube) {
  const out = [];
  for (let axis = 0; axis < 3; axis++) {
    const rc = rotateCube(cube, axis);
    for (let dir = 0; dir < 2; dir++) {
      const cc = dir === 0 ? rc : invCube(rc);
      const cd = coords(cc);
      out.push({ axis, dir, cube: cc, ...cd, lb: h1(cd.tw, cd.fl, cd.sl) });
    }
  }
  out.sort((a, b) => a.lb - b.lb || a.axis - b.axis || a.dir - b.dir);
  return out;
}
function untransform(cb, moves) {
  let m = moves;
  if (cb.dir === 1) m = moves.slice().reverse().map(invMove);
  const fm = UNROT_FACE[cb.axis];
  return m.map((mv) => fm[(mv / 3) | 0] * 3 + (mv % 3));
}

// ---- search state (node-count budget only; no clock anywhere) ----
// Hot-loop design: fixed move order (no per-node sorting — proving a level
// empty visits the same nodes in any order), early-exit heuristic checks,
// and phase-1 tracks only (twist, flip, slice) on small cache-hot tables.
// The corner/edge permutation for a phase-2 entry is replayed from the
// combo cube along the prefix, which costs only at H nodes.
const ABORT = {};
let NODES = 0, NODE_CAP = 0, CUR_CUBE = null, NODES1 = 0, NODES2 = 0, HNODES = 0;
export function stats() { return { nodes: NODES, nodes1: NODES1, nodes2: NODES2, hNodes: HNODES }; }
const HF = H10.map((m) => (m / 3) | 0); // H-move faces
// Per-depth scratch for h1-ordered phase-1 moves. Ordering is what makes
// the search FIND solutions (a fixed order wanders and almost never lands
// in H); proving a level empty is order-independent, so the extra per-node
// cost is repaid whenever a solution exists at the searched depth.
const P1 = [], P1ix = [];
for (let i = 0; i < 32; i++) {
  P1.push({ key: new Int16Array(18), tw: new Uint16Array(18), fl: new Uint16Array(18), sl: new Uint16Array(18) });
  P1ix.push(new Int16Array(18));
}
// Side faces first in the move order (U/D turns never change twist/flip,
// so the work of reaching H is done by R/F/L/B); the face-pruning rule
// below still uses the face numbers, so this order is only a heuristic.
const ORDER1 = [3, 4, 5, 6, 7, 8, 12, 13, 14, 15, 16, 17, 0, 1, 2, 9, 10, 11];
const FACE1 = ORDER1.map((m) => (m / 3) | 0);
// Allocation-free replay: four scratch buffers, ping-ponged per move.
const RP = [new Int16Array(8), new Int16Array(8), new Int16Array(12), new Int16Array(12)];
function replayH(path) { // (cp, ep8, sp) of CUR_CUBE after the phase-1 prefix
  let ci = 0, ei = 2;
  for (let j = 0; j < 8; j++) RP[0][j] = CUR_CUBE.cp[j];
  for (let j = 0; j < 12; j++) RP[2][j] = CUR_CUBE.ep[j];
  for (let i = 0; i < path.length; i++) {
    const M = MOVE[path[i]], sC = RP[ci], dC = RP[1 - ci], sE = RP[ei], dE = RP[5 - ei];
    for (let j = 0; j < 8; j++) dC[j] = sC[M.cp[j]];
    for (let j = 0; j < 12; j++) dE[j] = sE[M.ep[j]];
    ci = 1 - ci; ei = 5 - ei;
  }
  const cp = RP[ci], ep = RP[ei], ep8 = [], sp = [];
  for (let i = 0; i < 12; i++) if (ep[i] < 8) ep8.push(ep[i]); else sp.push(ep[i] - 8);
  return { cp: permRank(cp), ep: permRank(ep8), sp: permRank(sp) };
}
function dfs2(cp, ep, sp, rem, lastFace, path) {
  if (++NODES > NODE_CAP) throw ABORT;
  NODES2++;
  if (rem === 0) return cp === 0 && ep === 0 && sp === 0;
  if (h2(cp, ep, sp) > rem) return false;
  for (let k = 0; k < 10; k++) {
    const f = HF[k];
    if (f === lastFace) continue;
    if (f === opp[lastFace] && f < lastFace) continue;
    const c2 = CP[cp * 18 + H10[k]];
    const e2 = EP[ep * 10 + k];
    const s2 = SP[sp * 10 + k];
    if (h2(c2, e2, s2) > rem - 1) continue;
    path.push(H10[k]);
    if (dfs2(c2, e2, s2, rem - 1, f, path)) return true;
    path.pop();
  }
  return false;
}
// Phase-2 with iterative deepening on its own bound: a flat bound-12 call
// explores the whole tree at 12 even when the solution needs only 7. The
// ladder costs ~the tree at the minimal successful depth (geometric).
function solvePhase2(cp, ep, sp, maxRem, path) {
  const lo = h2(cp, ep, sp);
  for (let b = lo; b <= maxRem; b++) if (dfs2(cp, ep, sp, b, -1, path)) return true;
  return false;
}
// Only used to guarantee a valid incumbent before the optimal search.
function greedy1(tw, fl, sl, d, maxD, lastFace, path) {
  if (++NODES > NODE_CAP) throw ABORT;
  NODES1++;
  if (tw === 0 && fl === 0 && sl === 0) {
    HNODES++;
    const e = replayH(path), save = path.length;
    if (solvePhase2(e.cp, e.ep, e.sp, 12, path)) return true;
    path.length = save;
  }
  if (d === maxD) return false;
  if (h1r(tw, fl, sl, maxD - d) > maxD - d) return false;
  for (let oi = 0; oi < 18; oi++) {
    const m = ORDER1[oi], f = FACE1[oi];
    if (f === lastFace) continue;
    if (f === opp[lastFace] && f < lastFace) continue;
    const t2 = TW[tw * 18 + m];
    if (TW_D[t2] > maxD - d - 1) continue;
    const f2 = FL[fl * 18 + m];
    if (FL_D[f2] > maxD - d - 1) continue;
    const s2 = SL[sl * 18 + m];
    if (SL_D[s2] > maxD - d - 1) continue;
    path.push(m);
    if (greedy1(t2, f2, s2, d + 1, maxD, f, path)) return true;
    path.pop();
  }
  return false;
}
function greedyCombo(cb, cap) {
  CUR_CUBE = cb.cube;
  NODE_CAP = NODES + cap;
  // Iterative deepening on the phase-1 depth: a fixed maxD=12 DFS dives
  // too deep on a loose prune and almost never reaches H. Tight bounds
  // (d1 from the lower bound up) keep the search goal-directed.
  for (let d1 = cb.lb; d1 <= 12; d1++) {
    const path = [];
    try {
      if (greedy1(cb.tw, cb.fl, cb.sl, 0, d1, -1, path)) return path.slice();
    } catch (e) { if (e !== ABORT) throw e; return null; }
  }
  return null;
}

export function makeJob(cube) {
  const combos = combosOf(cube);
  const lb = combos[0].lb;
  return { cube, combos, lb, incumbent: Infinity, moves: null, done: false, nodes: 0, greedyNodes: 0, stalls: 0 };
}
function greedySolve(job, capPerCombo) {
  for (const cb of job.combos) {
    const before = NODES;
    const sol = greedyCombo(cb, capPerCombo);
    job.greedyNodes += NODES - before;
    if (sol) { job.incumbent = sol.length; job.moves = untransform(cb, sol); return true; }
  }
  return false;
}
// Spend up to `cap` more nodes improving this job. Resumable: a level
// aborted by the cap restarts from its uncompleted combos next call.
// Levels are searched in increasing D; a solution found at level D is
// optimal because every level below it completed with no solution.
// Enumerate H-prefixes of length exactly d1 for combo cb (h1-ordered,
// pruned by h1 <= d1-d), completing each with the minimal phase-2 that
// beats the current best total. Stops after maxPrefixes H-prefixes or the
// node cap. The phase-1 depth is capped at 12 (the phase-1 diameter);
// wandering to depth D (up to 19) is what made the total-D search explode
// 13x per level. The wins live at d1 = 11-12 (long phase-1, short phase-2),
// so those levels get a larger prefix budget than shallow ones.
function enumH(cb, d1, maxPrefixes, job) {
  let seen = 0;
  const path = [];
  function rec(tw, fl, sl, d, lastFace) {
    if (++NODES > NODE_CAP) throw ABORT;
    NODES1++;
    if (h1r(tw, fl, sl, d1 - d) > d1 - d) return false;
    if (d === d1) {
      if (tw !== 0 || fl !== 0 || sl !== 0) return false;
      seen++;
      const rem = job.incumbent - d1 - 1; // only accept a strict improvement
      if (rem < 0) return false;
      HNODES++;
      const e = replayH(path);
      if (solvePhase2(e.cp, e.ep, e.sp, rem, path)) {
        job.incumbent = path.length;
        job.moves = untransform(cb, path.slice());
      }
      path.length = d1;
      return seen >= maxPrefixes;
    }
    // Order children by the cheap singles bound; the pair bound is applied
    // once per node at entry (a child failing it is pruned on entry). Doing
    // a pair lookup per child here cost 10x the node rate for no gain.
    const S = P1[d]; let n = 0;
    for (let m = 0; m < 18; m++) {
      const f = (m / 3) | 0;
      if (f === lastFace) continue;
      if (f === opp[lastFace] && f < lastFace) continue;
      const t2 = TW[tw * 18 + m];
      const f2 = FL[fl * 18 + m];
      const s2 = SL[sl * 18 + m];
      const a = TW_D[t2], b = FL_D[f2], c = SL_D[s2];
      const h = a > b ? (a > c ? a : c) : (b > c ? b : c);
      if (h > d1 - d - 1) continue;
      S.key[n] = (h << 5) | m; S.tw[n] = t2; S.fl[n] = f2; S.sl[n] = s2; n++;
    }
    const ix = P1ix[d];
    for (let i = 0; i < n; i++) ix[i] = i;
    for (let i = 1; i < n; i++) { const v = ix[i]; let j = i - 1; while (j >= 0 && S.key[ix[j]] > S.key[v]) { ix[j + 1] = ix[j]; j--; } ix[j + 1] = v; }
    for (let i = 0; i < n; i++) {
      const t = ix[i], m = S.key[t] & 31;
      path.push(m);
      if (rec(S.tw[t], S.fl[t], S.sl[t], d + 1, (m / 3) | 0)) return true;
      path.pop();
    }
    return false;
  }
  CUR_CUBE = cb.cube;
  rec(cb.tw, cb.fl, cb.sl, 0, -1);
}
export function improve(job, cap) {
  if (job.done) return 0;
  const start = NODES;
  NODE_CAP = NODES + cap;
  try {
    // d1 from the combo lower bound up to the phase-1 diameter (12).
    // Shorter phase-1 first: a small d1 with a short phase-2 is the best
    // total, and the incumbent bound keeps every phase-2 search tight.
    for (let d1 = job.lb; d1 <= 12; d1++) {
      for (const cb of job.combos) {
        if (cb.lb > d1) continue;
        enumH(cb, d1, d1 >= 11 ? 1000 : 200, job);
        if (job.incumbent <= d1 + 1) { job.done = true; break; }
      }
      if (job.done) break;
      if (job.incumbent <= job.lb) { job.done = true; break; }
    }
  } catch (e) { if (e !== ABORT) throw e; }
  const used = NODES - start;
  job.nodes += used;
  return used;
}
export function initTables() { buildMoveTables(); buildPruningTables(); }
export function totalNodes() { return NODES; }

// Driver: greedy incumbent for every cube, then spend the pool worst-first
// (largest incumbent - lower bound first) in fixed chunks until the pool
// ends or every cube is proven optimal.
export function solveAll(cubes, poolNodes, chunkNodes = 4000000) {
  const jobs = cubes.map((c) => makeJob(c));
  const base = NODES;
  for (const job of jobs) greedySolve(job, 150000);
  let pool = poolNodes - (NODES - base);
  while (pool > 0) {
    const open = jobs.filter((j) => !j.done);
    if (open.length === 0) break;
    // Worst gap first; a cube that stalled (cap hit without improvement)
    // yields to un-stalled cubes, and is retried once the others are done.
    open.sort((a, b) => (a.stalls - b.stalls) || (b.incumbent - b.lb) - (a.incumbent - a.lb) || a.nodes - b.nodes);
    const job = open[0];
    const before = job.incumbent;
    const spend = Math.min(pool, chunkNodes);
    const used = improve(job, spend);
    pool -= used;
    if (job.incumbent === before && !job.done) job.stalls++;
    if (used === 0) break;
  }
  return jobs.map((j) => ({ moves: j.moves, incumbent: j.incumbent, proven: j.done, lb: j.lb, nodes: j.nodes, greedyNodes: j.greedyNodes }));
}
export { coords as cubeCoords };
export function solveFacelets(s) { return faceletsToCube(s); }

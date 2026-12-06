// Rubik's Cube solver: Kociemba two-phase algorithm, written from scratch.
// Input : <input>/<instance>/cube.txt   (54 facelets, order U R F D L B)
// Output: <output>/<instance>/solution.txt (space-separated HTM moves)
// Deterministic: fixed node budget per cube, no wall-clock cutoffs, no RNG.
import { existsSync, mkdirSync, readdirSync, readFileSync, statSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------- tuning ---
const NODE_BUDGET = 2500000; // DFS nodes (phase 1 + phase 2) per attempt
const MAX_PHASE1 = 12;       // longest phase-1 prefix we enumerate
const PHASE2_NODE_CAP = 300000; // per phase-1 leaf, so one leaf cannot eat all

// ----------------------------------------------------------------- faces ---
// Face indices: 0=U 1=R 2=F 3=D 4=L 5=B.  Axis of a face is face % 3.
const FACE_LETTER = ['U', 'R', 'F', 'D', 'L', 'B'];
// 18 moves: index = face * 3 + (power - 1), power 1 = clockwise quarter,
// 2 = half turn, 3 = counter-clockwise quarter (half-turn metric).
const MOVE_FACE = new Int8Array(18);
const MOVE_POWER = new Int8Array(18);
const MOVE_NAME = [];
for (let f = 0; f < 6; f++) {
  for (let p = 1; p <= 3; p++) {
    MOVE_FACE[f * 3 + p - 1] = f;
    MOVE_POWER[f * 3 + p - 1] = p;
    MOVE_NAME.push(FACE_LETTER[f] + (p === 2 ? '2' : p === 3 ? "'" : ''));
  }
}
// Phase-2 moves keep the cube inside G1 = <U, D, R2, F2, L2, B2>.
const PHASE2_MOVES = [0, 1, 2, 9, 10, 11, 4, 7, 13, 16]; // U U2 U' D D2 D' R2 F2 L2 B2

// ------------------------------------------------------- cubie geometry ----
// Coordinates: x = right, y = up, z = front.  Corner order:
// URF UFL ULB UBR DFR DLF DBL DRB.  Edge order:
// UR UF UL UB DR DF DL DB FR FL BL BR (last four are the slice edges).
const CORNER_POS = [
  [1, 1, 1], [-1, 1, 1], [-1, 1, -1], [1, 1, -1],
  [1, -1, 1], [-1, -1, 1], [-1, -1, -1], [1, -1, -1],
];
const EDGE_POS = [
  [1, 1, 0], [0, 1, 1], [-1, 1, 0], [0, 1, -1],
  [1, -1, 0], [0, -1, 1], [-1, -1, 0], [0, -1, -1],
  [1, 0, 1], [-1, 0, 1], [-1, 0, -1], [1, 0, -1],
];
// Sticker directions of each position, primary (U/D, resp. F/B) face first.
const U_DIR = [0, 1, 0], D_DIR = [0, -1, 0], R_DIR = [1, 0, 0];
const L_DIR = [-1, 0, 0], F_DIR = [0, 0, 1], B_DIR = [0, 0, -1];
const CORNER_DIRS = [
  [U_DIR, R_DIR, F_DIR], [U_DIR, F_DIR, L_DIR],
  [U_DIR, L_DIR, B_DIR], [U_DIR, B_DIR, R_DIR],
  [D_DIR, F_DIR, R_DIR], [D_DIR, L_DIR, F_DIR],
  [D_DIR, B_DIR, L_DIR], [D_DIR, R_DIR, B_DIR],
];
const EDGE_DIRS = [
  [U_DIR, R_DIR], [U_DIR, F_DIR], [U_DIR, L_DIR], [U_DIR, B_DIR],
  [D_DIR, R_DIR], [D_DIR, F_DIR], [D_DIR, L_DIR], [D_DIR, B_DIR],
  [F_DIR, R_DIR], [F_DIR, L_DIR], [B_DIR, L_DIR], [B_DIR, R_DIR],
];

// Clockwise quarter turn of a vector around the outward normal of `face`.
function rotateVec(face, v) {
  const x = v[0], y = v[1], z = v[2];
  switch (face) {
    case 0: return [-z, y, x];   // U
    case 3: return [z, y, -x];   // D
    case 1: return [x, z, -y];   // R
    case 4: return [x, -z, y];   // L
    case 2: return [y, -x, z];   // F
    default: return [-y, x, z];  // B
  }
}
function layerCoord(face, pos) {
  if (face === 0 || face === 3) return pos[1];
  if (face === 1 || face === 4) return pos[0];
  return pos[2];
}
function layerSign(face) { return face < 3 ? 1 : -1; }
function sameVec(a, b) { return a[0] === b[0] && a[1] === b[1] && a[2] === b[2]; }

// For each basic face turn, derive where every cubie comes from and how its
// orientation index transforms, purely from the 3D geometry above.
// cornerSrc[face][dest] = source position; cornerOri[face][dest][old] = new.
const cornerSrc = [], cornerOri = [], edgeSrc = [], edgeOri = [];
for (let face = 0; face < 6; face++) {
  const cs = new Int8Array(8), co = [], es = new Int8Array(12), eo = [];
  for (let dest = 0; dest < 8; dest++) {
    let src = dest;
    if (layerCoord(face, CORNER_POS[dest]) === layerSign(face)) {
      // Inverse-rotate the destination to find which cubie lands here.
      let p = CORNER_POS[dest];
      p = rotateVec(face, rotateVec(face, rotateVec(face, p)));
      for (let j = 0; j < 8; j++) if (sameVec(CORNER_POS[j], p)) src = j;
    }
    cs[dest] = src;
    const map = new Int8Array(3);
    for (let old = 0; old < 3; old++) {
      let dir = CORNER_DIRS[src][old];
      if (layerCoord(face, CORNER_POS[src]) === layerSign(face)) dir = rotateVec(face, dir);
      for (let k = 0; k < 3; k++) if (sameVec(CORNER_DIRS[dest][k], dir)) map[old] = k;
    }
    co.push(map);
  }
  for (let dest = 0; dest < 12; dest++) {
    let src = dest;
    if (layerCoord(face, EDGE_POS[dest]) === layerSign(face)) {
      let p = EDGE_POS[dest];
      p = rotateVec(face, rotateVec(face, rotateVec(face, p)));
      for (let j = 0; j < 12; j++) if (sameVec(EDGE_POS[j], p)) src = j;
    }
    es[dest] = src;
    const map = new Int8Array(2);
    for (let old = 0; old < 2; old++) {
      let dir = EDGE_DIRS[src][old];
      if (layerCoord(face, EDGE_POS[src]) === layerSign(face)) dir = rotateVec(face, dir);
      for (let k = 0; k < 2; k++) if (sameVec(EDGE_DIRS[dest][k], dir)) map[old] = k;
    }
    eo.push(map);
  }
  cornerSrc.push(cs); cornerOri.push(co); edgeSrc.push(es); edgeOri.push(eo);
}

// Apply one of the 18 moves to a cubie state {cp, co, ep, eo} in place.
const tmpCp = new Int8Array(8), tmpCo = new Int8Array(8);
const tmpEp = new Int8Array(12), tmpEo = new Int8Array(12);
function applyMove(state, move) {
  const face = MOVE_FACE[move];
  for (let n = 0; n < MOVE_POWER[move]; n++) {
    const cs = cornerSrc[face], co = cornerOri[face];
    const es = edgeSrc[face], eo = edgeOri[face];
    for (let i = 0; i < 8; i++) {
      tmpCp[i] = state.cp[cs[i]];
      tmpCo[i] = co[i][state.co[cs[i]]];
    }
    for (let i = 0; i < 12; i++) {
      tmpEp[i] = state.ep[es[i]];
      tmpEo[i] = eo[i][state.eo[es[i]]];
    }
    state.cp.set(tmpCp); state.co.set(tmpCo);
    state.ep.set(tmpEp); state.eo.set(tmpEo);
  }
}
function solvedState() {
  return {
    cp: new Int8Array([0, 1, 2, 3, 4, 5, 6, 7]),
    co: new Int8Array(8),
    ep: new Int8Array([0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]),
    eo: new Int8Array(12),
  };
}
// ------------------------------------------------------------ facelet in ---
// Facelet indices (U1..U9, R1..R9, F1..F9, D1..D9, L1..L9, B1..B9).
const CORNER_FACELET = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const EDGE_FACELET = [
  [5, 10], [7, 19], [3, 37], [1, 46],
  [32, 16], [28, 25], [30, 43], [34, 52],
  [23, 12], [21, 41], [50, 39], [48, 14],
];
const CORNER_COLORS = [
  [0, 1, 2], [0, 2, 4], [0, 4, 5], [0, 5, 1],
  [3, 2, 1], [3, 4, 2], [3, 5, 4], [3, 1, 5],
];
const EDGE_COLORS = [
  [0, 1], [0, 2], [0, 4], [0, 5],
  [3, 1], [3, 2], [3, 4], [3, 5],
  [2, 1], [2, 4], [5, 4], [5, 1],
];

function parseCube(text) {
  const chars = [];
  for (const ch of text) {
    const c = ch.toUpperCase();
    if ('URFDLB'.includes(c)) chars.push(c);
    if (chars.length === 54) break;
  }
  if (chars.length < 54) throw new Error('cube.txt: expected 54 facelets');
  // Map each colour letter to a face via the centres, so a cube presented
  // in a rotated orientation still parses against fixed centres.
  const colorOf = {};
  let centresOk = true;
  for (let f = 0; f < 6; f++) {
    const c = chars[f * 9 + 4];
    if (colorOf[c] !== undefined) centresOk = false;
    colorOf[c] = f;
  }
  const facelet = new Int8Array(54);
  for (let i = 0; i < 54; i++) {
    facelet[i] = centresOk ? colorOf[chars[i]] : 'URFDLB'.indexOf(chars[i]);
  }
  const state = solvedState();
  for (let i = 0; i < 8; i++) {
    const c = [facelet[CORNER_FACELET[i][0]], facelet[CORNER_FACELET[i][1]], facelet[CORNER_FACELET[i][2]]];
    let ori = 0;
    for (let k = 0; k < 3; k++) if (c[k] === 0 || c[k] === 3) ori = k;
    const seq = [c[ori], c[(ori + 1) % 3], c[(ori + 2) % 3]];
    let cubie = -1;
    for (let j = 0; j < 8; j++) {
      if (CORNER_COLORS[j][0] === seq[0] && CORNER_COLORS[j][1] === seq[1] && CORNER_COLORS[j][2] === seq[2]) cubie = j;
    }
    if (cubie < 0) throw new Error('cube.txt: unknown corner at position ' + i);
    state.cp[i] = cubie;
    state.co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const c = [facelet[EDGE_FACELET[i][0]], facelet[EDGE_FACELET[i][1]]];
    let cubie = -1;
    for (let j = 0; j < 12; j++) {
      const e = EDGE_COLORS[j];
      if ((e[0] === c[0] && e[1] === c[1]) || (e[0] === c[1] && e[1] === c[0])) cubie = j;
    }
    if (cubie < 0) throw new Error('cube.txt: unknown edge at position ' + i);
    state.ep[i] = cubie;
    state.eo[i] = c[0] === EDGE_COLORS[cubie][0] ? 0 : 1;
  }
  return state;
}

// ------------------------------------------------------------- coordinates -
// Phase 1 coordinates: corner twist (3^7), edge flip (2^11), and the set of
// positions occupied by the four slice edges (C(12,4) = 495).  The cube is
// in G1 exactly when twist = 0, flip = 0 and slice = SLICE_GOAL.
// Phase 2 coordinates: corner permutation (8!), UD-edge permutation (8!),
// slice-edge permutation (4!).
const SLICE_GOAL = 494; // slice edges in positions 8,9,10,11

const BINOM = [];
for (let n = 0; n <= 12; n++) {
  BINOM.push(new Int32Array(13));
  BINOM[n][0] = 1;
  for (let k = 1; k <= n; k++) BINOM[n][k] = BINOM[n - 1][k - 1] + BINOM[n - 1][k];
}
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];

function encodeTwist(co) {
  let v = 0;
  for (let i = 0; i < 7; i++) v = v * 3 + co[i];
  return v;
}
function decodeTwist(v, co) {
  let sum = 0;
  for (let i = 6; i >= 0; i--) { co[i] = v % 3; sum += co[i]; v = (v / 3) | 0; }
  co[7] = (3 - (sum % 3)) % 3;
}
function encodeFlip(eo) {
  let v = 0;
  for (let i = 0; i < 11; i++) v = (v << 1) | eo[i];
  return v;
}
function decodeFlip(v, eo) {
  let sum = 0;
  for (let i = 10; i >= 0; i--) { eo[i] = v & 1; sum += eo[i]; v >>= 1; }
  eo[11] = sum & 1;
}
function encodeSlice(ep) {
  let rank = 0, k = 0;
  for (let i = 0; i < 12; i++) {
    if (ep[i] >= 8) { rank += BINOM[i][k + 1]; k++; }
  }
  return rank;
}
function decodeSlicePositions(rank, out) {
  let r = rank;
  for (let k = 4; k >= 1; k--) {
    let p = k - 1;
    while (BINOM[p + 1][k] <= r) p++;
    out[k - 1] = p;
    r -= BINOM[p][k];
  }
}
// Lehmer-code rank of a permutation stored in arr[off .. off+n).
function encodePerm(arr, off, n, base) {
  let rank = 0;
  for (let i = 0; i < n; i++) {
    let smallerRight = 0;
    for (let j = i + 1; j < n; j++) if (arr[off + j] < arr[off + i]) smallerRight++;
    rank += smallerRight * FACT[n - 1 - i];
  }
  return rank + (base || 0);
}
function decodePerm(rank, n, out, off, base) {
  const avail = [];
  for (let i = 0; i < n; i++) avail.push(i + (base || 0));
  let r = rank;
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const idx = (r / f) | 0;
    r -= idx * f;
    out[off + i] = avail.splice(idx, 1)[0];
  }
}

// ------------------------------------------------------------ move tables --
const twistMove = new Uint16Array(2187 * 18);
const flipMove = new Uint16Array(2048 * 18);
const sliceMove = new Uint16Array(495 * 18);
const cornerPermMove = new Uint16Array(40320 * 10);
const cornerPermMove18 = new Uint16Array(40320 * 18); // tracked through phase 1
const udEdgePermMove = new Uint16Array(40320 * 10);
const slicePermMove = new Uint16Array(24 * 10);

function buildMoveTables() {
  const st = solvedState();
  for (let t = 0; t < 2187; t++) {
    decodeTwist(t, st.co);
    const base = Int8Array.from(st.co);
    for (let m = 0; m < 18; m++) {
      st.co.set(base);
      st.cp.set([0, 1, 2, 3, 4, 5, 6, 7]);
      st.ep.set([0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]);
      st.eo.fill(0);
      applyMove(st, m);
      twistMove[t * 18 + m] = encodeTwist(st.co);
    }
  }
  for (let f = 0; f < 2048; f++) {
    decodeFlip(f, st.eo);
    const base = Int8Array.from(st.eo);
    for (let m = 0; m < 18; m++) {
      st.eo.set(base);
      st.cp.set([0, 1, 2, 3, 4, 5, 6, 7]);
      st.co.fill(0);
      st.ep.set([0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]);
      applyMove(st, m);
      flipMove[f * 18 + m] = encodeFlip(st.eo);
    }
  }
  const pos = new Int8Array(4);
  for (let s = 0; s < 495; s++) {
    decodeSlicePositions(s, pos);
    const baseEp = new Int8Array(12).fill(-1);
    for (let k = 0; k < 4; k++) baseEp[pos[k]] = 8 + k;
    let next = 0;
    for (let i = 0; i < 12; i++) if (baseEp[i] < 0) baseEp[i] = next++;
    for (let m = 0; m < 18; m++) {
      st.ep.set(baseEp);
      st.cp.set([0, 1, 2, 3, 4, 5, 6, 7]);
      st.co.fill(0); st.eo.fill(0);
      applyMove(st, m);
      sliceMove[s * 18 + m] = encodeSlice(st.ep);
    }
  }
  // Corner permutation under all 18 moves (tracked through phase 1 so a
  // leaf needs no re-simulation), plus the phase-2 permutation tables.
  const phase2Index = new Int8Array(18).fill(-1);
  for (let i = 0; i < 10; i++) phase2Index[PHASE2_MOVES[i]] = i;
  for (let p = 0; p < 40320; p++) {
    decodePerm(p, 8, st.cp, 0, 0);
    const baseCp = Int8Array.from(st.cp);
    for (let m = 0; m < 18; m++) {
      st.cp.set(baseCp);
      st.co.fill(0); st.eo.fill(0);
      st.ep.set([0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]);
      applyMove(st, m);
      const coord = encodePerm(st.cp, 0, 8, 0);
      cornerPermMove18[p * 18 + m] = coord;
      if (phase2Index[m] >= 0) cornerPermMove[p * 10 + phase2Index[m]] = coord;
    }
    decodePerm(p, 8, st.ep, 0, 0);
    for (let i = 8; i < 12; i++) st.ep[i] = i;
    const baseEp = Int8Array.from(st.ep);
    for (let i = 0; i < 10; i++) {
      st.ep.set(baseEp);
      st.cp.set([0, 1, 2, 3, 4, 5, 6, 7]);
      st.co.fill(0); st.eo.fill(0);
      applyMove(st, PHASE2_MOVES[i]);
      udEdgePermMove[p * 10 + i] = encodePerm(st.ep, 0, 8, 0);
    }
  }
  for (let p = 0; p < 24; p++) {
    decodePerm(p, 4, st.ep, 8, 8);
    for (let i = 0; i < 8; i++) st.ep[i] = i;
    const baseEp = Int8Array.from(st.ep);
    for (let i = 0; i < 10; i++) {
      st.ep.set(baseEp);
      st.cp.set([0, 1, 2, 3, 4, 5, 6, 7]);
      st.co.fill(0); st.eo.fill(0);
      applyMove(st, PHASE2_MOVES[i]);
      // Rank of the slice permutation: values are 8..11, rank by relative order.
      let rank = 0;
      for (let a = 0; a < 4; a++) {
        let smaller = 0;
        for (let b = a + 1; b < 4; b++) if (st.ep[8 + b] < st.ep[8 + a]) smaller++;
        rank += smaller * FACT[3 - a];
      }
      slicePermMove[p * 10 + i] = rank;
    }
  }
}

// ----------------------------------------------------------- pruning BFS ---
// Exact distances in projected coordinate pairs, found by BFS from the goal.
// Each is an admissible lower bound for its phase, so max() of the pair of
// tables for a phase prunes the DFS safely.
const pruneTwistSlice = new Int8Array(2187 * 495);
const pruneFlipSlice = new Int8Array(2048 * 495);
const pruneTwistFlip = new Int8Array(2187 * 2048);
const pruneCornerSlice = new Int8Array(40320 * 24);
const pruneUdSlice = new Int8Array(40320 * 24);

function bfsPhase1(table, sizeA, moveA, goalA) {
  table.fill(-1);
  const queue = new Int32Array(sizeA * 495);
  let head = 0, tail = 0;
  const start = goalA * 495 + SLICE_GOAL;
  table[start] = 0;
  queue[tail++] = start;
  while (head < tail) {
    const idx = queue[head++];
    const a = (idx / 495) | 0;
    const s = idx - a * 495;
    const d = table[idx] + 1;
    const aBase = a * 18, sBase = s * 18;
    for (let m = 0; m < 18; m++) {
      const nIdx = moveA[aBase + m] * 495 + sliceMove[sBase + m];
      if (table[nIdx] < 0) {
        table[nIdx] = d;
        queue[tail++] = nIdx;
      }
    }
  }
}
function bfsPhase2(table, moveA) {
  table.fill(-1);
  const queue = new Int32Array(40320 * 24);
  let head = 0, tail = 0;
  table[0] = 0;
  queue[tail++] = 0;
  while (head < tail) {
    const idx = queue[head++];
    const a = (idx / 24) | 0;
    const s = idx - a * 24;
    const d = table[idx] + 1;
    const aBase = a * 10, sBase = s * 10;
    for (let i = 0; i < 10; i++) {
      const nIdx = moveA[aBase + i] * 24 + slicePermMove[sBase + i];
      if (table[nIdx] < 0) {
        table[nIdx] = d;
        queue[tail++] = nIdx;
      }
    }
  }
}
function bfsTwistFlip() {
  pruneTwistFlip.fill(-1);
  const queue = new Int32Array(2187 * 2048);
  let head = 0, tail = 0;
  pruneTwistFlip[0] = 0;
  queue[tail++] = 0;
  while (head < tail) {
    const idx = queue[head++];
    const t = (idx / 2048) | 0;
    const f = idx - t * 2048;
    const d = pruneTwistFlip[idx] + 1;
    const tBase = t * 18, fBase = f * 18;
    for (let m = 0; m < 18; m++) {
      const nIdx = twistMove[tBase + m] * 2048 + flipMove[fBase + m];
      if (pruneTwistFlip[nIdx] < 0) {
        pruneTwistFlip[nIdx] = d;
        queue[tail++] = nIdx;
      }
    }
  }
}
function buildPruningTables() {
  bfsPhase1(pruneTwistSlice, 2187, twistMove, 0);
  bfsPhase1(pruneFlipSlice, 2048, flipMove, 0);
  bfsTwistFlip();
  bfsPhase2(pruneCornerSlice, cornerPermMove);
  bfsPhase2(pruneUdSlice, udEdgePermMove);
}

// Move-ordering restriction: never turn the same face twice in a row, and
// for a commuting opposite pair keep one canonical order (U before D,
// R before L, F before B).  Every sequence has an equivalent canonical form
// no longer than itself, so this loses no optimal solutions.
function moveAllowed(prevFace, face) {
  if (face === prevFace) return false;
  if (prevFace >= 0 && face % 3 === prevFace % 3 && face < prevFace) return false;
  return true;
}

// ----------------------------------------------------------------- search --
// Enumerate phase-1 prefixes of increasing length; for every prefix that
// lands in G1, run a branch-and-bound phase-2 search that only accepts a
// total shorter than the best solution so far.  A fixed node budget bounds
// the work per cube (deterministic, independent of machine speed).
const cand1Move = [], cand1Score = [], cand1Twist = [], cand1Flip = [], cand1Slice = [], cand1Cp = [];
for (let d = 0; d <= MAX_PHASE1 + 1; d++) {
  cand1Move.push(new Int8Array(18));
  cand1Score.push(new Int8Array(18));
  cand1Twist.push(new Int32Array(18));
  cand1Flip.push(new Int32Array(18));
  cand1Slice.push(new Int32Array(18));
  cand1Cp.push(new Int32Array(18));
}
const cand2Move = [], cand2Score = [], cand2Cp = [], cand2Ud = [], cand2Sp = [];
for (let d = 0; d < 32; d++) {
  cand2Move.push(new Int8Array(10));
  cand2Score.push(new Int8Array(10));
  cand2Cp.push(new Int32Array(10));
  cand2Ud.push(new Int32Array(10));
  cand2Sp.push(new Int32Array(10));
}

function solveDirection(initial) {
  const twist0 = encodeTwist(initial.co);
  const flip0 = encodeFlip(initial.eo);
  const slice0 = encodeSlice(initial.ep);
  if (twist0 === 0 && flip0 === 0 && slice0 === SLICE_GOAL) {
    // Already in G1; still may need phase 2 unless fully solved.
    let solved = true;
    for (let i = 0; i < 8; i++) if (initial.cp[i] !== i) solved = false;
    for (let i = 0; i < 12; i++) if (initial.ep[i] !== i) solved = false;
    if (solved) return [];
  }
  let best = 100;
  let bestMoves = null;
  let nodes = 0;
  let currentBudget = NODE_BUDGET;
  let aborted = false;
  const path1 = new Int8Array(MAX_PHASE1 + 2);

  // Phase 2: branch and bound from a G1 state, seeking < p2Best moves.
  let p2Best = 0, p2Nodes = 0, p2Aborted = false;
  const path2 = new Int8Array(32);
  const bestPath2 = new Int8Array(32);
  function dfs2(cp, ud, sp, used, prevFace) {
    nodes++; p2Nodes++;
    if (nodes > currentBudget) { aborted = true; return; }
    if (p2Nodes > PHASE2_NODE_CAP) { p2Aborted = true; return; }
    if (cp === 0 && ud === 0 && sp === 0) {
      if (used < p2Best) {
        p2Best = used;
        for (let i = 0; i < used; i++) bestPath2[i] = path2[i];
      }
      return;
    }
    const lb = Math.max(pruneCornerSlice[cp * 24 + sp], pruneUdSlice[ud * 24 + sp]);
    if (used + lb >= p2Best) return;
    const moves = cand2Move[used], scores = cand2Score[used];
    const cps = cand2Cp[used], uds = cand2Ud[used], sps = cand2Sp[used];
    let count = 0;
    const cpBase = cp * 10, udBase = ud * 10, spBase = sp * 10;
    for (let i = 0; i < 10; i++) {
      const move = PHASE2_MOVES[i];
      if (!moveAllowed(prevFace, MOVE_FACE[move])) continue;
      const ncp = cornerPermMove[cpBase + i];
      const nud = udEdgePermMove[udBase + i];
      const nsp = slicePermMove[spBase + i];
      const clb = Math.max(pruneCornerSlice[ncp * 24 + nsp], pruneUdSlice[nud * 24 + nsp]);
      if (used + 1 + clb >= p2Best) continue;
      // Insertion sort by lower bound, most promising child first.
      let j = count++;
      while (j > 0 && scores[j - 1] > clb) {
        moves[j] = moves[j - 1]; scores[j] = scores[j - 1];
        cps[j] = cps[j - 1]; uds[j] = uds[j - 1]; sps[j] = sps[j - 1];
        j--;
      }
      moves[j] = i; scores[j] = clb; cps[j] = ncp; uds[j] = nud; sps[j] = nsp;
    }
    for (let k = 0; k < count; k++) {
      const i = moves[k];
      path2[used] = PHASE2_MOVES[i];
      dfs2(cps[k], uds[k], sps[k], used + 1, MOVE_FACE[PHASE2_MOVES[i]]);
      if (aborted || p2Aborted) return;
    }
  }

  const leafEp = new Int8Array(12), leafEpTmp = new Int8Array(12);
  function handleLeaf(d1, cp) {
    // Corner permutation coordinate was tracked through phase 1; only the
    // edge permutation still needs the prefix applied to the initial edges.
    leafEp.set(initial.ep);
    for (let i = 0; i < d1; i++) {
      const move = path1[i];
      const src = edgeSrc[MOVE_FACE[move]];
      for (let n = 0; n < MOVE_POWER[move]; n++) {
        for (let k = 0; k < 12; k++) leafEpTmp[k] = leafEp[src[k]];
        leafEp.set(leafEpTmp);
      }
    }
    const ud = encodePerm(leafEp, 0, 8, 0);
    const sp = encodePerm(leafEp, 8, 4, 0);
    const lb2 = Math.max(pruneCornerSlice[cp * 24 + sp], pruneUdSlice[ud * 24 + sp]);
    if (d1 + lb2 >= best) return;
    const limit = Math.min(best - d1 - 1, 20);
    p2Best = limit + 1;
    p2Nodes = 0;
    p2Aborted = false;
    dfs2(cp, ud, sp, 0, d1 > 0 ? MOVE_FACE[path1[d1 - 1]] : -1);
    if (p2Best <= limit) {
      best = d1 + p2Best;
      bestMoves = [];
      for (let i = 0; i < d1; i++) bestMoves.push(path1[i]);
      for (let i = 0; i < p2Best; i++) bestMoves.push(bestPath2[i]);
    }
  }

  function dfs1(twist, flip, slice, cp, depth, remaining, prevFace) {
    nodes++;
    if (nodes > currentBudget) { aborted = true; return; }
    if (remaining === 0) {
      if (twist === 0 && flip === 0 && slice === SLICE_GOAL) handleLeaf(depth, cp);
      return;
    }
    const lb = Math.max(
      pruneTwistSlice[twist * 495 + slice],
      pruneFlipSlice[flip * 495 + slice],
      pruneTwistFlip[twist * 2048 + flip],
    );
    if (lb > remaining) return;
    const moves = cand1Move[depth], scores = cand1Score[depth];
    const twists = cand1Twist[depth], flips = cand1Flip[depth], slices = cand1Slice[depth], cps = cand1Cp[depth];
    let count = 0;
    const tBase = twist * 18, fBase = flip * 18, sBase = slice * 18, cpBase = cp * 18;
    for (let m = 0; m < 18; m++) {
      if (!moveAllowed(prevFace, MOVE_FACE[m])) continue;
      const nt = twistMove[tBase + m];
      const nf = flipMove[fBase + m];
      const ns = sliceMove[sBase + m];
      const clb = Math.max(
        pruneTwistSlice[nt * 495 + ns],
        pruneFlipSlice[nf * 495 + ns],
        pruneTwistFlip[nt * 2048 + nf],
      );
      if (clb > remaining - 1) continue;
      let j = count++;
      while (j > 0 && scores[j - 1] > clb) {
        moves[j] = moves[j - 1]; scores[j] = scores[j - 1];
        twists[j] = twists[j - 1]; flips[j] = flips[j - 1]; slices[j] = slices[j - 1]; cps[j] = cps[j - 1];
        j--;
      }
      moves[j] = m; scores[j] = clb; twists[j] = nt; flips[j] = nf; slices[j] = ns;
      cps[j] = cornerPermMove18[cpBase + m];
    }
    for (let k = 0; k < count; k++) {
      path1[depth] = moves[k];
      dfs1(twists[k], flips[k], slices[k], cps[k], depth + 1, remaining - 1, MOVE_FACE[moves[k]]);
      if (aborted) return;
    }
  }

  const lb1 = Math.max(
    pruneTwistSlice[twist0 * 495 + slice0],
    pruneFlipSlice[flip0 * 495 + slice0],
    pruneTwistFlip[twist0 * 2048 + flip0],
  );
  // First aim for a total of at most 19 moves: the tighter phase-2 bound
  // makes each leaf far cheaper to settle, so many more leaves can be
  // examined.  Only if that fails do we relax the cap, in fixed steps.
  const attempts = [
    { cap: 20, budget: NODE_BUDGET, maxD1: MAX_PHASE1 },
    { cap: 22, budget: NODE_BUDGET, maxD1: MAX_PHASE1 },
    { cap: 100, budget: NODE_BUDGET * 2, maxD1: MAX_PHASE1 + 1 },
  ];
  for (const attempt of attempts) {
    best = attempt.cap;
    bestMoves = null;
    nodes = 0;
    currentBudget = attempt.budget;
    aborted = false;
    for (let d1 = lb1; d1 <= attempt.maxD1; d1++) {
      if (d1 >= best) break;
      // Deep phase-1 prefixes only pay off while the incumbent is still
      // long; skip them when a short solution is already in hand.
      if (d1 === 12 && best <= 16) break;
      dfs1(twist0, flip0, slice0, encodePerm(initial.cp, 0, 8, 0), 0, d1, -1);
      if (aborted) break;
    }
    if (bestMoves !== null) break;
  }
  if (bestMoves === null) {
    // Should not happen for a valid cube within the budget; fail loudly
    // rather than emit a wrong answer for this instance.
    throw new Error('no solution found within node budget');
  }
  return bestMoves;
}

// Inverse cubie state: position cp[i] receives cubie i with negated twist;
// edges keep their flip value (negation mod 2 is the identity).
function invertState(s) {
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

// Facelet slot geometry, in the same U,R,F,D,L,B order as the input.
const SLOT_POS = [], SLOT_NORMAL = [];
for (const z of [-1, 0, 1]) for (const x of [-1, 0, 1]) { SLOT_POS.push([x, 1, z]); SLOT_NORMAL.push(U_DIR); }
for (const y of [1, 0, -1]) for (const z of [1, 0, -1]) { SLOT_POS.push([1, y, z]); SLOT_NORMAL.push(R_DIR); }
for (const y of [1, 0, -1]) for (const x of [-1, 0, 1]) { SLOT_POS.push([x, y, 1]); SLOT_NORMAL.push(F_DIR); }
for (const z of [1, 0, -1]) for (const x of [-1, 0, 1]) { SLOT_POS.push([x, -1, z]); SLOT_NORMAL.push(D_DIR); }
for (const y of [1, 0, -1]) for (const z of [-1, 0, 1]) { SLOT_POS.push([-1, y, z]); SLOT_NORMAL.push(L_DIR); }
for (const y of [1, 0, -1]) for (const x of [1, 0, -1]) { SLOT_POS.push([x, y, -1]); SLOT_NORMAL.push(B_DIR); }
const SLOT_INDEX = new Map();
for (let i = 0; i < 54; i++) SLOT_INDEX.set(SLOT_POS[i].join(',') + '|' + SLOT_NORMAL[i].join(','), i);
const FACE_NORMAL = [U_DIR, R_DIR, F_DIR, D_DIR, L_DIR, B_DIR];

function stateToFacelets(state) {
  const out = new Array(54);
  for (let f = 0; f < 6; f++) out[f * 9 + 4] = FACE_LETTER[f];
  for (let i = 0; i < 8; i++) {
    for (let k = 0; k < 3; k++) {
      const color = CORNER_COLORS[state.cp[i]][(k - state.co[i] + 3) % 3];
      out[CORNER_FACELET[i][k]] = FACE_LETTER[color];
    }
  }
  for (let i = 0; i < 12; i++) {
    for (let k = 0; k < 2; k++) {
      const color = EDGE_COLORS[state.ep[i]][k ^ state.eo[i]];
      out[EDGE_FACELET[i][k]] = FACE_LETTER[color];
    }
  }
  return out;
}
// Conjugate the cube by a whole-cube rotation: physically rotate every
// sticker, then parse against the rotated centres.  This moves the G1 axis
// to a different pair of faces, giving the two-phase search a genuinely
// different decomposition of the same cube.
function rotateState(state, rot) {
  const facelets = stateToFacelets(state);
  const out = new Array(54);
  for (let i = 0; i < 54; i++) {
    const pos = rot(SLOT_POS[i]);
    const normal = rot(SLOT_NORMAL[i]);
    out[SLOT_INDEX.get(pos.join(',') + '|' + normal.join(','))] = facelets[i];
  }
  return parseCube(out.join(''));
}
function solutionSolves(initial, moves) {
  const st = {
    cp: Int8Array.from(initial.cp), co: Int8Array.from(initial.co),
    ep: Int8Array.from(initial.ep), eo: Int8Array.from(initial.eo),
  };
  for (const m of moves) applyMove(st, m);
  for (let i = 0; i < 8; i++) if (st.cp[i] !== i || st.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (st.ep[i] !== i || st.eo[i] !== 0) return false;
  return true;
}

// Solve forwards; unless that is already short, also solve the inverse cube
// and map its solution back (reverse order, invert each turn).  The two
// directions often differ by a move or two, so keep the shorter.  For the
// hardest cubes, additionally try the two other G1 axes via rotation
// conjugation.  Every mapped candidate is verified against the original
// cube before it can replace the incumbent, and all choices depend only on
// the cube, never on timing, so output stays deterministic.
function solveCube(initial) {
  let best = solveDirection(initial);
  if (best.length <= 17) return best;
  const inverseMoves = solveDirection(invertState(initial));
  const mapped = inverseMoves.slice().reverse().map((m) => {
    const power = MOVE_POWER[m];
    return MOVE_FACE[m] * 3 + (power === 2 ? 1 : power === 1 ? 2 : 0);
  });
  if (mapped.length < best.length && solutionSolves(initial, mapped)) best = mapped;
  if (best.length < 20) return best;
  const rotations = [
    { rot: (v) => [v[1], -v[0], v[2]], inv: (v) => [-v[1], v[0], v[2]] }, // U axis -> R
    { rot: (v) => [v[0], -v[2], v[1]], inv: (v) => [v[0], v[2], -v[1]] }, // U axis -> F
  ];
  for (const { rot, inv } of rotations) {
    const conjugated = solveDirection(rotateState(initial, rot));
    const candidate = conjugated.map((m) => {
      const normal = inv(FACE_NORMAL[MOVE_FACE[m]]);
      let face = 0;
      for (let f = 0; f < 6; f++) if (sameVec(FACE_NORMAL[f], normal)) face = f;
      return face * 3 + (MOVE_POWER[m] - 1);
    });
    if (candidate.length < best.length && solutionSolves(initial, candidate)) {
      best = candidate;
      if (best.length < 20) break;
    }
  }
  return best;
}

// -------------------------------------------------------------------- main -
function resolveDir(envValue, primary, fallback) {
  if (envValue) return envValue;
  if (existsSync(primary)) return primary;
  return fallback;
}

function main() {
  const inputDir = resolveDir(process.env.MAKEFUN_INPUT_DIR, '/input', './input');
  const outputDir = resolveDir(process.env.MAKEFUN_OUTPUT_DIR, '/output', './output');

  let instances = [];
  if (existsSync(inputDir)) {
    instances = readdirSync(inputDir)
      .filter((name) => {
        try { return statSync(join(inputDir, name)).isDirectory(); }
        catch { return false; }
      })
      .sort();
  }
  if (instances.length === 0) {
    for (let i = 1; i <= 10; i++) {
      const id = 'i' + String(i).padStart(3, '0');
      if (existsSync(join(inputDir, id, 'cube.txt'))) instances.push(id);
    }
  }
  if (instances.length === 0) return;

  buildMoveTables();
  buildPruningTables();

  for (const id of instances) {
    const cubePath = join(inputDir, id, 'cube.txt');
    if (!existsSync(cubePath)) continue;
    const state = parseCube(readFileSync(cubePath, 'utf8'));
    const moves = solveCube(state);
    const text = moves.map((m) => MOVE_NAME[m]).join(' ');
    const outPath = join(outputDir, id);
    mkdirSync(outPath, { recursive: true });
    writeFileSync(join(outPath, 'solution.txt'), text ? text + '\n' : '', 'utf8');
  }
}

main();

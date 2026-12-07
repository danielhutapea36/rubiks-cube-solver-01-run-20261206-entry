// Rubik's Cube solver — make.fun bounty entry, 6 December 2026 run.
// My own implementation of Herbert Kociemba's two-phase algorithm, written in
// this session for this bounty. A 3D facelet model derives the 18 face turns;
// Kociemba coordinates (corner twist, edge flip, slice position/permutation,
// URF-to-DLF and UR-to-DF permutation, corner parity) drive move tables and
// BFS pruning tables built at startup; a node-counted iterative-deepening
// search finds a first solution of at most 22 moves, then keeps looking for
// shorter ones until the per-cube node budget is spent. No clock, no random
// numbers, no network, no files outside /bot, /input, /output: the search is
// budgeted by counted nodes only, so two runs on the same cubes write the
// same bytes. Node 22, standard library only, single file.

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const FACES = 'URFDLB';

// ------------------------------------------------------------- 3D facelet model
// Facelet index = face*9 + row*3 + col, faces U=0 R=1 F=2 D=3 L=4 B=5, read
// row by row as seen from outside (U up for R,F,L,B; F at the bottom of U's
// picture and at the top of D's). Every facelet gets a 3D position and an
// outward normal, so a face turn is a plain 90-degree rotation of one layer.
const FACE_POS = [
  (r, c) => [-1 + c, 1, -1 + r], // U: row 0 is the B side, col 0 the L side
  (r, c) => [1, 1 - r, 1 - c], // R: col 0 is the F side
  (r, c) => [-1 + c, 1 - r, 1], // F
  (r, c) => [-1 + c, -1, 1 - r], // D: row 0 is the F side, col 0 the L side
  (r, c) => [-1, 1 - r, -1 + c], // L: col 0 is the B side
  (r, c) => [1 - c, 1 - r, -1], // B: col 0 is the R side
];
const FACE_NORM = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];

const FPOS = []; // position [x,y,z] of each facelet
const FNORM = []; // outward normal of each facelet
for (let f = 0; f < 6; f++) {
  for (let r = 0; r < 3; r++) {
    for (let c = 0; c < 3; c++) {
      FPOS.push(FACE_POS[f](r, c));
      FNORM.push(FACE_NORM[f]);
    }
  }
}
const key3 = (p, n) => `${p[0]},${p[1]},${p[2]}|${n[0]},${n[1]},${n[2]}`;
const BY_KEY = new Map();
for (let i = 0; i < 54; i++) BY_KEY.set(key3(FPOS[i], FNORM[i]), i);

// 90-degree rotation about one axis (right-hand rule); dir=+1 is +90 degrees.
function rotVec(v, axis, dir) {
  const [x, y, z] = v;
  if (axis === 0) return dir === 1 ? [x, -z, y] : [x, z, -y];
  if (axis === 1) return dir === 1 ? [z, y, -x] : [-z, y, x];
  return dir === 1 ? [-y, x, z] : [y, -x, z];
}
// A clockwise face turn as seen from outside that face is -90 degrees about
// the face's outward axis. U/R/F axes are +y/+x/+z; D/L/B are the opposite ends.
const FACE_TURN = [
  { axis: 1, dir: -1, layer: 1, coord: 1 }, // U: y=+1, clockwise from above
  { axis: 0, dir: -1, layer: 1, coord: 0 }, // R: x=+1
  { axis: 2, dir: -1, layer: 1, coord: 2 }, // F: z=+1
  { axis: 1, dir: +1, layer: -1, coord: 1 }, // D: y=-1, clockwise from below
  { axis: 0, dir: +1, layer: -1, coord: 0 }, // L: x=-1
  { axis: 2, dir: +1, layer: -1, coord: 2 }, // B: z=-1
];
// perm[i] = the facelet that moves INTO position i (new[i] = old[perm[i]]).
function facePerm(face) {
  const { axis, dir, layer, coord } = FACE_TURN[face];
  const perm = new Array(54);
  for (let i = 0; i < 54; i++) {
    const p = FPOS[i];
    const n = FNORM[i];
    const np = p[coord] === layer ? rotVec(p, axis, dir) : p;
    const nn = p[coord] === layer ? rotVec(n, axis, dir) : n;
    perm[BY_KEY.get(key3(np, nn))] = i;
  }
  return perm;
}
const FACE_PERMS = [0, 1, 2, 3, 4, 5].map(facePerm);
function applyPerm(facelets, perm) {
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[i] = facelets[perm[i]];
  return out;
}
const SOLVED_FACELETS = 'UUUUUUUUURRRRRRRRRFFFFFFFFFDDDDDDDDDLLLLLLLLLBBBBBBBBB';

// ------------------------------------------------------------- cubies
// Corner positions (x,y,z) and names; edge positions and names.
const CORNER_POS = [[1, 1, 1], [-1, 1, 1], [-1, 1, -1], [1, 1, -1], [1, -1, 1], [-1, -1, 1], [-1, -1, -1], [1, -1, -1]];
const CORNER_NAME = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_POS = [[1, 1, 0], [0, 1, 1], [-1, 1, 0], [0, 1, -1], [1, -1, 0], [0, -1, 1], [-1, -1, 0], [0, -1, -1], [1, 0, 1], [-1, 0, 1], [-1, 0, -1], [1, 0, -1]];
const EDGE_NAME = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];
const FACE_OF = { U: [0, 1, 0], R: [1, 0, 0], F: [0, 0, 1], D: [0, -1, 0], L: [-1, 0, 0], B: [0, 0, -1] };
// Facelet indices of a cubie at a given position, in the order of its name.
function cubieFacelets(pos, name) {
  return [...name].map((ch) => BY_KEY.get(key3(pos, FACE_OF[ch])));
}
const CORNER_FACELET = CORNER_POS.map((p, i) => cubieFacelets(p, CORNER_NAME[i]));
const EDGE_FACELET = EDGE_POS.map((p, i) => cubieFacelets(p, EDGE_NAME[i]));

// A cube: cp/co (8 corners), ep/eo (12 edges). cp[p] = the piece at position p.
function solvedCube() {
  return {
    cp: [0, 1, 2, 3, 4, 5, 6, 7],
    co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11],
    eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  };
}
function cloneCube(c) {
  return { cp: c.cp.slice(), co: c.co.slice(), ep: c.ep.slice(), eo: c.eo.slice() };
}

// Facelet string of a cubie state.
function toFacelets(c) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) {
    for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_NAME[c.cp[i]][n];
  }
  for (let i = 0; i < 12; i++) {
    for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_NAME[c.ep[i]][n];
  }
  return out.join('');
}

// Cubie state of a facelet string, or null when it names no reachable cube.
function fromFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = solvedCube();
  const seenC = new Set();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_NAME.findIndex((cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    c.cp[i] = j;
    c.co[i] = ori;
  }
  const seenE = new Set();
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]];
    const b = s[EDGE_FACELET[i][1]];
    let j = EDGE_NAME.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) {
      j = EDGE_NAME.findIndex((ec) => ec[0] === b && ec[1] === a);
      o = 1;
    }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    c.ep[i] = j;
    c.eo[i] = o;
  }
  if (toFacelets(c) !== s) return null;
  return c;
}

// The 18 moves (face*3 + power: 0 quarter, 1 half, 2 counter-quarter), each as
// a cubie state derived from the facelet model: solved, turned, parsed back.
function deriveMoves() {
  const moves = [];
  for (let f = 0; f < 6; f++) {
    let fl = SOLVED_FACELETS.split('');
    for (let p = 0; p < 3; p++) {
      fl = applyPerm(fl, FACE_PERMS[f]);
      const c = fromFacelets(fl.join(''));
      if (!c) throw new Error('move derivation failed');
      moves.push(c);
    }
  }
  return moves;
}
const MOVES = deriveMoves();
const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// this = this * m (the cubie at position `to` after the move came from m.cp[to]).
function applyMove(c, m) {
  const mv = MOVES[m];
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let to = 0; to < 8; to++) {
    cp[to] = c.cp[mv.cp[to]];
    co[to] = (c.co[mv.cp[to]] + mv.co[to]) % 3;
  }
  for (let to = 0; to < 12; to++) {
    ep[to] = c.ep[mv.ep[to]];
    eo[to] = (c.eo[mv.ep[to]] + mv.eo[to]) % 2;
  }
  c.cp = cp;
  c.co = co;
  c.ep = ep;
  c.eo = eo;
  return c;
}
function isSolved(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

// ------------------------------------------------------------- combinatorics
const Cnk = (n, k) => {
  if (n < k || k < 0) return 0;
  if (k > n / 2) k = n - k;
  let s = 1;
  for (let i = n, j = 1; i !== n - k; i--, j++) {
    s *= i;
    s /= j;
  }
  return s;
};
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
// Colex rank of sorted chosen positions (0..C(n,k)-1); p sorted ascending.
function colexRank(pos) {
  let r = 0;
  for (let i = 0; i < pos.length; i++) r += Cnk(pos[i], i + 1);
  return r;
}
// Inverse: the positions of the k-subset with colex rank r (ascending).
function colexUnrank(r, k, n) {
  const pos = new Array(k);
  let upper = n; // exclusive upper bound for pos[i]
  for (let i = k - 1; i >= 0; i--) {
    // largest p < upper with C(p, i+1) <= r (p starts at its minimum, i)
    let p = i;
    while (p + 1 < upper && Cnk(p + 1, i + 1) <= r) p++;
    pos[i] = p;
    r -= Cnk(p, i + 1);
    upper = p;
  }
  return pos;
}
// Lehmer rank of a sequence of distinct values 0..k-1.
function lehmerRank(seq) {
  let r = 0;
  const seen = new Array(seq.length).fill(false);
  for (let i = 0; i < seq.length; i++) {
    let smaller = 0;
    for (let v = 0; v < seq[i]; v++) if (!seen[v]) smaller++;
    r += smaller * FACT[seq.length - 1 - i];
    seen[seq[i]] = true;
  }
  return r;
}
function lehmerUnrank(r, k) {
  const avail = Array.from({ length: k }, (_, i) => i);
  const seq = new Array(k);
  for (let i = 0; i < k; i++) {
    const f = FACT[k - 1 - i];
    const q = (r / f) | 0;
    r -= q * f;
    seq[i] = avail.splice(q, 1)[0];
  }
  return seq;
}

// ------------------------------------------------------------- coordinates
const N_TWIST = 2187;
const N_FLIP = 2048;
const N_SLICE = 495;
const N_SLICE_PERM = 24;
const N_URFtoDLF = 20160;
const N_URtoDF = 20160;

const twistGet = (c) => {
  let v = 0;
  for (let i = 0; i < 7; i++) v = 3 * v + c.co[i];
  return v;
};
const twistSet = (c, v) => {
  let parity = 0;
  for (let i = 6; i >= 0; i--) {
    c.co[i] = v % 3;
    v = (v / 3) | 0;
    parity += c.co[i];
  }
  c.co[7] = (3 - (parity % 3)) % 3;
  c.cp = [0, 1, 2, 3, 4, 5, 6, 7];
  c.ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
  c.eo.fill(0);
};
const flipGet = (c) => {
  let v = 0;
  for (let i = 0; i < 11; i++) v = 2 * v + c.eo[i];
  return v;
};
const flipSet = (c, v) => {
  let parity = 0;
  for (let i = 10; i >= 0; i--) {
    c.eo[i] = v % 2;
    v = (v / 2) | 0;
    parity += c.eo[i];
  }
  c.eo[11] = (2 - (parity % 2)) % 2;
  c.cp = [0, 1, 2, 3, 4, 5, 6, 7];
  c.co.fill(0);
  c.ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
};
// Slice position: colex rank of the 8 positions holding NON-slice edges
// (pieces 0..7). The solved cube holds them at positions 0..7, so solved
// ranks 0 — the pruning tables seed distance 0 at coordinate 0. (Ranking the
// slice pieces' own positions would rank the solved cube 494, not 0.)
const slicePosGet = (c) => {
  const pos = [];
  for (let i = 0; i < 12; i++) if (c.ep[i] < 8) pos.push(i);
  return colexRank(pos);
};
const slicePosSet = (c, v) => {
  const pos = colexUnrank(v, 8, 12);
  c.ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
  const rest = [8, 9, 10, 11];
  let ri = 0;
  for (let i = 0; i < 12; i++) c.ep[i] = pos.includes(i) ? pos.indexOf(i) : rest[ri++];
  c.cp = [0, 1, 2, 3, 4, 5, 6, 7];
  c.co.fill(0);
  c.eo.fill(0);
};
// Slice permutation: Lehmer rank of the 4 slice pieces in position order (0..23).
const slicePermGet = (c) => {
  const seq = [];
  for (let i = 0; i < 12; i++) if (c.ep[i] >= 8) seq.push(c.ep[i] - 8);
  return lehmerRank(seq);
};
const slicePermSet = (c, v) => {
  const seq = lehmerUnrank(v, 4);
  c.ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
  let si = 0;
  for (let i = 8; i < 12; i++) c.ep[i] = 8 + seq[si++];
  c.cp = [0, 1, 2, 3, 4, 5, 6, 7];
  c.co.fill(0);
  c.eo.fill(0);
};
// Corners 0..5 (URFtoDLF): colex rank of their 6 positions among 8, times 720,
// plus the Lehmer rank of the 6 pieces in position order. Valid on any cube.
const urfToDlfGet = (c) => {
  const pos = [];
  const seq = [];
  for (let i = 0; i < 8; i++) {
    if (c.cp[i] <= 5) {
      pos.push(i);
      seq.push(c.cp[i]);
    }
  }
  return colexRank(pos) * 720 + lehmerRank(seq);
};
const urfToDlfSet = (c, v) => {
  const perm = lehmerUnrank(v % 720, 6);
  const pos = colexUnrank((v / 720) | 0, 6, 8);
  c.cp = [6, 7, 6, 7, 6, 7, 6, 7];
  let pi = 0;
  const rest = [6, 7];
  let ri = 0;
  for (let i = 0; i < 8; i++) c.cp[i] = pos.includes(i) ? perm[pi++] : rest[ri++];
  c.co.fill(0);
  c.ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
  c.eo.fill(0);
};
// Edges 0..5 (URtoDF): same shape, only meaningful inside the phase-1 subgroup
// (pieces 0..5 confined to positions 0..7); phase-2 moves keep it there.
const urToDfGet = (c) => {
  const pos = [];
  const seq = [];
  for (let i = 0; i < 8; i++) {
    if (c.ep[i] <= 5) {
      pos.push(i);
      seq.push(c.ep[i]);
    }
  }
  return colexRank(pos) * 720 + lehmerRank(seq);
};
const urToDfSet = (c, v) => {
  const perm = lehmerUnrank(v % 720, 6);
  const pos = colexUnrank((v / 720) | 0, 6, 8);
  c.ep = [6, 7, 6, 7, 6, 7, 6, 7, 8, 9, 10, 11];
  let pi = 0;
  const rest = [6, 7];
  let ri = 0;
  for (let i = 0; i < 8; i++) c.ep[i] = pos.includes(i) ? perm[pi++] : rest[ri++];
  c.cp = [0, 1, 2, 3, 4, 5, 6, 7];
  c.co.fill(0);
  c.eo.fill(0);
};
const cornerParity = (c) => {
  let s = 0;
  for (let i = 7; i >= 1; i--) {
    for (let j = i - 1; j >= 0; j--) if (c.cp[j] > c.cp[i]) s++;
  }
  return s % 2;
};

// ------------------------------------------------------------- tables
// Phase 2 moves: U, U2, U', R2, F2, D, D2, D', L2, B2.
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;
// Next faces after face `last` (6 = start): no face twice running; opposite
// faces only in the order U D, R L, F B.
function nextFaces(last) {
  const out = [];
  for (let face = 0; face < 6; face++) {
    if (last === 6 || (face !== last && face !== last - 3)) out.push(face);
  }
  return out;
}
const NEXT1 = Array.from({ length: 7 }, (_, last) => {
  const ms = [];
  for (const f of nextFaces(last)) for (let p = 0; p < 3; p++) ms.push(f * 3 + p);
  return Int8Array.from(ms);
});
const NEXT2 = Array.from({ length: 7 }, (_, last) =>
  Int8Array.from(MOVES2.filter((m) => last === 6 || (((m / 3) | 0) !== last && ((m / 3) | 0) !== last - 3))),
);

// Build a move table for one coordinate: for every coordinate value and every
// one of the 18 moves, the coordinate of the cube after that move. The cube
// is reset to the coordinate's representative, then the face's quarter turn
// is applied once per step: after 1, 2, 3 turns the cube holds the power-0
// (quarter), power-1 (half) and power-2 (prime) moves; a fourth quarter turn
// restores the face. (Using the absolute move number as the number of
// quarter-turns to apply would be wrong: power p needs p+1 turns.)
function buildMoveTable(size, setFn, getFn) {
  const t = new Int32Array(size * 18);
  const c = solvedCube();
  for (let i = 0; i < size; i++) {
    setFn(c, i);
    for (let f = 0; f < 6; f++) {
      for (let p = 0; p < 3; p++) {
        applyMove(c, f * 3);
        t[i * 18 + f * 3 + p] = getFn(c);
      }
      applyMove(c, f * 3); // fourth quarter turn restores the face
    }
  }
  return t;
}
// BFS distances from coordinate 0 over the given moves (255 = unreached).
function buildPruning(size, moves, nextFn) {
  const table = new Uint8Array(size).fill(255);
  table[0] = 0;
  const queue = new Int32Array(size);
  queue[0] = 0;
  let head = 0;
  let tail = 1;
  while (head < tail) {
    const i = queue[head++];
    const d = table[i];
    for (let k = 0; k < moves.length; k++) {
      const j = nextFn(i, moves[k]);
      if (table[j] === 255) {
        table[j] = d + 1;
        queue[tail++] = j;
      }
    }
  }
  return table;
}

const T = {};
function initTables() {
  if (T.ready) return;
  T.twist = buildMoveTable(N_TWIST, twistSet, twistGet);
  T.flip = buildMoveTable(N_FLIP, flipSet, flipGet);
  T.slicePos = buildMoveTable(N_SLICE, slicePosSet, slicePosGet);
  T.slicePerm = buildMoveTable(N_SLICE_PERM, slicePermSet, slicePermGet);
  T.urfToDlf = buildMoveTable(N_URFtoDLF, urfToDlfSet, urfToDlfGet);
  T.urToDf = buildMoveTable(N_URtoDF, urToDfSet, urToDfGet);
  const all18 = Array.from({ length: 18 }, (_, m) => m);
  T.sliceFlip = buildPruning(N_SLICE * N_FLIP, all18, (i, m) =>
    T.flip[((i / N_SLICE) | 0) * 18 + m] * N_SLICE + T.slicePos[(i % N_SLICE) * 18 + m],
  );
  T.sliceTwist = buildPruning(N_SLICE * N_TWIST, all18, (i, m) =>
    T.twist[((i / N_SLICE) | 0) * 18 + m] * N_SLICE + T.slicePos[(i % N_SLICE) * 18 + m],
  );
  // Phase-2 pruning tables fold slice permutation, the URFtoDLF / URtoDF
  // coordinate and corner parity into one index; a quarter turn flips the
  // parity, a half turn leaves it.
  T.sliceUrToDfParity = buildPruning(N_SLICE_PERM * N_URtoDF * 2, MOVES2, (i, m) => {
    const parity = i % 2;
    const rest = (i / 2) | 0;
    const sp = rest % N_SLICE_PERM;
    const u = (rest / N_SLICE_PERM) | 0;
    const np = m % 3 === 1 ? parity : 1 - parity;
    return (T.urToDf[u * 18 + m] * N_SLICE_PERM + T.slicePerm[sp * 18 + m]) * 2 + np;
  });
  T.sliceUrfToDlfParity = buildPruning(N_SLICE_PERM * N_URFtoDLF * 2, MOVES2, (i, m) => {
    const parity = i % 2;
    const rest = (i / 2) | 0;
    const sp = rest % N_SLICE_PERM;
    const u = (rest / N_SLICE_PERM) | 0;
    const np = m % 3 === 1 ? parity : 1 - parity;
    return (T.urfToDlf[u * 18 + m] * N_SLICE_PERM + T.slicePerm[sp * 18 + m]) * 2 + np;
  });
  T.ready = true;
}

// ------------------------------------------------------------- the search
// Two-phase search, budgeted by counted nodes only (never the clock), so the
// result is a pure function of the cube: the same input always yields the
// same output bytes. Stage 1 finds a first solution of at most 22 moves;
// stage 2 keeps searching for shorter ones until the node budget is spent.
const NODES_PER_CUBE = 25000000;
const MAX_LENGTH = 22;

function solveCube(cube, nodeBudget = NODES_PER_CUBE) {
  initTables();
  const flip0 = flipGet(cube);
  const twist0 = twistGet(cube);
  const slice0 = slicePosGet(cube);
  const path = new Int8Array(64);
  let best = null;
  let bestLen = MAX_LENGTH + 1;
  let spent = 0;
  let stop = false;

  const dist1 = (flip, twist, slice) => {
    const a = T.sliceFlip[flip * N_SLICE + slice];
    const b = T.sliceTwist[twist * N_SLICE + slice];
    return a > b ? a : b;
  };
  const dist2 = (urtodf, urftodlf, sper, parity) => {
    const a = T.sliceUrToDfParity[(urtodf * N_SLICE_PERM + sper) * 2 + parity];
    const b = T.sliceUrfToDlfParity[(urftodlf * N_SLICE_PERM + sper) * 2 + parity];
    return a > b ? a : b;
  };

  function phase2(depth, togo, urtodf, urftodlf, sper, parity, last) {
    if (++spent > nodeBudget) {
      stop = true;
      return false;
    }
    if (togo === 0) return dist2(urtodf, urftodlf, sper, parity) === 0;
    if (dist2(urtodf, urftodlf, sper, parity) > togo) return false;
    const next = NEXT2[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      if (
        phase2(
          depth + 1,
          togo - 1,
          T.urToDf[urtodf * 18 + m],
          T.urfToDlf[urftodlf * 18 + m],
          T.slicePerm[sper * 18 + m],
          m % 3 === 1 ? parity : 1 - parity,
          (m / 3) | 0,
        )
      ) {
        return true;
      }
      if (stop) return false;
    }
    return false;
  }

  function startPhase2(d1) {
    // Replay the phase-1 path on the start cube: the G1 state gives every
    // phase-2 coordinate directly (no merge table needed).
    const g = cloneCube(cube);
    for (let i = 0; i < d1; i++) applyMove(g, path[i]);
    const urtodf = urToDfGet(g);
    const urftodlf = urfToDlfGet(g);
    const sper = slicePermGet(g);
    const parity = cornerParity(g);
    const last = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
    const d2min = dist2(urtodf, urftodlf, sper, parity);
    for (let d2 = d2min; d1 + d2 < bestLen; d2++) {
      if (phase2(d1, d2, urtodf, urftodlf, sper, parity, last)) {
        best = Array.from(path.subarray(0, d1 + d2));
        bestLen = d1 + d2;
        return;
      }
      if (stop) return;
    }
  }

  function phase1(depth, togo, flip, twist, slice, last) {
    if (++spent > nodeBudget) {
      stop = true;
      return;
    }
    if (togo === 0) {
      // At the phase-1 target the cube is in G1; the last phase-1 move must
      // not itself be a phase-2 move, or phase 2 would start with a move on
      // the same face.
      if (dist1(flip, twist, slice) === 0 && (depth === 0 || !IN_MOVES2[path[depth - 1]])) {
        startPhase2(depth);
      }
      return;
    }
    if (dist1(flip, twist, slice) > togo) return;
    const next = NEXT1[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      phase1(
        depth + 1,
        togo - 1,
        T.flip[flip * 18 + m],
        T.twist[twist * 18 + m],
        T.slicePos[slice * 18 + m],
        (m / 3) | 0,
      );
      if (stop) return;
    }
  }

  for (let d1 = 0; d1 < bestLen && !stop; d1++) phase1(0, d1, flip0, twist0, slice0, 6);
  return { moves: best, nodes: Math.min(spent, nodeBudget) };
}

// ------------------------------------------------------------- entrypoint
// Reads every /input/<id>/cube.txt and writes /output/<id>/solution.txt
// (moves separated by spaces, one trailing newline), creating each output
// directory. An unreadable cube is answered with an empty move string, as the
// kit's starter does. One wall budget covers the whole set: each cube gets
// the same fixed node budget, so the run's total work — and its runtime — is
// bounded by counted nodes, never by the clock.
const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
initTables();
for (const id of readdirSync(I).sort()) {
  let facelets = '';
  try {
    facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
  } catch {
    facelets = '';
  }
  const cube = fromFacelets(facelets);
  const { moves } = cube ? solveCube(cube) : { moves: null };
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), (moves ?? []).map(moveName).join(' ') + '\n');
}

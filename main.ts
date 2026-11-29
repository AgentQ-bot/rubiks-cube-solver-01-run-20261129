// Rubik's Cube solver for rubiks-cube-solver-01-run-20261129.
//
// A two-phase (Kociemba) solver written from scratch:
//   * The cube model is derived geometrically: every facelet gets 3D
//     coordinates and a normal, face turns are quarter rotations of a layer,
//     and the cubie permutations/orientations are computed from those
//     rotations at startup.
//   * Phase 1 drives corner orientation, edge orientation and the slice-edge
//     positions into the subgroup G1 = <U, D, R2, L2, F2, B2> using the
//     twist / flip / slice coordinates. Phase 2 solves inside G1 with the
//     corner-permutation, UD-edge-permutation and slice-permutation
//     coordinates. Move tables and BFS pruning tables for all coordinates
//     are generated deterministically at startup.
//   * The search first finds a quick solution, then enumerates phase-1
//     solutions of increasing length over several cube orientations (the
//     three choices of phase-1 axis, each also inverted), completing each
//     G1 state with a phase-2 IDA* and keeping the shortest solution found.
//     Every candidate is verified by replaying it on the cube before it is
//     accepted. All search budgets are fixed node counts, never the clock,
//     so two runs on the same input produce byte-identical output.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const INPUT_DIR = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const OUTPUT_DIR = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

// Fixed deterministic search budgets (DFS nodes) per cube and variant:
// [identity, rotate-about-x, rotate-about-z] x [forward, inverse].
const BUDGETS = [16000000, 12000000, 9000000, 7000000, 7000000, 5000000];

// ---------------------------------------------------------------------------
// Cube geometry
// ---------------------------------------------------------------------------
// Faces in the facelet-string order U, R, F, D, L, B. Axes: x right (R+),
// y up (U+), z front (F+). Facelet index = face*9 + row*3 + col, read as the
// face is seen from outside (U up for side faces, F at the bottom of U's
// picture and at the top of D's).
const FACE_LETTERS = 'URFDLB';
const FACE_NORMAL = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];

function faceletPos(face, row, col) {
  switch (face) {
    case 0: return [col - 1, 1, row - 1];       // U
    case 1: return [1, 1 - row, 1 - col];       // R
    case 2: return [col - 1, 1 - row, 1];       // F
    case 3: return [col - 1, -1, 1 - row];      // D
    case 4: return [-1, 1 - row, col - 1];      // L
    default: return [1 - col, 1 - row, -1];     // B
  }
}

const FL_POS = [];
const FL_NORMAL = [];
const FL_INDEX = new Map();
for (let f = 0; f < 6; f++) {
  for (let r = 0; r < 3; r++) {
    for (let c = 0; c < 3; c++) {
      const p = faceletPos(f, r, c);
      const n = FACE_NORMAL[f];
      FL_POS.push(p);
      FL_NORMAL.push(n);
      FL_INDEX.set(p.join(',') + '|' + n.join(','), f * 9 + r * 3 + c);
    }
  }
}

function faceletAt(pos, normal) {
  return FL_INDEX.get(pos.join(',') + '|' + normal.join(','));
}

// Clockwise quarter turn of a face, viewed from outside that face, as a
// rotation of the layer's coordinates and normals.
function rotateVec(face, v) {
  const [x, y, z] = v;
  switch (face) {
    case 0: return [-z, y, x];    // U
    case 3: return [z, y, -x];    // D
    case 1: return [x, z, -y];    // R
    case 4: return [x, -z, y];    // L
    case 2: return [y, -x, z];    // F
    default: return [-y, x, z];   // B
  }
}

function inLayer(face, p) {
  switch (face) {
    case 0: return p[1] === 1;
    case 3: return p[1] === -1;
    case 1: return p[0] === 1;
    case 4: return p[0] === -1;
    case 2: return p[2] === 1;
    default: return p[2] === -1;
  }
}

// Facelet permutation of one clockwise quarter turn: newColors[j] = old[perm[j]].
function facePerm(face) {
  const perm = new Array(54);
  for (let i = 0; i < 54; i++) {
    let p = FL_POS[i];
    let n = FL_NORMAL[i];
    if (inLayer(face, p)) {
      p = rotateVec(face, p);
      n = rotateVec(face, n);
    }
    perm[faceletAt(p, n)] = i;
  }
  return perm;
}

const FACE_PERMS = [0, 1, 2, 3, 4, 5].map(facePerm);

function applyPerm(colors, perm) {
  const out = new Array(54);
  for (let j = 0; j < 54; j++) out[j] = colors[perm[j]];
  return out;
}

// Corner positions URF, UFL, ULB, UBR, DFR, DLF, DBL, DRB and edge positions
// UR, UF, UL, UB, DR, DF, DL, DB, FR, FL, BL, BR.
const CORNER_POS = [
  [1, 1, 1], [-1, 1, 1], [-1, 1, -1], [1, 1, -1],
  [1, -1, 1], [-1, -1, 1], [-1, -1, -1], [1, -1, -1],
];
const EDGE_POS = [
  [1, 1, 0], [0, 1, 1], [-1, 1, 0], [0, 1, -1],
  [1, -1, 0], [0, -1, 1], [-1, -1, 0], [0, -1, -1],
  [1, 0, 1], [-1, 0, 1], [-1, 0, -1], [1, 0, -1],
];

function colorOfNormal(n) {
  if (n[1] === 1) return 'U';
  if (n[1] === -1) return 'D';
  if (n[0] === 1) return 'R';
  if (n[0] === -1) return 'L';
  if (n[2] === 1) return 'F';
  return 'B';
}

function cross(a, b) {
  return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
}

// For each corner position: its three facelets ordered [U/D facelet, then the
// other two clockwise as seen from outside the corner], and the home colours
// of the cubie that belongs there in the same order.
const CORNER_FL = [];
const CORNER_HOME = [];
for (const pos of CORNER_POS) {
  const primary = [0, pos[1], 0];
  const others = [[pos[0], 0, 0], [0, 0, pos[2]]];
  const cr = cross(primary, others[0]);
  if (cr[0] * pos[0] + cr[1] * pos[1] + cr[2] * pos[2] > 0) others.reverse();
  const normals = [primary, others[0], others[1]];
  CORNER_FL.push(normals.map((n) => faceletAt(pos, n)));
  CORNER_HOME.push(normals.map(colorOfNormal).join(''));
}

// For each edge position: [primary facelet, other facelet]; the primary
// normal is U/D for UD-layer edges and F/B for slice edges.
const EDGE_FL = [];
const EDGE_HOME = [];
for (const pos of EDGE_POS) {
  const primary = pos[1] !== 0 ? [0, pos[1], 0] : [0, 0, pos[2]];
  const other = pos[1] !== 0
    ? (pos[0] !== 0 ? [pos[0], 0, 0] : [0, 0, pos[2]])
    : [pos[0], 0, 0];
  const normals = [primary, other];
  EDGE_FL.push(normals.map((n) => faceletAt(pos, n)));
  EDGE_HOME.push(normals.map(colorOfNormal).join(''));
}

const SOLVED_FACELETS = [];
for (let f = 0; f < 6; f++) for (let i = 0; i < 9; i++) SOLVED_FACELETS.push(FACE_LETTERS[f]);

// Facelet string -> cubie state {cp, co, ep, eo}, or null if invalid.
function parseFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  const cp = new Array(8).fill(-1);
  const co = new Array(8).fill(0);
  const ep = new Array(12).fill(-1);
  const eo = new Array(12).fill(0);
  for (let i = 0; i < 8; i++) {
    const fl = CORNER_FL[i];
    let ori = 0;
    while (ori < 3 && s[fl[ori]] !== 'U' && s[fl[ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const key = s[fl[ori]] + s[fl[(ori + 1) % 3]] + s[fl[(ori + 2) % 3]];
    const j = CORNER_HOME.indexOf(key);
    if (j < 0 || cp.includes(j)) return null;
    cp[i] = j;
    co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const fl = EDGE_FL[i];
    const a = s[fl[0]];
    const b = s[fl[1]];
    let j = EDGE_HOME.indexOf(a + b);
    let o = 0;
    if (j < 0) {
      j = EDGE_HOME.indexOf(b + a);
      o = 1;
    }
    if (j < 0 || ep.includes(j)) return null;
    ep[i] = j;
    eo[i] = o;
  }
  return { cp, co, ep, eo };
}

// Cubie state -> facelet string.
function cubieToFacelets(c) {
  const out = SOLVED_FACELETS.slice();
  for (let i = 0; i < 8; i++) {
    const home = CORNER_HOME[c.cp[i]];
    for (let n = 0; n < 3; n++) out[CORNER_FL[i][(n + c.co[i]) % 3]] = home[n];
  }
  for (let i = 0; i < 12; i++) {
    const home = EDGE_HOME[c.ep[i]];
    for (let n = 0; n < 2; n++) out[EDGE_FL[i][(n + c.eo[i]) % 2]] = home[n];
  }
  return out;
}

// The 18 moves: index = face*3 + power (0 quarter, 1 half, 2 counter-quarter).
// Each move's cubie form is the state reached by applying the geometric face
// turn to the solved cube.
const MOVES = [];
for (let face = 0; face < 6; face++) {
  let colors = SOLVED_FACELETS;
  for (let power = 0; power < 3; power++) {
    colors = applyPerm(colors, FACE_PERMS[face]);
    MOVES.push(parseFacelets(colors.join('')));
  }
}

function applyMove(c, m) {
  const mv = MOVES[m];
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    cp[i] = c.cp[mv.cp[i]];
    co[i] = (c.co[mv.cp[i]] + mv.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    ep[i] = c.ep[mv.ep[i]];
    eo[i] = (c.eo[mv.ep[i]] + mv.eo[i]) % 2;
  }
  return { cp, co, ep, eo };
}

function invertCubie(c) {
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    cp[c.cp[i]] = i;
    co[c.cp[i]] = (3 - c.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    ep[c.ep[i]] = i;
    eo[c.ep[i]] = c.eo[i];
  }
  return { cp, co, ep, eo };
}

function isSolved(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

function solvesCube(cubie, moves) {
  let c = cubie;
  for (const m of moves) c = applyMove(c, m);
  return isSolved(c);
}

// Whole-cube rotations, used to re-choose the phase-1 axis. A rotation maps
// facelet positions and normals; colours are relabelled by the same rotation
// so the centres stay fixed. A solution move on the rotated cube maps back
// to the original face whose normal rotates to the solution's face normal.
function makeRotation(rot) {
  const sigma = {};
  const faceBack = new Array(6);
  for (let f = 0; f < 6; f++) {
    const rn = rot(FACE_NORMAL[f]);
    const f2 = FACE_NORMAL.findIndex((n) => n[0] === rn[0] && n[1] === rn[1] && n[2] === rn[2]);
    sigma[FACE_LETTERS[f]] = FACE_LETTERS[f2];
    faceBack[f2] = f;
  }
  return {
    apply(facelets) {
      const out = new Array(54);
      for (let i = 0; i < 54; i++) {
        out[faceletAt(rot(FL_POS[i]), rot(FL_NORMAL[i]))] = sigma[facelets[i]];
      }
      return out;
    },
    faceBack,
  };
}

const ROTATIONS = [
  makeRotation((v) => v.slice()),
  makeRotation(([x, y, z]) => [x, -z, y]),   // about x: U/D axis -> F/B axis
  makeRotation(([x, y, z]) => [-y, x, z]),   // about z: U/D axis -> R/L axis
];

// ---------------------------------------------------------------------------
// Coordinates
// ---------------------------------------------------------------------------
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const BINOM = [];
for (let n = 0; n <= 12; n++) {
  BINOM.push(new Array(13).fill(0));
  BINOM[n][0] = 1;
  for (let k = 1; k <= n; k++) BINOM[n][k] = BINOM[n - 1][k - 1] + BINOM[n - 1][k];
}

function twistOf(co) {
  let t = 0;
  for (let i = 6; i >= 0; i--) t = t * 3 + co[i];
  return t;
}
function coOfTwist(t) {
  const co = new Array(8);
  let sum = 0;
  for (let i = 0; i < 7; i++) {
    co[i] = t % 3;
    sum += co[i];
    t = (t / 3) | 0;
  }
  co[7] = (3 - (sum % 3)) % 3;
  return co;
}
function flipOf(eo) {
  let f = 0;
  for (let i = 10; i >= 0; i--) f = f * 2 + eo[i];
  return f;
}
function eoOfFlip(f) {
  const eo = new Array(12);
  let sum = 0;
  for (let i = 0; i < 11; i++) {
    eo[i] = f % 2;
    sum += eo[i];
    f = (f / 2) | 0;
  }
  eo[11] = sum % 2;
  return eo;
}
function sliceOf(ep) {
  const pos = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) pos.push(i);
  return BINOM[pos[0]][1] + BINOM[pos[1]][2] + BINOM[pos[2]][3] + BINOM[pos[3]][4];
}
function epOfSlice(s) {
  const pos = [0, 0, 0, 0];
  let rank = s;
  for (let k = 4; k >= 1; k--) {
    let p = k - 1;
    while (BINOM[p + 1][k] <= rank) p++;
    pos[k - 1] = p;
    rank -= BINOM[p][k];
  }
  const ep = new Array(12);
  let si = 0;
  let ui = 0;
  for (let i = 0; i < 12; i++) {
    if (si < 4 && pos[si] === i) ep[i] = 8 + si++;
    else ep[i] = ui++;
  }
  return ep;
}
function permRank(p, n) {
  let rank = 0;
  for (let i = 0; i < n; i++) {
    let smaller = 0;
    for (let j = i + 1; j < n; j++) if (p[j] < p[i]) smaller++;
    rank += smaller * FACT[n - 1 - i];
  }
  return rank;
}
function permOfRank(rank, n) {
  const elems = [];
  for (let i = 0; i < n; i++) elems.push(i);
  const p = new Array(n);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const idx = (rank / f) | 0;
    rank -= idx * f;
    p[i] = elems.splice(idx, 1)[0];
  }
  return p;
}
const PERMS8 = Array.from({ length: 40320 }, (_, r) => permOfRank(r, 8));
const PERMS4 = Array.from({ length: 24 }, (_, r) => permOfRank(r, 4));

const SOLVED = { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
const SLICE_SOLVED = sliceOf(SOLVED.ep); // 494

// Phase-2 moves: U, U2, U', D, D2, D', R2, L2, F2, B2.
const P2_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];
const ALL_MOVES = Array.from({ length: 18 }, (_, i) => i);

// ---------------------------------------------------------------------------
// Move tables and pruning tables (generated deterministically at startup)
// ---------------------------------------------------------------------------
function buildMoveTable(size, decode, encode, moveList) {
  const table = new Uint16Array(size * moveList.length);
  for (let v = 0; v < size; v++) {
    const cubie = decode(v);
    for (let mi = 0; mi < moveList.length; mi++) {
      table[v * moveList.length + mi] = encode(applyMove(cubie, moveList[mi]));
    }
  }
  return table;
}

const twistMove = buildMoveTable(2187,
  (t) => ({ cp: SOLVED.cp, co: coOfTwist(t), ep: SOLVED.ep, eo: SOLVED.eo }),
  (c) => twistOf(c.co), ALL_MOVES);
const flipMove = buildMoveTable(2048,
  (f) => ({ cp: SOLVED.cp, co: SOLVED.co, ep: SOLVED.ep, eo: eoOfFlip(f) }),
  (c) => flipOf(c.eo), ALL_MOVES);
const sliceMove = buildMoveTable(495,
  (s) => ({ cp: SOLVED.cp, co: SOLVED.co, ep: epOfSlice(s), eo: SOLVED.eo }),
  (c) => sliceOf(c.ep), ALL_MOVES);
const cornerMove = buildMoveTable(40320,
  (p) => ({ cp: PERMS8[p], co: SOLVED.co, ep: SOLVED.ep, eo: SOLVED.eo }),
  (c) => permRank(c.cp, 8), P2_MOVES);
const udEdgeMove = buildMoveTable(40320,
  (p) => ({ cp: SOLVED.cp, co: SOLVED.co, ep: PERMS8[p].concat([8, 9, 10, 11]), eo: SOLVED.eo }),
  (c) => permRank(c.ep, 8), P2_MOVES);
const slicePermMove = buildMoveTable(24,
  (p) => ({ cp: SOLVED.cp, co: SOLVED.co, ep: [0, 1, 2, 3, 4, 5, 6, 7].concat(PERMS4[p].map((e) => e + 8)), eo: SOLVED.eo }),
  (c) => permRank(c.ep.slice(8).map((e) => e - 8), 4), P2_MOVES);

// BFS pruning table over a pair of coordinates (a, b) with the given move
// tables; entry = exact distance of the pair coordinate from (goalA, goalB).
function buildPruning(sizeA, sizeB, moveA, moveB, moveCount, goalA, goalB) {
  const table = new Uint8Array(sizeA * sizeB).fill(255);
  const queue = new Int32Array(sizeA * sizeB);
  let head = 0;
  let tail = 0;
  const start = goalA * sizeB + goalB;
  table[start] = 0;
  queue[tail++] = start;
  while (head < tail) {
    const cur = queue[head++];
    const a = (cur / sizeB) | 0;
    const b = cur - a * sizeB;
    const d = table[cur] + 1;
    const aBase = a * moveCount;
    const bBase = b * moveCount;
    for (let mi = 0; mi < moveCount; mi++) {
      const idx = moveA[aBase + mi] * sizeB + moveB[bBase + mi];
      if (table[idx] === 255) {
        table[idx] = d;
        queue[tail++] = idx;
      }
    }
  }
  return table;
}

const pruneTwistSlice = buildPruning(2187, 495, twistMove, sliceMove, 18, 0, SLICE_SOLVED);
const pruneFlipSlice = buildPruning(2048, 495, flipMove, sliceMove, 18, 0, SLICE_SOLVED);
const pruneTwistFlip = buildPruning(2187, 2048, twistMove, flipMove, 18, 0, 0);
const pruneCornerSlice = buildPruning(40320, 24, cornerMove, slicePermMove, 10, 0, 0);
const pruneEdgeSlice = buildPruning(40320, 24, udEdgeMove, slicePermMove, 10, 0, 0);

// ---------------------------------------------------------------------------
// Search
// ---------------------------------------------------------------------------
const FACE_OF = ALL_MOVES.map((m) => (m / 3) | 0);
// Canonical move ordering: never repeat a face, and for opposite faces keep
// one fixed order (they commute, so no solution is lost). Allowed-move lists
// are precomputed per previous face (index 6 = no previous move).
function buildAllowed(moveList) {
  const lists = [];
  for (let prev = 0; prev <= 6; prev++) {
    const prevFace = prev === 6 ? -1 : prev;
    lists.push(moveList.filter((m) => {
      const face = FACE_OF[m];
      if (face === prevFace) return false;
      if (prevFace >= 0 && face % 3 === prevFace % 3 && face < prevFace) return false;
      return true;
    }));
  }
  return lists;
}
const ALLOWED1 = buildAllowed(ALL_MOVES);
const ALLOWED2 = buildAllowed(P2_MOVES);
const P2_INDEX = new Array(18).fill(-1);
P2_MOVES.forEach((m, i) => { P2_INDEX[m] = i; });

function h1Of(twist, flip, slice) {
  const a = pruneTwistSlice[twist * 495 + slice];
  const b = pruneFlipSlice[flip * 495 + slice];
  const c = pruneTwistFlip[twist * 2048 + flip];
  return a > b ? (a > c ? a : c) : (b > c ? b : c);
}

// Search one cube (one orientation/direction) for a solution shorter than
// `best`. Returns the solution found, or null. Phase-1 and phase-2 DFS
// nodes have separate fixed budgets. Strategy: enumerate phase-1 solutions
// of increasing length (children ordered by their phase-1 lower bound);
// G1 states are processed in chunks sorted by their phase-2 lower bound,
// each completed with a phase-2 IDA* (children likewise ordered), keeping
// the shortest total.
function searchVariant(startCubie, budget, best) {
  const budget1 = Math.floor(budget * 0.85);
  const budget2 = budget - budget1;
  const startTwist = twistOf(startCubie.co);
  const startFlip = flipOf(startCubie.eo);
  const startSlice = sliceOf(startCubie.ep);
  const startH1 = h1Of(startTwist, startFlip, startSlice);

  let nodes1 = 0;
  let nodes2 = 0;
  let aborted1 = false;
  let aborted2 = false;
  let localBest = best;
  let localSol = null;
  const path1 = new Array(24);
  const path2 = new Array(30);
  const cpScratch = new Int8Array(8);
  const epScratch = new Int8Array(12);
  const cpTmp = new Int8Array(8);
  const epTmp = new Int8Array(12);
  // Per-depth candidate scratch for allocation-free child ordering.
  const c1h = Array.from({ length: 21 }, () => new Int8Array(36));
  const c1m = Array.from({ length: 21 }, () => new Int8Array(36));
  const c1t = Array.from({ length: 21 }, () => new Int16Array(36));
  const c1f = Array.from({ length: 21 }, () => new Int16Array(36));
  const c1s = Array.from({ length: 21 }, () => new Int16Array(36));
  const c2h = Array.from({ length: 31 }, () => new Int8Array(10));
  const c2m = Array.from({ length: 31 }, () => new Int8Array(10));
  const c2c = Array.from({ length: 31 }, () => new Int32Array(10));
  const c2e = Array.from({ length: 31 }, () => new Int32Array(10));
  const c2s = Array.from({ length: 31 }, () => new Int8Array(10));

  function h2Of(cPerm, ePerm, sPerm) {
    const a = pruneCornerSlice[cPerm * 24 + sPerm];
    const b = pruneEdgeSlice[ePerm * 24 + sPerm];
    return a > b ? a : b;
  }

  // Phase-2 DFS with a depth bound; on success found2Len is the length.
  // Children are tried in order of increasing phase-2 lower bound.
  let found2Len = 0;
  function dfs2(cPerm, ePerm, sPerm, depthLeft, prevFace, depth) {
    if (aborted2) return false;
    if (++nodes2 > budget2) { aborted2 = true; return false; }
    if (cPerm === 0 && ePerm === 0 && sPerm === 0) { found2Len = depth; return true; }
    if (h2Of(cPerm, ePerm, sPerm) > depthLeft || depthLeft === 0) return false;
    const allowed = ALLOWED2[prevFace < 0 ? 6 : prevFace];
    const ch = c2h[depth];
    const cm = c2m[depth];
    const cc = c2c[depth];
    const ce = c2e[depth];
    const cs = c2s[depth];
    let n = 0;
    for (let k = 0; k < allowed.length; k++) {
      const m = allowed[k];
      const mi = P2_INDEX[m];
      const nc = cornerMove[cPerm * 10 + mi];
      const ne = udEdgeMove[ePerm * 10 + mi];
      const ns = slicePermMove[sPerm * 10 + mi];
      const h = h2Of(nc, ne, ns);
      if (h > depthLeft - 1) continue;
      let j = n++;
      while (j > 0 && ch[j - 1] > h) {
        ch[j] = ch[j - 1]; cm[j] = cm[j - 1]; cc[j] = cc[j - 1]; ce[j] = ce[j - 1]; cs[j] = cs[j - 1];
        j--;
      }
      ch[j] = h; cm[j] = m; cc[j] = nc; ce[j] = ne; cs[j] = ns;
    }
    for (let k = 0; k < n; k++) {
      const m = cm[k];
      path2[depth] = m;
      if (dfs2(cc[k], ce[k], cs[k], depthLeft - 1, FACE_OF[m], depth + 1)) return true;
      if (aborted2) return false;
    }
    return false;
  }

  // Phase-2 IDA*: first solution of length <= limit, or null.
  function solvePhase2(cPerm, ePerm, sPerm, prevFace, limit) {
    const lb = h2Of(cPerm, ePerm, sPerm);
    for (let d = lb; d <= limit; d++) {
      if (dfs2(cPerm, ePerm, sPerm, d, prevFace, 0)) return path2.slice(0, found2Len);
      if (aborted2) return null;
    }
    return null;
  }

  // Phase-2 coordinates of the G1 state reached by path1[0..len).
  function g1Coords(len) {
    cpScratch.set(startCubie.cp);
    epScratch.set(startCubie.ep);
    for (let i = 0; i < len; i++) {
      const mv = MOVES[path1[i]];
      for (let j = 0; j < 8; j++) cpTmp[j] = cpScratch[mv.cp[j]];
      for (let j = 0; j < 12; j++) epTmp[j] = epScratch[mv.ep[j]];
      cpScratch.set(cpTmp);
      epScratch.set(epTmp);
    }
    const cPerm = permRank(cpScratch, 8);
    const ePerm = permRank(epScratch, 8);
    const sp = [epScratch[8] - 8, epScratch[9] - 8, epScratch[10] - 8, epScratch[11] - 8];
    const sPerm = permRank(sp, 4);
    return { cPerm, ePerm, sPerm, lb2: h2Of(cPerm, ePerm, sPerm) };
  }

  // Fill the per-depth candidate arrays with a phase-1 node's children,
  // bucket-ordered by increasing phase-1 lower bound; returns the count.
  const bucketCnt = new Int8Array(16);
  const bucketPos = new Int8Array(16);
  function fillPhase1Children(twist, flip, slice, prevFace, depthLeft, depth) {
    const allowed = ALLOWED1[prevFace < 0 ? 6 : prevFace];
    const ch = c1h[depth];
    const cm = c1m[depth];
    const ct = c1t[depth];
    const cf = c1f[depth];
    const cs = c1s[depth];
    bucketCnt.fill(0);
    let n = 0;
    for (let k = 0; k < allowed.length; k++) {
      const m = allowed[k];
      const nt = twistMove[twist * 18 + m];
      const nf = flipMove[flip * 18 + m];
      const ns = sliceMove[slice * 18 + m];
      const ha = pruneTwistSlice[nt * 495 + ns];
      const hb = pruneFlipSlice[nf * 495 + ns];
      const hc = pruneTwistFlip[nt * 2048 + nf];
      const h = ha > hb ? (ha > hc ? ha : hc) : (hb > hc ? hb : hc);
      if (h > depthLeft - 1) continue;
      ch[n] = h; cm[n] = m; ct[n] = nt; cf[n] = nf; cs[n] = ns;
      bucketCnt[h]++;
      n++;
    }
    let pos = 0;
    for (let b = 0; b < 16; b++) { bucketPos[b] = pos; pos += bucketCnt[b]; }
    // Stable scatter into the second half of the scratch arrays, then copy back.
    for (let k = 0; k < n; k++) {
      const j = 18 + bucketPos[ch[k]]++;
      ch[j] = ch[k]; cm[j] = cm[k]; ct[j] = ct[k]; cf[j] = cf[k]; cs[j] = cs[k];
    }
    for (let k = 0; k < n; k++) {
      ch[k] = ch[18 + k]; cm[k] = cm[18 + k]; ct[k] = ct[18 + k]; cf[k] = cf[18 + k]; cs[k] = cs[18 + k];
    }
    return n;
  }

  // Quick solve (only when no solution exists yet): phase-1 IDA* to the
  // first G1 state, then phase-2 IDA*.
  let quickDone = false;
  function dfs1Quick(twist, flip, slice, depthLeft, prevFace, depth) {
    if (aborted1 || quickDone) return;
    if (++nodes1 > budget1) { aborted1 = true; return; }
    if (twist === 0 && flip === 0 && slice === SLICE_SOLVED) {
      const g = g1Coords(depth);
      const sol2 = solvePhase2(g.cPerm, g.ePerm, g.sPerm, prevFace, 30);
      if (sol2 !== null) {
        localSol = path1.slice(0, depth).concat(sol2);
        localBest = localSol.length;
        quickDone = true;
      }
      return;
    }
    {
      const ha = pruneTwistSlice[twist * 495 + slice];
      const hb = pruneFlipSlice[flip * 495 + slice];
      const hc = pruneTwistFlip[twist * 2048 + flip];
      if ((ha > hb ? (ha > hc ? ha : hc) : (hb > hc ? hb : hc)) > depthLeft || depthLeft === 0) return;
    }
    if (depth < 6) {
      const n = fillPhase1Children(twist, flip, slice, prevFace, depthLeft, depth);
      const cm = c1m[depth];
      const ct = c1t[depth];
      const cf = c1f[depth];
      const cs = c1s[depth];
      for (let k = 0; k < n; k++) {
        const m = cm[k];
        path1[depth] = m;
        dfs1Quick(ct[k], cf[k], cs[k], depthLeft - 1, FACE_OF[m], depth + 1);
        if (aborted1 || quickDone) return;
      }
      return;
    }
    const allowed = ALLOWED1[prevFace < 0 ? 6 : prevFace];
    for (let k = 0; k < allowed.length; k++) {
      const m = allowed[k];
      path1[depth] = m;
      dfs1Quick(twistMove[twist * 18 + m], flipMove[flip * 18 + m], sliceMove[slice * 18 + m], depthLeft - 1, FACE_OF[m], depth + 1);
      if (aborted1 || quickDone) return;
    }
  }

  // Process collected G1 states of phase-1 length p1, best lower bounds first.
  let collected = [];
  function processCollected(p1) {
    collected.sort((x, y) => x.lb2 - y.lb2);
    for (const entry of collected) {
      if (aborted2) break;
      if (p1 + entry.lb2 >= localBest) break;
      const prevFace = p1 > 0 ? FACE_OF[entry.path[p1 - 1]] : -1;
      const sol2 = solvePhase2(entry.cPerm, entry.ePerm, entry.sPerm, prevFace, localBest - p1 - 1);
      if (sol2 !== null && p1 + sol2.length < localBest) {
        localBest = p1 + sol2.length;
        localSol = entry.path.concat(sol2);
      }
    }
    collected = [];
  }

  // Enumerate phase-1 solutions of exactly `target` moves, collecting the
  // G1 states that could still beat localBest.
  function dfs1Enum(twist, flip, slice, depthLeft, prevFace, depth, target) {
    if (aborted1) return;
    if (++nodes1 > budget1) { aborted1 = true; return; }
    if (twist === 0 && flip === 0 && slice === SLICE_SOLVED) {
      if (depthLeft === 0) {
        const g = g1Coords(depth);
        if (depth + g.lb2 < localBest) {
          collected.push({ path: path1.slice(0, depth), cPerm: g.cPerm, ePerm: g.ePerm, sPerm: g.sPerm, lb2: g.lb2 });
          if (collected.length >= 1200) processCollected(target);
        }
      }
      return;
    }
    {
      const ha = pruneTwistSlice[twist * 495 + slice];
      const hb = pruneFlipSlice[flip * 495 + slice];
      const hc = pruneTwistFlip[twist * 2048 + flip];
      if ((ha > hb ? (ha > hc ? ha : hc) : (hb > hc ? hb : hc)) > depthLeft || depthLeft === 0) return;
    }
    if (depth < 6) {
      const n = fillPhase1Children(twist, flip, slice, prevFace, depthLeft, depth);
      const cm = c1m[depth];
      const ct = c1t[depth];
      const cf = c1f[depth];
      const cs = c1s[depth];
      for (let k = 0; k < n; k++) {
        const m = cm[k];
        path1[depth] = m;
        dfs1Enum(ct[k], cf[k], cs[k], depthLeft - 1, FACE_OF[m], depth + 1, target);
        if (aborted1) return;
      }
      return;
    }
    const allowed = ALLOWED1[prevFace < 0 ? 6 : prevFace];
    for (let k = 0; k < allowed.length; k++) {
      const m = allowed[k];
      path1[depth] = m;
      dfs1Enum(twistMove[twist * 18 + m], flipMove[flip * 18 + m], sliceMove[slice * 18 + m], depthLeft - 1, FACE_OF[m], depth + 1, target);
      if (aborted1) return;
    }
  }

  if (best === 100) {
    for (let d1 = startH1; d1 <= 14 && !quickDone && !aborted1; d1++) {
      dfs1Quick(startTwist, startFlip, startSlice, d1, -1, 0);
    }
    if (localSol === null) return null;
  }

  for (let p1 = startH1; p1 < localBest && !aborted1; p1++) {
    dfs1Enum(startTwist, startFlip, startSlice, p1, -1, 0, p1);
    processCollected(p1);
    if (aborted2) break;
  }
  return localSol;
}

function invertMoves(moves) {
  const out = [];
  for (let i = moves.length - 1; i >= 0; i--) {
    const m = moves[i];
    const power = m % 3;
    out.push(FACE_OF[m] * 3 + (power === 1 ? 1 : 2 - power));
  }
  return out;
}

function solveCube(cubie) {
  if (isSolved(cubie)) return [];
  const facelets = cubieToFacelets(cubie);
  let best = 100;
  let bestSol = null;
  let variant = 0;
  for (const rotation of ROTATIONS) {
    const rotated = parseFacelets(rotation.apply(facelets).join(''));
    for (const inverted of [false, true]) {
      const budget = BUDGETS[variant++];
      const target = inverted ? invertCubie(rotated) : rotated;
      const sol = searchVariant(target, budget, best);
      if (sol === null) continue;
      let mapped = inverted ? invertMoves(sol) : sol;
      mapped = mapped.map((m) => rotation.faceBack[FACE_OF[m]] * 3 + (m % 3));
      if (mapped.length < best && solvesCube(cubie, mapped)) {
        best = mapped.length;
        bestSol = mapped;
      }
    }
  }
  return bestSol ?? [];
}

function moveName(m) {
  return FACE_LETTERS[FACE_OF[m]] + ['', '2', "'"][m % 3];
}

// ---------------------------------------------------------------------------
// Entry point
// ---------------------------------------------------------------------------
for (const id of readdirSync(INPUT_DIR, { withFileTypes: true }).filter((e) => e.isDirectory()).map((e) => e.name).sort()) {
  const text = readFileSync(join(INPUT_DIR, id, 'cube.txt'), 'utf8').trim();
  const cubie = parseFacelets(text);
  if (cubie === null) throw new Error(`${id}/cube.txt names no cube`);
  const moves = solveCube(cubie);
  mkdirSync(join(OUTPUT_DIR, id), { recursive: true });
  writeFileSync(join(OUTPUT_DIR, id, 'solution.txt'), moves.map(moveName).join(' ') + '\n');
}

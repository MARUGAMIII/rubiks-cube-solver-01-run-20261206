// Rubik's Cube solver: Kociemba two-phase search, written from scratch.
//
// All cubie/move/coordinate tables are derived at startup from 3D geometry:
// facelets, corner/edge positions and layer rotations are defined by integer
// coordinates, and every table is computed from those definitions.
// Phase 1 (to the subgroup <U,D,R2,F2,L2,B2>) is enumerated by increasing
// depth over several whole-cube orientations; endpoints are tried in order
// of their phase-2 lower bound. Phase 2 is searched with pruning tables
// plus a meet-in-the-middle table of every phase-2 state within 7 moves of
// solved. The search budget is counted in DFS nodes (never the wall clock),
// so two runs on the same input produce byte-identical output.
import { readdirSync, readFileSync, mkdirSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------- geometry
const FACES = ['U', 'R', 'F', 'D', 'L', 'B'];
// Outward unit vector of each face, axes are (x=R, y=U, z=F).
const FACE_DIR = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];
const FACE_AXIS = [1, 0, 2, 1, 0, 2];

// Position + outward normal of facelet i (Kociemba order U,R,F,D,L,B,
// each face row-major as seen looking at that face).
function faceletGeom(i) {
  const f = (i / 9) | 0, r = ((i % 9) / 3) | 0, c = i % 3;
  switch (f) {
    case 0: return [[c - 1, 1, r - 1], FACE_DIR[0]];        // U: B at top
    case 1: return [[1, 1 - r, 1 - c], FACE_DIR[1]];        // R: F at left
    case 2: return [[c - 1, 1 - r, 1], FACE_DIR[2]];        // F
    case 3: return [[c - 1, -1, 1 - r], FACE_DIR[3]];       // D: F at top
    case 4: return [[-1, 1 - r, c - 1], FACE_DIR[4]];       // L: B at left
    default: return [[1 - c, 1 - r, -1], FACE_DIR[5]];      // B: R at left
  }
}
const key3 = (v) => (v[0] + 1) + 3 * (v[1] + 1) + 9 * (v[2] + 1);
const FACELET_AT = new Map();
for (let i = 0; i < 54; i++) {
  const [p, n] = faceletGeom(i);
  FACELET_AT.set(key3(p) * 27 + key3(n), i);
}
const faceletIndex = (p, n) => FACELET_AT.get(key3(p) * 27 + key3(n));
function faceOfDir(n) {
  for (let f = 0; f < 6; f++)
    if (FACE_DIR[f][0] === n[0] && FACE_DIR[f][1] === n[1] && FACE_DIR[f][2] === n[2]) return f;
  return -1;
}

// Corner positions (URF UFL ULB UBR DFR DLF DBL DRB) and edge positions
// (UR UF UL UB DR DF DL DB FR FL BL BR). The last four edges are the
// UD-slice edges; the first eight are the UD edges.
const CORNER_POS = [[1,1,1],[-1,1,1],[-1,1,-1],[1,1,-1],[1,-1,1],[-1,-1,1],[-1,-1,-1],[1,-1,-1]];
const EDGE_POS = [[1,1,0],[0,1,1],[-1,1,0],[0,1,-1],[1,-1,0],[0,-1,1],[-1,-1,0],[0,-1,-1],
                  [1,0,1],[-1,0,1],[-1,0,-1],[1,0,-1]];
// Sticker normals of a position, primary first. Corners: U/D normal first,
// in cyclically consistent order around the corner (n0 x n1 = -n2) so that
// orientation values sum to 0 mod 3. Edges: U/D normal for UD edges,
// F/B normal for slice edges.
function cornerNormals(p) {
  const n0 = [0, p[1], 0], a = [p[0], 0, 0], b = [0, 0, p[2]];
  const cross = [n0[1] * a[2] - n0[2] * a[1], n0[2] * a[0] - n0[0] * a[2], n0[0] * a[1] - n0[1] * a[0]];
  return (cross[0] === -b[0] && cross[1] === -b[1] && cross[2] === -b[2]) ? [n0, a, b] : [n0, b, a];
}
function edgeNormals(p) {
  const primary = p[1] !== 0 ? [0, p[1], 0] : [0, 0, p[2]];
  for (let ax = 0; ax < 3; ax++) {
    if (p[ax] === 0) continue;
    const n = [0, 0, 0]; n[ax] = p[ax];
    if (n[0] !== primary[0] || n[1] !== primary[1] || n[2] !== primary[2]) return [primary, n];
  }
}
const CORNER_NORMALS = CORNER_POS.map(cornerNormals);
const EDGE_NORMALS = EDGE_POS.map(edgeNormals);
// Home colours (face indices) of each cubie, in normal order.
const CORNER_COLORS = CORNER_NORMALS.map((ns) => ns.map(faceOfDir));
const EDGE_COLORS = EDGE_NORMALS.map((ns) => ns.map(faceOfDir));
const posIndex = (list, p) => list.findIndex((q) => q[0] === p[0] && q[1] === p[1] && q[2] === p[2]);

// Rotate a vector by k quarter turns (right-hand rule) about an axis.
function rotVec(v, axis, k) {
  let [x, y, z] = v;
  for (let i = 0; i < (k & 3); i++) {
    if (axis === 0) { const t = y; y = -z; z = t; }
    else if (axis === 1) { const t = x; x = z; z = -t; }
    else { const t = x; x = -y; y = t; }
  }
  return [x, y, z];
}

// ------------------------------------------------------------- move tables
// Move m = face*3 + (power-1); power 1,2,3 are clockwise quarter, half,
// counter-clockwise quarter turns seen looking at the face.
const NMOVE = 18;
const moveFace = (m) => (m / 3) | 0;
const movePower = (m) => (m % 3) + 1;
const invMove = (m) => moveFace(m) * 3 + (movePower(m) === 2 ? 1 : 3 - movePower(m));
// For each move: where each corner/edge position goes, and how the
// orientation value stored at the source position transforms.
const cornerDest = [], cornerOriTrans = [], edgeDest = [], edgeOriTrans = [];
for (let m = 0; m < NMOVE; m++) {
  const f = moveFace(m), axis = FACE_AXIS[f], s = FACE_DIR[f][axis];
  const k = ((-movePower(m) * s) % 4 + 4) % 4; // clockwise from outside
  const cd = new Int8Array(8), ct = [], ed = new Int8Array(12), et = [];
  for (let i = 0; i < 8; i++) {
    const p = CORNER_POS[i], inLayer = p[axis] === s;
    const q = inLayer ? rotVec(p, axis, k) : p;
    cd[i] = posIndex(CORNER_POS, q);
    const tr = new Int8Array(3);
    for (let o = 0; o < 3; o++) {
      const n = inLayer ? rotVec(CORNER_NORMALS[i][o], axis, k) : CORNER_NORMALS[i][o];
      tr[o] = CORNER_NORMALS[cd[i]].findIndex((w) => w[0] === n[0] && w[1] === n[1] && w[2] === n[2]);
    }
    ct.push(tr);
  }
  for (let i = 0; i < 12; i++) {
    const p = EDGE_POS[i], inLayer = p[axis] === s;
    const q = inLayer ? rotVec(p, axis, k) : p;
    ed[i] = posIndex(EDGE_POS, q);
    const tr = new Int8Array(2);
    for (let o = 0; o < 2; o++) {
      const n = inLayer ? rotVec(EDGE_NORMALS[i][o], axis, k) : EDGE_NORMALS[i][o];
      tr[o] = EDGE_NORMALS[ed[i]].findIndex((w) => w[0] === n[0] && w[1] === n[1] && w[2] === n[2]);
    }
    et.push(tr);
  }
  cornerDest.push(cd); cornerOriTrans.push(ct);
  edgeDest.push(ed); edgeOriTrans.push(et);
}
const PHASE2_MOVES = [];
for (let m = 0; m < NMOVE; m++) {
  const f = moveFace(m);
  if (f === 0 || f === 3 || movePower(m) === 2) PHASE2_MOVES.push(m);
}

// Cubie state: cp/co (corner cubie + orientation per position),
// ep/eo likewise for edges. Orientation 0 means the cubie's U/D colour
// (corners, UD edges) or F/B colour (slice edges) sits on the primary face.
function applyMove(st, m) {
  const cd = cornerDest[m], ct = cornerOriTrans[m], ed = edgeDest[m], et = edgeOriTrans[m];
  const cp = new Int8Array(8), co = new Int8Array(8), ep = new Int8Array(12), eo = new Int8Array(12);
  for (let i = 0; i < 8; i++) { cp[cd[i]] = st.cp[i]; co[cd[i]] = ct[i][st.co[i]]; }
  for (let i = 0; i < 12; i++) { ep[ed[i]] = st.ep[i]; eo[ed[i]] = et[i][st.eo[i]]; }
  return { cp, co, ep, eo };
}
function parseCube(str) {
  const s = str.trim();
  const cp = new Int8Array(8), co = new Int8Array(8), ep = new Int8Array(12), eo = new Int8Array(12);
  for (let i = 0; i < 8; i++) {
    const cols = CORNER_NORMALS[i].map((n) => FACES.indexOf(s[faceletIndex(CORNER_POS[i], n)]));
    for (let c = 0; c < 8; c++) {
      const home = CORNER_COLORS[c];
      if (home.includes(cols[0]) && home.includes(cols[1]) && home.includes(cols[2])) { cp[i] = c; break; }
    }
    co[i] = cols.findIndex((col) => col === 0 || col === 3);
  }
  for (let i = 0; i < 12; i++) {
    const cols = EDGE_NORMALS[i].map((n) => FACES.indexOf(s[faceletIndex(EDGE_POS[i], n)]));
    for (let c = 0; c < 12; c++) {
      const home = EDGE_COLORS[c];
      if (home.includes(cols[0]) && home.includes(cols[1])) { ep[i] = c; break; }
    }
    eo[i] = cols[0] === EDGE_COLORS[ep[i]][0] ? 0 : 1;
  }
  return { cp, co, ep, eo };
}
// Inverse cube state (the group inverse): solving it and inverting the
// solution sequence solves the original cube.
function inverseState(st) {
  const cp = new Int8Array(8), co = new Int8Array(8), ep = new Int8Array(12), eo = new Int8Array(12);
  for (let i = 0; i < 8; i++) { cp[st.cp[i]] = i; co[st.cp[i]] = (3 - st.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[st.ep[i]] = i; eo[st.ep[i]] = st.eo[i]; }
  return { cp, co, ep, eo };
}
function cubieToFacelets(st) {
  const out = new Array(54);
  for (let f = 0; f < 6; f++) out[f * 9 + 4] = FACES[f];
  for (let i = 0; i < 8; i++)
    for (let a = 0; a < 3; a++)
      out[faceletIndex(CORNER_POS[i], CORNER_NORMALS[i][(st.co[i] + a) % 3])] = FACES[CORNER_COLORS[st.cp[i]][a]];
  for (let i = 0; i < 12; i++)
    for (let a = 0; a < 2; a++)
      out[faceletIndex(EDGE_POS[i], EDGE_NORMALS[i][st.eo[i] ^ a])] = FACES[EDGE_COLORS[st.ep[i]][a]];
  return out.join('');
}
function isSolved(st) {
  for (let i = 0; i < 8; i++) if (st.cp[i] !== i || st.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (st.ep[i] !== i || st.eo[i] !== 0) return false;
  return true;
}

// -------------------------------------------------------------- coordinates
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const POP = new Uint8Array(256);
for (let i = 1; i < 256; i++) POP[i] = POP[i >> 1] + (i & 1);
function permRank(p, n, off) {
  let rank = 0, used = 0;
  for (let i = 0; i < n; i++) {
    const v = p[off + i];
    rank += POP[((1 << v) - 1) & ~used] * FACT[n - 1 - i];
    used |= 1 << v;
  }
  return rank;
}
function permUnrank(rank, n, out, off) {
  const avail = [];
  for (let i = 0; i < n; i++) avail.push(i);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i], idx = (rank / f) | 0;
    rank -= idx * f;
    out[off + i] = avail.splice(idx, 1)[0];
  }
}
const CHOOSE = [];
for (let n = 0; n < 13; n++) { CHOOSE.push(new Int32Array(13)); CHOOSE[n][0] = 1; }
for (let n = 1; n < 13; n++) for (let k = 1; k < 13; k++)
  CHOOSE[n][k] = CHOOSE[n - 1][k - 1] + (CHOOSE[n - 1][k] || 0);

const N_TWIST = 2187, N_FLIP = 2048, N_SLICE = 495, N_PERM8 = 40320, N_SPERM = 24;
const twistCoord = (co) => { let v = 0; for (let i = 6; i >= 0; i--) v = v * 3 + co[i]; return v; };
const flipCoord = (eo) => { let v = 0; for (let i = 10; i >= 0; i--) v = v * 2 + eo[i]; return v; };
function sliceCoord(ep) {
  let rank = 0, k = 0;
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) { k++; rank += CHOOSE[i][k]; }
  return rank;
}
const SLICE_GOAL = sliceCoord([0,1,2,3,4,5,6,7,8,9,10,11]);

function repState(kind, coord) {
  const st = {
    cp: Int8Array.from([0,1,2,3,4,5,6,7]), co: new Int8Array(8),
    ep: Int8Array.from([0,1,2,3,4,5,6,7,8,9,10,11]), eo: new Int8Array(12),
  };
  if (kind === 'twist') {
    let v = coord, sum = 0;
    for (let i = 0; i < 7; i++) { st.co[i] = v % 3; sum += st.co[i]; v = (v / 3) | 0; }
    st.co[7] = (3 - (sum % 3)) % 3;
  } else if (kind === 'flip') {
    let sum = 0;
    for (let i = 0; i < 11; i++) { st.eo[i] = (coord >> i) & 1; sum += st.eo[i]; }
    st.eo[11] = sum & 1;
  } else if (kind === 'slice') {
    const pos = [];
    let v = coord;
    for (let k = 4; k >= 1; k--) {
      let i = k - 1;
      while (CHOOSE[i + 1][k] <= v) i++;
      pos.unshift(i); v -= CHOOSE[i][k];
    }
    let ud = 0, sl = 8;
    for (let i = 0; i < 12; i++) st.ep[i] = pos.includes(i) ? sl++ : ud++;
  } else if (kind === 'cperm') {
    permUnrank(coord, 8, st.cp, 0);
  } else if (kind === 'eperm') {
    permUnrank(coord, 8, st.ep, 0);
  } else if (kind === 'sperm') {
    const tmp = new Int8Array(4);
    permUnrank(coord, 4, tmp, 0);
    for (let i = 0; i < 4; i++) st.ep[8 + i] = tmp[i] + 8;
  }
  return st;
}
function extractCoord(kind, st) {
  switch (kind) {
    case 'twist': return twistCoord(st.co);
    case 'flip': return flipCoord(st.eo);
    case 'slice': return sliceCoord(st.ep);
    case 'cperm': return permRank(st.cp, 8, 0);
    case 'eperm': return permRank(st.ep, 8, 0);
    case 'sperm': {
      const tmp = new Int8Array(4);
      for (let i = 0; i < 4; i++) tmp[i] = st.ep[8 + i] - 8;
      return permRank(tmp, 4, 0);
    }
  }
}
function buildMoveTable(kind, n) {
  const table = new Uint16Array(n * NMOVE);
  for (let coord = 0; coord < n; coord++) {
    const rep = repState(kind, coord);
    for (let m = 0; m < NMOVE; m++)
      table[coord * NMOVE + m] = extractCoord(kind, applyMove(rep, m));
  }
  return table;
}
const twistMove = buildMoveTable('twist', N_TWIST);
const flipMove = buildMoveTable('flip', N_FLIP);
const sliceMove = buildMoveTable('slice', N_SLICE);
const cpermMove = buildMoveTable('cperm', N_PERM8);
const epermMove = buildMoveTable('eperm', N_PERM8);
const spermMove = buildMoveTable('sperm', N_SPERM);

// ------------------------------------------------------------ pruning (BFS)
function buildPruning(nA, moveA, nB, moveB, goalA, goalB, moves) {
  const dist = new Uint8Array(nA * nB).fill(0xff);
  const queue = new Int32Array(nA * nB);
  let head = 0, tail = 0;
  const start = goalA * nB + goalB;
  dist[start] = 0; queue[tail++] = start;
  while (head < tail) {
    const cur = queue[head++];
    const a = (cur / nB) | 0, b = cur - a * nB, d = dist[cur] + 1;
    const aBase = a * NMOVE, bBase = b * NMOVE;
    for (let i = 0; i < moves.length; i++) {
      const m = moves[i];
      const nxt = moveA[aBase + m] * nB + moveB[bBase + m];
      if (dist[nxt] === 0xff) { dist[nxt] = d; queue[tail++] = nxt; }
    }
  }
  return dist;
}
const ALL_MOVES = Array.from({ length: NMOVE }, (_, i) => i);
const sliceTwistPrun = buildPruning(N_SLICE, sliceMove, N_TWIST, twistMove, SLICE_GOAL, 0, ALL_MOVES);
const sliceFlipPrun = buildPruning(N_SLICE, sliceMove, N_FLIP, flipMove, SLICE_GOAL, 0, ALL_MOVES);
const cpermSpermPrun = buildPruning(N_PERM8, cpermMove, N_SPERM, spermMove, 0, 0, PHASE2_MOVES);
const epermSpermPrun = buildPruning(N_PERM8, epermMove, N_SPERM, spermMove, 0, 0, PHASE2_MOVES);

const h1Of = (twist, flip, slice) => Math.max(
  sliceTwistPrun[slice * N_TWIST + twist], sliceFlipPrun[slice * N_FLIP + flip]);
const h2Of = (cperm, eperm, sperm) => Math.max(
  cpermSpermPrun[cperm * N_SPERM + sperm], epermSpermPrun[eperm * N_SPERM + sperm]);

// ------------------------------------------- phase-2 meet in the middle
// Every phase-2 state within MITM_DEPTH moves of solved, mapped to a code
// holding the move sequence that reaches it from solved (base-10 digits of
// PHASE2_MOVES indices, behind a leading 1). The table is complete to that
// depth, so a missing state is provably farther than MITM_DEPTH away.
const MITM_DEPTH = 7;
const mitm = new Map();
{
  mitm.set(0, 1);
  let frontier = [[0, 0, 0, 1]];
  for (let d = 1; d <= MITM_DEPTH; d++) {
    const next = [];
    for (const [c, e, s, code] of frontier) {
      for (let mi = 0; mi < PHASE2_MOVES.length; mi++) {
        const m = PHASE2_MOVES[mi];
        const nc = cpermMove[c * NMOVE + m], ne = epermMove[e * NMOVE + m], ns = spermMove[s * NMOVE + m];
        const key = (nc * N_PERM8 + ne) * N_SPERM + ns;
        if (!mitm.has(key)) {
          const ncode = code * 10 + mi;
          mitm.set(key, ncode);
          next.push([nc, ne, ns, ncode]);
        }
      }
    }
    frontier = next;
  }
}
const mitmDist = (code) => code < 10 ? 0 : code < 100 ? 1 : code < 1000 ? 2 :
  code < 10000 ? 3 : code < 100000 ? 4 : code < 1000000 ? 5 : code < 10000000 ? 6 : 7;

// ------------------------------------------------------------------- search
// Node budget per cube (deterministic work limit, tuned so the whole set of
// ten finishes well inside the 60s wall on one CPU).
const NODE_BUDGET = 8000000;

function compress(moves) {
  const out = [];
  for (const m of moves) {
    const f = moveFace(m);
    if (out.length && moveFace(out[out.length - 1]) === f) {
      const p = (movePower(out.pop()) + movePower(m)) % 4;
      if (p) out.push(f * 3 + p - 1);
    } else out.push(m);
  }
  return out;
}

export const STATS = {};

// Whole-cube rotations used as search orientations, as 3x3 integer matrices
// (row-major): identity, the other two axes brought to UD in both spins,
// and a half-turn spin about UD. (All 24 rotations were tried; spreading
// the node budget over more variants scored worse.)
const ROTATIONS = [
  [1,0,0, 0,1,0, 0,0,1],   // identity
  [1,0,0, 0,0,-1, 0,1,0],  // quarter turn about x
  [0,-1,0, 1,0,0, 0,0,1],  // quarter turn about z
  [1,0,0, 0,0,1, 0,-1,0],  // three-quarter turn about x
  [0,1,0, -1,0,0, 0,0,1],  // three-quarter turn about z
  [-1,0,0, 0,1,0, 0,0,-1], // half turn about y
];
const matVec = (m, v) => [
  m[0] * v[0] + m[1] * v[1] + m[2] * v[2],
  m[3] * v[0] + m[4] * v[1] + m[5] * v[2],
  m[6] * v[0] + m[7] * v[1] + m[8] * v[2],
];
const matTVec = (m, v) => [
  m[0] * v[0] + m[3] * v[1] + m[6] * v[2],
  m[1] * v[0] + m[4] * v[1] + m[7] * v[2],
  m[2] * v[0] + m[5] * v[1] + m[8] * v[2],
];
function rotateFacelets(str, mat) {
  const out = new Array(54);
  for (let i = 0; i < 54; i++) {
    const [p, n] = faceletGeom(i);
    const colour = FACES.indexOf(str[i]);
    out[faceletIndex(matVec(mat, p), matVec(mat, n))] =
      FACES[faceOfDir(matVec(mat, FACE_DIR[colour]))];
  }
  return out.join('');
}

function solveString(str, budget = NODE_BUDGET) {
  const ctx = {
    budget,
    nodes: 0, aborted: false, best: 100, bestSol: null,
    endpoints: 0, phase2Calls: 0, progression: [],
  };
  const path1 = [], path2 = [];
  let p2Limit = Infinity, p2Aborted = false;
  // Scratch child lists per phase-2 DFS depth: [move, cperm, eperm, sperm, h].
  const scratch2 = new Int32Array(20 * 10 * 5);

  function phase2DFS(cperm, eperm, sperm, depthLeft, prevFace) {
    if (++ctx.nodes > ctx.budget) { ctx.aborted = true; return false; }
    if (ctx.nodes > p2Limit) { p2Aborted = true; return false; }
    const h2 = h2Of(cperm, eperm, sperm);
    if (h2 > depthLeft) return false;
    if (h2 <= MITM_DEPTH) {
      const code = mitm.get((cperm * N_PERM8 + eperm) * N_SPERM + sperm);
      if (code !== undefined) {
        if (mitmDist(code) > depthLeft) return false;
        let c = code;
        while (c > 1) { path2.push(invMove(PHASE2_MOVES[c % 10])); c = (c / 10) | 0; }
        return true;
      }
      if (depthLeft <= MITM_DEPTH) return false;
    }
    const base = path2.length * 50;
    let nChild = 0;
    for (let i = 0; i < PHASE2_MOVES.length; i++) {
      const m = PHASE2_MOVES[i], f = moveFace(m);
      if (f === prevFace) continue;
      if (prevFace >= 0 && f % 3 === prevFace % 3 && f < prevFace) continue;
      const nc = cpermMove[cperm * NMOVE + m];
      const ne = epermMove[eperm * NMOVE + m];
      const ns = spermMove[sperm * NMOVE + m];
      const ch = h2Of(nc, ne, ns);
      if (ch > depthLeft - 1) continue;
      const o = base + nChild * 5;
      scratch2[o] = m; scratch2[o + 1] = nc; scratch2[o + 2] = ne; scratch2[o + 3] = ns; scratch2[o + 4] = ch;
      nChild++;
    }
    // Insertion sort children by lower bound, most promising first.
    for (let i = 1; i < nChild; i++) {
      const o = base + i * 5;
      const m = scratch2[o], nc = scratch2[o + 1], ne = scratch2[o + 2], ns = scratch2[o + 3], ch = scratch2[o + 4];
      let j = i - 1;
      while (j >= 0 && scratch2[base + j * 5 + 4] > ch) {
        const p = base + j * 5, q = p + 5;
        scratch2[q] = scratch2[p]; scratch2[q + 1] = scratch2[p + 1]; scratch2[q + 2] = scratch2[p + 2];
        scratch2[q + 3] = scratch2[p + 3]; scratch2[q + 4] = scratch2[p + 4];
        j--;
      }
      const q = base + (j + 1) * 5;
      scratch2[q] = m; scratch2[q + 1] = nc; scratch2[q + 2] = ne; scratch2[q + 3] = ns; scratch2[q + 4] = ch;
    }
    for (let i = 0; i < nChild; i++) {
      const o = base + i * 5;
      const m = scratch2[o];
      path2.push(m);
      if (phase2DFS(scratch2[o + 1], scratch2[o + 2], scratch2[o + 3], depthLeft - 1, moveFace(m))) return true;
      path2.pop();
      if (ctx.aborted || p2Aborted) return false;
    }
    return false;
  }

  // Try one G1 endpoint: path1 holds the phase-1 moves (in the current
  // orientation), faceMapBack maps orientation faces to original faces.
  function tryEndpoint(ep, ori) {
    const faceMapBack = ori.faceMapBack;
    const depth = ep.path.length;
    const last = depth > 0 ? ep.path[depth - 1] : -1;
    const mergeBonus = (last >= 0 && (moveFace(last) === 0 || moveFace(last) === 3 || movePower(last) === 2)) ? 1 : 0;
    const d2max = ctx.best >= 100 ? ep.h2 + 6 : ctx.best - depth - 1 + mergeBonus;
    if (ep.h2 > d2max) return;
    ctx.phase2Calls++;
    p2Limit = Math.min(ctx.budget, ctx.nodes + 400000);
    p2Aborted = false;
    path2.length = 0;
    if (phase2DFS(ep.cperm, ep.eperm, ep.sperm, d2max, -1)) {
      let sol = compress(ep.path.concat(path2))
        .map((m) => faceMapBack[moveFace(m)] * 3 + movePower(m) - 1);
      if (ori.invert) sol = sol.slice().reverse().map(invMove);
      const compressed = compress(sol);
      if (compressed.length < ctx.best) {
        ctx.best = compressed.length;
        ctx.bestSol = compressed;
        ctx.progression.push([ctx.nodes, ctx.best, depth]);
      }
    }
  }

  // Enumerate phase-1 paths of exactly maxDepth moves, collecting endpoints.
  // The edge permutation is only materialised at endpoints (by replaying
  // the path), which keeps the inner loop to table lookups.
  function enumerate(st, maxDepth, enumBudget) {
    const endpoints = [];
    path1.length = 0;
    function dfs(depth, twist, flip, slice, cperm, prevFace) {
      if (++ctx.nodes > enumBudget) { ctx.aborted = true; return; }
      if (depth === maxDepth) {
        if (twist === 0 && flip === 0 && slice === SLICE_GOAL) {
          const ep = Int8Array.from(st.ep), tmp = new Int8Array(12);
          for (const m of path1) {
            const ed = edgeDest[m];
            for (let i = 0; i < 12; i++) tmp[ed[i]] = ep[i];
            ep.set(tmp);
          }
          const eperm = permRank(ep, 8, 0);
          const stmp = new Int8Array(4);
          for (let i = 0; i < 4; i++) stmp[i] = ep[8 + i] - 8;
          const sperm = permRank(stmp, 4, 0);
          endpoints.push({
            path: path1.slice(), cperm, eperm, sperm,
            h2: h2Of(cperm, eperm, sperm),
          });
        }
        return;
      }
      const remaining = maxDepth - depth - 1;
      const tBase = twist * NMOVE, fBase = flip * NMOVE, sBase = slice * NMOVE, cBase = cperm * NMOVE;
      for (let f = 0; f < 6; f++) {
        if (f === prevFace) continue;
        if (prevFace >= 0 && f % 3 === prevFace % 3 && f < prevFace) continue;
        for (let p = 0; p < 3; p++) {
          const m = f * 3 + p;
          const nt = twistMove[tBase + m];
          const ns = sliceMove[sBase + m];
          if (sliceTwistPrun[ns * N_TWIST + nt] > remaining) continue;
          const nf = flipMove[fBase + m];
          if (sliceFlipPrun[ns * N_FLIP + nf] > remaining) continue;
          path1.push(m);
          dfs(depth + 1, nt, nf, ns, cpermMove[cBase + m], f);
          path1.pop();
          if (ctx.aborted) return;
        }
      }
    }
    dfs(0, twistCoord(st.co), flipCoord(st.eo), sliceCoord(st.ep), permRank(st.cp, 8, 0), -1);
    ctx.endpoints += endpoints.length;
    endpoints.sort((a, b) => a.h2 - b.h2);
    return endpoints;
  }

  // Search variants: each orientation of the cube and of its inverse.
  const invStr = cubieToFacelets(inverseState(parseCube(str)));
  const orientations = [];
  for (const mat of ROTATIONS) {
    const faceMapBack = [];
    for (let f = 0; f < 6; f++)
      faceMapBack.push(faceOfDir(matTVec(mat, FACE_DIR[f])));
    for (const [variantStr, invert] of [[str.trim(), false], [invStr, true]]) {
      const st = parseCube(rotateFacelets(variantStr, mat));
      orientations.push({
        st, faceMapBack, invert, promise: 99,
        nextD1: h1Of(twistCoord(st.co), flipCoord(st.eo), sliceCoord(st.ep)),
      });
    }
  }

  // Rounds of increasing phase-1 depth across all variants, so a good
  // solution is found early and the bound tightens for deeper rounds.
  // Each round gets a share of the node budget; deeper rounds first try
  // the variants whose shallower endpoints had the smallest total lower
  // bound (phase-1 depth + phase-2 lower bound).
  const rounds = [[10, 0.15], [11, 0.40], [12, 0.94]];
  for (const [cap, share] of rounds) {
    const ordered = cap === 10
      ? orientations
      : orientations.slice().sort((a, b) => a.promise - b.promise);
    const enumBudget = Math.floor(ctx.budget * share);
    for (const ori of ordered) {
      while (ori.nextD1 <= cap && ori.nextD1 < ctx.best && ctx.best > 15) {
        if (ctx.nodes > enumBudget) break;
        const d1 = ori.nextD1++;
        const endpoints = enumerate(ori.st, d1, enumBudget);
        ctx.aborted = false; // collected endpoints are still worth trying
        if (endpoints.length)
          ori.promise = Math.min(ori.promise, d1 + endpoints[0].h2);
        for (const ep of endpoints) {
          if (ctx.nodes > ctx.budget || ctx.best <= 15) break;
          if (ep.h2 > ctx.best - d1) break; // sorted by h2; merge can save 1
          tryEndpoint(ep, ori);
        }
        if (ctx.nodes > ctx.budget) {
          Object.assign(STATS, { nodes: ctx.nodes, endpoints: ctx.endpoints, phase2Calls: ctx.phase2Calls, best: ctx.best, progression: ctx.progression });
          return ctx.bestSol;
        }
      }
    }
  }
  Object.assign(STATS, { nodes: ctx.nodes, endpoints: ctx.endpoints, phase2Calls: ctx.phase2Calls, best: ctx.best, progression: ctx.progression });
  return ctx.bestSol;
}

const moveName = (m) => FACES[moveFace(m)] + ['', '2', "'"][movePower(m) - 1];

// ---------------------------------------------------------------------- I/O
export { parseCube, applyMove, isSolved, solveString, twistCoord, flipCoord, sliceCoord, permRank, h1Of, h2Of, twistMove, flipMove, sliceMove, cpermMove, epermMove, spermMove, PHASE2_MOVES, moveName, compress, faceletGeom, rotVec, FACE_AXIS, FACE_DIR, SLICE_GOAL, edgeDest, inverseState, cubieToFacelets };
const INPUT = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const OUTPUT = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
const isMain = process.argv[1] && import.meta.url === 'file://' + process.argv[1];
const ids = isMain ? readdirSync(INPUT).sort() : [];
// One deterministic node pool for the whole set: cubes that finish early
// (already at 15 moves or fewer) pass their unused budget to later cubes,
// which may spend up to a cap while keeping a reserve for the rest.
let pool = NODE_BUDGET * ids.length;
for (let idx = 0; idx < ids.length; idx++) {
  const id = ids[idx];
  const text = readFileSync(join(INPUT, id, 'cube.txt'), 'utf8');
  const st = parseCube(text);
  const surplus = pool - NODE_BUDGET * (ids.length - idx);
  const budget = NODE_BUDGET + Math.max(0, Math.min(4000000, surplus));
  const sol = isSolved(st) ? [] : solveString(text, budget);
  pool -= isSolved(st) ? 0 : STATS.nodes;
  // Self-check: replay the solution on the cubie state.
  let check = st;
  for (const m of sol) check = applyMove(check, m);
  if (!isSolved(check)) console.error(`warning: solution for ${id} does not solve the cube`);
  mkdirSync(join(OUTPUT, id), { recursive: true });
  writeFileSync(join(OUTPUT, id, 'solution.txt'), sol.map(moveName).join(' ') + '\n');
}

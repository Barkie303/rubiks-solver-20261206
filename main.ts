// Near-optimal Rubik's Cube solver: Kociemba's two-phase method pushed
// toward optimality. The cubie model comes from 3D sticker geometry —
// each face turn is an integer rotation of cubie positions and sticker
// normals, derived here rather than copied from a table. All search
// budgets are node counts, so every run is deterministic.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const FACES = 'URFDLB';
// Face normals in (x=R, y=U, z=F) coordinates, faces ordered U,R,F,D,L,B.
const FN = [[0,1,0],[1,0,0],[0,0,1],[0,-1,0],[-1,0,0],[0,0,-1]];
// For each face picture: which axis runs across (col) and down (row), and the
// sign that maps a coordinate in {-1,0,1} to an index in {0,1,2} via s*c+1.
const FCOL = [[0,1],[2,-1],[0,1],[0,1],[2,1],[0,-1]];
const FROW = [[2,1],[1,-1],[1,-1],[2,-1],[1,-1],[1,-1]];
function faceletIndex(f, p) {
  const c = FCOL[f][1] * p[FCOL[f][0]] + 1;
  const r = FROW[f][1] * p[FROW[f][0]] + 1;
  return f * 9 + r * 3 + c;
}
// Cubie home positions: corners URF,UFL,ULB,UBR,DFR,DLF,DBL,DRB;
// edges UR,UF,UL,UB,DR,DF,DL,DB,FR,FL,BL,BR.
const CPOS = [[1,1,1],[-1,1,1],[-1,1,-1],[1,1,-1],[1,-1,1],[-1,-1,1],[-1,-1,-1],[1,-1,-1]];
const EPOS = [[1,1,0],[0,1,1],[-1,1,0],[0,1,-1],[1,-1,0],[0,-1,1],[-1,-1,0],[0,-1,-1],[1,0,1],[-1,0,1],[-1,0,-1],[1,0,-1]];

// Corner sticker order: the U/D normal first, then the other two in the
// cyclic order whose triple product with the first is -1 (one consistent
// handedness for every corner, so orientation arithmetic mod 3 is sound).
const CFACE = []; // per corner: [faceIdx, faceIdx, faceIdx] in cyclic order
const CVEC = [];  // per corner: the same order as normal vectors
const CFLET = []; // per corner: facelet indices in cyclic order
const CCOL = [];  // per corner: home colours in cyclic order
for (let i = 0; i < 8; i++) {
  const [sx, sy, sz] = CPOS[i];
  const fx = sx > 0 ? 1 : 4, fy = sy > 0 ? 0 : 3, fz = sz > 0 ? 2 : 5;
  const order = sx * sy * sz > 0 ? [fy, fx, fz] : [fy, fz, fx];
  CFACE.push(order);
  CVEC.push(order.map((f) => FN[f]));
  CFLET.push(order.map((f) => faceletIndex(f, CPOS[i])));
  CCOL.push(order.map((f) => FACES[f]));
}
// Edge primary face: U/D for UD-layer edges, F/B for slice edges.
const EFLET = []; // per edge: [primary facelet, other facelet]
const ECOL = [];  // per edge: [primary home colour, other home colour]
const EVEC = [];  // per edge: primary normal vector
for (let i = 0; i < 12; i++) {
  const [sx, sy, sz] = EPOS[i];
  const fx = sx > 0 ? 1 : 4, fy = sy > 0 ? 0 : 3, fz = sz > 0 ? 2 : 5;
  const prim = sy !== 0 ? fy : fz;
  const other = sy !== 0 ? (sx !== 0 ? fx : fz) : fx;
  EFLET.push([faceletIndex(prim, EPOS[i]), faceletIndex(other, EPOS[i])]);
  ECOL.push([FACES[prim], FACES[other]]);
  EVEC.push(FN[prim]);
}

// Facelet string -> cubie state {cp,co,ep,eo}, or null if it names no cube.
function parseCube(s) {
  if (!/^[URFDLB]{54}$/.test(s)) return null;
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  const usedC = new Set(), usedE = new Set();
  for (let i = 0; i < 8; i++) {
    const cols = [s[CFLET[i][0]], s[CFLET[i][1]], s[CFLET[i][2]]];
    let o = -1;
    for (let k = 0; k < 3; k++) if (cols[k] === 'U' || cols[k] === 'D') o = k;
    if (o < 0) return null;
    let j = -1;
    for (let t = 0; t < 8; t++)
      if (CCOL[t][0] === cols[o] && CCOL[t][1] === cols[(o + 1) % 3] && CCOL[t][2] === cols[(o + 2) % 3]) j = t;
    if (j < 0 || usedC.has(j)) return null;
    usedC.add(j); cp[i] = j; co[i] = o;
  }
  for (let i = 0; i < 12; i++) {
    const a = s[EFLET[i][0]], b = s[EFLET[i][1]];
    let j = -1, o = 0;
    for (let t = 0; t < 12; t++) if (ECOL[t][0] === a && ECOL[t][1] === b) { j = t; o = 0; }
    if (j < 0) for (let t = 0; t < 12; t++) if (ECOL[t][0] === b && ECOL[t][1] === a) { j = t; o = 1; }
    if (j < 0 || usedE.has(j)) return null;
    usedE.add(j); ep[i] = j; eo[i] = o;
  }
  return { cp, co, ep, eo };
}

// Rotate vector v about face f's normal: power 1 = clockwise quarter turn
// seen looking at the face (-90 deg by the right-hand rule), 2 = half,
// 3 = counter-clockwise quarter. Rodrigues with integer arithmetic.
function rotVec(v, f, power) {
  const a = FN[f];
  const d = a[0] * v[0] + a[1] * v[1] + a[2] * v[2];
  const cx = a[1] * v[2] - a[2] * v[1], cy = a[2] * v[0] - a[0] * v[2], cz = a[0] * v[1] - a[1] * v[0];
  if (power === 1) return [a[0] * d - cx, a[1] * d - cy, a[2] * d - cz];
  if (power === 3) return [a[0] * d + cx, a[1] * d + cy, a[2] * d + cz];
  return [2 * a[0] * d - v[0], 2 * a[1] * d - v[1], 2 * a[2] * d - v[2]];
}
const eq3 = (a, b) => a[0] === b[0] && a[1] === b[1] && a[2] === b[2];
const dot3 = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
// The 18 moves, derived: move m = face*3 + (power-1). MOVES[m].cp[i] is the
// corner position whose cubie lands on i; .co[i] the orientation shift there.
const MOVES = [];
for (let m = 0; m < 18; m++) {
  const f = (m / 3) | 0, power = (m % 3) + 1, a = FN[f];
  const mv = { cp: new Array(8), co: new Array(8), ep: new Array(12), eo: new Array(12) };
  for (let j = 0; j < 8; j++) {
    let dest = j, shift = 0;
    if (dot3(CPOS[j], a) === 1) {
      const np = rotVec(CPOS[j], f, power);
      dest = CPOS.findIndex((p) => eq3(p, np));
      const rn = rotVec(CVEC[j][0], f, power);
      shift = CVEC[dest].findIndex((v) => eq3(v, rn));
    }
    mv.cp[dest] = j; mv.co[dest] = shift;
  }
  for (let j = 0; j < 12; j++) {
    let dest = j, flip = 0;
    if (dot3(EPOS[j], a) === 1) {
      const np = rotVec(EPOS[j], f, power);
      dest = EPOS.findIndex((p) => eq3(p, np));
      flip = eq3(rotVec(EVEC[j], f, power), EVEC[dest]) ? 0 : 1;
    }
    mv.ep[dest] = j; mv.eo[dest] = flip;
  }
  MOVES.push(mv);
}

// Apply move m to cubie arrays, writing into the out arrays.
function applyMove(cp, co, ep, eo, m, ocp, oco, oep, oeo) {
  const M = MOVES[m];
  for (let i = 0; i < 8; i++) { const j = M.cp[i]; ocp[i] = cp[j]; oco[i] = (co[j] + M.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { const j = M.ep[i]; oep[i] = ep[j]; oeo[i] = eo[j] ^ M.eo[i]; }
}
function isSolvedCubie(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}
// Coordinates (Kociemba): twist 3^7, flip 2^11, slice C(12,4),
// cornerPerm 8!, udEdgePerm 8!, slicePerm 4!.
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const BINOM = [];
for (let n = 0; n <= 12; n++) {
  BINOM.push(new Array(13).fill(0));
  for (let k = 0; k <= n; k++) BINOM[n][k] = k === 0 || k === n ? 1 : BINOM[n - 1][k - 1] + BINOM[n - 1][k];
}
function getTwist(co) { let t = 0; for (let i = 6; i >= 0; i--) t = t * 3 + co[i]; return t; }
function getFlip(eo) { let f = 0; for (let i = 0; i < 11; i++) f |= eo[i] << i; return f; }
function getSlice(ep) {
  let rank = 0, j = 0;
  for (let p = 0; p < 12; p++) if (ep[p] >= 8) { j++; rank += BINOM[p][j]; }
  return rank;
}
const SLICE_GOAL = 494;

function permRank(p, n, off, sub) {
  let r = 0;
  for (let i = 0; i < n; i++) {
    let c = 0;
    for (let j = i + 1; j < n; j++) if (p[off + j] < p[off + i]) c++;
    r = r * (n - i) + c;
  }
  return r;
}
function permUnrank(r, n) {
  const avail = [];
  for (let i = 0; i < n; i++) avail.push(i);
  const p = new Array(n);
  for (let i = 0; i < n; i++) {
    const idx = (r / FACT[n - 1 - i]) | 0;
    r -= idx * FACT[n - 1 - i];
    p[i] = avail.splice(idx, 1)[0];
  }
  return p;
}
const getCornerPerm = (cp) => permRank(cp, 8, 0);
const getUDEdgePerm = (ep) => permRank(ep, 8, 0);
function getSlicePerm(ep) {
  const p = [ep[8] - 8, ep[9] - 8, ep[10] - 8, ep[11] - 8];
  return permRank(p, 4, 0);
}
// Representative cubie arrays for one coordinate value (for move tables).
function twistRep(t) {
  const co = new Array(8); let s = 0;
  for (let i = 0; i < 7; i++) { co[i] = t % 3; s += co[i]; t = (t / 3) | 0; }
  co[7] = (3 - (s % 3)) % 3;
  return co;
}
function flipRep(f) {
  const eo = new Array(12); let s = 0;
  for (let i = 0; i < 11; i++) { eo[i] = (f >> i) & 1; s += eo[i]; }
  eo[11] = s & 1;
  return eo;
}

function sliceRep(s) {
  const pos = [];
  let r = s;
  for (let k = 4; k >= 1; k--) {
    let p = k - 1;
    while (BINOM[p + 1][k] <= r) p++;
    pos.push(p); r -= BINOM[p][k];
  }
  pos.reverse();
  const ep = new Array(12);
  let u = 0, q = 0;
  for (let p = 0; p < 12; p++) ep[p] = pos.includes(p) ? 8 + q++ : u++;
  return ep;
}
// Move tables.
const twistMove = new Uint16Array(2187 * 18);
const flipMove = new Uint16Array(2048 * 18);
const sliceMove = new Uint16Array(495 * 18);
const cornerMove = new Uint16Array(40320 * 18);
for (let t = 0; t < 2187; t++) {
  const co = twistRep(t), nc = new Array(8);
  for (let m = 0; m < 18; m++) {
    const M = MOVES[m];
    for (let i = 0; i < 8; i++) nc[i] = (co[M.cp[i]] + M.co[i]) % 3;
    twistMove[t * 18 + m] = getTwist(nc);
  }
}
for (let f = 0; f < 2048; f++) {
  const eo = flipRep(f), ne = new Array(12);
  for (let m = 0; m < 18; m++) {
    const M = MOVES[m];
    for (let i = 0; i < 12; i++) ne[i] = eo[M.ep[i]] ^ M.eo[i];
    flipMove[f * 18 + m] = getFlip(ne);
  }
}

for (let s = 0; s < 495; s++) {
  const ep = sliceRep(s), ne = new Array(12);
  for (let m = 0; m < 18; m++) {
    const M = MOVES[m];
    for (let i = 0; i < 12; i++) ne[i] = ep[M.ep[i]];
    sliceMove[s * 18 + m] = getSlice(ne);
  }
}
for (let c = 0; c < 40320; c++) {
  const cp = permUnrank(c, 8), nc = new Array(8);
  for (let m = 0; m < 18; m++) {
    const M = MOVES[m];
    for (let i = 0; i < 8; i++) nc[i] = cp[M.cp[i]];
    cornerMove[c * 18 + m] = getCornerPerm(nc);
  }
}
// Phase-2 moves: U,D in all powers plus R2,L2,F2,B2.
const P2MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];
const cornerMove2 = new Uint16Array(40320 * 10);
const udEdgeMove2 = new Uint16Array(40320 * 10);
const slicePermMove2 = new Uint8Array(24 * 10);
for (let c = 0; c < 40320; c++) {
  for (let mi = 0; mi < 10; mi++) cornerMove2[c * 10 + mi] = cornerMove[c * 18 + P2MOVES[mi]];
}
for (let u = 0; u < 40320; u++) {
  const ep = permUnrank(u, 8).concat([8, 9, 10, 11]), ne = new Array(12);
  for (let mi = 0; mi < 10; mi++) {
    const M = MOVES[P2MOVES[mi]];
    for (let i = 0; i < 12; i++) ne[i] = ep[M.ep[i]];
    udEdgeMove2[u * 10 + mi] = getUDEdgePerm(ne);
  }
}
for (let s = 0; s < 24; s++) {
  const ep = [0, 1, 2, 3, 4, 5, 6, 7].concat(permUnrank(s, 4).map((x) => x + 8)), ne = new Array(12);
  for (let mi = 0; mi < 10; mi++) {
    const M = MOVES[P2MOVES[mi]];
    for (let i = 0; i < 12; i++) ne[i] = ep[M.ep[i]];
    slicePermMove2[s * 10 + mi] = getSlicePerm(ne);
  }
}

// Pruning tables by BFS over coordinate pairs. Each entry is a lower bound
// on the moves still needed to bring that pair to its goal values.
function bfsPair(sizeA, sizeB, moveA, moveB, nMoves, startA, startB) {
  const table = new Uint8Array(sizeA * sizeB).fill(255);
  const queue = new Int32Array(sizeA * sizeB);
  let head = 0, tail = 0;
  const start = startA * sizeB + startB;
  table[start] = 0; queue[tail++] = start;
  while (head < tail) {
    const cur = queue[head++];
    const a = (cur / sizeB) | 0, b = cur - a * sizeB;
    const d = table[cur] + 1;
    const aBase = a * nMoves, bBase = b * nMoves;
    for (let m = 0; m < nMoves; m++) {
      const nxt = moveA[aBase + m] * sizeB + moveB[bBase + m];
      if (table[nxt] === 255) { table[nxt] = d; queue[tail++] = nxt; }
    }
  }
  return table;
}
function bfsSingle(size, move, nMoves) {
  const table = new Uint8Array(size).fill(255);
  const queue = new Int32Array(size);
  let head = 0, tail = 0;
  table[0] = 0; queue[tail++] = 0;
  while (head < tail) {
    const cur = queue[head++];
    const d = table[cur] + 1, base = cur * nMoves;
    for (let m = 0; m < nMoves; m++) {
      const nxt = move[base + m];
      if (table[nxt] === 255) { table[nxt] = d; queue[tail++] = nxt; }
    }
  }
  return table;
}
const prunTS = bfsPair(2187, 495, twistMove, sliceMove, 18, 0, SLICE_GOAL);
const prunFS = bfsPair(2048, 495, flipMove, sliceMove, 18, 0, SLICE_GOAL);
const prunCS = bfsPair(40320, 24, cornerMove2, slicePermMove2, 10, 0, 0);
const prunES = bfsPair(40320, 24, udEdgeMove2, slicePermMove2, 10, 0, 0);

// One more total-move lower bound: slice+cornerPerm jointly. It relaxes
// the full problem, so its BFS distances never overestimate the moves
// still needed. Built with a level-synchronous BFS over coordinate pairs.
function bfsSC() {
  // Frontier grouped by slice value, so table writes for one move stay
  // inside a single 40 KB row of the table (cache-friendly).
  const table = new Uint8Array(495 * 40320).fill(255);
  let fC = new Int32Array(1); fC[0] = 0;
  let fOff = new Int32Array(496);
  for (let a = SLICE_GOAL + 1; a < 496; a++) fOff[a] = 1;
  table[SLICE_GOAL * 40320] = 0;
  let tmpS = new Int32Array(1024), tmpC = new Int32Array(1024);
  const cnt = new Int32Array(495);
  for (let d = 1; ; d++) {
    cnt.fill(0);
    let tn = 0;
    for (let a = 0; a < 495; a++) {
      const gs = fOff[a], ge = fOff[a + 1];
      if (gs === ge) continue;
      const aBase = a * 18;
      for (let m = 0; m < 18; m++) {
        const na = sliceMove[aBase + m], base = na * 40320;
        for (let i = gs; i < ge; i++) {
          const nb = cornerMove[fC[i] * 18 + m];
          const idx = base + nb;
          if (table[idx] === 255) {
            table[idx] = d;
            if (tn === tmpS.length) {
              const nS = new Int32Array(tmpS.length * 2), nC = new Int32Array(tmpC.length * 2);
              nS.set(tmpS); nC.set(tmpC); tmpS = nS; tmpC = nC;
            }
            tmpS[tn] = na; tmpC[tn] = nb; tn++; cnt[na]++;
          }
        }
      }
    }
    if (tn === 0) break;
    const nOff = new Int32Array(496);
    for (let a = 0; a < 495; a++) nOff[a + 1] = nOff[a] + cnt[a];
    const nC = new Int32Array(tn);
    const pos = Int32Array.from(nOff);
    for (let i = 0; i < tn; i++) nC[pos[tmpS[i]]++] = tmpC[i];
    fC = nC; fOff = nOff;
  }
  return table;
}
const prunSC = bfsSC();
// Orientation pair bound: moves needed to untwist and unflip jointly.
const prunTF = bfsPair(2187, 2048, twistMove, flipMove, 18, 0, 0);
// Rank of the UD edges' relative order among the UD positions (defined
// for any state; phase-2 moves preserve the position sets, so this order
// evolves on its own under them).
function udGenOf(ep) {
  let r = 0, mask = 0;
  for (let i = 0, k = 0; i < 12; i++) {
    const v = ep[i];
    if (v >= 8) continue;
    let c = 0;
    for (let j = 0; j < v; j++) if (!(mask & (1 << j))) c++;
    r = r * (8 - k) + c;
    mask |= 1 << v;
    k++;
  }
  return r;
}

// Search bookkeeping: a shared node counter against a deterministic budget.
const ABORT = { tag: 'abort' };
const FOUND = { tag: 'found' };
let nodeCount = 0;
let nodeBudget = Infinity;
function tick() {
  if (++nodeCount > nodeBudget) throw ABORT;
}
// Edge-permutation buffers per search depth. Phase 1 tracks twist, flip,
// slice and cornerPerm through move tables, so only the edge permutation
// (needed to read phase-2 coordinates at G1 nodes) is walked explicitly.
const MAXD = 40;
const epBuf = [];
for (let d = 0; d < MAXD; d++) epBuf.push(new Uint8Array(12));
function loadEp(c) { epBuf[0].set(c.ep); }
function stepEp(d, m) {
  const M = MOVES[m].ep, src = epBuf[d], dst = epBuf[d + 1];
  for (let i = 0; i < 12; i++) dst[i] = src[M[i]];
}
const path1 = new Int32Array(MAXD);
const p1lbOf = (t, f, s) => {
  const a = prunTS[t * 495 + s], b = prunFS[f * 495 + s];
  return a > b ? a : b;
};
const p2lbOf = (c, u, s) => {
  const a = prunCS[c * 24 + s], b = prunES[u * 24 + s];
  return a > b ? a : b;
};
// Move pruning shared by both phases: never turn one face twice in a row,
// and of two opposite faces only allow U<R<F-side first (they commute).
function moveAllowed(face, prevFace) {
  if (face === prevFace) return false;
  if (prevFace >= 0 && face % 3 === prevFace % 3 && prevFace > face) return false;
  return true;
}

// Phase 2: IDA* over (cornerPerm, udEdgePerm, slicePerm) with the combined
// pruning tables. Scratch candidate rows are kept per depth, ordered by the
// child lower bound so promising moves go first.
const s2mi = new Int32Array(MAXD * 10), s2c = new Int32Array(MAXD * 10);
const s2u = new Int32Array(MAXD * 10), s2s = new Int32Array(MAXD * 10), s2lb = new Int32Array(MAXD * 10);
// One bounded DFS: any phase-2 solution of length <= bound, or -1. (IDA*
// repetition is avoided; callers that need the phase-2 optimum loop bounds.)
// A per-attempt node cap keeps single hard G1 states from eating the
// whole budget; exceeding it throws P2CAP.
const P2CAP = { tag: 'p2cap' };
let p2Nodes = 0, p2Cap = Infinity;
function phase2Find(c, u, s, bound, depth, prevFace, out) {
  tick();
  if (++p2Nodes > p2Cap) throw P2CAP;
  const lb = p2lbOf(c, u, s);
  if (lb === 0) return depth;
  if (depth + lb > bound) return -1;
  const off = depth * 10;
  let n = 0;
  for (let mi = 0; mi < 10; mi++) {
    const face = (P2MOVES[mi] / 3) | 0;
    if (!moveAllowed(face, prevFace)) continue;
    const nc = cornerMove2[c * 10 + mi], nu = udEdgeMove2[u * 10 + mi], ns = slicePermMove2[s * 10 + mi];
    const clb = p2lbOf(nc, nu, ns);
    if (depth + 1 + clb > bound) continue;
    s2mi[off + n] = mi; s2c[off + n] = nc; s2u[off + n] = nu; s2s[off + n] = ns; s2lb[off + n] = clb; n++;
  }
  for (let i = 1; i < n; i++) {
    const mi = s2mi[off + i], cc = s2c[off + i], uu = s2u[off + i], ss = s2s[off + i], ll = s2lb[off + i];
    let j = i - 1;
    while (j >= 0 && s2lb[off + j] > ll) {
      s2mi[off + j + 1] = s2mi[off + j]; s2c[off + j + 1] = s2c[off + j];
      s2u[off + j + 1] = s2u[off + j]; s2s[off + j + 1] = s2s[off + j]; s2lb[off + j + 1] = s2lb[off + j]; j--;
    }
    s2mi[off + j + 1] = mi; s2c[off + j + 1] = cc; s2u[off + j + 1] = uu; s2s[off + j + 1] = ss; s2lb[off + j + 1] = ll;
  }
  for (let i = 0; i < n; i++) {
    out[depth] = P2MOVES[s2mi[off + i]];
    const r = phase2Find(s2c[off + i], s2u[off + i], s2s[off + i], bound, depth + 1, (P2MOVES[s2mi[off + i]] / 3) | 0, out);
    if (r >= 0) return r;
  }
  return -1;
}

function phase2Solve(c, u, s, maxBound, prevFace, out) {
  p2Cap = Infinity;
  const lb = p2lbOf(c, u, s);
  for (let b = lb; b <= maxBound; b++) {
    const r = phase2Find(c, u, s, b, 0, prevFace, out);
    if (r >= 0) return r;
  }
  return -1;
}
// Phase-1 candidate scratch, per depth, ordered by child phase-1 bound.
const s1m = new Int32Array(MAXD * 18), s1t = new Int32Array(MAXD * 18), s1f = new Int32Array(MAXD * 18);
const s1A = new Int32Array(MAXD * 18), s1B = new Int32Array(MAXD * 18);
const s1s = new Int32Array(MAXD * 18), s1c = new Int32Array(MAXD * 18), s1lb = new Int32Array(MAXD * 18);
const s1p1 = new Int32Array(MAXD * 18), s1sc = new Int32Array(MAXD * 18);
const t1m = new Int32Array(18), t1t = new Int32Array(18), t1f = new Int32Array(18), t1s = new Int32Array(18);
const t1c = new Int32Array(18), t1lb = new Int32Array(18), t1p1 = new Int32Array(18), t1sc = new Int32Array(18);
// boundP1 limits the phase-1 length (via the phase-1 bound); boundTot
// limits the total length (via the total-move bounds). Candidates are
// ordered by their phase-1 bound so G1 is reached quickly.
genPhase1.cnt = new Int32Array(2048);
const childEp = new Uint8Array(12);
function genPhase1(depth, t, f, s, c, prevFace, boundP1, boundTot) {
  const off = depth * 18;
  let n = 0;
  for (let m = 0; m < 18; m++) {
    const face = (m / 3) | 0;
    if (!moveAllowed(face, prevFace)) continue;
    const nt = twistMove[t * 18 + m], nf = flipMove[f * 18 + m], ns = sliceMove[s * 18 + m];
    const lb = p1lbOf(nt, nf, ns);
    if (depth + 1 + lb > boundP1) continue;
    const nc = cornerMove[c * 18 + m];
    const sc = prunSC[ns * 40320 + nc];
    if (depth + 1 + sc > boundTot) continue;
    // Order by an estimated total: phase-1 bound plus joint phase-2
    // corner/edge bounds, so dives head for G1 states whose phase 2 will
    // be short. The estimate is only worth its cost near the G1 depth.
    let est = 0;
    if (depth >= boundP1 - 4) {
      const M = MOVES[m].ep, srcEp = epBuf[depth];
      for (let k = 0; k < 12; k++) childEp[k] = srcEp[M[k]];
      const spg = spGenOf(childEp);
      est = Math.max(prunCS[nc * 24 + spg], prunES[udGenOf(childEp) * 24 + spg]);
    }
    t1m[n] = m; t1t[n] = nt; t1f[n] = nf; t1s[n] = ns; t1c[n] = nc;
    t1lb[n] = (lb + est) * 32 + sc; t1p1[n] = lb; t1sc[n] = sc; n++;
  }
  // Counting sort by the ordering key, over the range actually present.
  const cnt = genPhase1.cnt;
  let kMin = 2048, kMax = -1;
  for (let i = 0; i < n; i++) { const k = t1lb[i]; if (k < kMin) kMin = k; if (k > kMax) kMax = k; }
  for (let k = kMin; k <= kMax; k++) cnt[k] = 0;
  for (let i = 0; i < n; i++) cnt[t1lb[i]]++;
  let sum = 0;
  for (let k = kMin; k <= kMax; k++) { const v = cnt[k]; cnt[k] = sum; sum += v; }
  for (let i = 0; i < n; i++) {
    const j = off + cnt[t1lb[i]]++;
    s1m[j] = t1m[i]; s1t[j] = t1t[i]; s1f[j] = t1f[i]; s1s[j] = t1s[i];
    s1c[j] = t1c[i]; s1lb[j] = t1lb[i]; s1p1[j] = t1p1[i]; s1sc[j] = t1sc[i];
  }
  return n;
}

// Fast first solution: shortest phase 1 (IDA*), then optimal phase 2 for it.
let fastC = 0;
function dfsFast1(depth, t, f, s, c, prevFace, bound) {
  tick();
  if (p1lbOf(t, f, s) === 0) { fastC = c; return depth; }
  if (depth >= bound) return -1;
  const n = genPhase1(depth, t, f, s, c, prevFace, bound, 1000000);
  const off = depth * 18;
  for (let i = 0; i < n; i++) {
    const m = s1m[off + i];
    stepEp(depth, m);
    path1[depth] = m;
    const r = dfsFast1(depth + 1, s1t[off + i], s1f[off + i], s1s[off + i], s1c[off + i], (m / 3) | 0, bound);
    if (r >= 0) return r;
  }
  return -1;
}
function fastSolve(cubie) {
  loadEp(cubie);
  const t = getTwist(cubie.co), f = getFlip(cubie.eo), s = getSlice(cubie.ep), c = getCornerPerm(cubie.cp);
  let d1 = -1;
  for (let b = p1lbOf(t, f, s); ; b++) {
    d1 = dfsFast1(0, t, f, s, c, -1, b);
    if (d1 >= 0) break;
  }
  const ep = epBuf[d1];
  const out = new Array(MAXD);
  const prevFace = d1 > 0 ? (path1[d1 - 1] / 3) | 0 : -1;
  const d2 = phase2Solve(fastC, getUDEdgePerm(ep), getSlicePerm(ep), 30, prevFace, out);
  const moves = [];
  for (let i = 0; i < d1; i++) moves.push(path1[i]);
  for (let i = 0; i < d2; i++) moves.push(out[i]);
  return moves;
}

// Optimal-seeking search: find a solution shorter than `limit`, or prove
// none exists. Phase-1 lengths are swept upward from the minimum; the
// depth-first walk for one length runs a bounded phase-2 search at every
// G1 state it reaches, and each improvement tightens the pruning bound
// for the rest of the sweep. Moves are ordered by an estimated total
// (phase-1 bound plus joint phase-2 corner/edge bounds) so promising G1
// states surface early. The node budget caps the work.
function spGenOf(ep) {
  let r = 0, mask = 0;
  for (let i = 0, k = 0; i < 12; i++) {
    const v = ep[i] - 8;
    if (v < 0) continue;
    let c = 0;
    for (let j = 0; j < v; j++) if (!(mask & (1 << j))) c++;
    r = r * (4 - k) + c;
    mask |= 1 << v;
    k++;
  }
  return r;
}
function improveSearch(cubie, limit, budget) {
  nodeCount = 0; nodeBudget = budget;
  loadEp(cubie);
  const t0 = getTwist(cubie.co), f0 = getFlip(cubie.eo), s0 = getSlice(cubie.ep), c0 = getCornerPerm(cubie.cp);
  const p1lb0 = p1lbOf(t0, f0, s0), sc0 = prunSC[s0 * 40320 + c0];
  const LB = Math.max(p1lb0, sc0, prunTF[t0 * 2048 + f0]);
  let best = limit, bestMoves = null;
  if (best <= LB) return { moves: null, proven: true, nodes: 0 };
  const out2 = new Array(MAXD);
  const record = (depth, d2) => {
    bestMoves = [];
    for (let k = 0; k < depth; k++) bestMoves.push(path1[k]);
    for (let k = 0; k < d2; k++) bestMoves.push(out2[k]);
  };

  function dfsD1(depth, t, f, s, c, prevFace, d1target, lb, sc) {
    if (++nodeCount > nodeBudget) throw ABORT;
    if (depth + lb > d1target) return;
    if (depth + sc >= best) return;
    if (depth + prunTF[t * 2048 + f] >= best) return;
    if (lb === 0 && depth === d1target) {
      const ep = epBuf[depth];
      const u = getUDEdgePerm(ep), sp = getSlicePerm(ep);
      if (depth + p2lbOf(c, u, sp) < best) {
        p2Nodes = 0; p2Cap = 4000;
        let d2 = -1;
        try { d2 = phase2Find(c, u, sp, best - 1 - depth, 0, prevFace, out2); }
        catch (e) { if (e !== P2CAP) throw e; }
        if (d2 >= 0) {
          best = depth + d2; record(depth, d2);
          if (DEBUG) console.error('best', best, 'd1', d1target, 'nodes', nodeCount);
          if (best <= LB) throw FOUND;
        }
      }
      return;
    }
    if (depth >= d1target) return;
    // Inline child generation, insertion-sorted by an estimated total.
    const off = depth * 18;
    const nearG1 = depth >= d1target - 4;
    const srcEp = epBuf[depth];
    let n = 0;
    for (let m = 0; m < 18; m++) {
      const face = (m / 3) | 0;
      if (!moveAllowed(face, prevFace)) continue;
      const nt = twistMove[t * 18 + m], nf = flipMove[f * 18 + m], ns = sliceMove[s * 18 + m];
      const nlb = p1lbOf(nt, nf, ns);
      if (depth + 1 + nlb > d1target) continue;
      const nc = cornerMove[c * 18 + m];
      const nsc = prunSC[ns * 40320 + nc];
      if (depth + 1 + nsc >= best) continue;
      let est = 0;
      if (nearG1) {
        const M = MOVES[m].ep;
        for (let k = 0; k < 12; k++) childEp[k] = srcEp[M[k]];
        const spg = spGenOf(childEp);
        est = Math.max(prunCS[nc * 24 + spg], prunES[udGenOf(childEp) * 24 + spg]);
      }
      const key = (nlb + est) * 32 + nsc;
      const pA = nt | (nf << 12) | (ns << 23);
      const pB = nc | (nlb << 17) | (nsc << 22);
      let j = n - 1;
      while (j >= 0 && s1lb[off + j] > key) {
        s1m[off + j + 1] = s1m[off + j]; s1lb[off + j + 1] = s1lb[off + j];
        s1A[off + j + 1] = s1A[off + j]; s1B[off + j + 1] = s1B[off + j];
        j--;
      }
      s1m[off + j + 1] = m; s1lb[off + j + 1] = key;
      s1A[off + j + 1] = pA; s1B[off + j + 1] = pB;
      n++;
    }
    for (let i = 0; i < n; i++) {
      const m = s1m[off + i], pA = s1A[off + i], pB = s1B[off + i];
      stepEp(depth, m); path1[depth] = m;
      dfsD1(depth + 1, pA & 4095, (pA >> 12) & 2047, pA >>> 23, pB & 131071, (m / 3) | 0, d1target, (pB >> 17) & 31, pB >> 22);
    }
  }
  try {
    for (let d1 = p1lb0; d1 < best; d1++) {
      dfsD1(0, t0, f0, s0, c0, -1, d1, p1lb0, sc0);
      if (DEBUG) console.error('d1 done', d1, 'best', best, 'nodes', nodeCount);
    }
    return { moves: bestMoves, proven: best <= LB, nodes: nodeCount };
  } catch (e) {
    if (e === FOUND) return { moves: bestMoves, proven: true, nodes: nodeCount };
    if (e === ABORT) return { moves: bestMoves, proven: false, nodes: nodeCount };
    throw e;
  }
}

// Merge adjacent turns of one face (U U -> U2, U U' -> nothing, ...).
function mergeMoves(moves) {
  const st = [];
  for (const m of moves) {
    const face = (m / 3) | 0, q = (m % 3) + 1;
    if (st.length && ((st[st.length - 1] / 3) | 0) === face) {
      const sum = ((st[st.length - 1] % 3) + 1 + q) % 4;
      st.pop();
      if (sum !== 0) st.push(face * 3 + sum - 1);
    } else st.push(m);
  }
  return st;
}
function invertCubie(c) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) { cp[c.cp[i]] = i; co[c.cp[i]] = (3 - c.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[c.ep[i]] = i; eo[c.ep[i]] = c.eo[i]; }
  return { cp, co, ep, eo };
}
function invertMoves(moves) {
  const out = [];
  for (let i = moves.length - 1; i >= 0; i--) {
    const m = moves[i], p = m % 3;
    out.push(((m / 3) | 0) * 3 + (p === 1 ? 1 : 2 - p));
  }
  return out;
}
// Whole-cube rotations give the solver different G1 axes to work with:
// rotate the cube (centres relabelled to the fixed scheme), solve there,
// and map the moves back. Rotation is a group symmetry, so lengths and
// validity carry over exactly.
const FLET_POS = [], FLET_NORM = [];
for (let f = 0; f < 6; f++) {
  for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) {
    const p = [FN[f][0], FN[f][1], FN[f][2]];
    p[FCOL[f][0]] = FCOL[f][1] * (c - 1);
    p[FROW[f][0]] = FROW[f][1] * (r - 1);
    FLET_POS.push(p); FLET_NORM.push(f);
  }
}
const faceOfVec = (v) => FN.findIndex((n) => eq3(n, v));
function toFacelets(c) {
  const out = new Array(54);
  for (let f = 0; f < 6; f++) out[f * 9 + 4] = FACES[f];
  for (let i = 0; i < 8; i++) for (let m = 0; m < 3; m++) out[CFLET[i][m]] = CCOL[c.cp[i]][(m - c.co[i] + 3) % 3];
  for (let i = 0; i < 12; i++) {
    out[EFLET[i][0]] = ECOL[c.ep[i]][c.eo[i]];
    out[EFLET[i][1]] = ECOL[c.ep[i]][1 - c.eo[i]];
  }
  return out.join('');
}
function rotateCubie(cubie, R) {
  const s = toFacelets(cubie);
  const out = new Array(54);
  for (let idx = 0; idx < 54; idx++) {
    const np = R(FLET_POS[idx]);
    const nnf = faceOfVec(R(FN[FLET_NORM[idx]]));
    const ncolor = FACES[faceOfVec(R(FN[FACES.indexOf(s[idx])]))];
    out[faceletIndex(nnf, np)] = ncolor;
  }
  return parseCube(out.join(''));
}
function unrotateMoves(moves, Rinv) {
  return moves.map((m) => faceOfVec(Rinv(FN[(m / 3) | 0])) * 3 + (m % 3));
}
const ROT_X90 = (v) => [v[0], -v[2], v[1]];
const ROT_X90_INV = (v) => [v[0], v[2], -v[1]];
const ROT_Z_90 = (v) => [v[1], -v[0], v[2]];
const ROT_Z_90_INV = (v) => [-v[1], v[0], v[2]];
const ROTATIONS = [
  [ROT_X90, ROT_X90_INV], [ROT_Z_90, ROT_Z_90_INV],
];
function solves(cubie, moves) {
  let cp = cubie.cp.slice(), co = cubie.co.slice(), ep = cubie.ep.slice(), eo = cubie.eo.slice();
  for (const m of moves) {
    const ncp = new Array(8), nco = new Array(8), nep = new Array(12), neo = new Array(12);
    applyMove(cp, co, ep, eo, m, ncp, nco, nep, neo);
    cp = ncp; co = nco; ep = nep; eo = neo;
  }
  return isSolvedCubie({ cp, co, ep, eo });
}

// Per-cube node budgets (deterministic; calibrated so ten hard cubes stay
// well inside the 60 s limit on this machine).
const BUDGET_ORIG = 2000000;
const BUDGET_INV = 1300000;
const BUDGET_ROT = 400000;
const DEBUG = process.env.MAKEFUN_DEBUG === '1';
function solveCube(cubie) {
  if (isSolvedCubie(cubie)) return [];
  nodeCount = 0; nodeBudget = Infinity;
  let best = mergeMoves(fastSolve(cubie));
  const t0 = getTwist(cubie.co), f0 = getFlip(cubie.eo), s0 = getSlice(cubie.ep), c0 = getCornerPerm(cubie.cp);
  const LB = Math.max(p1lbOf(t0, f0, s0), prunSC[s0 * 40320 + c0], prunTF[t0 * 2048 + f0]);
  if (DEBUG) console.error('fast', best.length, 'LB', LB, 'p1lb', p1lbOf(t0, f0, s0), 'sc', prunSC[s0 * 40320 + c0], 'tf', prunTF[t0 * 2048 + f0]);
  let proven = best.length <= LB;
  if (!proven) {
    // Rotated axes first: sweeps on other G1 axes often tighten the
    // incumbent before the main sweep spends its budget.
    for (const [R, Rinv] of ROTATIONS) {
      const rc = rotateCubie(cubie, R);
      if (!rc) continue;
      nodeCount = 0; nodeBudget = Infinity;
      const cand0 = mergeMoves(unrotateMoves(fastSolve(rc), Rinv));
      if (cand0.length < best.length && solves(cubie, cand0)) best = cand0;
      if (best.length <= LB) break;
      const rr = improveSearch(rc, best.length, BUDGET_ROT);
      if (DEBUG) console.error('rot nodes', rr.nodes);
      if (rr.moves) {
        const cand = mergeMoves(unrotateMoves(rr.moves, Rinv));
        if (cand.length < best.length && solves(cubie, cand)) best = cand;
      }
      if (best.length <= LB) break;
    }
    proven = best.length <= LB;
  }
  if (!proven) {
    const r1 = improveSearch(cubie, best.length, BUDGET_ORIG);
    if (DEBUG) console.error('orig nodes', r1.nodes, 'proven', r1.proven);
    if (r1.moves) { const cand = mergeMoves(r1.moves); if (cand.length < best.length) best = cand; }
    proven = r1.proven || best.length <= LB;
  }
  if (!proven) {
    const inv = invertCubie(cubie);
    nodeCount = 0; nodeBudget = Infinity;
    const invFast = mergeMoves(invertMoves(fastSolve(inv)));
    if (invFast.length < best.length) best = invFast;
    if (best.length > LB) {
      const r2 = improveSearch(inv, best.length, BUDGET_INV);
      if (DEBUG) console.error('inv nodes', r2.nodes, 'proven', r2.proven);
      if (r2.moves) { const cand = mergeMoves(invertMoves(r2.moves)); if (cand.length < best.length) best = cand; }
    }
  }
  if (!solves(cubie, best)) {
    nodeCount = 0; nodeBudget = Infinity;
    best = mergeMoves(fastSolve(cubie));
    if (!solves(cubie, best)) return [];
  }
  return best;
}

const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];
const IN_DIR = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const OUT_DIR = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
for (const id of readdirSync(IN_DIR).sort()) {
  const outPath = join(OUT_DIR, id, 'solution.txt');
  try {
    const text = readFileSync(join(IN_DIR, id, 'cube.txt'), 'utf8').trim();
    const cubie = parseCube(text);
    const moves = cubie ? solveCube(cubie) : [];
    mkdirSync(join(OUT_DIR, id), { recursive: true });
    writeFileSync(outPath, moves.length ? moves.map(moveName).join(' ') + '\n' : '');
    if (DEBUG) console.error(id, 'moves', moves.length);
  } catch (e) {
    if (DEBUG) console.error('error on', id, e && e.stack ? e.stack : e);
    try {
      mkdirSync(join(OUT_DIR, id), { recursive: true });
      writeFileSync(outPath, '');
    } catch (_) { /* output dir unwritable: nothing more to do */ }
  }
}

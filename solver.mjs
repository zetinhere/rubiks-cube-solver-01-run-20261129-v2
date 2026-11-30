// Thistlethwaite 4-stage Rubik's cube solver — my own implementation.
// Algorithm (genuinely different from Kociemba two-phase, v1): four nested
// subgroups, restricting one face pair to half-turns per stage:
//   G0 --18 moves--> G1 = <U,D,L,R,F2,B2>     (edge orientation = 0)
//      --14 moves--> G2 = <U,D,R2,L2,F2,B2>   (corner orientation = 0, E-slice)
//      --10 moves--> G3 = <half-turns>        (domino: tetrads, parity)
//      --6 moves---> solved.
// Per stage: stage 1 greedy descent on the exact EO pattern distance;
// stage 2 exact table lookup over the (corner-orientation, E-slice) coset
// space (1,082,565 cosets, BFS at startup); stage 3 IDA* over G2 moves with
// the exact (tetrad, edge-set, parity) joint distance as heuristic and an
// exact half-turn-group membership test as goal, minimising the combined
// stage-3 + stage-4 length; stage 4 exact table lookup over the 663,552
// half-turn-group states (BFS at startup). Deterministic: searches count
// nodes, never the clock; all tables are built by deterministic BFS.
// Cube model: Kociemba cubie representation; the six quarter-turn tables are
// the competition kit's published move spec (generator/subject/cube.mjs).

export const FACES = 'URFDLB';

// Six quarter-turn tables (kit BASIC spec): cp[to] = source corner position,
// co[to] = orientation delta, ep/eo likewise for edges.
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // U
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // R
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] }, // F
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // D
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // L
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] }, // B
];

function composeMove(a, b) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let to = 0; to < 8; to++) { const mid = b.cp[to]; cp[to] = a.cp[mid]; co[to] = (a.co[mid] + b.co[to]) % 3; }
  for (let to = 0; to < 12; to++) { const mid = b.ep[to]; ep[to] = a.ep[mid]; eo[to] = (a.eo[mid] + b.eo[to]) % 2; }
  return { cp, co, ep, eo };
}
export const MOVES = [];
for (let f = 0; f < 6; f++) {
  let acc = BASIC[f];
  for (let p = 0; p < 3; p++) { MOVES.push(acc); acc = composeMove(acc, BASIC[f]); }
}
export const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];
export const EP_NEWPOS = MOVES.map((mv) => { const np = new Array(12); for (let to = 0; to < 12; to++) np[mv.ep[to]] = to; return np; });
export const CP_NEWPOS = MOVES.map((mv) => { const np = new Array(8); for (let to = 0; to < 8; to++) np[mv.cp[to]] = to; return np; });
const EP_PREV = MOVES.map((mv) => { const np = new Array(12); for (let to = 0; to < 12; to++) np[mv.ep[to]] = to; return np; });

export function applyMove(st, m) {
  const mv = MOVES[m];
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let to = 0; to < 8; to++) { cp[to] = st.cp[mv.cp[to]]; co[to] = (st.co[mv.cp[to]] + mv.co[to]) % 3; }
  for (let to = 0; to < 12; to++) { ep[to] = st.ep[mv.ep[to]]; eo[to] = (st.eo[mv.ep[to]] + mv.eo[to]) % 2; }
  return { cp, co, ep, eo };
}
export function isSolved(st) {
  for (let i = 0; i < 8; i++) if (st.cp[i] !== i || st.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (st.ep[i] !== i || st.eo[i] !== 0) return false;
  return true;
}

// facelet parsing (kit net diagram)
const CORNER_FACELET = [[8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11], [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51]];
const EDGE_FACELET = [[5, 10], [7, 19], [3, 37], [1, 46], [32, 16], [28, 25], [30, 43], [34, 52], [23, 12], [21, 41], [50, 39], [48, 14]];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];
export function parseFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  const seenC = new Set(), seenE = new Set();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const c0 = s[CORNER_FACELET[i][ori]];
    const c1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const c2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === c0 && cc[1] === c1 && cc[2] === c2);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    cp[i] = j; co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]], b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) { j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a); o = 1; }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    ep[i] = j; eo[i] = o;
  }
  return { cp, co, ep, eo };
}

// ------------------------------------------------------------ index codecs
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040];
export function coIndex(co) { let x = 0; for (let i = 0; i < 7; i++) x = x * 3 + co[i]; return x; }
export function coFromIndex(x, co) {
  for (let i = 6; i >= 0; i--) { co[i] = x % 3; x = (x / 3) | 0; }
  co[7] = (3 - ((co[0] + co[1] + co[2] + co[3] + co[4] + co[5] + co[6]) % 3)) % 3;
}
export function eoIndex(eo) { let x = 0; for (let i = 0; i < 11; i++) x = x * 2 + eo[i]; return x; }
export function eoFromIndex(x, eo) {
  for (let i = 10; i >= 0; i--) { eo[i] = x % 2; x = (x / 2) | 0; }
  eo[11] = (eo[0] + eo[1] + eo[2] + eo[3] + eo[4] + eo[5] + eo[6] + eo[7] + eo[8] + eo[9] + eo[10]) % 2;
}
export function cpIndex(cp) {
  let x = 0;
  for (let i = 0; i < 8; i++) { let c = 0; for (let j = i + 1; j < 8; j++) if (cp[j] < cp[i]) c++; x += c * FACT[7 - i]; }
  return x;
}
export function cpFromIndex(x, cp) {
  const avail = [0, 1, 2, 3, 4, 5, 6, 7];
  for (let i = 0; i < 8; i++) { const f = FACT[7 - i]; const c = (x / f) | 0; x %= f; cp[i] = avail.splice(c, 1)[0]; }
}
export function permIndex(a) {
  let x = 0;
  for (let i = 0; i < a.length; i++) { let c = 0; for (let j = i + 1; j < a.length; j++) if (a[j] < a[i]) c++; x += c * FACT[a.length - 1 - i]; }
  return x;
}
export function permFromIndex(x, n, out) {
  const avail = []; for (let i = 0; i < n; i++) avail.push(i);
  for (let i = 0; i < n; i++) { const f = FACT[n - 1 - i]; const c = (x / f) | 0; x %= f; out[i] = avail.splice(c, 1)[0]; }
  return out;
}
function Cnk(n, k) { if (k < 0 || k > n) return 0; let v = 1; for (let i = 0; i < k; i++) v = v * (n - i) / (i + 1); return v; }
export function combRank(sub, n) {
  let r = 0, prev = -1;
  for (let i = 0; i < sub.length; i++) { for (let v = prev + 1; v < sub[i]; v++) r += Cnk(n - 1 - v, sub.length - 1 - i); prev = sub[i]; }
  return r;
}
export function combUnrank(r, n, k, out) {
  let prev = -1;
  for (let i = 0; i < k; i++) { let v = prev + 1; while (r >= Cnk(n - 1 - v, k - 1 - i)) { r -= Cnk(n - 1 - v, k - 1 - i); v++; } out[i] = v; prev = v; }
  return out;
}

// ------------------------------------------------------------ move sets
export const HALF = [1, 4, 7, 10, 13, 16]; // U2 R2 F2 D2 L2 B2
export const G1MOVES = [0, 1, 2, 9, 10, 11, 12, 13, 14, 3, 4, 5, 7, 16]; // U,D,L,R q+h, F2,B2
export const G2MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16]; // U,D q+h, R2,L2,F2,B2
const UD_SLOTS = [0, 1, 2, 3, 4, 5, 6, 7];
const E_SLOTS = [8, 9, 10, 11];
const T1 = [0, 2, 4, 6]; // tetrad-1 corner pieces
const S1 = [0, 2, 4, 6]; // set-1 UD edge pieces {UR,UL,DR,DL}

// ------------------------------------------------------------ tables (built once)
let T = null;
function buildPDB(size, moveTable, moves, start = 0) {
  const dist = new Uint8Array(size).fill(255);
  dist[start] = 0;
  const q = new Int32Array(size);
  let qh = 0, qt = 0;
  q[qt++] = start;
  while (qh < qt) {
    const s = q[qh++];
    const d = dist[s];
    const base = s * 18;
    for (const m of moves) {
      const n = moveTable[base + m];
      if (dist[n] === 255) { dist[n] = d + 1; q[qt++] = n; }
    }
  }
  return dist;
}
function buildCoMove() {
  const t = new Uint16Array(2187 * 18);
  const co = new Array(8), nc = new Array(8);
  for (let idx = 0; idx < 2187; idx++) {
    coFromIndex(idx, co);
    for (let m = 0; m < 18; m++) {
      const mv = MOVES[m];
      for (let to = 0; to < 8; to++) nc[to] = (co[mv.cp[to]] + mv.co[to]) % 3;
      t[idx * 18 + m] = coIndex(nc);
    }
  }
  return t;
}
function buildEoMove() {
  const t = new Uint16Array(2048 * 18);
  const eo = new Array(12), ne = new Array(12);
  for (let idx = 0; idx < 2048; idx++) {
    eoFromIndex(idx, eo);
    for (let m = 0; m < 18; m++) {
      const mv = MOVES[m];
      for (let to = 0; to < 12; to++) ne[to] = (eo[mv.ep[to]] + mv.eo[to]) % 2;
      t[idx * 18 + m] = eoIndex(ne);
    }
  }
  return t;
}
function buildCpMove() {
  const t = new Uint16Array(40320 * 18);
  const cp = new Array(8), nc = new Array(8);
  for (let idx = 0; idx < 40320; idx++) {
    cpFromIndex(idx, cp);
    for (let m = 0; m < 18; m++) {
      const mv = MOVES[m];
      for (let to = 0; to < 8; to++) nc[to] = cp[mv.cp[to]];
      t[idx * 18 + m] = cpIndex(nc);
    }
  }
  return t;
}
function buildEsliceMove() {
  const t = new Uint16Array(495 * 18);
  const sub = new Array(4), nsub = new Array(4);
  for (let idx = 0; idx < 495; idx++) {
    combUnrank(idx, 12, 4, sub);
    for (let m = 0; m < 18; m++) {
      const nm = EP_NEWPOS[m];
      for (let k = 0; k < 4; k++) nsub[k] = nm[sub[k]];
      nsub.sort((a, b) => a - b);
      t[idx * 18 + m] = combRank(nsub, 12);
    }
  }
  return t;
}
function buildCtMove() {
  const t = new Uint8Array(70 * 10);
  const sub = new Array(4), nsub = new Array(4);
  for (let idx = 0; idx < 70; idx++) {
    combUnrank(idx, 8, 4, sub);
    for (let gi = 0; gi < 10; gi++) {
      const nm = CP_NEWPOS[G2MOVES[gi]];
      for (let k = 0; k < 4; k++) nsub[k] = nm[sub[k]];
      nsub.sort((a, b) => a - b);
      t[idx * 10 + gi] = combRank(nsub, 8);
    }
  }
  return t;
}
function buildEtMove() {
  const t = new Uint8Array(70 * 10);
  const sub = new Array(4), nsub = new Array(4);
  for (let idx = 0; idx < 70; idx++) {
    combUnrank(idx, 8, 4, sub);
    for (let gi = 0; gi < 10; gi++) {
      const nm = EP_NEWPOS[G2MOVES[gi]];
      for (let k = 0; k < 4; k++) { const p = UD_SLOTS[sub[k]]; nsub[k] = UD_SLOTS.indexOf(nm[p]); }
      nsub.sort((a, b) => a - b);
      t[idx * 10 + gi] = combRank(nsub, 8);
    }
  }
  return t;
}
function buildEpUDMove() {
  const t = new Uint16Array(40320 * 6);
  const ud = new Array(8), nud = new Array(8);
  for (let idx = 0; idx < 40320; idx++) {
    permFromIndex(idx, 8, ud);
    for (let hi = 0; hi < 6; hi++) {
      const prev = EP_PREV[HALF[hi]];
      for (let s = 0; s < 8; s++) { const p = prev[UD_SLOTS[s]]; nud[s] = ud[UD_SLOTS.indexOf(p)]; }
      t[idx * 6 + hi] = permIndex(nud);
    }
  }
  return t;
}
function buildEpEMove() {
  const t = new Uint8Array(24 * 6);
  const e = new Array(4), ne = new Array(4);
  for (let idx = 0; idx < 24; idx++) {
    permFromIndex(idx, 4, e);
    for (let hi = 0; hi < 6; hi++) {
      const prev = EP_PREV[HALF[hi]];
      for (let s = 0; s < 4; s++) { const p = prev[E_SLOTS[s]]; ne[s] = e[E_SLOTS.indexOf(p)]; }
      t[idx * 6 + hi] = permIndex(ne);
    }
  }
  return t;
}
// Stage-2 table: BFS over (co, eslice) with G1 moves from solved; parent/move
// let the stage-2 solution be read off by walking parents back to solved.
function buildStage2(coMove, esMove) {
  const N = 2187 * 495;
  const dist = new Uint8Array(N).fill(255);
  const parent = new Int32Array(N).fill(-1);
  const pmove = new Uint8Array(N);
  const es0 = combRank([8, 9, 10, 11], 12);
  dist[es0] = 0;
  const q = new Int32Array(N);
  let qh = 0, qt = 0, maxd = 0;
  q[qt++] = es0;
  while (qh < qt) {
    const s = q[qh++];
    const d = dist[s];
    if (d > maxd) maxd = d;
    const co = (s / 495) | 0, es = s % 495;
    for (const m of G1MOVES) {
      const ns = coMove[co * 18 + m] * 495 + esMove[es * 18 + m];
      if (dist[ns] === 255) { dist[ns] = d + 1; parent[ns] = s; pmove[ns] = m; q[qt++] = ns; }
    }
  }
  return { dist, parent, pmove, maxd, count: qt };
}
// Half-turn-group table: BFS over (cp, epUD, epE) with half-turns from solved.
function buildStage4(cpMove, epUDMove, epEMove) {
  const idOf = new Map();
  const parent = [-1];
  const pmove = [0];
  const dist = [0];
  const q = [0];
  idOf.set(0, 0);
  let qh = 0, maxd = 0;
  while (qh < q.length) {
    const key = q[qh];
    const id = idOf.get(key);
    const d = dist[id];
    if (d > maxd) maxd = d;
    qh++;
    const cp = (key / (40320 * 24)) | 0;
    const rem = key % (40320 * 24);
    const epUD = (rem / 24) | 0, epE = rem % 24;
    for (let hi = 0; hi < 6; hi++) {
      const ncp = cpMove[cp * 18 + HALF[hi]];
      const nepUD = epUDMove[epUD * 6 + hi];
      const nepE = epEMove[epE * 6 + hi];
      const nk = (ncp * 40320 + nepUD) * 24 + nepE;
      if (!idOf.has(nk)) {
        const nid = q.length;
        idOf.set(nk, nid);
        parent.push(id);
        pmove.push(HALF[hi]);
        dist.push(d + 1);
        q.push(nk);
      }
    }
  }
  return { idOf, parent: Int32Array.from(parent), pmove: Uint8Array.from(pmove), dist: Uint8Array.from(dist), maxd, count: q.length };
}
// Stage-3 joint PDB: exact distance to (ctetrad, etetrad, parity) = solved
// values, over G2 moves. Solved ct/et ranks are combRank([0,2,4,6], 8).
function buildJointPDB(ctMove, etMove) {
  const N = 70 * 70 * 2;
  const dist = new Uint8Array(N).fill(255);
  const ct0 = combRank([0, 2, 4, 6], 8), et0 = combRank([0, 2, 4, 6], 8);
  const start = (ct0 * 70 + et0) * 2;
  dist[start] = 0;
  const q = new Int32Array(N);
  let qh = 0, qt = 0, maxd = 0;
  q[qt++] = start;
  while (qh < qt) {
    const s = q[qh++];
    const d = dist[s];
    if (d > maxd) maxd = d;
    const par = s % 2, tmp = (s / 2) | 0, et = tmp % 70, ct = (tmp / 70) | 0;
    for (let gi = 0; gi < 10; gi++) {
      const m = G2MOVES[gi];
      const ns = (ctMove[ct * 10 + gi] * 70 + etMove[et * 10 + gi]) * 2 + (par ^ ((m === 0 || m === 2 || m === 9 || m === 11) ? 1 : 0));
      if (dist[ns] === 255) { dist[ns] = d + 1; q[qt++] = ns; }
    }
  }
  return { dist, maxd, count: qt };
}

export function buildTables(log) {
  const t0 = Date.now();
  const coMove = buildCoMove();
  const eoMove = buildEoMove();
  const cpMove = buildCpMove();
  const esMove = buildEsliceMove();
  const ctMove = buildCtMove();
  const etMove = buildEtMove();
  const epUDMove = buildEpUDMove();
  const epEMove = buildEpEMove();
  const eoPDB = buildPDB(2048, eoMove, [...Array(18).keys()]);
  const s2 = buildStage2(coMove, esMove);
  const joint = buildJointPDB(ctMove, etMove);
  const s4 = buildStage4(cpMove, epUDMove, epEMove);
  if (log) log(`tables built in ${Date.now() - t0}ms; stage2 cosets=${s2.count} maxd=${s2.maxd}; joint states=${joint.count} maxd=${joint.maxd}; H states=${s4.count} maxd=${s4.maxd}`);
  T = { coMove, eoMove, cpMove, esMove, ctMove, etMove, epUDMove, epEMove, eoPDB, s2, joint, s4 };
  return T;
}

// ------------------------------------------------------------ state helpers
function cornerPos(st, q) { for (let p = 0; p < 8; p++) if (st.cp[p] === q) return p; return -1; }
function edgePos(st, e) { for (let p = 0; p < 12; p++) if (st.ep[p] === e) return p; return -1; }
function ctetradOf(st) {
  const sub = T1.map((q) => cornerPos(st, q)).sort((a, b) => a - b);
  return combRank(sub, 8);
}
function etetradOf(st) {
  const sub = S1.map((e) => UD_SLOTS.indexOf(edgePos(st, e))).sort((a, b) => a - b);
  return combRank(sub, 8);
}
function parityOf(st) {
  let inv = 0;
  for (let i = 0; i < 8; i++) for (let j = i + 1; j < 8; j++) if (st.cp[i] > st.cp[j]) inv++;
  return inv % 2;
}
function jointOf(st) {
  return (ctetradOf(st) * 70 + etetradOf(st)) * 2 + parityOf(st);
}
function hKeyOf(st) {
  // (cp, epUD, epE) key for the half-turn-group table
  const cp = cpIndex(st.cp);
  const ud = UD_SLOTS.map((s) => st.ep[s]);
  const epUD = permIndex(ud);
  const e = E_SLOTS.map((s) => st.ep[s] - 8);
  const epE = permIndex(e);
  return (cp * 40320 + epUD) * 24 + epE;
}
function esliceOf(st) {
  const sub = [];
  for (let p = 0; p < 12; p++) if (st.ep[p] >= 8) sub.push(p);
  sub.sort((a, b) => a - b);
  return combRank(sub, 12);
}
const INV_MOVE = (m) => (m % 3 === 0) ? m + 2 : (m % 3 === 2) ? m - 2 : m;

// ------------------------------------------------------------ stages
// Stage 1: greedy descent on exact EO distance (18 moves).
function stage1(st) {
  const moves = [];
  let cur = st;
  let d = T.eoPDB[eoIndex(cur.eo)];
  while (d > 0) {
    let done = false;
    for (let m = 0; m < 18; m++) {
      const ns = applyMove(cur, m);
      if (T.eoPDB[eoIndex(ns.eo)] === d - 1) { moves.push(m); cur = ns; d--; done = true; break; }
    }
    if (!done) return null;
  }
  return { moves, state: cur };
}
// Stage 2: table lookup over (co, eslice).
function stage2(st) {
  const idx = coIndex(st.co) * 495 + esliceOf(st);
  if (T.s2.dist[idx] === 255) return null;
  const fwd = [];
  let cur = idx;
  while (T.s2.parent[cur] !== -1) { fwd.push(T.s2.pmove[cur]); cur = T.s2.parent[cur]; }
  // fwd is collected target -> solved order: pmove[cur] takes parent[cur] to
  // cur, so the inverse moves in that same order take the state to solved.
  const moves = fwd.map(INV_MOVE);
  let s2 = st;
  for (const m of moves) s2 = applyMove(s2, m);
  return { moves, state: s2 };
}
// Stage 4: table lookup over (cp, epUD, epE).
function stage4(st) {
  const key = hKeyOf(st);
  const id = T.s4.idOf.get(key);
  if (id === undefined) return null;
  const fwd = [];
  let cur = id;
  while (T.s4.parent[cur] !== -1) { fwd.push(T.s4.pmove[cur]); cur = T.s4.parent[cur]; }
  // Half-turns are self-inverse, and fwd is already in target -> solved
  // order (pmove[cur] takes parent[cur] to cur), so apply it as collected.
  const moves = fwd;
  let s4 = st;
  for (const m of moves) s4 = applyMove(s4, m);
  return { moves, state: s4 };
}

// Stage 3: IDA* over G2 moves minimising the COMBINED stage-3 + stage-4
// length. h = joint PDB (exact distance to tetrad/edge-set/parity solved);
// at a half-turn-group state the exact stage-4 length comes from the H
// table. The search records the best combined total found in the iteration
// and does not expand past a half-turn state (a longer stage-3 path through
// it can beat stopping there by at most a move, and expanding past it
// explodes the tree). (ct, et, par) are tracked incrementally through the
// move tables instead of being recomputed from the cubie state per node.
let s3Nodes = 0, s3NodeLimit = 0, s3Best = null, s3BestTotal = Infinity;
const s3Path = new Int16Array(64);
const S3ABORT = -2;
function s3dfs(st, ct, et, par, g, bound, prevFace) {
  if (++s3Nodes > s3NodeLimit) throw S3ABORT;
  const h = T.joint.dist[(ct * 70 + et) * 2 + par];
  const f = g + h;
  if (f > bound) return f;
  if (h === 0) {
    const id = T.s4.idOf.get(hKeyOf(st));
    if (id !== undefined) {
      const total = g + T.s4.dist[id];
      if (total < s3BestTotal) {
        s3BestTotal = total;
        s3Best = { g, path: Array.from(s3Path.slice(0, g)), hId: id };
      }
      return total; // prune: do not expand past a half-turn state
    }
  }
  let minNext = Infinity;
  for (let gi = 0; gi < 10; gi++) {
    const m = G2MOVES[gi];
    const face = (m / 3) | 0;
    if (face === prevFace) continue;
    if (prevFace >= 0 && face === (prevFace + 3) % 6 && face < prevFace) continue;
    const ns = applyMove(st, m);
    s3Path[g] = m;
    const r = s3dfs(ns, T.ctMove[ct * 10 + gi], T.etMove[et * 10 + gi], par ^ ((m === 0 || m === 2 || m === 9 || m === 11) ? 1 : 0), g + 1, bound, face);
    if (r < minNext) minNext = r;
  }
  return minNext;
}
function stage3(st, nodeLimit) {
  s3Nodes = 0; s3NodeLimit = nodeLimit; s3Best = null; s3BestTotal = Infinity;
  const ct0 = ctetradOf(st), et0 = etetradOf(st), par0 = parityOf(st);
  let bound = T.joint.dist[(ct0 * 70 + et0) * 2 + par0];
  try {
    for (;;) {
      const r = s3dfs(st, ct0, et0, par0, 0, bound, -1);
      if (s3Best !== null && s3BestTotal <= bound) {
        const moves = s3Best.path;
        let s3 = st;
        for (const m of moves) s3 = applyMove(s3, m);
        return { moves, state: s3, nodes: s3Nodes, total34: s3BestTotal, hId: s3Best.hId };
      }
      if (r === Infinity) return s3Best === null ? null : finishStage3(st);
      bound = Math.min(r, s3BestTotal);
    }
  } catch (e) {
    if (e === S3ABORT) return s3Best === null ? null : finishStage3(st, true);
    throw e;
  }
}
function finishStage3(st, aborted = false) {
  const moves = s3Best.path;
  let s3 = st;
  for (const m of moves) s3 = applyMove(s3, m);
  return { moves, state: s3, nodes: s3Nodes, total34: s3BestTotal, hId: s3Best.hId, aborted };
}

// ------------------------------------------------------------ driver
export function solveCube(facelets, nodeLimitStage3 = 10_000_000) {
  const st0 = parseFacelets(facelets);
  if (!st0) return { ok: false, why: 'unparseable' };
  const t0 = Date.now();
  const s1 = stage1(st0);
  if (!s1) return { ok: false, why: 'stage1', ms: Date.now() - t0 };
  const s2 = stage2(s1.state);
  if (!s2) return { ok: false, why: 'stage2', ms: Date.now() - t0 };
  const s3 = stage3(s2.state, nodeLimitStage3);
  if (!s3) return { ok: false, why: 'stage3', ms: Date.now() - t0 };
  const s4 = stage4(s3.state);
  if (!s4) return { ok: false, why: 'stage4', ms: Date.now() - t0 };
  if (!isSolved(s4.state)) return { ok: false, why: 'not-solved', ms: Date.now() - t0 };
  const moves = [...s1.moves, ...s2.moves, ...s3.moves, ...s4.moves].map(moveName);
  return {
    ok: true, moves, ms: Date.now() - t0,
    lens: [s1.moves.length, s2.moves.length, s3.moves.length, s4.moves.length],
    s3nodes: s3.nodes, s3aborted: !!s3.aborted,
  };
}

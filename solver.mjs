// A Rubik's Cube solver: Herbert Kociemba's two-phase algorithm, implemented from
// scratch for this entry (no code copied from any solver; the algorithm itself is
// the published one from Kociemba's "The Two-Phase Algorithm"). Solves 3x3x3 cubes
// in the half-turn metric, searching for short solutions under a deterministic
// node budget (never the clock), so two runs write identical bytes.
//
// Coordinates (all read off the cubie model):
//   twist  0..2186   corner orientations (base 3, first 7 corners)
//   flip   0..2047   edge orientations (base 2, first 11 edges)
//   slice  0..494    which 4 of 12 positions hold the middle-slice edges
//   URFtoDLF 0..20159 permutation of 6 corners (URF..DLF) over 8 positions
//   URtoDF   0..20159 permutation of 6 UD edges (UR..DF) over 8 UD positions (phase 2)
//   URtoUL / UBtoDF 0..1319 / 0..335 in phase 2: permutations of 3 UD edges
//   parity 0..1      corner permutation parity
// Phase 1 reaches the subgroup G1 = <U, D, R2, F2, L2, B2> (twist = flip = 0 and
// the slice edges home); phase 2 solves inside G1 with the 10 moves of G1.
// The pruning tables are generated here at startup by breadth-first search.

export const FACES = 'URFDLB';

// The six face turns as cubie permutations and orientation deltas (the standard
// Kociemba move definitions). A move is face*3 + power: 0 quarter, 1 half, 2 counter.
// cp/co index corners URF UFL ULB UBR DFR DLF DBL DRB; ep/eo index edges
// UR UF UL UB DR DF DL DB FR FL BL BR.
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];

// Facelet slots of each corner / edge position, in Kociemba's 54-letter order
// (faces U, R, F, D, L, B, nine facelets each, row by row).
const f = (face, n) => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FACELET = [
  [f('U', 9), f('R', 1), f('F', 3)], [f('U', 7), f('F', 1), f('L', 3)],
  [f('U', 1), f('L', 1), f('B', 3)], [f('U', 3), f('B', 1), f('R', 3)],
  [f('D', 3), f('F', 9), f('R', 7)], [f('D', 1), f('L', 9), f('F', 7)],
  [f('D', 7), f('B', 9), f('L', 7)], [f('D', 9), f('R', 9), f('B', 7)],
];
const EDGE_FACELET = [
  [f('U', 6), f('R', 2)], [f('U', 8), f('F', 2)], [f('U', 4), f('L', 2)], [f('U', 2), f('B', 2)],
  [f('D', 6), f('R', 8)], [f('D', 2), f('F', 8)], [f('D', 4), f('L', 8)], [f('D', 8), f('B', 8)],
  [f('F', 6), f('R', 4)], [f('F', 4), f('L', 6)], [f('B', 6), f('L', 4)], [f('B', 4), f('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

export class Cube {
  constructor(o) {
    this.cp = o ? o.cp.slice() : [0, 1, 2, 3, 4, 5, 6, 7];
    this.co = o ? o.co.slice() : [0, 0, 0, 0, 0, 0, 0, 0];
    this.ep = o ? o.ep.slice() : [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
    this.eo = o ? o.eo.slice() : [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
  }
  clone() { return new Cube(this); }
  cornerMultiply(m) {
    const cp = new Array(8), co = new Array(8);
    for (let to = 0; to < 8; to++) { const from = m.cp[to]; cp[to] = this.cp[from]; co[to] = (this.co[from] + m.co[to]) % 3; }
    this.cp = cp; this.co = co; return this;
  }
  edgeMultiply(m) {
    const ep = new Array(12), eo = new Array(12);
    for (let to = 0; to < 12; to++) { const from = m.ep[to]; ep[to] = this.ep[from]; eo[to] = (this.eo[from] + m.eo[to]) % 2; }
    this.ep = ep; this.eo = eo; return this;
  }
  multiply(m) { return this.cornerMultiply(m).edgeMultiply(m); }
  turn(m) {
    const face = BASIC[(m / 3) | 0];
    for (let k = 0; k <= m % 3; k++) this.multiply(face);
    return this;
  }
  apply(moves) { for (const m of moves) this.turn(m); return this; }
  inverse() {
    const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
    for (let i = 0; i < 8; i++) { cp[this.cp[i]] = i; co[this.cp[i]] = (3 - this.co[i]) % 3; }
    for (let i = 0; i < 12; i++) { ep[this.ep[i]] = i; eo[this.ep[i]] = this.eo[i]; }
    return new Cube({ cp, co, ep, eo });
  }
  isSolved() {
    for (let i = 0; i < 8; i++) if (this.cp[i] !== i || this.co[i] !== 0) return false;
    for (let i = 0; i < 12; i++) if (this.ep[i] !== i || this.eo[i] !== 0) return false;
    return true;
  }
  toFacelets() {
    const out = new Array(54);
    for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
    for (let i = 0; i < 8; i++) for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + this.co[i]) % 3]] = CORNER_COLOR[this.cp[i]][n];
    for (let i = 0; i < 12; i++) for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + this.eo[i]) % 2]] = EDGE_COLOR[this.ep[i]][n];
    return out.join('');
  }
  static fromFacelets(s) {
    if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
    for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
    const c = new Cube();
    const seenC = new Set();
    for (let i = 0; i < 8; i++) {
      let ori = 0;
      while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
      if (ori === 3) return null;
      const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
      const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
      const j = CORNER_COLOR.findIndex((cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
      if (j < 0 || seenC.has(j)) return null;
      seenC.add(j); c.cp[i] = j; c.co[i] = ori;
    }
    const seenE = new Set();
    for (let i = 0; i < 12; i++) {
      const a = s[EDGE_FACELET[i][0]], b = s[EDGE_FACELET[i][1]];
      let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
      let o = 0;
      if (j < 0) { j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a); o = 1; }
      if (j < 0 || seenE.has(j)) return null;
      seenE.add(j); c.ep[i] = j; c.eo[i] = o;
    }
    if (c.toFacelets() !== s) return null;
    return c;
  }
}

export const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];
export const moveCube = (m) => new Cube().turn(m);

// ---------------------------------------------------------------- coordinates

const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const CNK = (() => {
  const t = Array.from({ length: 13 }, () => new Array(13).fill(0));
  for (let n = 0; n <= 12; n++) { t[n][0] = 1; for (let k = 1; k <= n; k++) t[n][k] = t[n - 1][k - 1] + t[n - 1][k]; }
  return (n, k) => (n < 0 || k < 0 || k > n ? 0 : t[n][k]);
})();

// A permutation coordinate for a contiguous range of cubie values [lo..hi] over
// n positions: index = combinationRank * (k+1)! + permutationRank, where the
// combination is which positions hold the range's cubies and the permutation is
// their order there. get/set are exact inverses; set() leaves other positions -1
// so two such coordinates can be merged (phase 2's URtoDF from URtoUL + UBtoDF).
// With fromEnd, the combination is counted from the far end of the positions, so
// the solved cube (the range's cubies on the last positions) has rank 0; that is
// the convention the slice coordinate needs, so that slice 0 means "slice home".
function subsetCoord(n, lo, hi, fromEnd = false) {
  const k = hi - lo; // number of cubies - 1
  const size = CNK(n, k + 1) * FACT[k + 1];
  return {
    size,
    get(perm) {
      let comb = 0, x = 0;
      const vals = new Array(k + 1);
      if (fromEnd) {
        for (let j = n - 1; j >= 0; j--) {
          if (perm[j] >= lo && perm[j] <= hi) { comb += CNK(n - 1 - j, x + 1); vals[k - x] = perm[j]; x++; }
        }
      } else {
        for (let j = 0; j < n; j++) {
          if (perm[j] >= lo && perm[j] <= hi) { comb += CNK(j, x + 1); vals[x] = perm[j]; x++; }
        }
      }
      // Lehmer code of vals over the sorted remaining values lo..hi
      let pr = 0;
      const rem = [];
      for (let v = lo; v <= hi; v++) rem.push(v);
      for (let j = 0; j <= k; j++) {
        const idx = rem.indexOf(vals[j]);
        pr = pr * (k + 1 - j) + idx;
        rem.splice(idx, 1);
      }
      return comb * FACT[k + 1] + pr;
    },
    set(perm, index) {
      for (let j = 0; j < n; j++) perm[j] = -1;
      let pr = index % FACT[k + 1];
      let comb = (index / FACT[k + 1]) | 0;
      // decode permutation (factorial number system over lo..hi)
      const rem = [];
      for (let v = lo; v <= hi; v++) rem.push(v);
      const vals = new Array(k + 1);
      for (let j = 0; j <= k; j++) {
        const f = FACT[k - j];
        const idx = (pr / f) | 0;
        pr -= idx * f;
        vals[j] = rem[idx];
        rem.splice(idx, 1);
      }
      // decode combination: positions p_0 < ... < p_k
      const pos = new Array(k + 1);
      if (fromEnd) {
        let x = k;
        for (let j = 0; j < n && x >= 0; j++) {
          const c = CNK(n - 1 - j, x + 1);
          if (comb >= c) { pos[k - x] = j; comb -= c; x--; }
        }
      } else {
        let x = k;
        for (let j = n - 1; j >= 0 && x >= 0; j--) {
          const c = CNK(j, x + 1);
          if (comb >= c) { pos[x] = j; comb -= c; x--; }
        }
      }
      for (let j = 0; j <= k; j++) perm[pos[j]] = vals[j];
      return perm;
    },
  };
}

const twistCoord = {
  size: 2187,
  get(c) { let v = 0; for (let i = 0; i < 7; i++) v = 3 * v + c.co[i]; return v; },
  set(c, v) {
    let parity = 0;
    for (let i = 6; i >= 0; i--) { c.co[i] = v % 3; v = (v / 3) | 0; parity += c.co[i]; }
    c.co[7] = (3 - (parity % 3)) % 3;
    return c;
  },
};
const flipCoord = {
  size: 2048,
  get(c) { let v = 0; for (let i = 0; i < 11; i++) v = 2 * v + c.eo[i]; return v; },
  set(c, v) {
    let parity = 0;
    for (let i = 10; i >= 0; i--) { c.eo[i] = v % 2; v = (v / 2) | 0; parity += c.eo[i]; }
    c.eo[11] = (2 - (parity % 2)) % 2;
    return c;
  },
};

const COORDS = {
  twist: twistCoord,
  flip: flipCoord,
  frtobr: subsetCoord(12, 8, 11, true), // slice edges FR FL BL BR: 495*24 = 11880; fromEnd so 0 is solved
  urftodlf: subsetCoord(8, 0, 5),   // corners URF..DLF: 28*720 = 20160
  urtodf: subsetCoord(12, 0, 5),    // UD edges UR..DF: 924*720 (20160 inside G1)
  urtoul: subsetCoord(12, 0, 2),    // UD edges UR UF UL: 220*6 = 1320 (336 in G1)
  ubtodf: subsetCoord(12, 3, 5),    // UD edges UB DR DF: 220*6 = 1320 (336 in G1)
};

export const cornerParity = (c) => {
  let s = 0;
  for (let i = 7; i >= 1; i--) for (let j = i - 1; j >= 0; j--) if (c.cp[j] > c.cp[i]) s++;
  return s % 2;
};

// ---------------------------------------------------------------- tables

const N_TWIST = 2187, N_FLIP = 2048, N_SLICE = 495, N_SLICE2 = 24;
const N_URFtoDLF = 20160, N_URtoDF = 20160, N_URtoUL = 1320, N_UBtoDF = 1320;

// Phase 2's moves: U, U2, U', R2, F2, D, D2, D', L2, B2.
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;

// Moves allowed after a move of face f: never the same face twice running, and
// opposite faces only in the order U D, R L, F B (so no U D U either). last = 6
// means "no previous move".
const NEXT1 = Array.from({ length: 7 }, (_, last) => {
  const out = [];
  for (let face = 0; face < 6; face++)
    if (last === 6 || (face !== last && face !== last - 3))
      for (let p = 0; p < 3; p++) out.push(face * 3 + p);
  return out;
});
const NEXT2 = Array.from({ length: 7 }, (_, last) =>
  MOVES2.filter((m) => last === 6 || (((m / 3) | 0) !== last && ((m / 3) | 0) !== last - 3)));

const T = { ready: false };

function moveTable(coord, size, corners) {
  const table = new Uint16Array(size * 18);
  const cube = new Cube();
  const name = corners ? 'cp' : 'ep';
  const apply = corners ? 'cornerMultiply' : 'edgeMultiply';
  for (let i = 0; i < size; i++) {
    coord.set(cube[name], i);
    for (let j = 0; j < 6; j++) {
      for (let k = 0; k < 3; k++) {
        cube[apply](BASIC[j]);
        table[i * 18 + j * 3 + k] = coord.get(cube[name]);
      }
      cube[apply](BASIC[j]);
    }
    // restore identity for the next index
    for (let j = 0; j < (corners ? 8 : 12); j++) cube[name][j] = j;
    if (corners) cube.co.fill(0); else cube.eo.fill(0);
  }
  return table;
}

function moveTableOri(coord, size) {
  // Orientation coordinates (twist / flip): the cube's orientations only.
  const table = new Uint16Array(size * 18);
  const cube = new Cube();
  const name = coord === COORDS.twist ? 'co' : 'eo';
  const apply = coord === COORDS.twist ? 'cornerMultiply' : 'edgeMultiply';
  for (let i = 0; i < size; i++) {
    coord.set(cube, i);
    for (let j = 0; j < 6; j++) {
      for (let k = 0; k < 3; k++) {
        cube[apply](BASIC[j]);
        table[i * 18 + j * 3 + k] = coord.get(cube);
      }
      cube[apply](BASIC[j]);
    }
    cube.co.fill(0); cube.eo.fill(0);
    cube.cp = [0, 1, 2, 3, 4, 5, 6, 7];
    cube.ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
  }
  return table;
}

// Breadth-first search over a coordinate space: table[i] = moves from i to 0.
function pruningTable(size, moves, next) {
  const table = new Uint8Array(size).fill(255);
  table[0] = 0;
  const queue = new Int32Array(size);
  let head = 0, tail = 1, done = 1;
  queue[0] = 0;
  for (let depth = 0; done < size; depth++) {
    const levelEnd = tail;
    while (head < levelEnd) {
      const i = queue[head++];
      for (let k = 0; k < moves.length; k++) {
        const j = next(i, moves[k]);
        if (table[j] === 255) { table[j] = depth + 1; queue[tail++] = j; done++; }
      }
    }
  }
  return table;
}

export function initTables() {
  if (T.ready) return;
  T.twist = moveTableOri(COORDS.twist, N_TWIST);
  T.flip = moveTableOri(COORDS.flip, N_FLIP);
  T.frtobr = moveTable(COORDS.frtobr, 11880, false);
  T.urftodlf = moveTable(COORDS.urftodlf, N_URFtoDLF, true);
  T.urtodf = moveTable(COORDS.urtodf, N_URtoDF, false);
  T.urtoul = moveTable(COORDS.urtoul, N_URtoUL, false);
  T.ubtodf = moveTable(COORDS.ubtodf, N_UBtoDF, false);
  // Phase 1 pruning: distance to G1, by (slice, twist) and (slice, flip).
  T.sliceTwist = pruningTable(N_SLICE * N_TWIST, Array.from({ length: 18 }, (_, m) => m), (i, m) => {
    const slice = i % N_SLICE, twist = (i / N_SLICE) | 0;
    return T.twist[twist * 18 + m] * N_SLICE + ((T.frtobr[(slice * N_SLICE2) * 18 + m] / N_SLICE2) | 0);
  });
  T.sliceFlip = pruningTable(N_SLICE * N_FLIP, Array.from({ length: 18 }, (_, m) => m), (i, m) => {
    const slice = i % N_SLICE, flip = (i / N_SLICE) | 0;
    return T.flip[flip * 18 + m] * N_SLICE + ((T.frtobr[(slice * N_SLICE2) * 18 + m] / N_SLICE2) | 0);
  });
  // Phase 2 pruning: distance to solved inside G1, by (slice perm, corner perm,
  // parity) and (slice perm, UD-edge perm, parity). Inside G1 the slice edges
  // never leave the slice, so the FRtoBR coordinate is just its permutation 0..23.
  T.sliceURFtoDLFParity = pruningTable(N_SLICE2 * N_URFtoDLF * 2, MOVES2, (i, m) => {
    const parity = i % 2, slice = ((i / 2) | 0) % N_SLICE2, c = (i / 2 / N_SLICE2) | 0;
    return (T.urftodlf[c * 18 + m] * N_SLICE2 + T.frtobr[slice * 18 + m]) * 2 + (parity ^ (m % 3 === 1 ? 0 : 1));
  });
  T.sliceURtoDFParity = pruningTable(N_SLICE2 * N_URtoDF * 2, MOVES2, (i, m) => {
    const parity = i % 2, slice = ((i / 2) | 0) % N_SLICE2, c = (i / 2 / N_SLICE2) | 0;
    return (T.urtodf[c * 18 + m] * N_SLICE2 + T.frtobr[slice * 18 + m]) * 2 + (parity ^ (m % 3 === 1 ? 0 : 1));
  });
  T.ready = true;
}

// Merge the two 3-edge phase-2 coordinates into the 6-edge one. Inside G1 the
// six UD edges sit on the eight UD positions, so both three-edge coordinates are
// under 336 and the six-edge one under 20160. Computed directly (no table).
function mergeURtoDF(urtoul, ubtodf) {
  // Decode each 3-edge coordinate into (positions, order).
  const decode = (index, lo) => {
    const pr0 = index % 6, comb = (index / 6) | 0;
    const rem = [lo, lo + 1, lo + 2];
    const vals = new Array(3);
    let pr = pr0;
    for (let j = 0; j < 3; j++) { const f = FACT[2 - j]; const idx = (pr / f) | 0; pr -= idx * f; vals[j] = rem[idx]; rem.splice(idx, 1); }
    const pos = new Array(3);
    let x = 2, c = comb;
    for (let j = 11; j >= 0 && x >= 0; j--) {
      const cc = CNK(j, x + 1);
      if (c >= cc) { pos[x] = j; c -= cc; x--; }
    }
    return { pos, vals };
  };
  const a = decode(urtoul, 0), b = decode(ubtodf, 3);
  // Merge the two position sets (disjoint, 6 positions) and their orders.
  const all = [];
  for (let j = 0; j < 3; j++) all.push([a.pos[j], a.vals[j]]);
  for (let j = 0; j < 3; j++) all.push([b.pos[j], b.vals[j]]);
  all.sort((p, q) => p[0] - q[0]);
  let comb = 0;
  for (let j = 0; j < 6; j++) comb += CNK(all[j][0], j + 1);
  let pr = 0;
  const rem = [0, 1, 2, 3, 4, 5];
  for (let j = 0; j < 6; j++) {
    const idx = rem.indexOf(all[j][1]);
    pr = pr * (6 - j) + idx;
    rem.splice(idx, 1);
  }
  return comb * 720 + pr;
}


// ---------------------------------------------------------------- the search

// The shortest solution of `cube` with at most maxLength moves that the search
// finds within `budget` nodes (a node is one phase-1 or phase-2 call); null when
// none fits. Best-tracking in one pass: phase 1 is enumerated by increasing
// depth, and for every prefix that reaches G1 the shortest phase 2 under the
// current best length is tried, so the bound tightens as better solutions turn
// up and the remaining budget goes to looking for shorter ones.
export function solveAxis(cube, maxLength, budget) {
  initTables();
  const state = { spent: 0, stop: false };
  const flip0 = COORDS.flip.get(cube);
  const twist0 = COORDS.twist.get(cube);
  const frtobr0 = COORDS.frtobr.get(cube.ep);
  const slice0 = (frtobr0 / N_SLICE2) | 0;
  const parity0 = cornerParity(cube);
  const urftodlf0 = COORDS.urftodlf.get(cube.cp);
  const urtoul0 = COORDS.urtoul.get(cube.ep);
  const ubtodf0 = COORDS.ubtodf.get(cube.ep);

  const path = new Int8Array(64);
  let best = null;
  let bestLen = maxLength + 1;
  const dist1 = (flip, twist, slice) =>
    Math.max(T.sliceFlip[N_SLICE * flip + slice], T.sliceTwist[N_SLICE * twist + slice]);
  const dist2 = (urtodf, urftodlf, frtobr, parity) =>
    Math.max(
      T.sliceURtoDFParity[(N_SLICE2 * urtodf + frtobr) * 2 + parity],
      T.sliceURFtoDLFParity[(N_SLICE2 * urftodlf + frtobr) * 2 + parity],
    );

  function phase2(depth, togo, urtodf, urftodlf, frtobr, parity, last) {
    if (++state.spent > budget) { state.stop = true; return false; }
    if (togo === 0) return dist2(urtodf, urftodlf, frtobr, parity) === 0;
    if (dist2(urtodf, urftodlf, frtobr, parity) > togo) return false;
    const next = NEXT2[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      if (phase2(depth + 1, togo - 1, T.urtodf[urtodf * 18 + m], T.urftodlf[urftodlf * 18 + m],
        T.frtobr[frtobr * 18 + m], parity ^ (m % 3 === 1 ? 0 : 1), (m / 3) | 0)) return true;
      if (state.stop) return false;
    }
    return false;
  }

  function startPhase2(d1) {
    let urftodlf = urftodlf0, frtobr = frtobr0, parity = parity0;
    let urtoul = urtoul0, ubtodf = ubtodf0;
    for (let i = 0; i < d1; i++) {
      const m = path[i];
      urftodlf = T.urftodlf[urftodlf * 18 + m];
      frtobr = T.frtobr[frtobr * 18 + m];
      parity ^= (m % 3 === 1 ? 0 : 1);
      urtoul = T.urtoul[urtoul * 18 + m];
      ubtodf = T.ubtodf[ubtodf * 18 + m];
    }
    const urtodf = mergeURtoDF(urtoul, ubtodf);
    const last = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
    const d2min = dist2(urtodf, urftodlf, frtobr, parity);
    for (let d2 = d2min; d1 + d2 < bestLen; d2++) {
      if (phase2(d1, d2, urtodf, urftodlf, frtobr, parity, last)) {
        best = Array.from(path.subarray(0, d1 + d2));
        bestLen = d1 + d2;
        return;
      }
      if (state.stop) return;
    }
  }

  function phase1(depth, togo, flip, twist, slice, last) {
    if (++state.spent > budget) { state.stop = true; return; }
    if (togo === 0) {
      if (dist1(flip, twist, slice) === 0 && (depth === 0 || !IN_MOVES2[path[depth - 1]])) startPhase2(depth);
      return;
    }
    if (dist1(flip, twist, slice) > togo) return;
    const next = NEXT1[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      phase1(depth + 1, togo - 1, T.flip[flip * 18 + m], T.twist[twist * 18 + m],
        (T.frtobr[(slice * N_SLICE2) * 18 + m] / N_SLICE2) | 0, (m / 3) | 0);
      if (state.stop) return;
    }
  }

  // Phase 1's depth never needs to pass 12 (its diameter); start at the lower
  // bound so shallow depths are not re-enumerated.
  const d1min = dist1(flip0, twist0, slice0);
  for (let d1 = d1min; d1 <= 12 && d1 < bestLen && !state.stop; d1++) {
    phase1(0, d1, flip0, twist0, slice0, 6);
  }
  return { moves: best, nodes: Math.min(state.spent, budget) };
}

// ---------------------------------------------------------------- rotations

// Whole-cube rotations, built from 3D facelet geometry: each facelet slot has a
// position and an outward normal; a rotation moves both. The cubie at corner or
// edge position p moves to position q, and its orientation follows where its
// U/D sticker lands. Trying the three phase-1 axes (UD, FB, RL) is the same
// search on the cube conjugated by the rotation that maps that axis onto UD.
// A solution S' of the conjugated cube C' = R*C*R^-1 gives a solution of C as
// R^-1*S'*R, one face turn per move of S'.
const SLOT_POS = [];
const SLOT_NOR = [];
function faceSlots(nor, coords) {
  for (let n = 0; n < 9; n++) { SLOT_POS.push(coords[n]); SLOT_NOR.push(nor); }
}
faceSlots([0, 1, 0], [[-1, 1, -1], [0, 1, -1], [1, 1, -1], [-1, 1, 0], [0, 1, 0], [1, 1, 0], [-1, 1, 1], [0, 1, 1], [1, 1, 1]]);
faceSlots([1, 0, 0], [[1, 1, 1], [1, 1, 0], [1, 1, -1], [1, 0, 1], [1, 0, 0], [1, 0, -1], [1, -1, 1], [1, -1, 0], [1, -1, -1]]);
faceSlots([0, 0, 1], [[-1, 1, 1], [0, 1, 1], [1, 1, 1], [-1, 0, 1], [0, 0, 1], [1, 0, 1], [-1, -1, 1], [0, -1, 1], [1, -1, 1]]);
faceSlots([0, -1, 0], [[-1, -1, 1], [0, -1, 1], [1, -1, 1], [-1, -1, 0], [0, -1, 0], [1, -1, 0], [-1, -1, -1], [0, -1, -1], [1, -1, -1]]);
faceSlots([-1, 0, 0], [[-1, 1, -1], [-1, 1, 0], [-1, 1, 1], [-1, 0, -1], [-1, 0, 0], [-1, 0, 1], [-1, -1, -1], [-1, -1, 0], [-1, -1, 1]]);
faceSlots([0, 0, -1], [[1, 1, -1], [0, 1, -1], [-1, 1, -1], [1, 0, -1], [0, 0, -1], [-1, 0, -1], [1, -1, -1], [0, -1, -1], [-1, -1, -1]]);
const slotKey = (n, p) => n.join(',') + '|' + p.join(',');
const SLOT_BY_KEY = new Map();
for (let s = 0; s < 54; s++) SLOT_BY_KEY.set(slotKey(SLOT_NOR[s], SLOT_POS[s]), s);
const cornerOfSlot = new Map(), edgeOfSlot = new Map();
CORNER_FACELET.forEach((sl, p) => sl.forEach((s, j) => cornerOfSlot.set(s, [p, j])));
EDGE_FACELET.forEach((sl, p) => sl.forEach((s, j) => edgeOfSlot.set(s, [p, j])));
const matVec = (M, v) => [
  M[0][0] * v[0] + M[0][1] * v[1] + M[0][2] * v[2],
  M[1][0] * v[0] + M[1][1] * v[1] + M[1][2] * v[2],
  M[2][0] * v[0] + M[2][1] * v[1] + M[2][2] * v[2],
];

function rotationCube(M) {
  const mapSlot = (s) => SLOT_BY_KEY.get(slotKey(matVec(M, SLOT_NOR[s]), matVec(M, SLOT_POS[s])));
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let p = 0; p < 8; p++) {
    const mapped = CORNER_FACELET[p].map(mapSlot);
    const q = cornerOfSlot.get(mapped[0])[0];
    cp[q] = p;
    co[q] = cornerOfSlot.get(mapped[0])[1];
  }
  for (let p = 0; p < 12; p++) {
    const mapped = EDGE_FACELET[p].map(mapSlot);
    const q = edgeOfSlot.get(mapped[0])[0];
    ep[q] = p;
    eo[q] = edgeOfSlot.get(mapped[0])[1];
  }
  return new Cube({ cp, co, ep, eo });
}

// Rx: U->F (phase-1 axis FB), Rz: U->L (phase-1 axis RL); identity keeps UD.
const ROT_MATS = [
  [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
  [[1, 0, 0], [0, 0, -1], [0, 1, 0]],
  [[0, -1, 0], [1, 0, 0], [0, 0, 1]],
];
const ROTS = ROT_MATS.map(rotationCube);
const MOVE_CUBES = Array.from({ length: 18 }, (_, m) => moveCube(m));
function sameCube(A, B) {
  return A.cp.every((v, i) => v === B.cp[i]) && A.co.every((v, i) => v === B.co[i])
    && A.ep.every((v, i) => v === B.ep[i]) && A.eo.every((v, i) => v === B.eo[i]);
}
// For each rotation, the move a move of the conjugated cube maps back to:
// S = R^-1 * S' * R, applied move by move.
const UNCONJUGATE = ROTS.map((R) => {
  const Ri = R.inverse();
  return Array.from({ length: 18 }, (_, m) => {
    const T = Ri.clone().multiply(MOVE_CUBES[m]).multiply(R);
    const back = MOVE_CUBES.findIndex((mc) => sameCube(mc, T));
    if (back < 0) throw new Error('rotation does not map a face turn to a face turn');
    return back;
  });
});
function conjugateCube(R, cube) {
  return R.clone().multiply(cube).multiply(R.inverse());
}

// ---------------------------------------------------------------- driver

// Solve one cube on all three axes, splitting a deterministic node budget
// across them, and return the shortest solution found (never null for a valid
// cube: a 22-move solution always exists on every axis).
export function solveCube(cube, budgetPerCube) {
  initTables();
  let best = null;
  const perAxis = Math.floor(budgetPerCube / 3);
  for (let k = 0; k < 3; k++) {
    const R = ROTS[k];
    const rotated = k === 0 ? cube : conjugateCube(R, cube);
    const r = solveAxis(rotated, 22, perAxis);
    if (r.moves) {
      const moves = k === 0 ? r.moves : r.moves.map((m) => UNCONJUGATE[k][m]);
      if (best === null || moves.length < best.length) best = moves;
    }
    if (best !== null && best.length <= 16) break; // cannot be beaten meaningfully
  }
  return best;
}

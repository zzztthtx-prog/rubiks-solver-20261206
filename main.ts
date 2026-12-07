// Rubik's Cube solver entry: one program answers every instance of a set.
// Node 22 runs `node /bot/main.ts`; reads /input/<id>/cube.txt, writes
// /output/<id>/solution.txt (moves separated by spaces, half-turn metric).
// Deterministic by construction: the search is budgeted in nodes, never by the
// clock, so two executions write identical bytes.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { Cube, moveName, solveCube } from './solver.mjs';

// Nodes of search per cube (split evenly over the three phase-1 axes). The
// whole set is 10 cubes; at roughly 20M nodes a second this keeps a run near
// seventeen seconds on one CPU, well inside the 60 s wall.
const NODES_PER_CUBE = 30000000;
// A fallback that only runs when no axis found any solution at all (a 22-move
// solution always exists, so this is a safety net, not the normal path).
const FALLBACK_NODES = 30000000;

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

for (const id of readdirSync(I).sort()) {
  const cube = Cube.fromFacelets(readFileSync(join(I, id, 'cube.txt'), 'utf8').trim());
  if (cube === null) throw new Error(`${id}/cube.txt names no cube`);
  let moves = solveCube(cube, NODES_PER_CUBE);
  if (moves === null) {
    const { solveAxis } = await import('./solver.mjs');
    const r = solveAxis(cube, 22, FALLBACK_NODES);
    moves = r.moves;
  }
  if (moves === null) throw new Error(`${id}: no solution found`);
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), moves.map(moveName).join(' ') + '\n');
}

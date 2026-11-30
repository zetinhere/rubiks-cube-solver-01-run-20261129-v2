// Rubik's Cube solver entry (v2): Thistlethwaite's four-stage algorithm, my own
// implementation from scratch in solver.mjs — genuinely different from the v1
// entry's Kociemba two-phase search.
//   G0 --18 moves--> G1 = <U,D,L,R,F2,B2>   (edge orientation = 0)
//      --14 moves--> G2 = <U,D,R2,L2,F2,B2> (corner orientation = 0, E-slice)
//      --10 moves--> G3 = <half-turns>      (domino: tetrads, parity)
//      --6 moves---> solved.
// Per stage: stage 1 greedy descent on the exact edge-orientation distance;
// stage 2 exact table lookup over the (corner-orientation, E-slice) coset
// space (BFS at startup); stage 3 IDA* over G2 moves with the exact
// (tetrad, edge-set, parity) joint distance as heuristic, minimising the
// combined stage-3 + stage-4 length; stage 4 exact table lookup over the
// 663,552 half-turn-group states (BFS at startup).
// Node 22, plain JavaScript (no dependencies, no network). Reads
// /input/<id>/cube.txt, writes /output/<id>/solution.txt. Deterministic:
// every search counts nodes, never the clock, and all tables are built by
// deterministic BFS, so two executions on the same set write the same bytes.
// Table generation is shared across the set's 10 cubes. Stage 3 is capped
// at a fixed 10,000,000 nodes per cube, so the work per cube is bounded and
// the whole set stays inside the 60 s wall.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { buildTables, solveCube } from './solver.mjs';

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

buildTables();
for (const id of readdirSync(I).sort()) {
  const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
  const r = solveCube(facelets);
  // A cube that fails to solve gets an empty answer (0 points for it) rather
  // than aborting the run and forfeiting the whole set.
  const moves = r.ok ? r.moves : [];
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), moves.join(' ') + '\n');
}

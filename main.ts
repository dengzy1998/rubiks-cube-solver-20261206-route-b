// Entry point: node /bot/main.ts on Node 22. Reads every instance under
// /input/<id>/cube.txt and writes /output/<id>/solution.txt, creating the
// output directories. Input/output directories can be overridden with
// MAKEFUN_INPUT_DIR / MAKEFUN_OUTPUT_DIR (the kit's local runs do this).
// The node pool (MAKEFUN_NODE_POOL, default 250M) is the whole search
// budget for the set, counted in DFS nodes, never in wall-clock time, so
// two runs on the same cubes produce byte-identical answers.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { initTables, moveName, solveAll, solveFacelets } from './solver.mjs';

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
const POOL = Number(process.env.MAKEFUN_NODE_POOL ?? 65000000);

const ids = readdirSync(I).sort();
const cubes = ids.map((id) => solveFacelets(readFileSync(join(I, id, 'cube.txt'), 'utf8').trim()));
initTables();
const results = solveAll(cubes, POOL);
for (let i = 0; i < ids.length; i++) {
  const moves = results[i].moves ?? [];
  mkdirSync(join(O, ids[i]), { recursive: true });
  writeFileSync(join(O, ids[i], 'solution.txt'), moves.map(moveName).join(' ') + '\n');
}

import { spawnSync } from 'node:child_process';
import { createHash } from 'node:crypto';
import { randomTerrain } from '../app/terrain.js';

const executable = process.argv[2];
const repetitions = Number(process.argv[3] ?? 3);
const selected = new Set(process.argv.slice(4));
if (!executable || !Number.isSafeInteger(repetitions) || repetitions < 1 || repetitions % 2 === 0) {
  console.error('Usage: node tools/bench-grid.mjs <Release pathlab_demo executable> [odd repetitions, default 3] [algorithm@space ...]');
  process.exit(2);
}

const side = 4096;
const seed = 2330439047;
const { grid, start, goal } = randomTerrain(side, side, seed);
const bitmap = Buffer.from(grid.blocked);
const algorithms = [
  [0, 'A*'], [1, 'Dijkstra'], [2, 'JPS'], [3, '流场'], [6, 'Theta*'], [7, 'JPS+'],
  [8, 'LPA*'], [9, 'D* Lite'], [10, 'CPD'], [11, 'CH'], [12, 'Subgoal Graph'],
  [14, 'Anya 风格'], [15, 'Polyanya 风格'],
];
const spaces = ['算法默认', 'HPA*', 'MMA', 'HAA*'];
const cases = algorithms.map(([id, name]) => ({ id, name, space: 0 }));
cases.push({ id: 14, name: 'Anya 风格（提高预算）', space: 0, budget: 2_000_000 });
for (const space of [1, 2, 3]) cases.push({ id: 0, name: 'A*', space });
for (const id of [2, 6, 7, 11, 12, 15]) {
  const [, name] = algorithms.find(([algorithm]) => algorithm === id);
  cases.push({ id, name, space: 1 }, { id, name, space: 2 });
}
const comparison = cases.filter(({ name, space }) => !selected.size || selected.has(`${name}@${spaces[space]}`));
if (!comparison.length) {
  console.error('No matching benchmark cases');
  process.exit(2);
}

const median = values => values.slice().sort((a, b) => a - b)[Math.floor(values.length / 2)];
console.log(JSON.stringify({
  width: side, height: side, seed, start, goal, repetitions,
  bitmapSha256: createHash('sha256').update(bitmap).digest('hex'),
}));
for (const { id, name, space, budget = 0 } of comparison) {
  // Worker mode 10 accepts the same bitmap and settings as the 2D grid UI.
  // Fix 32-cell sectors, default portals, no trace, and a 1 × 1 footprint.
  const input = Buffer.concat([
    Buffer.from([
      10, side, side, id, start.x, start.y, 0, goal.x, goal.y, 0,
      32, 0, 6, 8, 0, 0, budget, 0, 1, space,
    ].join(' ') + ' '),
    bitmap,
  ]);
  const samples = [];
  let status = 'found';
  let reason;
  for (let i = 0; i < repetitions; i++) {
    const run = spawnSync(executable, [], {
      input, encoding: 'utf8', timeout: 120_000, maxBuffer: 8 * 1024 * 1024, windowsHide: true,
    });
    if (run.error || run.status !== 0) {
      if (run.error?.code === 'ENOENT') throw run.error;
      reason = run.error?.code ?? run.stderr.trim();
      status = reason === 'ETIMEDOUT' ? 'timeout' : 'error';
      break;
    }
    const { result } = JSON.parse(run.stdout);
    const { found, budgetExhausted, buildMs, queryMs, cost, length, steps, path } = result;
    samples.push({ buildMs, queryMs, cost, length, steps });
    if (!found) {
      status = budgetExhausted ? 'budget' : 'no-path';
      break;
    }
    if (path[0]?.x !== start.x || path[0]?.y !== start.y ||
        path.at(-1)?.x !== goal.x || path.at(-1)?.y !== goal.y) {
      throw new Error(`Unexpected endpoints for ${name} + ${spaces[space]}`);
    }
    if (cost !== samples[0].cost || length !== samples[0].length || steps !== samples[0].steps) {
      throw new Error(`Inconsistent route for ${name} + ${spaces[space]}`);
    }
  }
  const timing = samples.length ? {
    buildMs: median(samples.map(sample => sample.buildMs)),
    queryMs: median(samples.map(sample => sample.queryMs)),
    totalMs: median(samples.map(sample => sample.buildMs + sample.queryMs)),
    cost: samples[0].cost,
    length: samples[0].length,
  } : {};
  console.log(JSON.stringify({ algorithm: name, space: spaces[space], budget, status, reason, ...timing, samples }));
}

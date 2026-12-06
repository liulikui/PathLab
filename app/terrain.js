import { MapGrid, TileMap } from './map-model.js';

export const minMapSide = 128;

export function makeTerrain(mode, example) {
  const voxel = mode === '3d';
  const grid2d = mode === '2d';
  const side = grid2d ? minMapSide : 32;
  const grid = new MapGrid(voxel ? 16 : side, voxel ? 11 : side, voxel ? 4 : 1);
  const start = voxel ? { x: 2, y: 8, z: 0 } : grid2d ? { x: 14, y: 101, z: 0 } : { x: 4, y: 23, z: 0 };
  const goal = voxel ? { x: 13, y: 2, z: 3 } : grid2d ? { x: 114, y: 23, z: 0 } : { x: 27, y: 7, z: 0 };
  const rts = mode === 'rts' ? new TileMap(grid) : null;
  const buildings = new Set();
  if (example) {
    for (let id = 0; id < grid.size; id++) {
      const p = grid.point(id);
      const { x, y, z } = p;
      if (voxel) {
        if ((x === 7 || x === 8) && !(z === 2 && y >= 4 && y <= 7) ||
            (z === 1 && x >= 2 && x <= 5 && y >= 3 && y <= 6) ||
            (z === 3 && x >= 11 && y >= 6 && y <= 8)) grid.setBlocked(p);
      } else if (rts) {
        const row = Math.floor(y * 20 / grid.height);
        if (x >= 17 && row <= 11) rts.setTile(p, { height: 1, ramp: row >= 10 && x >= 23 && x <= 28 });
        if (x >= 9 && x <= 12 && row >= 4 && row <= 12 || x >= 7 && x <= 10 && row >= 17 ||
            x >= 16 && x <= 19 && row >= 15) rts.setTile(p, { ground: true, air: true });
        if (x >= 20 && x <= 23 && row >= 5 && row <= 8) rts.setTile(p, { air: true });
        if (x === 24 && y === 21) {
          buildings.add(id);
        }
      } else if (x < 2 || y < 2 || x >= grid.width - 2 || y >= grid.height - 2 ||
          (x >= 38 && x <= 45 && y <= 81) ||
          (x >= 72 && x <= 83 && y >= 43) ||
          (x >= 99 && x <= 106 && y <= 62) ||
          (x >= 51 && x <= 65 && y >= 111) ||
          (x >= 12 && x <= 23 && y >= 37 && y <= 49) ||
          (x >= 20 && x <= 30 && y >= 66 && y <= 77) ||
          (x >= 112 && x <= 119 && y >= 90 && y <= 106)) grid.setBlocked(p);
    }
  }
  return { grid, start, goal, rts, buildings };
}

export function randomTerrain(width, height, seed) {
  const grid = new MapGrid(width, height, 1);
  const transpose = height > width;
  const along = Math.max(width, height), across = Math.min(width, height);
  const orient = (x, y) => transpose ? { x: y, y: x, z: 0 } : { x, y, z: 0 };
  const step = Math.min(width, height) >= 128 ? 16 : Math.max(1, Math.min(width, height) / 16);
  const cols = Math.ceil(along / step), rows = Math.ceil(across / step);
  function hash(x, y) {
    let word = seed ^ Math.imul(x + 1, 0x9e3779b1) ^ Math.imul(y + 1, 0x85ebca77);
    word = Math.imul(word ^ (word >>> 16), 0x7feb352d);
    return ((word ^ (word >>> 15)) >>> 0) / 4294967296;
  }
  function noise(x, y, scale) {
    const ix = Math.floor(x / scale), iy = Math.floor(y / scale);
    const smooth = n => n * n * (3 - 2 * n);
    const u = smooth(x / scale - ix), v = smooth(y / scale - iy);
    const a = hash(ix, iy) * (1 - u) + hash(ix + 1, iy) * u;
    const b = hash(ix, iy + 1) * (1 - u) + hash(ix + 1, iy + 1) * u;
    return a * (1 - v) + b * v;
  }
  const startCol = Math.floor(cols / 8), endCol = cols - 1 - startCol;
  const corridor = new Int32Array(cols);
  let passage = Math.floor(rows / 2);
  for (let x = 0; x < cols; x++) {
    const target = Math.floor(rows * (.19 + .62 * noise(x, 17, Math.max(3, rows / 4))));
    passage += Math.sign(target - passage);
    corridor[x] = passage;
    for (let y = 0; y < rows; y++) {
      if (Math.abs(y - passage) <= 1 || .7 * noise(x, y, 7) + .3 * noise(x + 113, y, 2) < .57) continue;
      if (step === 16) grid.blockTile(transpose ? y : x, transpose ? x : y);
      else {
        for (let dy = 0; dy < step; dy++) {
          for (let dx = 0; dx < step; dx++) grid.setBlocked(orient(x * step + dx, y * step + dy));
        }
      }
    }
  }
  const endpoint = col => orient(
    Math.min(along - 1, col * step + Math.floor(step / 2)),
    Math.min(across - 1, corridor[col] * step + Math.floor(step / 2)),
  );
  return { grid, start: endpoint(startCol), goal: endpoint(endCol), rts: null, buildings: new Set(), example: false, seed };
}

export function resizeTerrain(terrain, width, height, copyObstacles = true) {
  const grid = new MapGrid(width, height, 1);
  const rts = terrain.rts ? new TileMap(grid) : null;
  const buildings = new Set();
  if (rts && copyObstacles) {
    const overlap = Math.min(height, terrain.grid.height);
    for (let y = 0; y < overlap; y++) {
      const offset = y * terrain.grid.width;
      rts.flags.set(terrain.rts.flags.subarray(offset, offset + Math.min(width, terrain.grid.width)), y * width);
    }
    for (const id of terrain.grid.obstacles()) {
      const point = terrain.grid.point(id);
      if (point.x < width && point.y < height) grid.setBlocked(point);
    }
    for (const id of terrain.buildings) {
      const point = terrain.grid.point(id);
      if (point.x + 1 < width && point.y + 1 < height) buildings.add(grid.id(point));
    }
  } else if (copyObstacles) {
    for (const id of terrain.grid.obstacles()) {
      const point = terrain.grid.point(id);
      if (point.x < width && point.y < height) grid.setBlocked(point);
    }
  }
  const clamp = point => ({ x: Math.min(point.x, width - 1), y: Math.min(point.y, height - 1), z: 0 });
  const start = clamp(terrain.start);
  const goal = clamp(terrain.goal);
  if (!rts) {
    grid.setBlocked(start, false);
    grid.setBlocked(goal, false);
  }
  return { grid, start, goal, rts, buildings, example: false };
}

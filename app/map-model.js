export const overviewSize = 16;
export const paintTileSize = 64;

export class MapGrid {
  constructor(width, height, depth) {
    Object.assign(this, { width, height, depth, size: width * height * depth });
    this.blocked = new Uint8Array(Math.ceil(this.size / 8));
    this.blocksWide = Math.ceil(width / overviewSize);
    this.blocksHigh = Math.ceil(height / overviewSize);
    this.blockCounts = new Uint16Array(this.blocksWide * this.blocksHigh * depth);
    this.paintColumns = Math.ceil(width / paintTileSize);
    this.paintRevisions = new Uint32Array(this.paintColumns * Math.ceil(height / paintTileSize));
    this.revision = 0;
  }

  id({ x, y, z = 0 }) {
    if (!Number.isInteger(x) || x < 0 || x >= this.width || !Number.isInteger(y) || y < 0 || y >= this.height ||
        !Number.isInteger(z) || z < 0 || z >= this.depth) return -1;
    return x + this.width * (y + this.height * z);
  }

  point(id) {
    return { x: id % this.width, y: Math.floor(id / this.width) % this.height, z: Math.floor(id / (this.width * this.height)) };
  }

  open(id) { return id >= 0 && id < this.size && !(this.blocked[id >> 3] & (1 << (id & 7))); }

  blockId({ x, y, z = 0 }) {
    return Math.floor(x / overviewSize) + this.blocksWide * (Math.floor(y / overviewSize) + z * this.blocksHigh);
  }

  paintTile(x, y) {
    return (x >> 6) + this.paintColumns * (y >> 6);
  }

  setBlocked(p, blocked = true) {
    const id = this.id(p);
    if (id < 0 || this.open(id) !== blocked) return;
    this.blocked[id >> 3] ^= 1 << (id & 7);
    this.blockCounts[this.blockId(p)] += blocked ? 1 : -1;
    this.revision++;
    this.paintRevisions[this.paintTile(p.x, p.y)]++;
  }

  blockTile(bx, by) {
    const x = bx * overviewSize, y = by * overviewSize;
    const width = Math.min(overviewSize, this.width - x), height = Math.min(overviewSize, this.height - y);
    if (this.width % 8 || width % 8) {
      for (let row = y; row < y + height; row++) {
        for (let col = x; col < x + width; col++) this.setBlocked({ x: col, y: row });
      }
      return;
    }
    for (let row = y; row < y + height; row++) {
      const from = (row * this.width + x) >> 3;
      this.blocked.fill(255, from, from + (width >> 3));
    }
    this.blockCounts[bx + by * this.blocksWide] = width * height;
    this.revision++;
    this.paintRevisions[this.paintTile(x, y)]++;
  }

  *obstacles() {
    for (let i = 0; i < this.blocked.length; i++) {
      const byte = this.blocked[i];
      if (!byte) continue;
      for (let bit = 0; bit < 8; bit++) if (byte & (1 << bit)) yield 8 * i + bit;
    }
  }

}

export class TileMap {
  constructor(grid) {
    this.grid = grid;
    this.revision = 0;
    this.flags = new Uint8Array(grid.size);
  }

  tile(p) {
    const f = this.flags[this.grid.id(p)] ?? 0;
    return { height: f & 1, ramp: Boolean(f & 2), ground: Boolean(f & 4), air: Boolean(f & 8) };
  }

  blocked(id, layer) { return Boolean(this.flags[id] & (layer === 'ground' ? 4 : 8)); }

  setTile(p, changes) {
    const tile = { ...this.tile(p), ...changes };
    this.flags[this.grid.id(p)] = Number(Boolean(tile.height)) | (tile.ramp ? 2 : 0) |
      (tile.ground ? 4 : 0) | (tile.air ? 8 : 0);
    this.revision++;
    this.grid.paintRevisions[this.grid.paintTile(p.x, p.y)]++;
    if (changes.ground !== undefined) this.grid.setBlocked(p, tile.ground);
  }

  footprintCells(p, side) {
    const cells = [];
    const low = Math.floor((side - 1) / 2), high = Math.floor(side / 2);
    for (let y = -low; y <= high; y++) {
      for (let x = -low; x <= high; x++) cells.push(this.grid.id({ x: p.x + x, y: p.y + y }));
    }
    return cells;
  }
}

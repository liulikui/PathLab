import { coveredCells, footprintBounds } from './occupancy.js';

export const colors = {
  floor: '#15242c', wall: '#293b47', grid: '#223640', border: '#4a6572',
  discover: '#254653', expand: '#226565', scan: '#244c5b', jump: '#da9ce7',
  start: '#61efbf', goal: '#ff837e', path: '#f5d17d', air: '#9ab4ff',
  ramp: '#477f68', cliff: '#385a55', building: '#95643d',
  noFly: '#68456f', blockedBoth: '#714751',
  abstract: '#b894ea', refine: '#827049', portal: '#6fd7ef',
};

export function makeRenderer(canvas) {
  const screen = canvas.getContext('2d');
  const backdrop = document.createElement('canvas');
  const backdropContext = backdrop.getContext('2d');
  let ctx = screen;
  let backdropState;
  let project;
  let unproject;
  const screenCenter = point => project?.({ ...point, x: point.x + .5, y: point.y + .5 });
  let cell;
  let camera = null;
  let currentGrid;
  const rasterTiles = new Map();
  let drawnPath, worldPath;
  const rgb = color => [1, 3, 5].map(offset => parseInt(color.slice(offset, offset + 2), 16));
  const palette = [colors.floor, colors.discover, colors.scan, colors.expand, colors.discover,
    colors.discover, colors.refine, colors.wall, colors.cliff, colors.ramp, colors.noFly, colors.blockedBoth].map(rgb);

  function raster(grid, tx, ty, marks, markRevisions, rts) {
    const id = grid.paintTile(tx, ty);
    const revision = grid.paintRevisions[id];
    const markRevision = markRevisions?.[id] ?? 0;
    let entry = rasterTiles.get(id);
    if (entry?.revision !== revision || entry?.marks !== marks || entry?.markRevision !== markRevision) {
      if (!entry) {
        const tile = document.createElement('canvas');
        tile.width = Math.min(paintTileSize, grid.width - tx);
        tile.height = Math.min(paintTileSize, grid.height - ty);
        const context = tile.getContext('2d');
        entry = { tile, context, image: context.createImageData(tile.width, tile.height) };
      }
      const { tile, context, image } = entry;
      for (let y = 0, offset = 0; y < tile.height; y++) {
        let index = (ty + y) * grid.width + tx;
        for (let x = 0; x < tile.width; x++, index++) {
          const flags = rts?.flags[index] ?? 0;
          const [r, g, b] = palette[(flags & 12) === 12 ? 11 : !grid.open(index) ? 7 :
            marks[index] || (flags & 8 ? 10 : flags & 2 ? 9 : flags & 1 ? 8 : 0)];
          image.data[offset++] = r;
          image.data[offset++] = g;
          image.data[offset++] = b;
          image.data[offset++] = 255;
        }
      }
      context.putImageData(image, 0, 0);
      Object.assign(entry, { revision, marks, markRevision });
    }
    rasterTiles.delete(id);
    rasterTiles.set(id, entry);
    if (rasterTiles.size > 192) rasterTiles.delete(rasterTiles.keys().next().value);
    return entry.tile;
  }

  function draw({ grid, rts, buildings, layer, marks, markRevisions, flow, path, start, goal, hover, squad, selected, showFootprint, showMotionLines, side, sectorSize, navigation, mma, view, placement, networkOwners, endpointsOverlay, fitOverview }) {
    const { width, height } = canvas.getBoundingClientRect();
    if (!width || !height) return;
    const ratio = Math.min(2, window.devicePixelRatio || 1);
    if (canvas.width !== Math.round(width * ratio) || canvas.height !== Math.round(height * ratio)) {
      canvas.width = Math.round(width * ratio);
      canvas.height = Math.round(height * ratio);
    }
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.clearRect(0, 0, width, height);
    const voxel = grid.depth > 1;
    const a = voxel ? .55 : 0;
    const b = voxel ? .27 : 0;
    const v = voxel ? .65 : 1;
    const rise = voxel ? 1.6 : 0;
    const left = grid.height * a;
    const top = (grid.depth - 1) * rise;
    const spanX = grid.width + left;
    const spanY = grid.width * b + grid.height * v + top;
    const fit = Math.max(.0001, Math.min((width - 26) / spanX, (height - 26) / spanY, 36));
    const minScale = view && !fitOverview ? Math.max(2, fit) : fit;
    const local = view && !fitOverview && fit < 5;
    cell = view ? Math.min(48, Math.max(minScale, view.scale ?? (local ? 12 : fit))) : fit;
    const centerAxis = (value, range, pixels) => {
      const margin = Math.min(range / 2, Math.max(0, (pixels / 2 - 8) / cell));
      return Math.min(range - margin, Math.max(margin, value ?? range / 2));
    };
    const x = view ? centerAxis(view.x ?? (local && start ? start.x + .5 : null), grid.width, width) : grid.width / 2;
    const y = view ? centerAxis(view.y ?? (local && start ? start.y + .5 : null), grid.height, height) : grid.height / 2;
    camera = view ? { view, minScale, x, y, width, height } : null;
    if (view && view.x != null) Object.assign(view, { x, y });
    const originX = width / 2 - x * cell + left * cell / 2;
    const originY = height / 2 - (voxel ? spanY / 2 - top : y) * cell;
    project = ({ x, y, z = 0 }) => [originX + cell * (x - a * y), originY + cell * (b * x + v * y - rise * z)];
    unproject = (px, py, z) => {
      const u = (px - originX) / cell;
      const w = (py - originY) / cell + rise * z;
      const y = (w - b * u) / (v + b * a);
      return { x: Math.floor(u + a * y), y: Math.floor(y), z };
    };
    function tile(p, fill, stroke = colors.grid) {
      const { x, y, z } = p;
      ctx.beginPath();
      ctx.moveTo(...project(p));
      ctx.lineTo(...project({ x: x + 1, y, z }));
      ctx.lineTo(...project({ x: x + 1, y: y + 1, z }));
      ctx.lineTo(...project({ x, y: y + 1, z }));
      ctx.closePath();
      ctx.fillStyle = fill;
      ctx.fill();
      ctx.strokeStyle = stroke;
      ctx.lineWidth = .75;
      ctx.stroke();
    }
    const center = screenCenter;
    function dot(p, color, radius, minRadius = 2) {
      if (!p) return;
      ctx.beginPath();
      ctx.arc(...center(p), Math.max(radius, minRadius), 0, Math.PI * 2);
      ctx.fillStyle = color;
      ctx.fill();
      ctx.strokeStyle = '#101c23';
      ctx.lineWidth = minRadius ? 1.3 : Math.min(1.3, radius * .55);
      ctx.stroke();
    }
    function route(points, color, weight = .18) {
      if (points.length < 2) return;
      ctx.beginPath();
      ctx.moveTo(...center(points[0]));
      for (let i = 1; i < points.length; i++) ctx.lineTo(...center(points[i]));
      ctx.lineJoin = 'round';
      ctx.lineCap = 'round';
      ctx.lineWidth = Math.max(1.6, cell * weight);
      ctx.strokeStyle = color;
      ctx.stroke();
    }
    const stride = grid.width * grid.height;
    const minX = view ? Math.max(0, Math.floor(-originX / cell)) : 0;
    const minY = view ? Math.max(0, Math.floor(-originY / cell)) : 0;
    const maxX = view ? Math.min(grid.width, Math.ceil((width - originX) / cell)) : grid.width;
    const maxY = view ? Math.min(grid.height, Math.ceil((height - originY) / cell)) : grid.height;
    function* visibleCells(z) {
      for (let row = minY; row < maxY; row++) {
        for (let col = minX; col < maxX; col++) yield col + grid.width * row + z * stride;
      }
    }
    function drawGrid() {
      if (currentGrid !== grid) {
        rasterTiles.clear();
        currentGrid = grid;
      }
      ctx.imageSmoothingEnabled = false;
      for (let ty = Math.floor(minY / paintTileSize) * paintTileSize; ty < maxY; ty += paintTileSize) {
        for (let tx = Math.floor(minX / paintTileSize) * paintTileSize; tx < maxX; tx += paintTileSize) {
          const tile = raster(grid, tx, ty, marks, markRevisions, rts);
          ctx.drawImage(tile, originX + tx * cell, originY + ty * cell, tile.width * cell, tile.height * cell);
        }
      }
      if (cell >= 4) {
        ctx.beginPath();
        for (let x = minX; x <= maxX; x++) {
          ctx.moveTo(originX + x * cell, originY + minY * cell);
          ctx.lineTo(originX + x * cell, originY + maxY * cell);
        }
        for (let y = minY; y <= maxY; y++) {
          ctx.moveTo(originX + minX * cell, originY + y * cell);
          ctx.lineTo(originX + maxX * cell, originY + y * cell);
        }
        ctx.lineWidth = .65;
        ctx.strokeStyle = colors.grid;
        ctx.stroke();
      }
    }
    if (view && !rts) drawGrid();
    // Ghost floors establish depth while the active floor stays readable and editable.
    const layers = [...Array(grid.depth).keys()].filter(z => z !== layer).concat(layer);
    for (const z of view ? [] : layers) {
      const active = z === layer;
      ctx.globalAlpha = active ? 1 : .25;
      for (const id of visibleCells(z)) {
        const p = grid.point(id);
        const terrain = rts?.tile(p);
        const blocked = !grid.open(id) || terrain?.ground;
        const mark = marks[id];
        const fill = blocked ? colors.wall : mark === 6 ? colors.refine : mark === 3 ? colors.expand :
          mark === 2 ? colors.scan : mark === 1 ? colors.discover : terrain?.ramp ? colors.ramp :
          terrain?.height ? colors.cliff : colors.floor;
        if (active || blocked || mark) tile(p, fill, blocked ? '#3c5360' : colors.grid);
        else if (p.x === 0 || p.y === 0 || p.x === grid.width - 1 || p.y === grid.height - 1) tile(p, '#12262d');
        if (terrain?.air) dot(p, colors.air, cell * .12);
      }
      if (voxel) {
        ctx.font = '11px Consolas, monospace';
        ctx.fillStyle = active ? colors.start : '#b8d4dc';
        const label = project({ x: 0, y: 0, z });
        ctx.fillText('Z' + z, label[0] - 18, label[1] - 4);
      }
    }
    ctx.globalAlpha = 1;
    function drawDetails() {
      if (sectorSize && sectorSize * cell >= 5) {
        ctx.beginPath();
        for (let x = Math.max(sectorSize, Math.ceil(minX / sectorSize) * sectorSize); x <= maxX && x < grid.width; x += sectorSize) {
          ctx.moveTo(...project({ x, y: 0 }));
          ctx.lineTo(...project({ x, y: grid.height }));
        }
        for (let y = Math.max(sectorSize, Math.ceil(minY / sectorSize) * sectorSize); y <= maxY && y < grid.height; y += sectorSize) {
          ctx.moveTo(...project({ x: 0, y }));
          ctx.lineTo(...project({ x: grid.width, y }));
        }
        ctx.strokeStyle = '#91b0bb99';
        ctx.lineWidth = 1;
        ctx.setLineDash([5, 4]);
        ctx.stroke();
        ctx.setLineDash([]);
      }
      for (const id of buildings) {
        const { x, y } = grid.point(id);
        if (view && (x + 1 < minX || x >= maxX || y + 1 < minY || y >= maxY)) continue;
        for (const dy of [0, 1]) for (const dx of [0, 1]) tile({ x: x + dx, y: y + dy, z: 0 }, colors.building, '#c69560');
      }
      if (navigation) {
        const drawMarkers = (ids, color, radius) => {
          // Native cell IDs are sorted by row. Skip rows above the viewport.
          let low = 0, high = ids.length;
          while (low < high) {
            const mid = Math.floor((low + high) / 2);
            if (ids[mid] < minY * grid.width) low = mid + 1;
            else high = mid;
          }
          for (let i = low; i < ids.length && ids[i] < maxY * grid.width; i++) {
            const p = grid.point(ids[i]);
            if (p.x >= minX && p.x < maxX) dot(p, color, Math.min(5, cell * radius), 1);
          }
        };
        drawMarkers(navigation.nodes, mma ? colors.abstract : colors.portal, mma ? .32 : .23);
        drawMarkers(navigation.crossings, colors.portal, .23);
      }
    }
    if (view && rts) {
      const state = [grid, grid.revision, rts, rts.revision, buildings,
        width, height, ratio, originX, originY, cell, sectorSize, navigation, mma];
      if (!backdropState || state.some((value, index) => value !== backdropState[index])) {
        if (backdrop.width !== canvas.width) backdrop.width = canvas.width;
        if (backdrop.height !== canvas.height) backdrop.height = canvas.height;
        ctx = backdropContext;
        try {
          ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
          ctx.clearRect(0, 0, width, height);
          drawGrid();
          drawDetails();
        } finally {
          ctx = screen;
        }
        backdropState = state;
      }
      ctx.setTransform(1, 0, 0, 1, 0, 0);
      ctx.drawImage(backdrop, 0, 0);
      ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    } else {
      drawDetails();
    }
    function* decorationCells() {
      if (!marks.length) return;
      for (let z = 0; z < grid.depth; z++) yield* visibleCells(z);
    }
    for (const id of decorationCells()) {
      if (marks[id] === 4) dot(grid.point(id), colors.jump, cell * .15);
      if (marks[id] === 5) dot(grid.point(id), colors.abstract, cell * .24);
      if (marks[id] !== 3 || !flow || flow[id] < 0 || grid.point(id).z !== layer || cell < 8) continue;
      const [x, y] = center(grid.point(id));
      const [tx, ty] = center(grid.point(flow[id]));
      const angle = Math.atan2(ty - y, tx - x);
      ctx.save();
      ctx.translate(x, y);
      ctx.rotate(angle);
      ctx.strokeStyle = '#9ee9db';
      ctx.lineWidth = .85;
      ctx.beginPath();
      ctx.moveTo(-cell * .2, 0);
      ctx.lineTo(cell * .19, 0);
      ctx.lineTo(cell * .04, -cell * .12);
      ctx.moveTo(cell * .19, 0);
      ctx.lineTo(cell * .04, cell * .12);
      ctx.stroke();
      ctx.restore();
    }
    if (view && path.length > 1) {
      if (drawnPath !== path) {
        drawnPath = path;
        worldPath = new Path2D();
        worldPath.moveTo(path[0].x + .5, path[0].y + .5);
        for (let i = 1; i < path.length; i++) worldPath.lineTo(path[i].x + .5, path[i].y + .5);
      }
      ctx.save();
      ctx.translate(originX, originY);
      ctx.scale(cell, cell);
      ctx.lineWidth = Math.max(1.6 / cell, .18);
      ctx.lineCap = 'round';
      ctx.lineJoin = 'round';
      ctx.strokeStyle = colors.path;
      ctx.stroke(worldPath);
      ctx.restore();
    } else {
      route(path, colors.path);
    }
    function drawOccupancy(position, side, outline, emphasized) {
      const bounds = footprintBounds(position, side);
      const cells = coveredCells(bounds);
      const [left, top] = project({ x: cells.left, y: cells.top });
      const w = cells.width * cell, h = cells.height * cell;
      ctx.fillStyle = outline + '30';
      ctx.fillRect(left, top, w, h);
      ctx.strokeStyle = outline + '80';
      ctx.lineWidth = 1;
      if (cell >= 4) {
        ctx.beginPath();
        for (let i = 1; i < cells.width; i++) {
          const x = left + i * cell;
          ctx.moveTo(x, top);
          ctx.lineTo(x, top + h);
        }
        for (let i = 1; i < cells.height; i++) {
          const y = top + i * cell;
          ctx.moveTo(left, y);
          ctx.lineTo(left + w, y);
        }
        ctx.stroke();
      }
      const [x, y] = project(bounds);
      ctx.strokeStyle = emphasized ? outline : outline + '80';
      ctx.lineWidth = emphasized ? 2 : 1;
      ctx.strokeRect(x, y, side * cell, side * cell);
    }

    if (squad) {
      dot(goal, colors.goal, cell * .34);
      dot(goal, '#192b32', cell * .11);
      for (const unit of squad.units) {
        const color = unit.layer === 'air' ? colors.air : colors.start;
        const position = unit.visualPosition ?? unit.position;
        const isSelected = selected.has(unit.id);
        if (showMotionLines) {
          route([position, ...unit.path], color + '75', .09);
          if (unit.goal) dot(unit.goal, color + '65', cell * .29);
        }
        const offset = unit.side % 2 ? 0 : .5;
        if (isSelected || showFootprint) {
          drawOccupancy(position, unit.side, isSelected ? colors.path : color, isSelected);
        }
        dot({ x: position.x + offset, y: position.y + offset }, color, cell * (.28 + (unit.side - 1) * .06), 0);
        if (networkOwners && cell >= 6) {
          const owner = networkOwners.players[(unit.id - 1) % networkOwners.players.length];
          const [x, y] = center({ x: position.x + offset, y: position.y + offset });
          ctx.font = 'bold 11px Consolas, monospace';
          ctx.textAlign = 'center';
          ctx.strokeStyle = '#10181e';
          ctx.lineWidth = 3;
          ctx.fillStyle = owner === networkOwners.local ? '#f5d17d' : '#e5edf2';
          ctx.strokeText(String(unit.id), x, y - cell * .53);
          ctx.fillText(String(unit.id), x, y - cell * .53);
          ctx.textAlign = 'start';
        }
        if (unit.pushedBy) {
          const [x, y] = center({ x: position.x + offset, y: position.y + offset });
          ctx.beginPath();
          ctx.arc(x, y, cell * (.42 + (unit.side - 1) * .06), 0, Math.PI * 2);
          ctx.strokeStyle = '#ffa66a';
          ctx.lineWidth = 2;
          ctx.stroke();
        }
      }
    }
    if (placement) drawOccupancy(placement.position, placement.side, placement.valid ? colors.start : colors.goal, true);
    else if (hover && grid.id(hover) >= 0) tile(hover, '#ffffff19', '#c5e3e9');
    if (!squad && !endpointsOverlay) {
      dot(start, colors.start, cell * .33);
      dot(goal, colors.goal, cell * .34);
      dot(goal, '#192b32', cell * .11);
    }
    if (view && !rts && side > 1 && hover) {
      const low = Math.floor((side - 1) / 2);
      const [left, top] = project({ x: hover.x - low, y: hover.y - low });
      ctx.strokeStyle = colors.path;
      ctx.strokeRect(left, top, side * cell, side * cell);
    }
  }

  return {
    draw,
    screenCenter,
    pick(x, y, z) { return unproject?.(x, y, z); },
    unitBounds(unit) {
      const low = Math.floor((unit.side - 1) / 2);
      const position = unit.visualPosition ?? unit.position;
      const [x, y] = project({ x: position.x - low, y: position.y - low });
      const size = unit.side * cell;
      return { x, y, width: size, height: size };
    },
    zoom(multiplier, px, py) {
      if (!camera) return;
      const { view, minScale, x, y, width, height } = camera;
      const fromScale = view.scale ?? cell;
      const scale = Math.min(48, Math.max(minScale, fromScale * multiplier));
      const dx = (px ?? width / 2) - width / 2;
      const dy = (py ?? height / 2) - height / 2;
      Object.assign(view, { scale, x: (view.x ?? x) + dx / fromScale - dx / scale,
        y: (view.y ?? y) + dy / fromScale - dy / scale });
    },
    pan(dx, dy) {
      if (camera) Object.assign(camera.view, {
        x: (camera.view.x ?? camera.x) - dx / cell, y: (camera.view.y ?? camera.y) - dy / cell,
      });
    },
    fit() {
      if (camera) Object.assign(camera.view, { scale: null, x: null, y: null });
    },
    focus(x, y) {
      if (camera) Object.assign(camera.view, { x, y });
    },
    bounds() {
      if (!camera) return null;
      const { x, y, width, height } = camera;
      return { x: x - width / (2 * cell), y: y - height / (2 * cell), width: width / cell, height: height / cell };
    },
  };
}

import { paintTileSize } from './map-model.js';

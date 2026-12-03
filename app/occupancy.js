export function footprintBounds(position, side) {
  const low = Math.floor((side - 1) / 2);
  return { x: position.x - low, y: position.y - low, side };
}

export function coveredCells({ x, y, side }) {
  // Cell squares that only touch the hull at an edge have zero overlap.
  const left = Math.floor(x), top = Math.floor(y);
  return { left, top, width: Math.ceil(x + side) - left, height: Math.ceil(y + side) - top };
}

export function buildingOccupies(grid, buildings, { x, y }) {
  return buildings.has(grid.id({ x, y })) || buildings.has(grid.id({ x: x - 1, y })) ||
    buildings.has(grid.id({ x, y: y - 1 })) || buildings.has(grid.id({ x: x - 1, y: y - 1 }));
}

export function canPlaceUnit(grid, rts, buildings, unit, others) {
  const { left, top, width, height } = coveredCells(footprintBounds(unit.position, unit.side));
  if (left < 0 || top < 0 || left + width > grid.width || top + height > grid.height) return false;
  for (const other of others) {
    const bounds = footprintBounds(other.position, other.side);
    if (left < bounds.x + bounds.side && left + width > bounds.x &&
        top < bounds.y + bounds.side && top + height > bounds.y) return false;
  }
  for (let y = top; y < top + height; y++) {
    for (let x = left; x < left + width; x++) {
      if (rts.blocked(grid.id({ x, y }), unit.layer)) return false;
      if (unit.layer === 'ground' && buildingOccupies(grid, buildings, { x, y })) return false;
    }
  }
  return true;
}

const algorithmIds = ['astar', 'dijkstra', 'jps', 'flow', 'hpa', 'mma'];
const xyz = ({ x, y, z = 0 }) => [x, y, z];

async function request(body) {
  const response = await fetch('/api/native', {
    method: 'POST', headers: { 'X-PathLab': '1' }, body: Array.isArray(body) ? body.join(' ') : body,
  });
  const result = await response.json();
  if (!response.ok) throw new Error(result.error ?? '原生计算失败');
  return result;
}

export function searchNative({ grid, start, goal }, algorithm, settings) {
  const id = algorithmIds.indexOf(algorithm);
  if (grid.depth === 1) {
    const header = [5, grid.width, grid.height, id, ...xyz(start), ...xyz(goal),
      settings.sector, settings.portals, settings.wide, settings.stride, settings.representative, settings.crossing,
      id >= 4 ? settings.budget : 0, settings.trace, settings.side].join(' ');
    return request(new Blob([header, ' ', grid.blocked], { type: 'application/octet-stream' }));
  }
  const blocked = [...grid.obstacles()];
  return request([0, grid.width, grid.height, grid.depth, algorithmIds.indexOf(algorithm),
    ...xyz(start), ...xyz(goal), blocked.length, ...blocked]);
}

export function replayNative({ grid, goal, rts, buildings, units, edits, moves, changes, algorithm, settings }) {
  const header = [7, grid.width, grid.height, ...xyz(goal)].join(' ');
  const tail = [
    buildings.length, ...buildings, units.length,
    ...units.flatMap(unit => [...xyz(unit.position), Number(unit.layer === 'air'), unit.side]),
    algorithmIds.indexOf(algorithm), settings.sector, settings.portals, settings.wide, settings.stride,
    settings.representative, settings.crossing, settings.budget, settings.trace,
    edits.length, ...edits.flatMap(({ tick, id, enabled }) => [tick, id, Number(enabled)]),
    moves.length, ...moves.flatMap(({ tick, target, mask }) => [tick, ...xyz(target), mask]),
    changes.length, ...changes.flatMap(({ tick, kind, id, value }) => [tick, kind, id, value])].join(' ');
  return request(new Blob([header, ' ', rts.flags, ' ', tail], { type: 'application/octet-stream' }));
}

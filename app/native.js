const algorithmIds = ['astar', 'dijkstra', 'jps', 'flow', 'hpa', 'mma', 'theta', 'jps-plus', 'lpa', 'dstar-lite',
  'cpd', 'ch', 'subgoal', 'haa', 'anya', 'polyanya'];
export const rtsAlgorithmIds = [...algorithmIds.slice(0, 6), 'sc2-legacy', ...algorithmIds.slice(6)];
const xyz = ({ x, y, z = 0 }) => [x, y, z];

async function request(body, path = '/api/native', keepalive = false) {
  const response = await fetch(path, {
    method: 'POST', headers: { 'X-PathLab': '1' }, body: Array.isArray(body) ? body.join(' ') : body, keepalive,
  });
  const result = await response.json();
  if (!response.ok) throw new Error(result.error ?? '原生计算失败');
  return result;
}

export const spaceIds = ['auto', 'hpa', 'mma', 'haa'];
const hierarchyFields = s => [s.sector, s.portals, s.wide, s.stride, s.representative, s.crossing, s.budget];

export function searchNative({ grid, start, goal }, algorithm, settings, space = 'auto') {
  if (space === 'auto' && (algorithm === 'ch' || algorithm === 'subgoal') && grid.size > 262144) {
    return Promise.reject(Error('当前预计算实验支持最多 262,144 格，请缩小地图'));
  }
  const id = algorithmIds.indexOf(algorithm);
  if (grid.depth === 1) {
    const header = [10, grid.width, grid.height, id, ...xyz(start), ...xyz(goal),
      ...hierarchyFields(settings), settings.trace, settings.side, spaceIds.indexOf(space)].join(' ');
    return request(new Blob([header, ' ', grid.blocked], { type: 'application/octet-stream' }));
  }
  const blocked = [...grid.obstacles()];
  return request([0, grid.width, grid.height, grid.depth, algorithmIds.indexOf(algorithm),
    ...xyz(start), ...xyz(goal), blocked.length, ...blocked]);
}

export function simulateAvoidanceNative(grid, movement, agents, algorithm, settings, space) {
  return request([9, grid.width, grid.height, movement, agents.length,
    ...agents.flatMap(([x, y, gx, gy, side]) => [x, y, 0, gx, gy, 0, side]),
    rtsAlgorithmIds.indexOf(algorithm), ...hierarchyFields(settings), spaceIds.indexOf(space)]);
}

export function encodeRtsScenario({ grid, goal, rts, buildings, units, algorithm, movement, avoidance = 0, settings, space = 'auto' }) {
  const header = [grid.width, grid.height, ...xyz(goal)].join(' ');
  const intervals = units.map(unit => unit.moveInterval ?? 1);
  const tail = [
    buildings.length, ...buildings, units.length,
    ...units.flatMap(unit => [...xyz(unit.position), Number(unit.layer === 'air'), unit.side]),
    rtsAlgorithmIds.indexOf(algorithm), ...hierarchyFields(settings), settings.trace, movement, avoidance, spaceIds.indexOf(space),
    ...(intervals.some(value => value !== 1) ? intervals : []),
  ].join(' ');
  return new Blob([header, ' ', rts.flags, ' ', tail], { type: 'application/octet-stream' });
}

export function startNativeRts(scenario, bytes) {
  return request(bytes ? new Blob([bytes], { type: 'application/octet-stream' }) :
    encodeRtsScenario(scenario), '/api/rts/start');
}

export function stepNativeRts(session, steps, actions = [], lockstep = false) {
  if (!actions.length && steps && !lockstep) {
    return request([steps, 0, 'compact'], '/api/rts/step/' + session);
  }
  return request([steps, actions.length, ...actions.flatMap(action => action.ids ?
    [action.type, ...xyz(action.target), ...(action.anchor ? [action.anchor] : []), action.ids.length, ...action.ids] :
    [action.type, action.id, action.value])],
    '/api/rts/' + (lockstep ? 'sync/' : 'step/') + session);
}

export function closeNativeRts(session) {
  if (session) void request('', '/api/rts/close/' + session, true).catch(() => {});
}

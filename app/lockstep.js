import { MapGrid, TileMap } from './map-model.js';
import { encodeRtsScenario, rtsAlgorithmIds, spaceIds } from './native.js';

const protocol = 15;

async function post(path, body, binary = false, keepalive = false) {
  const response = await fetch(path, { method: 'POST', headers: { 'X-PathLab': '1' }, body, keepalive });
  if (response.ok && binary) return response.arrayBuffer();
  const json = await response.json().catch(() => ({}));
  if (!response.ok) throw Error(json.error ?? '联机接口需要 Windows 桌面版');
  return json;
}

export function parseEndpoint(address, defaultPort) {
  const [ip, portText, extra] = address.trim().split(':');
  const octets = ip.split('.');
  const port = Number(portText ?? defaultPort);
  if (extra !== undefined || octets.length !== 4 || octets.some(part => !/^\d{1,3}$/.test(part) || Number(part) > 255) ||
      !Number.isInteger(port) || port < 1 || port > 65535) throw Error('请输入 IPv4 地址，可附端口，例如 192.168.1.23:47880');
  return { ip: octets.map(Number).join('.'), port };
}

export async function openRoom(port, scenario) {
  const result = await post('/api/sync/host/' + port, encodeRtsScenario(scenario));
  return { ...result, host: true, ip: '127.0.0.1' };
}

export async function joinRoom(endpoint, code) {
  const result = await post(peerPath(endpoint, 'join'), protocol + ' ' + code);
  if (result.v !== protocol) throw Error('联机协议版本不匹配');
  return { ...endpoint, ...result, code, host: false };
}

const peerPath = (peer, verb) => '/api/sync/peer/' + peer.ip + '/' + peer.port + '/' + verb;
export const roomMap = peer => post(peerPath(peer, 'map'), peer.token, true);
export const roomStatus = peer => post(peerPath(peer, 'status'), peer.token);
export const startRoom = (peer, scenario) => post(peerPath(peer, 'start'), scenario ?
  new Blob([peer.token, ' ', encodeRtsScenario(scenario)], { type: 'application/octet-stream' }) : peer.token);
export const leaveRoom = peer => post(peerPath(peer, 'leave'), peer.token, false, true).catch(() => {});

export function submitFrame(peer, frame, hash, actions) {
  return post(peerPath(peer, 'frame'), [peer.token, frame, hash, actions.length,
    ...actions.flatMap(action => action.ids ?
      [action.type, action.target.x, action.target.y, action.target.z ?? 0, ...(action.anchor ? [action.anchor] : []),
        action.ids.length, ...action.ids] :
      [action.type, action.id, action.value])].join(' '));
}

export function unpackActions(rows) {
  return rows.map(([type, a, b, c, d, anchor]) => type === 0 || type === 7 ?
    { type, target: { x: a, y: b, z: c }, ids: d, anchor } : { type, id: a, value: b });
}

export function decodeRoomMap(buffer) {
  const data = new Uint8Array(buffer);
  const decoder = new TextDecoder();
  let headerEnd = -1;
  for (let i = 0; i < 5; i++) {
    headerEnd = data.indexOf(32, headerEnd + 1);
    if (headerEnd === -1 || headerEnd > 64) throw Error('联机场景头无效');
  }
  const [width, height, gx, gy, gz] = decoder.decode(data.subarray(0, headerEnd)).split(' ').map(Number);
  const end = headerEnd + 1 + width * height;
  if (![width, height].every(n => Number.isInteger(n) && n >= 128 && n <= 4096 && !(n & (n - 1))) ||
      gx < 0 || gx >= width || gy < 0 || gy >= height || gz !== 0 || end >= data.length) throw Error('联机地图无效');
  const values = decoder.decode(data.subarray(end)).trim().split(/\s+/).map(Number);
  let cursor = 0;
  const read = (min, max) => {
    const value = values[cursor++];
    if (!Number.isInteger(value) || value < min || value > max) throw Error('联机场景数据无效');
    return value;
  };
  const buildings = Array.from({ length: read(0, width * height) }, () => read(0, width * height - 1));
  const units = Array.from({ length: read(1, width * height) }, (_, index) => ({
    id: index + 1, position: { x: read(0, width - 1), y: read(0, height - 1), z: read(0, 0) },
    layer: read(0, 1) ? 'air' : 'ground', side: read(1, 7),
  }));
  const encodedAlgorithm = rtsAlgorithmIds[read(0, rtsAlgorithmIds.length - 1)];
  const legacySpace = ['hpa', 'mma', 'haa'].includes(encodedAlgorithm);
  const algorithm = encodedAlgorithm === 'sc2-legacy' || legacySpace ? 'astar' : encodedAlgorithm;
  const settings = { sector: read(4, 64), portals: read(0, 2), wide: read(2, 64), stride: read(2, 64),
    representative: read(0, 1), crossing: read(0, 1), budget: read(0, 67108864), trace: read(0, 100000), show: true };
  const encodedMovement = read(0, 4);
  const movement = encodedAlgorithm === 'sc2-legacy' ? 1 : encodedMovement;
  const avoidance = cursor < values.length ? read(0, 5) : 0;
  const encodedSpace = cursor < values.length ? spaceIds[read(0, spaceIds.length - 1)] : 'auto';
  const hasIntervals = cursor < values.length;
  for (const unit of units) unit.moveInterval = hasIntervals ? read(1, 4) : 1;
  const space = encodedSpace === 'auto' && legacySpace ? encodedAlgorithm : encodedSpace;
  if (space !== 'auto' && (settings.sector < 32 || settings.sector % 2)) {
    throw Error('联机分区边长需为 32–64 的偶数');
  }
  const grid = new MapGrid(width, height, 1);
  const rts = new TileMap(grid);
  const flags = data.slice(headerEnd + 1, end);
  rts.flags.set(flags);
  for (let i = 0; i < flags.length; i++) {
    if (flags[i] & 4) grid.setBlocked(grid.point(i));
  }
  const goal = { x: gx, y: gy, z: 0 };
  const terrain = { grid, rts, buildings: new Set(buildings), start: units[0].position, goal, view: {}, manualUnits: units };
  return { terrain, scenario: { ...terrain, buildings, rts: { flags }, units, algorithm, movement, avoidance, settings, space,
    edits: [], moves: [], changes: [] } };
}

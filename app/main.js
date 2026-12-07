import { searchNative, simulateAvoidanceNative, startNativeRts, stepNativeRts, closeNativeRts } from './native.js';
import { makeTerrain, minMapSide, resizeTerrain, randomTerrain } from './terrain.js';
import { MapGrid, TileMap } from './map-model.js';
import { makeMinimap } from './minimap.js';
import { colors, makeRenderer } from './render.js';
import { makeSequencer } from './sequencer.js';
import { parseEndpoint, openRoom, joinRoom, roomMap, roomStatus, startRoom, leaveRoom, submitFrame,
  unpackActions, decodeRoomMap } from './lockstep.js';
import { buildingOccupies, canPlaceUnit, coveredCells, footprintBounds } from './occupancy.js';
import './lab.js';

const $ = id => document.getElementById(id);
const canvas = $('map');
const renderer = makeRenderer(canvas);
const miniCanvas = $('minimap');
const minimap = makeMinimap(miniCanvas);
const startMarker = $('start-marker');
const goalMarker = $('goal-marker');
for (const id of ['map-width', 'map-height', 'rts-width', 'rts-height']) {
  for (let size = minMapSide; size <= 4096; size *= 2) $(id).add(new Option(size, size));
}
for (let side = 1; side <= 7; side++) {
  for (const id of ['collision-side', 'placement-side']) $(id).add(new Option(side + ' × ' + side + ' 格', side));
}
const algorithms = [
  ['astar', 'A*', '启发式搜索'], ['dijkstra', 'Dijkstra', '最短路径'],
  ['jps', 'JPS', '跳点搜索'], ['flow', '流场', '目标反向传播'],
  ['theta', 'Theta*', '任意角度'], ['jps-plus', 'JPS+', '预计算跳点'],
  ['lpa', 'LPA*', '增量搜索'], ['dstar-lite', 'D* Lite', '移动起点重规划'],
  ['cpd', 'CPD', '压缩方向表'],
  ['ch', 'CH', '收缩层次'], ['subgoal', 'Subgoal Graph', '障碍角点图'],
  ['anya', 'Anya 风格', '横向栅格区间'], ['polyanya', 'Polyanya 风格', '导航网格区间'],
];
const navigationStructures = [
  ['auto', '算法默认'], ['hpa', 'HPA*', '入口抽象'], ['mma', 'MMA', '连通区抽象'], ['haa', 'HAA*', '多尺寸门户'],
];
const movementRules = ['常规避让', 'SC2 风格推挤', 'PIBT 协作', 'LaCAM 协作', '时空预约'];
for (const id of ['demo-movement-rule', 'movement-rule']) {
  movementRules.forEach((label, rule) => $(id).add(new Option(label, rule)));
}
const baseBrushes = [['wall', '障碍'], ['erase', '擦除'], ['start', '设起点'], ['goal', '设终点']];
const rtsBrushes = [['block-all', '实体墙'], ['wall', '地面阻挡'], ['erase', '擦除'], ['start', '编组起点'],
  ['cliff', '高地'], ['ramp', '坡道'], ['air', '禁飞'], ['building', '建筑开关']];
const manualBrushes = rtsBrushes.filter(([id]) => id !== 'start');
const mapNames = { '2d': '峡谷通道', '3d': '分层空间', rts: '高地集结' };
const worlds = new Map();
let mode = '2d';
let terrain;
let layer = 0;
let algorithm = 'astar';
let gridAlgorithm = 'astar';
let rtsAlgorithm = 'astar';
let gridSpace = 'auto';
let rtsSpace = 'auto';
const selected = new Set();
let savingControlGroup = false;
const groupButtons = Array.from({ length: 9 }, (_, index) => {
  const button = document.createElement('button');
  button.type = 'button';
  button.textContent = index + 1;
  button.onclick = () => useControlGroup(index, savingControlGroup);
  $('control-groups').append(button);
  return button;
});
const footprints = { '2d': 1, rts: 1 };
let preview = null;
let tileEdits = new Map();
let terrainTimer = null;
let displayedTileChanges = new Map();
let replayView = null;
let avoidanceView = null;
let brush = 'wall';
let run = null;
let frame = 0;
let timer = null;
let rtsPlayback = null;
let network = null;
let networkConnecting = false;
let rtsHistory = false;
const rtsHistoryLimit = 600;
let hover = null;
let lastPaint = null;
let drag = null;
let marquee = null;
let panMode = false;
let marks;
let markRevisions;
const emptyMarks = new Uint8Array(0);
const emptyPath = [];
const emptyPerformance = [];
let drawFrame = null;
const sequencer = makeSequencer($, tick => {
  if (!run?.frames?.length || working) return;
  pause();
  let low = 0, high = lastFrame();
  while (low < high) {
    const mid = (low + high) >>> 1;
    if (run.frames[mid].tick < tick) low = mid + 1;
    else high = mid;
  }
  if (low && tick - run.frames[low - 1].tick < run.frames[low].tick - tick) low--;
  frame = low;
  rtsHistory = frame < lastFrame();
  update();
});
let markedUntil = 0;
let counters;
let generation = 0;
let working = false;
let rtsActionInFlight = null;
const queuedRtsMoves = [];
let failure = '';
let rtsWarmup = null;
let rtsWarmupTimer = null;
const defaultSettings = { sector: 32, portals: 0, wide: 6, stride: 8, representative: 0, crossing: 0,
  trace: 25000, budget: 0, show: true };
const localRefiners = ['theta', 'jps-plus', 'lpa', 'dstar-lite', 'cpd', 'ch', 'subgoal', 'anya', 'polyanya'];
const preferences = Object.fromEntries(navigationStructures.map(([id]) => [id, { ...defaultSettings }]));
const parameterInputs = {
  'sector-size': 'sector', 'portal-policy': 'portals', 'portal-wide': 'wide', 'portal-stride': 'stride',
  'region-representative': 'representative', 'region-crossing': 'crossing',
  'search-budget': 'budget', 'trace-limit': 'trace', 'show-sectors': 'show',
};

function selectedSpace() { return mode === 'rts' ? rtsSpace : mode === '2d' ? gridSpace : 'auto'; }
function effectiveSpace() {
  const space = selectedSpace();
  return space === 'auto' && mode === 'rts' && localRefiners.includes(algorithm) ? 'hpa' : space;
}
function hierarchical() { return effectiveSpace() !== 'auto'; }
function intervalSearch() { return algorithm === 'anya' || algorithm === 'polyanya'; }
function usesPreprocessing() { return hierarchical() || intervalSearch() || ['jps-plus', 'cpd', 'ch', 'subgoal'].includes(algorithm); }
function settings() {
  return hierarchical() ? preferences[effectiveSpace()] : defaultSettings;
}

function refreshParameters(populate = true) {
  const visible = mode !== '3d' && hierarchical();
  $('grid-sector-toggle').hidden = mode === 'rts';
  $('rts-navigation-toggle').hidden = mode !== 'rts' || !visible;
  $('hierarchy-settings').hidden = !visible || Boolean(avoidanceView);
  if (!visible) return;
  const options = settings();
  const hpa = effectiveSpace() !== 'mma';
  $('portal-settings').hidden = !hpa;
  $('threshold-settings').hidden = !hpa || options.portals !== 0;
  $('stride-settings').hidden = !hpa || options.portals !== 2;
  $('representative-settings').hidden = hpa;
  $('crossing-settings').hidden = hpa;
  const name = navigationStructures.find(([id]) => id === effectiveSpace())[1];
  $('settings-summary').textContent = name + ' · ' + options.sector + ' × ' + options.sector;
  if (!populate) return;
  for (const [id, key] of Object.entries(parameterInputs)) {
    const input = $(id);
    if (input.type === 'checkbox') input.checked = options[key];
    else input.value = options[key];
  }
}

function buttons(container, options, active, select) {
  container.replaceChildren(...options.map(([id, label, detail]) => {
    const button = document.createElement('button');
    button.textContent = label;
    if (detail) {
      const small = document.createElement('small');
      small.textContent = detail;
      button.append(small);
    }
    button.setAttribute('aria-pressed', String(id === active));
    button.onclick = () => select(id);
    return button;
  }));
}

function makeSideTabs(sidebar, initial) {
  const tabs = [...document.querySelectorAll('.' + sidebar + ' [role="tab"]')];
  let selected = $(initial);
  function activate(tab) {
    selected = tab;
    for (const item of tabs) {
      const active = item === selected;
      item.setAttribute('aria-selected', String(active));
      item.tabIndex = active ? 0 : -1;
      $(item.getAttribute('aria-controls')).hidden = !active;
    }
    draw();
  }
  for (const tab of tabs) {
    tab.onclick = () => activate(tab);
    tab.onkeydown = event => {
      const visible = tabs.filter(item => !item.hidden);
      const index = visible.indexOf(tab);
      const offsets = { ArrowLeft: -1, ArrowRight: 1, ArrowUp: -1, ArrowDown: 1 };
      const next = event.key === 'Home' ? visible[0] : event.key === 'End' ? visible.at(-1) :
        visible[(index + offsets[event.key] + visible.length) % visible.length];
      if (!next) return;
      event.preventDefault();
      activate(next);
      next.focus();
    };
  }
  return () => activate(selected.hidden ? tabs.find(tab => !tab.hidden) : selected);
}

const refreshSettingsTab = makeSideTabs('sidebar.controls', 'tab-terrain');
const refreshReadoutTab = makeSideTabs('sidebar.readout', 'tab-overview');
const narrowWorkspace = matchMedia('(max-width: 900px)');
const updatePerformanceLayout = () => { $('unit-performance').open = !narrowWorkspace.matches; };
updatePerformanceLayout();
narrowWorkspace.addEventListener('change', updatePerformanceLayout);

function refreshControls() {
  const rts = mode === 'rts';
  const manual = rts && $('unit-type').value === 'manual';
  const { grid, example } = avoidanceView ?? terrain;
  document.querySelectorAll('[data-mode]').forEach(button =>
    button.setAttribute('aria-pressed', String(button.dataset.mode === mode)));
  $('map-name').textContent = avoidanceView ? '空地图 · ' + movementRules[avoidanceView.rule] :
    example ? mapNames[mode] : '自定义地图';
  $('dimensions').textContent = [grid.width, grid.height, ...(grid.depth > 1 ? [grid.depth] : [])].join(' × ');
  $('layer-tools').hidden = grid.depth === 1;
  $('rts-tools').hidden = !rts;
  $('unit-orders').hidden = !rts;
  if (rts) refreshControlGroups();
  $('rts-avoidance-tools').hidden = !rts;
  $('sync-tools').hidden = !rts;
  $('avoidance-rule-label').hidden = !rts || !hierarchical() || Number($('movement-rule').value) >= 2;
  $('placement-settings').hidden = !rts || (!manual && brush !== 'place');
  $('select-unit').setAttribute('aria-pressed', String(brush === 'select'));
  $('place-unit').setAttribute('aria-pressed', String(brush === 'place'));
  $('remove-unit').setAttribute('aria-pressed', String(brush === 'remove-unit'));
  $('zoom-tools').hidden = mode === '3d';
  $('map-size').hidden = mode !== '2d';
  $('rts-size').hidden = !rts;
  $('random-map').hidden = mode === '3d';
  $('minimap-section').hidden = mode === '3d';
  miniCanvas.title = rts ? '左键定位视口 · 右键让所选单位移动' : '左键定位视口';
  miniCanvas.setAttribute('aria-label', '小地图，' + miniCanvas.title);
  $('terrain-inspection').hidden = !rts;
  $('collision-side').value = collisionSide();
  refreshParameters();
  if (grid.depth > 1) {
    $('layers').replaceChildren(...Array.from({ length: grid.depth }, (_, z) => new Option('Z = ' + z, z, false, z === layer)));
  }
  const available = mode === '3d' ? algorithms.slice(0, 4).filter(([id]) => id !== 'jps') : algorithms;
  const hasStructures = mode !== '3d';
  $('navigation-structures').hidden = !hasStructures;
  const hint = $('space-hint');
  hint.hidden = selectedSpace() !== 'auto';
  hint.textContent = rts ? (hierarchical() ? '当前算法通过 HPA* 建立粗路径。' : '在原始网格上寻路。') :
    '使用所选算法自带的网格或索引。';
  $('mapf-settings').hidden = mode !== '2d';
  $('close-avoidance-demo').hidden = !avoidanceView;
  for (const id of ['terrain-tools', 'collision-tools', 'map-tools']) $(id).hidden = Boolean(avoidanceView);
  for (const id of ['tab-map-settings', 'tab-terrain', 'tab-units']) $(id).hidden = Boolean(avoidanceView);
  $('tab-units').textContent = rts ? '单位操作' : '碰撞体积';
  $('tab-structure').hidden = !hasStructures;
  $('tab-avoidance').hidden = mode === '3d';
  $('tab-overview').hidden = mode === '3d';
  $('tab-sync').hidden = !rts;
  refreshSettingsTab();
  refreshReadoutTab();
  const selectAlgorithm = id => {
    algorithm = id;
    if (mode === '2d') gridAlgorithm = id;
    if (rts) rtsAlgorithm = id;
    invalidate();
    refreshControls();
  };
  buttons($('route-algorithms'), available, algorithm, selectAlgorithm);
  buttons($('space-algorithms'), hasStructures ? navigationStructures : [], selectedSpace(), id => {
    if (rts) rtsSpace = id;
    else gridSpace = id;
    invalidate();
    refreshControls();
  });
  buttons($('brushes'), rts ? (manual || network ? manualBrushes : rtsBrushes) : baseBrushes, brush, id => {
    brush = id;
    refreshControls();
    draw();
  });
  $('brush-hint').textContent = brush === 'select' ?
    '从空地拖框多选。拖拽直接摆放，右键寻路。单机可按住 Alt 拖拽复制。' :
    brush === 'place' ? '左键放到绿色预览位置。按 Esc 或点击「选择单位」退出摆放。' :
    brush === 'remove-unit' ? '左键点击单位占地以移除。' :
    brush === 'building' ? '点击切换 2 × 2 建筑，可在编组行进时操作。' :
    brush === 'block-all' ? '实体墙同时阻挡地面和飞行单位。' :
    brush === 'ramp' ? '将高地边缘涂为坡道，连接相差一级的地面。' :
    brush === 'start' || brush === 'goal' ? '点击一个格子放置标记。' :
    mode === '2d' ? '滚轮缩放，按住 Shift 拖动平移。点击小地图定位。' : '在画布上点击或拖动编辑。';
  const entries = avoidanceView ? [['地面单位', colors.start], ['移动目标', colors.start + '65'],
    ...(avoidanceView.rule === 1 ? [['被推挤单位', '#ffa66a']] : [])] :
    rts ? [['地面单位', colors.start], ['飞行单位', colors.air], ['集结命令点', colors.goal],
    ['地面阻挡', colors.wall], ['建筑（地面阻挡）', colors.building], ['禁飞区', colors.noFly],
    ['实体墙（地面和飞行）', colors.blockedBoth], ['高地', colors.cliff], ['坡道', colors.ramp]] :
    [['障碍', colors.wall], ['起点', colors.start], ['目标', colors.goal]];
  if (!rts && !avoidanceView) {
    if (hierarchical()) entries.push(['已扩展抽象节点', colors.abstract], ['已细化路径格', colors.refine]);
    else entries.push(['待探索', colors.discover], ['已扩展', colors.expand]);
    entries.push(['最终路径', colors.path]);
    if (algorithm === 'jps') entries.push(['扫描格', colors.scan], ['跳点', colors.jump]);
  }
  if (rts && hierarchical() && $('show-rts-navigation').checked) {
    entries.push(['分区边界', '#91b0bb']);
    if (effectiveSpace() === 'mma') entries.push(['连通区代表点', colors.abstract], ['跨区口', colors.portal]);
    else entries.push(['门户点', colors.portal]);
  }
  $('legend').replaceChildren(...entries.map(([label, color]) => {
    const li = document.createElement('li');
    const chip = document.createElement('span');
    chip.className = 'swatch';
    chip.style.backgroundColor = color;
    li.append(chip, label);
    return li;
  }));
}

function pause() {
  clearInterval(timer);
  timer = null;
  rtsPlayback = null;
}

function setRosterBrush(next) {
  brush = next;
  panMode = false;
  $('pan-map').setAttribute('aria-pressed', 'false');
  canvas.dataset.pan = 'false';
  refreshControls();
  draw();
}

function resetMarks() {
  const replay = Boolean(run?.events?.length);
  marks = replay ? new Uint8Array(terrain.grid.size) : emptyMarks;
  markRevisions = replay && mode === '2d' ? new Uint32Array(terrain.grid.paintRevisions.length) : null;
  counters = { expanded: 0, scanned: 0, jumps: 0, abstract: 0, refined: 0 };
  markedUntil = 0;
}

function invalidate() {
  if (network) endNetwork('已离开联机房间');
  pause();
  closeNativeRts(run?.session);
  generation++;
  rtsActionInFlight = null;
  queuedRtsMoves.length = 0;
  working = false;
  failure = '';
  if (avoidanceView) hover = null;
  avoidanceView = null;
  run = null;
  preview = null;
  clearTimeout(terrainTimer);
  tileEdits.clear();
  displayedTileChanges.clear();
  frame = 0;
  rtsHistory = false;
  resetMarks();
  update();
  scheduleRtsWarmup();
}

function scheduleRtsWarmup() {
  clearTimeout(rtsWarmupTimer);
  if (mode === 'rts' && !network) {
    rtsWarmupTimer = setTimeout(() => void warmRts(), 150);
  }
}

function warmRts() {
  clearTimeout(rtsWarmupTimer);
  if (run?.session) return Promise.resolve(true);
  const requestId = generation;
  if (rtsWarmup?.generation === requestId) return rtsWarmup.promise;
  const previous = rtsWarmup?.promise;
  const warmup = { generation: requestId };
  rtsWarmup = warmup;
  warmup.promise = (async () => {
    await previous;
    if (mode !== 'rts' || requestId !== generation || network) return false;
    const scenario = preview ?? makeScenario();
    if (!scenario.units.length) return false;
    const { id, packet } = await startNativeRts(scenario);
    if (requestId !== generation || network || run?.session) {
      closeNativeRts(id);
      return false;
    }
    failure = '';
    run = { ...packet, scenario, session: id };
    frame = 0;
    rtsHistory = false;
    resetMarks();
    return true;
  })().catch(error => {
    if (requestId === generation) failure = error.message;
    return false;
  }).finally(() => {
    if (rtsWarmup === warmup) rtsWarmup = null;
    if (requestId === generation) update();
  });
  update();
  return warmup.promise;
}

function switchWorld(next, replace) {
  mode = next;
  if (replace !== undefined || !worlds.has(mode)) {
    const example = replace ?? true;
    worlds.set(mode, { ...makeTerrain(mode, example), example, view: {} });
  }
  terrain = worlds.get(mode);
  if (mode !== '3d' && (terrain.grid.width < minMapSide || terrain.grid.height < minMapSide)) {
    terrain = { ...terrain, ...resizeTerrain(terrain, Math.max(minMapSide, terrain.grid.width),
      Math.max(minMapSide, terrain.grid.height)), example: terrain.example };
    worlds.set(mode, terrain);
  }
  layer = 0;
  brush = mode === 'rts' ? 'select' : 'wall';
  selected.clear();
  savingControlGroup = false;
  hover = null;
  drag = null;
  clearMarquee();
  lastPaint = null;
  canvas.dataset.pan = String(mode !== '3d' && panMode);
  canvas.dataset.dragging = 'false';
  algorithm = mode === '2d' ? gridAlgorithm : mode === 'rts' ? rtsAlgorithm : 'astar';
  $('map-width').value = terrain.grid.width;
  $('map-height').value = terrain.grid.height;
  $('rts-width').value = terrain.grid.width;
  $('rts-height').value = terrain.grid.height;
  invalidate();
  refreshControls();
}

function paintMarks() {
  if (frame < markedUntil) resetMarks();
  while (markedUntil < frame) {
    const { type, id } = run.events[markedUntil++];
    const previous = marks[id];
    if (type === 'discover' && marks[id] < 2) marks[id] = 1;
    if (type === 'expand') {
      if (marks[id] !== 4) marks[id] = 3;
      counters.expanded++;
    }
    if (type === 'scan') {
      if (marks[id] < 3) marks[id] = 2;
      counters.scanned++;
    }
    if (type === 'jump') {
      marks[id] = 4;
      counters.jumps++;
    }
    if (type === 'abstract_discover' && marks[id] === 0) marks[id] = 1;
    if (type === 'abstract_expand') {
      marks[id] = 5;
      counters.abstract++;
    }
    if (type === 'refine') {
      marks[id] = 6;
      counters.refined++;
    }
    if (markRevisions && marks[id] !== previous) {
      markRevisions[terrain.grid.paintTile(id % terrain.grid.width, Math.floor(id / terrain.grid.width))]++;
    }
  }
}

function reached(unit) {
  return unit.goal && unit.position.x === unit.goal.x && unit.position.y === unit.goal.y;
}

function update() {
  if (!working && !rtsActionInFlight && queuedRtsMoves.length) queueMicrotask(drainRtsMoves);
  updateNavigationMemory(run?.memory);
  const count = lastFrame();
  const done = run && frame === count && !run.active;
  const squad = currentSquad();
  const ordered = squad?.units.filter(unit => unit.target) ?? [];
  updateUnitControls(squad);
  if (run?.events) paintMarks();
  let status = '等待运行';
  if (rtsWarmup?.generation === generation) status = '正在准备地图碰撞与寻路索引…';
  else if (working) status = queuedRtsMoves.length ? '原生库计算中 · 新移动指令已排队' : '原生库计算中';
  else if (rtsPlayback && run?.slowStep && frame === count) status = '正在等待原生模拟帧…';
  else if (failure) status = failure;
  else if (done && avoidanceView) status = run.result.found ? '全部受令单位到达' :
    run.result.stalled ? '持续无位移 · 仍有单位未到达' : '已达演示帧上限 · 仍有单位未到达';
  else if (done && run.result) status = run.result.budgetExhausted ? '已达到扩展预算' :
    run.result.found ? '已找到路径' : '目标不可达';
  else if (done && squad && run.scenario?.moves.length) {
    if (ordered.length && ordered.every(reached)) {
      status = '已到达编组位';
    } else status = network?.started ? '编组持续无位移 · 仍有单位未到达' : '模拟已因持续无位移停止 · 仍有单位未到达';
  } else if (run && !done) status = rtsPlayback && run.active ? '实时模拟中' :
    timer || rtsPlayback ? '正在回放' : '已暂停';
  else if (mode === 'rts') status = squad?.units.length ? '左键框选，右键移动' :
    $('unit-type').value === 'manual' ? '请选择「添加单位」后点击地图' : '编组起点空间不足';
  const statusNode = $('status');
  if (statusNode.textContent !== status) {
    statusNode.textContent = status;
    statusNode.title = status;
  }
  const result = done && run.result;
  const stats = result?.stats ?? counters;
  const notes = [];
  if (ordered.some(unit => unit.goal && unit.targetRedirected)) notes.push('点击处不可达，已在可达一侧分配集结位。');
  if (result?.traceTruncated) notes.push('回放已达到记录上限，统计为完整计算结果。');
  if (result?.pathTruncated) notes.push('路径过长，地图只显示前段。');
  if (result?.fieldOmitted) notes.push('大图只显示流场生成的路径。');
  if (result && algorithm === 'jps' && !result.scanTrace && terrain.grid.size > 1024 * 1024) notes.push('大图 JPS 回放跳点和扩展事件。');
  $('result-note').hidden = notes.length === 0;
  $('result-note').textContent = notes.join(' ');
  const occupied = squad?.units.filter(unit => selected.has(unit.id)) ?? [];
  const rows = mode === 'rts' ? [
    ['模拟帧', squad?.tick ?? '—'], ['单位数量', squad?.units.length ?? '—'],
    ['已选择', selected.size], ['到达编组位', ordered.filter(reached).length + ' / ' + ordered.length],
    ...occupied.map(unit => ['单位 ' + unit.id + (unit.layer === 'air' ? '（飞行）' : '（地面）'), '', unit.id]),
  ] : avoidanceView ? [
    ['回放帧', frame],
    ['到达编组位', run ? run.frames[frame].units.filter(unit => unit.target && reached(unit)).length +
      ' / ' + run.result.ordered : '—'],
    ['被推挤次数（全程）', run?.result.pushes ?? '—'],
    ['模拟总耗时', run ? run.result.queryMs.toFixed(2) + ' ms' : '—'],
  ] : [
    ...(hierarchical() ? [['抽象扩展', stats.abstract], ['细化路径格', stats.refined]] : [['已扩展', stats.expanded]]),
    ...(algorithm === 'jps' ? [['已扫描', stats.scanned], ['跳点事件', stats.jumps]] : []),
    [!hierarchical() && (intervalSearch() || algorithm === 'theta') ? '路径线段数' : '路径步数', result?.found ? result.steps : '—'],
    intervalSearch() && !hierarchical() ? ['路径长度（格）', result?.length?.toFixed(3) ?? '—'] : ['整数代价', result?.cost ?? '—'],
    ...(result && hierarchical() ? [['抽象节点', result.nodes], ['有向边', result.edges]] : []),
    ...(result && intervalSearch() && !hierarchical() ? [['通行区域', result.nodes]] : []),
    ...(result && usesPreprocessing() ? [['预计算', result.buildMs.toFixed(2) + ' ms']] : []),
    ...(result ? [['查询', result.queryMs.toFixed(2) + ' ms']] : []),
  ];
  const statsList = $('stats');
  for (let i = 0; i < rows.length; i++) {
    const [label, value, footprint] = rows[i];
    let row = statsList.children[i];
    if (!row) {
      row = document.createElement('div');
      const number = document.createElement('dd');
      number.className = 'mono';
      row.append(document.createElement('dt'), number);
      statsList.append(row);
    }
    if (row.firstChild.textContent !== label) row.firstChild.textContent = label;
    if (!footprint && row.lastChild.textContent !== String(value)) row.lastChild.textContent = value;
    row.classList.toggle('unit-footprint-count', Boolean(footprint));
    row.lastChild.id = footprint ? 'unit-occupancy-' + footprint : '';
  }
  while (statsList.children.length > rows.length) statsList.lastChild.remove();
  const runLabel = timer || rtsPlayback ? 'Ⅱ 暂停' : run && !done ? '▶ 继续' :
    avoidanceView ? '▶ 回放避让' : mode === 'rts' ? '▶ 回放移动' : '▶ 运行寻路';
  if ($('run').textContent !== runLabel) $('run').textContent = runLabel;
  $('run').disabled = working || ((mode === 'rts' || avoidanceView) && !count && !run?.active);
  $('timeline').max = count;
  $('timeline').value = frame;
  $('timeline').disabled = working || count === 0;
  $('progress').value = frame + ' / ' + count;
  $('next').disabled = working || Boolean(done) || ((mode === 'rts' || avoidanceView) && !count && !run?.active);
  $('reset').disabled = working || !frame;
  draw();
}

function updateUnitControls(squad) {
  const rts = mode === 'rts';
  $('footprint-unit-label').hidden = !rts;
  $('show-footprint-label').hidden = !rts;
  $('show-motion-lines-label').hidden = !rts;
  $('unit-performance').hidden = !rts;
  $('collision-side').disabled = rts && working;
  $('footprint-unit').disabled = rts && working;
  $('movement-rule').disabled = rts && (working || Boolean(network && !network.host));
  $('avoidance-rule').disabled = $('movement-rule').disabled;
  if (!rts) return;
  const field = $('footprint-unit');
  const units = squad?.units ?? [];
  const speed = $('unit-move-speed');
  let commonSpeed;
  for (const id of selected) {
    const unit = units[id - 1];
    if (!unit || (network?.started && !ownsNetworkUnit(network, id))) continue;
    const value = unit.moveSpeed ?? 1;
    commonSpeed = commonSpeed === undefined || commonSpeed === value ? value : '';
  }
  speed.value = commonSpeed ?? '';
  speed.disabled = working || commonSpeed === undefined || Boolean(network && !network.started);
  if (field.options.length !== units.length + 1) {
    const old = field.value;
    field.replaceChildren(new Option('新编组默认值', '0'), ...units.map(unit => new Option('单位 ' + unit.id, unit.id)));
    if (units.some(unit => String(unit.id) === old)) field.value = old;
  }
  const actual = units.find(unit => String(unit.id) === field.value);
  $('collision-side').value = actual?.side ?? collisionSide();
  sequencer.setData(run?.performance ?? emptyPerformance, run?.frames?.at(-1)?.tick ?? 0,
    run?.frames?.[0]?.tick ?? 0, run?.session);
  sequencer.seek(squad?.tick ?? 0);
}

function draw() {
  if (drawFrame !== null) return;
  drawFrame = requestAnimationFrame(now => {
    drawFrame = null;
    if (rtsPlayback) {
      if ((!network || lobbyPractice()) && run.active && !run.pending && lastFrame() - frame < 2 && !working) void liveStep(run);
      const elapsed = Math.max(0, Math.min(.1, (now - rtsPlayback.lastTime) / 1000));
      rtsPlayback.lastTime = now;
      rtsPlayback.cursor = Math.min(lastFrame(), rtsPlayback.cursor + elapsed * rtsPlayback.rate);
      if (Math.floor(rtsPlayback.cursor) > frame) advance(Math.floor(rtsPlayback.cursor) - frame);
    }
    paintView();
    if (rtsPlayback) draw();
  });
}

function positionEndpoint(marker, point, preferBelow) {
  const position = point && renderer.screenCenter(point);
  if (!position) {
    marker.hidden = true;
    return;
  }
  const [x, y] = position;
  const width = canvas.clientWidth, height = canvas.clientHeight;
  marker.hidden = x < 0 || x >= width || y < 0 || y >= height;
  if (marker.hidden) return;
  marker.style.transform = 'translate(' + x + 'px,' + y + 'px)';
  marker.style.setProperty('--label-shift', Math.min(width - 22, Math.max(22, x)) - x + 'px');
  marker.dataset.labelBelow = String(y < 30 || (preferBelow && y <= height - 30));
}

function paintView() {
  if ($('map-view').hidden) return;
  const result = run?.result;
  const tick = rtsTick();
  if (run?.scenario && (replayView?.run !== run || replayView.tick !== tick)) {
    syncTerrainAt(tick);
    const buildingBase = run.scenario.buildings;
    const buildingEdit = run.scenario.edits.findLast(edit => edit.tick <= tick);
    const sameBuildings = replayView?.run === run && replayView.buildingBase === buildingBase &&
      replayView.buildingEdit === buildingEdit;
    replayView = { run, tick, buildingBase, buildingEdit,
      buildings: sameBuildings ? replayView.buildings : buildingsAt(run.scenario, tick),
      goal: run.scenario.moves.findLast(move => move.tick <= tick)?.target };
  } else if (!run?.scenario) {
    replayView = null;
  }
  const display = avoidanceView ?? terrain;
  const buildings = replayView?.buildings ?? display.buildings;
  const squad = currentSquad();
  const showNavigation = mode === 'rts' && hierarchical() && $('show-rts-navigation').checked;
  const profile = showNavigation && (squad.units.find(unit => selected.has(unit.id)) ?? squad.units[0]);
  const profileHint = $('rts-navigation-profile');
  profileHint.hidden = !showNavigation;
  if (showNavigation) {
    const label = profile ? '当前显示' + (profile.layer === 'air' ? '飞行' : '地面') +
      '单位 ' + profile.id + '（' + profile.side + ' × ' + profile.side + '）。选择单位可切换。' : '放置单位后显示对应的通行点。';
    if (profileHint.textContent !== label) profileHint.textContent = label;
  }
  const visibleSquad = visualSquad(avoidanceView ? run?.frames?.[frame] : squad);
  const goal = replayView?.goal ?? display.goal;
  const endpointsOverlay = mode === '2d' && !avoidanceView;
  let placement;
  if (mode === 'rts' && brush === 'place' && hover) {
    const unit = unitToPlace(hover);
    placement = { ...unit, valid: canPlaceUnit(terrain.grid, terrain.rts, buildings, unit, squad.units) };
  }
  for (const unit of visibleSquad?.units ?? []) {
    if (!selected.has(unit.id)) continue;
    const bounds = footprintBounds(unit.visualPosition ?? unit.position, unit.side);
    const { width, height } = coveredCells(bounds);
    const readout = $('unit-occupancy-' + unit.id);
    const value = unit.side + ' × ' + unit.side + ' · ' + (width * height) + ' 格';
    if (readout && readout.textContent !== value) readout.textContent = value;
  }
  renderer.draw({
    ...display, goal, buildings, layer, hover, marks, markRevisions, selected, side: collisionSide(),
    showFootprint: Boolean(avoidanceView) || $('show-footprint').checked,
    showMotionLines: Boolean(avoidanceView) || $('show-motion-lines').checked,
    view: mode !== '3d' ? display.view : null,
    sectorSize: !avoidanceView && hierarchical() && (mode === 'rts' ? showNavigation : settings().show) ? settings().sector : 0,
    navigation: profile ? (squad.navigation ?? run?.navigation)?.[profile.layer + profile.side] : null,
    mma: effectiveSpace() === 'mma',
    flow: result?.field?.next,
    path: result?.path && frame === run.events?.length ? result.path : emptyPath,
    squad: visibleSquad, placement, endpointsOverlay,
    fitOverview: endpointsOverlay && display.grid.width === minMapSide && display.grid.height === minMapSide,
    networkOwners: network?.started ? { players: network.players, local: network.id } : null,
  });
  positionEndpoint(startMarker, endpointsOverlay ? display.start : null, false);
  positionEndpoint(goalMarker, endpointsOverlay ? goal : null, true);
  if (mode !== '3d') minimap.draw(display.grid, renderer.bounds(), display.start, goal, visibleSquad, display.rts, buildings);
  const coordinates = hover ? ['X ' + hover.x, 'Y ' + hover.y, ...(mode === '3d' ? ['Z ' + hover.z] : [])].join('  ') : '—';
  if ($('coordinates').textContent !== coordinates) $('coordinates').textContent = coordinates;
  if (terrain.rts) {
    const info = $('terrain-inspection');
    const description = describeTerrain(hover, buildings);
    if (info.textContent !== description) info.textContent = description;
  }
}

function describeTerrain(point, buildings) {
  if (!point) return '悬停格子查看通行限制';
  const tile = terrain.rts.tile(point);
  const building = buildingOccupies(terrain.grid, buildings, point);
  const ground = tile.ground || building;
  if (ground && tile.air) return '该格阻挡地面和飞行单位';
  if (building) return '建筑占地 · 飞行单位可通过';
  if (ground) return '地面阻挡 · 飞行单位可通过';
  if (tile.air) return '禁飞区 · 阻挡飞行单位';
  if (tile.ramp) return '坡道 · 地面单位可上下高地';
  if (tile.height) return '高地 · 地面单位经坡道上下';
  return '平地 · 地面和飞行单位可通过';
}

function buildingsAt(scenario, tick) {
  const buildings = new Set(scenario.buildings);
  for (const edit of scenario.edits) {
    if (edit.tick > tick) break;
    if (edit.enabled) buildings.add(edit.id);
    else buildings.delete(edit.id);
  }
  return buildings;
}

function collisionSide() { return footprints[mode] ?? 1; }

function rtsTick() { return run?.frames?.[frame]?.tick ?? 0; }

function makeScenario() {
  const type = $('unit-type').value;
  const { start, grid, rts, buildings } = terrain;
  const side = collisionSide();
  const layers = type === 'manual' ? [] : type === 'heavy' ? ['ground', 'ground'] : type === 'air' ? ['air', 'air', 'air'] :
    ['ground', 'ground', 'ground', ...(type === 'mixed' ? ['air', 'air'] : [])];
  const taken = new Set();
  const buildingsOccupied = new Set();
  for (const id of buildings) {
    const { x, y } = grid.point(id);
    for (const dx of [0, 1]) for (const dy of [0, 1]) buildingsOccupied.add(grid.id({ x: x + dx, y: y + dy }));
  }
  function* candidates() {
    for (let distance = 0; distance <= 48; distance++) {
      for (let dy = -distance; dy <= distance; dy++) {
        const dx = distance - Math.abs(dy);
        yield { x: start.x - dx, y: start.y + dy, z: 0 };
        if (dx) yield { x: start.x + dx, y: start.y + dy, z: 0 };
      }
    }
  }
  const units = type === 'manual' ? [...(terrain.manualUnits ?? [])] : [];
  for (const layer of layers) {
    for (const position of candidates()) {
      if (grid.id(position) < 0) continue;
      const cells = rts.footprintCells(position, side);
      if (cells.some(id => id < 0 || taken.has(id) || rts.blocked(id, layer) ||
          (layer === 'ground' && buildingsOccupied.has(id)))) continue;
      for (const id of cells) taken.add(id);
      units.push({ id: units.length + 1, position, layer, side });
      break;
    }
  }
  return { ...terrain, rts: { flags: rts.flags.slice() }, buildings: [...buildings],
    units: units.map(unit => ({ ...unit, moveSpeed: terrain.moveSpeeds?.get(unit.id) ?? unit.moveSpeed ?? 1 })),
    edits: [], moves: [], changes: [], algorithm, space: rtsSpace, movement: Number($('movement-rule').value),
    avoidance: Number($('avoidance-rule').value), settings: { ...settings() } };
}

function currentSquad() {
  if (mode !== 'rts') return null;
  if (run?.frames?.[frame]) return run.frames[frame];
  preview ??= makeScenario();
  return { tick: 0, units: preview.units.map(unit => ({ ...unit, path: [], goal: null })) };
}

function visualSquad(squad = currentSquad()) {
  if (!rtsPlayback || !squad) return squad;
  const next = run?.frames?.[frame + 1];
  const progress = rtsPlayback.cursor - frame;
  if (progress <= 0 || next?.tick !== squad.tick + 1) return squad;
  const relocated = next.relocated && new Set(next.relocated);
  const time = progress * 12;
  const motion = next.substeps ?? emptyPath;
  let segment = 0;
  while (segment < motion.length && motion[segment][0] <= time) segment++;
  const before = motion[segment - 1], after = motion[segment];
  const startTime = before?.[0] ?? 0, endTime = after?.[0] ?? 12;
  const fraction = (time - startTime) / (endTime - startTime);
  return { ...squad, units: squad.units.map((unit, index) => {
    if (relocated?.has(unit.id)) return unit;
    const p = unit.position, { position: to, path, goal, side, pushedBy } = next.units[index];
    const a = before?.[1][index], b = after?.[1][index];
    const x = a?.[0] ?? p.x, y = a?.[1] ?? p.y;
    const nextX = b?.[0] ?? to.x, nextY = b?.[1] ?? to.y;
    let visiblePath = path;
    if (motion.length) {
      const remaining = [];
      let previousX = x, previousY = y;
      for (let i = segment; i <= motion.length; ++i) {
        const point = motion[i]?.[1][index];
        const wx = point?.[0] ?? to.x, wy = point?.[1] ?? to.y;
        if (previousX !== wx || previousY !== wy) {
          remaining.push({ x: wx, y: wy, z: 0 });
          previousX = wx;
          previousY = wy;
        }
      }
      if (remaining.length) visiblePath = [...remaining, ...path];
    } else if (p.x !== to.x || p.y !== to.y) {
      visiblePath = [to, ...path];
    }
    return { ...unit, side, goal, pushedBy, path: visiblePath,
      visualPosition: { x: x + (nextX - x) * fraction, y: y + (nextY - y) * fraction } };
  }) };
}

async function loadRun(scenario, at = 0, bytes) {
  const requestId = ++generation;
  closeNativeRts(run?.session);
  if (scenario) run = null;
  working = true;
  failure = '';
  update();
  try {
    if (scenario) {
      const { id, packet } = await startNativeRts(scenario, bytes);
      if (requestId !== generation) {
        closeNativeRts(id);
        return false;
      }
      run = { ...packet, scenario, session: id };
      frame = 0;
      rtsHistory = false;
    } else {
      const result = await searchNative(terrain, algorithm, { ...settings(), side: collisionSide() }, selectedSpace());
      if (requestId !== generation) return false;
      run = result;
      frame = Math.min(at, lastFrame());
    }
    resetMarks();
    return true;
  } catch (error) {
    if (requestId === generation) failure = error.message;
    return false;
  } finally {
    if (requestId === generation) {
      working = false;
      update();
    }
  }
}

function readAgents(grid) {
  const lines = $('mapf-agents').value.trim().split(/\r?\n/);
  if (lines.length > 16 || lines.some(line => !/^\s*\d+(?:[ ,，]+\d+){4}\s*$/.test(line))) {
    throw Error('每行填写起点 X、Y，终点 X、Y 和碰撞边长，最多 16 行');
  }
  return lines.map(line => {
    const values = line.trim().split(/[ ,，]+/).map(Number);
    const [x, y, gx, gy, side] = values;
    if (grid.id({ x, y }) < 0 || grid.id({ x: gx, y: gy }) < 0 || side < 1 || side > 7) {
      throw Error('单位坐标必须在空地图内，碰撞边长为 1 到 7');
    }
    return values;
  });
}

async function runAvoidanceDemo() {
  invalidate();
  const requestId = generation;
  const rule = Number($('demo-movement-rule').value);
  const grid = new MapGrid(minMapSide, minMapSide, 1);
  try {
    const agents = readAgents(grid);
    if (agents.every(([x, y, gx, gy]) => x === gx && y === gy)) {
      throw Error('至少需要一个起点和终点不同的单位');
    }
    const [x, y] = agents[0];
    avoidanceView = { grid, rule, start: null, goal: null, buildings: new Set(), view: { x: x + .5, y: y + .5 } };
    hover = null;
    working = true;
    refreshControls();
    update();
    const packet = await simulateAvoidanceNative(grid, rule, agents, algorithm, settings(), gridSpace);
    if (requestId !== generation) return;
    run = packet;
    play();
  } catch (error) {
    if (requestId === generation) failure = error.message;
  } finally {
    if (requestId === generation) {
      working = false;
      refreshControls();
      update();
    }
  }
}

$('run-avoidance-demo').onclick = runAvoidanceDemo;
$('close-avoidance-demo').onclick = () => { invalidate(); refreshControls(); };

const memoryLabels = ['网格与位图', '地形与通行缓存', '动态占格', '分层索引', '搜索工作区', '流场'];
const byteFormat = bytes => bytes < 1024 ? bytes + ' B' :
  bytes < 1048576 ? (bytes / 1024).toFixed(1) + ' KiB' : (bytes / 1048576).toFixed(2) + ' MiB';

function updateNavigationMemory(rows) {
  const panel = $('navigation-memory');
  panel.hidden = !rows;
  $('memory-empty').hidden = !panel.hidden;
  if (!rows) return;
  const total = (mode === 'rts' ? '当前采样 ' : '最近查询快照 ') +
    byteFormat(rows.reduce((sum, row) => sum + row[0], 0));
  if ($('navigation-memory-total').textContent !== total) $('navigation-memory-total').textContent = total;
  if (!panel.querySelector('details').open) return;
  const list = $('navigation-memory-rows');
  rows.forEach(([bytes, peak, blocks, allocations], index) => {
    if (!list.children[index * 2]) {
      const term = document.createElement('dt');
      term.textContent = memoryLabels[index];
      list.append(term, document.createElement('dd'));
    }
    const item = list.children[index * 2 + 1];
    const value = byteFormat(bytes) + ' · 峰值 ' + byteFormat(peak) + ' · ' + blocks + ' 块 · 累计 ' + allocations + ' 次';
    if (item.textContent !== value) item.textContent = value;
  });
}

$('navigation-memory').querySelector('details').addEventListener('toggle', () => updateNavigationMemory(run?.memory));

function appendLivePacket(live, packet) {
  live.memory = packet.memory;
  for (const snapshot of packet.frames) {
    const previous = live.frames.at(-1);
    snapshot.navigation = packet.navigation ?? previous?.navigation ?? live.navigation;
    if (snapshot.tick === previous?.tick) {
      if (previous.relocated) snapshot.relocated = [...new Set([...previous.relocated, ...(snapshot.relocated ?? [])])];
      snapshot.substeps ??= previous.substeps;
      live.frames[live.frames.length - 1] = snapshot;
    } else live.frames.push(snapshot);
  }
  live.active = packet.active;
  const overflow = Math.max(0, live.frames.length - rtsHistoryLimit);
  if (overflow) {
    live.frames.splice(0, overflow);
    frame = Math.max(0, frame - overflow);
    if (rtsPlayback) rtsPlayback.cursor = Math.max(0, rtsPlayback.cursor - overflow);
    const first = live.frames[0].tick;
    const scenario = live.scenario;
    if (scenario.edits[0]?.tick < first) {
      scenario.buildings = [...buildingsAt(scenario, first - 1)];
      scenario.edits = scenario.edits.filter(edit => edit.tick >= first);
    }
    if (scenario.changes[0]?.tick < first) {
      for (const change of scenario.changes) {
        if (change.tick >= first) break;
        scenario.rts.flags[change.id] = change.value;
      }
      scenario.changes = scenario.changes.filter(change => change.tick >= first);
    }
    const lastMove = scenario.moves.findLastIndex(move => move.tick < first);
    if (lastMove > 0) scenario.moves.splice(0, lastMove);
  }
  if (!live.profiledUnits?.size) return;
  const first = live.frames[0].tick;
  const previousPerformance = new Map(live.performance.map(row => [row.id, row.samples]));
  live.performance = packet.performance.filter(group => live.profiledUnits.has(group.id)).map(group => {
    const samples = previousPerformance.get(group.id) ?? [];
    for (const sample of group.samples) {
      const previous = samples.at(-1);
      if (previous?.[0] !== sample[0]) {
        samples.push(sample);
        continue;
      }
      previous[1] += sample[1];
      previous[2] += sample[2];
      for (let i = 3; i < sample.length; i += 3) {
        let slot = 3;
        while (slot < previous.length && previous[slot] !== sample[i]) slot += 3;
        if (slot === previous.length) previous.push(...sample.slice(i, i + 3));
        else {
          previous[slot + 1] += sample[i + 1];
          previous[slot + 2] += sample[i + 2];
        }
      }
    }
    const expired = samples.findIndex(sample => sample[0] >= first);
    if (expired < 0) samples.length = 0;
    else if (expired) samples.splice(0, expired);
    return { ...group, samples };
  });
}

async function liveStep(live) {
  if (live.pending) return live.pending;
  const slowStep = setTimeout(() => {
    if (run !== live) return;
    live.slowStep = true;
    update();
  }, 250);
  live.pending = (async () => {
    try {
      const packet = await stepNativeRts(live.session, 1);
      if (run !== live) return false;
      appendLivePacket(live, packet);
      if (!live.active && frame === lastFrame() && !working) pause();
      return true;
    } catch (error) {
      if (run === live) {
        live.active = false;
        failure = error.message;
        pause();
      }
      return false;
    } finally {
      clearTimeout(slowStep);
      live.slowStep = false;
      live.pending = null;
      if (run === live) update();
    }
  })();
  return live.pending;
}

function scenarioAtPlayhead() {
  const tick = rtsTick();
  syncTerrainAt(tick);
  const buildings = buildingsAt(run.scenario, tick);
  return { ...run.scenario, rts: { flags: terrain.rts.flags.slice() }, buildings: [...buildings],
    units: currentSquad().units.map(rosterUnit),
    moves: [], edits: [], changes: [] };
}

async function issueRts(actions) {
  if (network && !(lobbyPractice() && actions.every(action => action.type === 0 || action.type === 7))) {
    queueNetworkActions(actions);
    return;
  }
  if (working || rtsActionInFlight) {
    const move = actions[0];
    if (actions.length === 1 && move?.ids) {
      const entry = { generation, network, move };
      const previous = queuedRtsMoves.at(-1);
      const lastMove = previous?.move;
      if (move.type === 0 && lastMove?.type === 0 && lastMove.ids.length === move.ids.length &&
          lastMove.ids.every((id, i) => id === move.ids[i])) queuedRtsMoves[queuedRtsMoves.length - 1] = entry;
      else queuedRtsMoves.push(entry);
      update();
    }
    return;
  }
  const request = {};
  rtsActionInFlight = request;
  try {
    await applyRtsActions(actions);
  } finally {
    if (rtsActionInFlight === request) {
      rtsActionInFlight = null;
      drainRtsMoves();
    }
  }
}

async function applyRtsActions(actions) {
  const newSession = !run?.session || (rtsHistory && frame < lastFrame());
  // The command is applied at the native frontier. Buffered frames already
  // describe the safe motion from the interpolated pose to that boundary.
  const preservePlayback = !newSession && Boolean(rtsPlayback) && [0, 4, 5, 8].includes(actions[0]?.type);
  if (!preservePlayback) pause();
  if (newSession) {
    if (!run?.session && !network) {
      const requestId = generation;
      working = true;
      const ready = await warmRts();
      if (requestId !== generation) return;
      working = false;
      if (!ready) { update(); return; }
    } else {
      const scenario = run?.session ? scenarioAtPlayhead() : preview ?? makeScenario();
      if (!scenario.units.length || !await loadRun(scenario)) return;
    }
  }
  const live = run;
  working = true;
  failure = '';
  update();
  try {
    if (live.pending && !await live.pending) return;
    if (run !== live) return;
    const placement = Boolean(actions[0]?.anchor);
    const packet = await stepNativeRts(live.session, placement ? 0 : 1, actions);
    if (run !== live) return;
    recordActions(live, packet, actions);
    if (!preservePlayback) frame = lastFrame();
    appendLivePacket(live, packet);
    rtsHistory = false;
    if (placement && !packet.rejected.length) {
      terrain.manualUnits = packet.frames[0].units.map(rosterUnit);
      terrain.moveSpeeds = undefined;
      $('unit-type').value = 'manual';
      if (packet.copies?.length) {
        selected.clear();
        for (const id of packet.copies) selected.add(id);
      }
      refreshControls();
      updateUnitSelection(packet.copies?.[0] ?? actions[0].anchor);
    }
    if (packet.rejected.length) failure = placement ?
      '无法放置整组：落点与地形或其他单位重叠，或超出地图。' : '部分修改会与现有单位或地形重叠，已跳过。';
  } catch (error) {
    if (run === live) failure = error.message;
  } finally {
    if (run === live) {
      working = false;
      if (!preservePlayback && (live.active || frame < lastFrame())) play();
      else {
        if (frame === lastFrame() && !live.active) pause();
        update();
      }
    }
  }
}

function drainRtsMoves() {
  if (working || rtsActionInFlight) return;
  while (queuedRtsMoves.length) {
    const entry = queuedRtsMoves.shift();
    if (entry.generation !== generation || entry.network !== network || mode !== 'rts') continue;
    void issueRts([entry.move]);
    return;
  }
}

function recordActions(live, packet, actions) {
  const tick = packet.frames[0].tick;
  const scenario = live.scenario;
  for (const [i, action] of actions.entries()) {
    if (packet.rejected.includes(i)) continue;
    if (action.type === 0) {
      scenario.moves.push({ tick, target: action.target });
      live.profiledUnits ??= new Set();
      for (const id of action.ids) live.profiledUnits.add(id);
    }
    else if (action.type === 1) scenario.edits.push({ tick, id: action.id, enabled: Boolean(action.value) });
    else if (action.type === 2) scenario.changes.push({ tick, id: action.id, value: action.value });
    else if (action.type === 4) scenario.movement = action.value;
    else if (action.type === 5) scenario.avoidance = action.value;
    else if (action.type === 8) {
      terrain.moveSpeeds ??= new Map();
      terrain.moveSpeeds.set(action.id, action.value);
    }
  }
  if (actions.length) {
    terrain.buildings = buildingsAt(scenario, Infinity);
    replayView = null;
  }
}

async function prepare() {
  if (mode !== 'rts') return loadRun(null);
  if (!network) return warmRts();
  const scenario = makeScenario();
  if (!scenario.units.length) return false;
  if (scenario.units.some(unit => terrain.grid.id(unit.position) < 0)) {
    failure = '编组起点空间不足';
    update();
    return false;
  }
  return loadRun(scenario);
}

function lastFrame() {
  return run?.events?.length ?? Math.max(0, (run?.frames?.length ?? 0) - 1);
}

function advance(amount) {
  frame = Math.min(frame + amount, lastFrame());
  if (frame === lastFrame()) {
    rtsHistory = false;
    if (!run?.active && !working && !network?.started) pause();
  }
  update();
}

function play() {
  const rate = Number($('speed').value);
  if ((mode === 'rts' || avoidanceView) && (frame < lastFrame() || run?.active || network?.started)) {
    const rates = { 30: 2, 150: 8, 600: 18, 2400: 36 };
    rtsPlayback = { lastTime: performance.now(), rate: network ? 10 : rates[rate], cursor: frame };
  } else if (mode !== 'rts' && !avoidanceView) {
    timer = setInterval(() => advance(rate / 30), 1000 / 30);
  }
  update();
}

async function editBuilding(id, p) {
  if (working) return;
  const scenario = run?.scenario;
  const tick = rtsTick();
  const visible = scenario ? buildingsAt(scenario, tick) : terrain.buildings;
  const enabled = !visible.has(id);
  if (enabled) {
    const touched = [id, ...[
      { x: p.x + 1, y: p.y }, { x: p.x, y: p.y + 1 }, { x: p.x + 1, y: p.y + 1 },
    ].map(cell => terrain.grid.id(cell))];
    const occupied = [...currentSquad().units, ...manualRoster()].filter(unit => unit.layer === 'ground')
      .flatMap(unit => terrain.rts.footprintCells(unit.position, unit.side));
    if (touched.some(cell => cell < 0 || occupied.includes(cell))) return;
  }
  if (!scenario) {
    terrain.buildings = new Set(terrain.buildings);
    if (enabled) terrain.buildings.add(id);
    else terrain.buildings.delete(id);
    invalidate();
    return;
  }
  await issueRts([{ type: 1, id, value: Number(enabled) }]);
}

async function moveSelected(target, selection = [...selected], anchor = null, duplicate = false) {
  if (!selection.length) return;
  if (duplicate && (network || networkConnecting)) {
    failure = '联机期间编组名单固定，Alt 拖拽复制可在单机使用。';
    update();
    return;
  }
  const startOnMove = network?.host && !network.started && !network.starting && network.players.length >= 2;
  const ids = selection.filter(id => !(network?.started || startOnMove) || ownsNetworkUnit(network, id)).sort((a, b) => a - b);
  if (!ids.length || (anchor && !ids.includes(anchor))) {
    $('sync-state').textContent = '请选择本机可控制的单位';
    return;
  }
  const actions = [{ type: duplicate ? 6 : anchor ? 7 : 0, target, ids, anchor }];
  if (startOnMove) {
    queueNetworkActions(actions);
    await beginNetwork(network);
    return;
  }
  if (network?.started && (!rtsPlayback || rtsHistory)) followNetwork();
  await issueRts(actions);
}

function lobbyPractice() {
  return network?.host && !network.started && !network.starting;
}

function ownsNetworkUnit(peer, id) {
  return peer.players[(id - 1) % peer.players.length] === peer.id;
}

function lockNetworkControls() {
  const locked = Boolean(network || networkConnecting);
  for (const id of ['algorithms', 'navigation-structures', 'map-size', 'rts-size', 'random-map', 'preset', 'clear',
    'unit-type', 'place-unit', 'remove-unit', 'hierarchy-settings']) $(id).inert = locked;
  $('sync-host').disabled = locked;
  $('sync-join').disabled = locked;
  for (const id of ['sync-port', 'sync-address', 'sync-code']) $(id).disabled = locked;
  $('sync-leave').hidden = !network;
  $('sync-start').hidden = !network?.host || network.started;
  $('sync-start').disabled = (network?.players.length ?? 0) < 2 || Boolean(network?.starting);
  $('sync-follow').hidden = !network?.started;
}

function renderNetworkStatus(peer) {
  $('sync-info').textContent = (peer.host ? '房主 · ' + (peer.addresses?.length ? peer.addresses.join(' / ') : '本机 IPv4') :
    '客户端 ' + peer.id + ' · ' + peer.ip) + ' : ' + peer.port + '\n房间码 ' + peer.code +
    ' · ' + peer.players.length + ' 名玩家' +
    (peer.started ? '\n可控单位 ' + run.scenario.units.filter(unit => ownsNetworkUnit(peer, unit.id)).map(unit => unit.id).join('、') : '');
  $('sync-state').textContent = peer.started ?
    (peer.verified === null ? '等待首帧校验' : '已同步至帧 ' + peer.verified + '\n哈希 ' + peer.verifiedHash) :
    (peer.starting ? '正在启动帧同步…' : peer.host ?
      (peer.players.length < 2 ? '等待玩家加入 · 房主可右键练习移动' : '已可同步 · 右键移动或点击「开始同步」') :
      '等待房主开始，移动指令可先排队');
  lockNetworkControls();
}

function endNetwork(message) {
  const peer = network;
  if (!peer) return;
  network = null;
  clearTimeout(peer.timer);
  void leaveRoom(peer);
  pause();
  if (run?.session) {
    closeNativeRts(run.session);
    run.session = null;
    run.active = false;
  }
  $('sync-info').textContent = '';
  $('sync-state').textContent = message;
  lockNetworkControls();
}

function queueNetworkActions(actions) {
  const peer = network;
  for (const action of actions) {
    if (!peer.started && action.type !== 0 && action.type !== 7) {
      $('sync-state').textContent = '开始同步后可修改地形和单位设置';
      continue;
    }
    if (([3, 8].includes(action.type) && !ownsNetworkUnit(peer, action.id)) || ([4, 5].includes(action.type) && !peer.host)) {
      $('sync-state').textContent = '只能调整本机单位，移动规则由房主设置';
      continue;
    }
    peer.queue.push(action);
  }
}

async function beginNetwork(peer) {
  if (network !== peer || !peer.host || peer.started || peer.starting || peer.players.length < 2) return;
  const scenario = scenarioAtPlayhead();
  peer.starting = true;
  pause();
  renderNetworkStatus(peer);
  try {
    await startRoom(peer, scenario);
  } catch (error) {
    if (network !== peer || peer.started) return;
    peer.starting = false;
    lockNetworkControls();
    $('sync-state').textContent = error.message;
    if (run?.active || frame < lastFrame()) play();
  }
}

async function adoptNetworkStart(peer) {
  pause();
  peer.starting = true;
  renderNetworkStatus(peer);
  const bytes = await roomMap(peer);
  if (network !== peer) return false;
  const { terrain: arena, scenario } = decodeRoomMap(bytes);
  arena.view = terrain.view;
  arena.controlGroups = terrain.controlGroups;
  terrain = arena;
  scenario.view = arena.view;
  worlds.set('rts', arena);
  preview = null;
  replayView = null;
  displayedTileChanges.clear();
  if (!await loadRun(scenario, 0, bytes) || network !== peer) {
    throw Error(failure || '本机联机模拟初始化失败');
  }
  peer.hash = run.hash;
  const owned = new Set(scenario.units.filter(unit => ownsNetworkUnit(peer, unit.id)).map(unit => unit.id));
  if (arena.controlGroups) arena.controlGroups = arena.controlGroups.map(ids => ids.filter(id => owned.has(id)));
  peer.queue = peer.queue.map(action => ({ ...action, ids: action.ids.filter(id => owned.has(id)) }))
    .filter(action => action.ids.length && (!action.anchor || action.ids.includes(action.anchor)));
  peer.starting = false;
  peer.started = true;
  refreshControlGroups();
  renderNetworkStatus(peer);
  play();
  return true;
}

function followNetwork() {
  pause();
  frame = Math.max(0, lastFrame() - 1);
  rtsHistory = false;
  play();
}

async function pollNetwork(peer) {
  if (network !== peer) return;
  try {
    if (!peer.started) {
      const status = await roomStatus(peer);
      if (network !== peer) return;
      peer.players = status.players;
      if (status.started) {
        if (!await adoptNetworkStart(peer)) return;
      } else {
        renderNetworkStatus(peer);
      }
    } else {
      peer.pending ??= peer.queue.splice(0, 256);
      const batch = await submitFrame(peer, peer.frame, peer.hash, peer.pending);
      if (network !== peer) return;
      if (batch.frame !== undefined) {
        if (batch.frame !== peer.frame || batch.hash !== peer.hash) throw Error('帧号或状态哈希不一致，同步已停止');
        const actions = unpackActions(batch.actions);
        const packet = await stepNativeRts(run.session, 1, actions, true);
        if (network !== peer) return;
        if (packet.frames.at(-1)?.tick !== peer.frame + 1 || !packet.hash) throw Error('本机模拟帧号异常');
        recordActions(run, packet, actions);
        appendLivePacket(run, packet);
        for (const [i, action] of actions.entries()) {
          if (action.type !== 7 || !ownsNetworkUnit(peer, action.anchor)) continue;
          failure = packet.rejected.includes(i) ? '无法放置整组：落点与地形或其他单位重叠，或超出地图。' : '';
        }
        $('movement-rule').value = String(run.scenario.movement);
        $('avoidance-rule').value = String(run.scenario.avoidance);
        peer.verified = batch.verified;
        peer.verifiedHash = batch.hash;
        peer.hash = packet.hash;
        peer.frame++;
        peer.pending = null;
        renderNetworkStatus(peer);
        update();
      }
    }
    peer.timer = setTimeout(() => void pollNetwork(peer), peer.started ? 25 : 350);
  } catch (error) {
    if (network !== peer) return;
    endNetwork(error.message);
    refreshControls();
    update();
  }
}

async function connectNetwork(host) {
  if (network || networkConnecting) return;
  const originalGeneration = generation;
  networkConnecting = true;
  lockNetworkControls();
  $('sync-state').textContent = '正在建立联机房间…';
  let peer;
  try {
    const port = Number($('sync-port').value);
    if (!Number.isInteger(port) || port < 1 || port > 65535) throw Error('端口应在 1–65535 之间');
    if (host) {
      const scenario = run?.scenario ? scenarioAtPlayhead() : preview ?? makeScenario();
      if (scenario.units.length < 2) throw Error('开服至少需要两个单位');
      peer = await openRoom(port, scenario);
    } else {
      const code = $('sync-code').value.trim();
      if (!/^\d{8}$/.test(code)) throw Error('请输入 8 位房间码');
      peer = await joinRoom(parseEndpoint($('sync-address').value, port), code);
    }
    const bytes = await roomMap(peer);
    const layout = decodeRoomMap(bytes);
    if (mode !== 'rts' || generation !== originalGeneration) throw Error('联机操作已取消');
    if (host) layout.terrain.controlGroups = terrain.controlGroups;
    worlds.set('rts', layout.terrain);
    rtsAlgorithm = layout.scenario.algorithm;
    rtsSpace = layout.scenario.space;
    const preference = rtsSpace === 'auto' && localRefiners.includes(rtsAlgorithm) ? 'hpa' : rtsSpace;
    Object.assign(preferences[preference], layout.scenario.settings);
    $('unit-type').value = 'manual';
    $('movement-rule').value = String(layout.scenario.movement);
    $('avoidance-rule').value = String(layout.scenario.avoidance);
    switchWorld('rts');
    setRosterBrush('select');
    network = Object.assign(peer, { frame: 0, queue: [], players: [], verified: null, started: false });
    if (!await loadRun(layout.scenario, 0, bytes) || network !== peer) {
      throw Error(failure || '本机联机模拟初始化失败');
    }
    peer.hash = run.hash;
    refreshControls();
    void pollNetwork(peer);
  } catch (error) {
    if (peer === network) endNetwork(error.message);
    else if (peer) void leaveRoom(peer);
    $('sync-state').textContent = error.message;
  } finally {
    networkConnecting = false;
    lockNetworkControls();
  }
}

const tileFlags = tile => (tile.height ? 1 : 0) | (tile.ramp ? 2 : 0) | (tile.ground ? 4 : 0) | (tile.air ? 8 : 0);
const decodeTile = bits => ({ height: bits & 1, ramp: Boolean(bits & 2), ground: Boolean(bits & 4), air: Boolean(bits & 8) });

function syncTerrainAt(tick) {
  const scenario = run?.scenario;
  if (!scenario || mode !== 'rts') return;
  const next = new Map();
  for (const change of scenario.changes) {
    if (change.tick > tick) break;
    next.set(change.id, change.value);
  }
  for (const [id] of displayedTileChanges) {
    if (!next.has(id)) terrain.rts.setTile(terrain.grid.point(id), decodeTile(scenario.rts.flags[id]));
  }
  for (const [id, bits] of next) {
    if (displayedTileChanges.get(id) !== bits) terrain.rts.setTile(terrain.grid.point(id), decodeTile(bits));
  }
  displayedTileChanges = next;
}

async function applyChanges(items) {
  if (!items.length || working || mode !== 'rts') return;
  await issueRts(items.map(({ kind, id, value }) => ({ type: kind ? 3 : 2, id, value })));
}

function flushTileEdits() {
  clearTimeout(terrainTimer);
  const items = [...tileEdits].map(([id, value]) => ({ id, value, kind: 0 }));
  tileEdits.clear();
  void applyChanges(items);
}

function selectUnit(point, extend, pointer) {
  const hits = visualSquad().units.filter(unit => {
    if (pointer) {
      const b = renderer.unitBounds(unit);
      const rect = canvas.getBoundingClientRect();
      const x = pointer.clientX - rect.left, y = pointer.clientY - rect.top;
      return x >= b.x && x < b.x + b.width && y >= b.y && y < b.y + b.height;
    }
    const low = Math.floor((unit.side - 1) / 2), high = Math.floor(unit.side / 2);
    const x = point.x - unit.position.x, y = point.y - unit.position.y;
    return x >= -low && x <= high && y >= -low && y <= high;
  });
  const index = hits.findIndex(unit => selected.has(unit.id));
  const hit = hits[(index + 1) % hits.length];
  if (!extend) selected.clear();
  if (hit) {
    if (selected.has(hit.id)) selected.delete(hit.id);
    else selected.add(hit.id);
  }
  updateUnitSelection(hit?.id);
}

function updateUnitSelection(preferred) {
  const field = $('footprint-unit');
  const current = Number(field.value);
  const id = selected.has(preferred) ? preferred : selected.has(current) ? current :
    (selected.values().next().value ?? 0);
  field.value = String(id);
  refreshControlGroups();
  update();
}

function refreshControlGroups() {
  const groups = terrain.controlGroups;
  for (const [index, button] of groupButtons.entries()) {
    const ids = groups?.[index];
    const count = ids?.length ?? 0;
    button.disabled = !count && !savingControlGroup;
    button.dataset.assigned = String(Boolean(count));
    button.setAttribute('aria-pressed', String(Boolean(count) && count === selected.size && ids.every(id => selected.has(id))));
    button.title = '编组 ' + (index + 1) + (count ? ' · ' + count + ' 个单位' : ' · 空');
    button.setAttribute('aria-label', button.title);
  }
  const save = $('save-control-group');
  save.setAttribute('aria-pressed', String(savingControlGroup));
  save.textContent = savingControlGroup ? '请选择编号' : '保存编组';
}

function useControlGroup(index, save) {
  const units = currentSquad().units;
  const canSelect = unit => !network?.started || ownsNetworkUnit(network, unit.id);
  savingControlGroup = false;
  if (save) {
    terrain.controlGroups ??= [];
    terrain.controlGroups[index] = units.filter(unit => selected.has(unit.id) && canSelect(unit)).map(unit => unit.id);
    refreshControlGroups();
    return;
  }
  const ids = new Set(terrain.controlGroups?.[index]);
  if (!ids.size) return;
  selected.clear();
  for (const unit of units) {
    if (ids.has(unit.id) && canSelect(unit)) selected.add(unit.id);
  }
  setRosterBrush('select');
  updateUnitSelection();
}

function clearMarquee() {
  marquee = null;
  $('selection-box').hidden = true;
  $('drag-target').hidden = true;
  delete canvas.dataset.movingUnits;
}

function canvasPoint(event) {
  const box = canvas.getBoundingClientRect();
  return { x: event.clientX - box.left, y: event.clientY - box.top };
}

function selectionRect(event) {
  const p = canvasPoint(event);
  if (!marquee.active && Math.hypot(p.x - marquee.x, p.y - marquee.y) >= 4) marquee.active = true;
  return { x: Math.min(p.x, marquee.x), y: Math.min(p.y, marquee.y),
    width: Math.abs(p.x - marquee.x), height: Math.abs(p.y - marquee.y) };
}

function manualRoster() {
  return $('unit-type').value === 'manual' ? terrain.manualUnits ?? [] : [];
}

function unitToPlace(position) {
  return { position, side: Number($('placement-side').value), layer: $('placement-layer').value };
}

function rosterUnit({ id, position, side, layer, moveSpeed = 1 }) {
  return { id, position, side, layer, moveSpeed };
}

function remapControlGroups(groups, roster) {
  if (!groups) return;
  const remapped = new Map(roster.map((unit, index) => [unit.id, index + 1]));
  return groups.map(ids => ids.filter(id => remapped.has(id)).map(id => remapped.get(id)));
}

function editManualRoster(point, sideChange) {
  if (working) return;
  const units = currentSquad().units.map(rosterUnit);
  const { grid, rts } = terrain;
  const tick = rtsTick();
  const scenario = run?.scenario;
  syncTerrainAt(tick);
  const buildings = scenario ? buildingsAt(scenario, tick) : terrain.buildings;
  const hit = sideChange ? units.find(unit => unit.id === sideChange.id) :
    brush === 'remove-unit' ? units.find(unit => rts.footprintCells(unit.position, unit.side).includes(grid.id(point))) : null;
  if ((sideChange || brush === 'remove-unit') && !hit) return;
  const edited = sideChange ? { ...hit, side: sideChange.side } : hit ? null : unitToPlace(point);
  const other = units.filter(unit => unit !== hit);
  if (edited && !canPlaceUnit(grid, rts, buildings, edited, other)) {
    failure = '该占地与地形或其他单位冲突，或超出地图';
    update();
    return;
  }
  if (sideChange) units[units.indexOf(hit)] = edited;
  const roster = sideChange ? units : edited ? [...other, edited] : other;
  if (!edited && hit) terrain.controlGroups = remapControlGroups(terrain.controlGroups, roster);
  terrain.manualUnits = roster.map((unit, index) => ({ ...unit, id: index + 1 }));
  terrain.moveSpeeds = undefined;
  $('unit-type').value = 'manual';
  terrain.buildings = buildings;
  if (!sideChange) {
    selected.clear();
    $('footprint-unit').value = '0';
  }
  invalidate();
  refreshControls();
}

function paint(p, clearReplay = true) {
  if (avoidanceView) return;
  const { grid, rts } = terrain;
  const id = grid.id(p);
  if (id < 0) return false;
  if (brush === 'place' || brush === 'remove-unit') {
    editManualRoster(p);
    return false;
  } else if (brush === 'start' || brush === 'goal') {
    if (!grid.open(id) || (rts && !rts.tile(p))) return false;
    terrain[brush] = p;
  } else if (rts && brush === 'building') {
    void editBuilding(id, p);
    return false;
  } else if (rts) {
    const changes = {
      'block-all': { ground: true, air: true },
      wall: { ground: true }, air: { air: true }, cliff: { height: 1, ramp: false },
      ramp: { height: 1, ramp: true }, erase: { height: 0, ramp: false, ground: false, air: false },
    };
    if (manualRoster().some(unit => (unit.layer === 'air' ? changes[brush].air : changes[brush].ground) &&
        rts.footprintCells(unit.position, unit.side).includes(id))) return false;
    if (run?.scenario) {
      if (working) return false;
      pause();
      const current = tileEdits.has(id) ? decodeTile(tileEdits.get(id)) : rts.tile(p);
      tileEdits.set(id, tileFlags({ ...current, ...changes[brush] }));
      clearTimeout(terrainTimer);
      terrainTimer = setTimeout(flushTileEdits, 45);
      return false;
    }
    rts.setTile(p, changes[brush]);
  } else {
    if (brush === 'wall' && [terrain.start, terrain.goal].some(point => grid.id(point) === id)) return false;
    if (grid.open(id) === (brush === 'erase')) return false;
    grid.setBlocked(p, brush === 'wall');
  }
  if (clearReplay) invalidate();
  return true;
}

function pointerCell(event) {
  const p = canvasPoint(event);
  return renderer.pick(p.x, p.y, layer);
}

function paintLine(from, to) {
  let { x, y } = from;
  const dx = Math.abs(to.x - x);
  const dy = -Math.abs(to.y - y);
  const sx = Math.sign(to.x - x);
  const sy = Math.sign(to.y - y);
  let error = dx + dy;
  let changed = false;
  while (x !== to.x || y !== to.y) {
    const twice = 2 * error;
    if (twice >= dy) { error += dy; x += sx; }
    if (twice <= dx) { error += dx; y += sy; }
    if (paint({ x, y, z: layer }, false)) changed = true;
  }
  if (changed) invalidate();
}

canvas.onpointerdown = event => {
  if (mode !== '3d' && (event.button === 1 || (event.button === 0 && (panMode || (mode === '2d' && event.shiftKey))))) {
    event.preventDefault();
    drag = { x: event.clientX, y: event.clientY };
    hover = null;
    canvas.dataset.dragging = 'true';
    canvas.setPointerCapture(event.pointerId);
    return;
  }
  if (avoidanceView || (event.button !== 0 && !(mode === 'rts' && event.button === 2))) return;
  if (mode === 'rts' && brush === 'select' && event.button === 0) {
    event.preventDefault();
    canvas.focus({ preventScroll: true });
    const p = canvasPoint(event);
    const grabbed = !event.shiftKey && visualSquad().units.find(unit => {
      if (!selected.has(unit.id)) return false;
      const bounds = renderer.unitBounds(unit);
      return p.x >= bounds.x && p.x < bounds.x + bounds.width && p.y >= bounds.y && p.y < bounds.y + bounds.height;
    });
    marquee = { ...p, pointer: event.pointerId, extend: event.shiftKey, active: false,
      units: grabbed ? [...selected] : null, anchor: grabbed?.id, duplicate: event.altKey };
    canvas.setPointerCapture(event.pointerId);
    return;
  }
  const p = pointerCell(event);
  if (!p || terrain.grid.id(p) < 0) return;
  if (mode === 'rts' && event.button === 2) {
    event.preventDefault();
    void moveSelected(p);
    return;
  }
  hover = p;
  paint(p);
  if (!['building', 'start', 'goal', 'place', 'remove-unit'].includes(brush)) {
    lastPaint = p;
    canvas.setPointerCapture(event.pointerId);
  }
  draw();
};
canvas.onpointermove = event => {
  if (marquee?.pointer === event.pointerId) {
    const rect = selectionRect(event);
    if (marquee.active) {
      if (marquee.units) {
        const target = $('drag-target');
        const p = canvasPoint(event);
        target.textContent = marquee.duplicate || event.altKey ? '复制到此' : '放置到此';
        target.style.transform = 'translate(' + p.x + 'px, ' + p.y + 'px)';
        target.hidden = p.x < 0 || p.x >= canvas.clientWidth || p.y < 0 || p.y >= canvas.clientHeight;
        canvas.dataset.movingUnits = 'true';
        return;
      }
      const box = $('selection-box');
      const width = canvas.clientWidth, height = canvas.clientHeight;
      const x = Math.max(0, rect.x), y = Math.max(0, rect.y);
      Object.assign(box.style, { left: x + 'px', top: y + 'px',
        width: Math.max(0, Math.min(width, rect.x + rect.width) - x) + 'px',
        height: Math.max(0, Math.min(height, rect.y + rect.height) - y) + 'px' });
      box.hidden = false;
    }
    return;
  }
  if (drag) {
    renderer.pan(event.clientX - drag.x, event.clientY - drag.y);
    drag = { x: event.clientX, y: event.clientY };
    draw();
    return;
  }
  const p = pointerCell(event);
  const next = p && (avoidanceView ?? terrain).grid.id(p) >= 0 ? p : null;
  const changed = next?.x !== hover?.x || next?.y !== hover?.y || next?.z !== hover?.z;
  hover = next;
  if (lastPaint && hover) {
    paintLine(lastPaint, hover);
    lastPaint = hover;
  }
  if (changed) draw();
};
canvas.onpointerup = event => {
  if (marquee?.pointer !== event.pointerId || event.button !== 0) return;
  const rect = selectionRect(event);
  const { active, extend, units, anchor, duplicate } = marquee;
  clearMarquee();
  if (!active) {
    const p = pointerCell(event);
    if (p) selectUnit(p, extend, event);
    return;
  }
  if (units) {
    const point = pointerCell(event);
    const p = canvasPoint(event);
    if (point && p.x >= 0 && p.x < canvas.clientWidth && p.y >= 0 && p.y < canvas.clientHeight &&
        terrain.grid.id(point) >= 0) void moveSelected(point, units, anchor, duplicate || event.altKey);
    return;
  }
  if (!extend) selected.clear();
  for (const unit of visualSquad().units) {
    const b = renderer.unitBounds(unit);
    if (b.x < rect.x + rect.width && b.x + b.width > rect.x &&
        b.y < rect.y + rect.height && b.y + b.height > rect.y) selected.add(unit.id);
  }
  updateUnitSelection();
};
canvas.onpointerleave = () => { hover = null; draw(); };
canvas.oncontextmenu = event => { if (mode === 'rts') event.preventDefault(); };
canvas.onlostpointercapture = event => {
  if (marquee?.pointer === event.pointerId) clearMarquee();
  lastPaint = null;
  drag = null;
  canvas.dataset.dragging = 'false';
};
canvas.addEventListener('wheel', event => {
  if (mode === '3d') return;
  event.preventDefault();
  const box = canvas.getBoundingClientRect();
  renderer.zoom(event.deltaY < 0 ? 1.4 : 1 / 1.4, event.clientX - box.left, event.clientY - box.top);
  hover = null;
  draw();
}, { passive: false });
canvas.onkeydown = event => {
  if (avoidanceView) return;
  const moves = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, -1], ArrowDown: [0, 1] };
  if (moves[event.key]) {
    event.preventDefault();
    const [dx, dy] = moves[event.key];
    const { x, y } = hover ?? { x: terrain.start.x, y: terrain.start.y };
    const next = { x: x + dx, y: y + dy, z: layer };
    if (terrain.grid.id(next) >= 0) hover = next;
    draw();
  } else if (event.key === 'Enter' || event.key === ' ') {
    event.preventDefault();
    const point = hover ?? { ...terrain.start, z: layer };
    if (mode === 'rts' && brush === 'select') selectUnit(point, event.shiftKey);
    else paint(point);
  }
};
document.querySelectorAll('[data-mode]').forEach(button => {
  button.onclick = () => {
    $('map-view').hidden = false;
    $('lab-view').hidden = true;
    $('lab-tab').setAttribute('aria-pressed', 'false');
    if (mode !== button.dataset.mode) switchWorld(button.dataset.mode);
    else refreshControls();
  };
});
$('lab-tab').onclick = () => {
  pause();
  update();
  $('map-view').hidden = true;
  $('lab-view').hidden = false;
  $('lab-tab').setAttribute('aria-pressed', 'true');
  document.querySelectorAll('[data-mode]').forEach(button => button.setAttribute('aria-pressed', 'false'));
};
$('layers').onchange = event => { layer = Number(event.target.value); hover = null; draw(); };
$('unit-type').onchange = () => {
  const type = $('unit-type').value;
  if (type === 'heavy') footprints.rts = 3;
  selected.clear();
  terrain.controlGroups = undefined;
  terrain.moveSpeeds = undefined;
  savingControlGroup = false;
  invalidate();
  setRosterBrush(type === 'manual' ? 'place' : 'select');
};
$('select-unit').onclick = () => setRosterBrush('select');
$('movement-rule').onchange = async event => {
  if (run?.session) await issueRts([{ type: 4, id: 0, value: Number(event.target.value) }]);
  else {
    invalidate();
  }
  if (run?.scenario) $('movement-rule').value = String(run.scenario.movement);
  refreshControls();
};
$('avoidance-rule').onchange = async event => {
  if (run?.session) await issueRts([{ type: 5, id: 0, value: Number(event.target.value) }]);
  else invalidate();
  if (run?.scenario) $('avoidance-rule').value = String(run.scenario.avoidance);
};
$('sync-host').onclick = () => void connectNetwork(true);
$('sync-join').onclick = () => void connectNetwork(false);
$('sync-start').onclick = () => { if (network) void beginNetwork(network); };
$('sync-leave').onclick = () => {
  endNetwork('已离开联机房间');
  invalidate();
  refreshControls();
};
$('sync-follow').onclick = followNetwork;
$('place-unit').onclick = () => {
  if ($('unit-type').value !== 'manual' && brush !== 'place') $('placement-side').value = collisionSide();
  setRosterBrush(brush === 'place' ? 'select' : 'place');
};
$('remove-unit').onclick = () => setRosterBrush(brush === 'remove-unit' ? 'select' : 'remove-unit');
$('save-control-group').onclick = () => {
  savingControlGroup = !savingControlGroup;
  refreshControlGroups();
};
$('unit-move-speed').onchange = async event => {
  const value = Number(event.target.value);
  const actions = currentSquad().units.filter(unit => selected.has(unit.id) &&
    (!network?.started || ownsNetworkUnit(network, unit.id))).map(unit => ({ type: 8, id: unit.id, value }));
  const world = terrain;
  for (let offset = 0; offset < actions.length && terrain === world && mode === 'rts'; offset += 20000) {
    await issueRts(actions.slice(offset, offset + 20000));
  }
  if (terrain === world && mode === 'rts') updateUnitControls(currentSquad());
};
window.addEventListener('keydown', event => {
  if (mode !== 'rts' || $('map-view').hidden || event.defaultPrevented || event.isComposing) return;
  if (event.key !== 'Escape') {
    if (event.altKey || event.target.closest?.('input, select, textarea, [contenteditable]')) return;
    const digit = /^(?:Digit|Numpad)([1-9])$/.exec(event.code)?.[1] ?? /^[1-9]$/.exec(event.key)?.[0];
    if (!digit || event.repeat) return;
    event.preventDefault();
    useControlGroup(Number(digit) - 1, event.shiftKey || event.ctrlKey || event.metaKey || savingControlGroup);
    return;
  }
  if (event.target instanceof HTMLSelectElement) return;
  if (savingControlGroup) {
    savingControlGroup = false;
    refreshControlGroups();
    event.preventDefault();
    return;
  }
  if (marquee) {
    const { pointer } = marquee;
    clearMarquee();
    if (canvas.hasPointerCapture(pointer)) canvas.releasePointerCapture(pointer);
    event.preventDefault();
    return;
  }
  if (!['place', 'remove-unit'].includes(brush)) return;
  event.preventDefault();
  setRosterBrush('select');
});
$('placement-side').onchange = draw;
$('placement-layer').onchange = draw;
$('footprint-unit').onchange = () => updateUnitControls(currentSquad());
$('show-footprint').onchange = draw;
$('show-motion-lines').onchange = draw;
$('collision-side').onchange = event => {
  const id = Number($('footprint-unit').value);
  if (mode === 'rts' && network) {
    if (id) queueNetworkActions([{ type: 3, id, value: Number(event.target.value) }]);
    else $('sync-state').textContent = '请选择本机单位，再修改碰撞体积';
    updateUnitControls(currentSquad());
    return;
  }
  if (mode === 'rts' && id) {
    const side = Number(event.target.value);
    if ($('unit-type').value === 'manual' && !run?.scenario?.moves.length) editManualRoster(null, { id, side });
    else void applyChanges([{ kind: 1, id, value: side }]);
    return;
  }
  footprints[mode] = Number(event.target.value);
  selected.clear();
  invalidate();
  refreshControls();
};
$('preset').onclick = () => switchWorld(mode, true);
$('clear').onclick = () => {
  if (mode === '2d') updateMapSize(terrain.grid.width, terrain.grid.height, false);
  else if (mode === 'rts') {
    worlds.set('rts', { ...resizeTerrain(terrain, terrain.grid.width, terrain.grid.height, false),
      manualUnits: terrain.manualUnits, moveSpeeds: terrain.moveSpeeds,
      controlGroups: terrain.controlGroups, view: terrain.view });
    switchWorld('rts');
  }
  else switchWorld(mode, false);
};
function updateMapSize(width, height, copyObstacles) {
  const view = width === terrain.grid.width && height === terrain.grid.height ? terrain.view : {};
  worlds.set('2d', { ...resizeTerrain(terrain, width, height, copyObstacles), view });
  switchWorld('2d');
}
$('map-size').onsubmit = event => {
  event.preventDefault();
  if (mode !== '2d') return;
  const width = Number($('map-width').value);
  const height = Number($('map-height').value);
  if (width === terrain.grid.width && height === terrain.grid.height) return;
  updateMapSize(width, height, true);
};
$('rts-size').onsubmit = event => {
  event.preventDefault();
  if (mode !== 'rts') return;
  const width = Number($('rts-width').value), height = Number($('rts-height').value);
  if (width === terrain.grid.width && height === terrain.grid.height) return;
  const resized = resizeTerrain(terrain, width, height);
  const roster = (terrain.manualUnits ?? []).filter(unit =>
    canPlaceUnit(resized.grid, resized.rts, resized.buildings, unit, []));
  const manual = $('unit-type').value === 'manual';
  const manualUnits = roster.map((unit, index) => ({ ...unit, id: index + 1,
    moveSpeed: (manual ? terrain.moveSpeeds?.get(unit.id) : undefined) ?? unit.moveSpeed }));
  const controlGroups = manual ? remapControlGroups(terrain.controlGroups, roster) : terrain.controlGroups;
  worlds.set('rts', { ...resized, manualUnits, controlGroups,
    moveSpeeds: manual ? undefined : terrain.moveSpeeds, view: {} });
  switchWorld('rts');
};
$('random-map').onsubmit = event => {
  event.preventDefault();
  if (mode === '3d') return;
  const input = $('map-seed');
  const seed = input.value === '' ? crypto.getRandomValues(new Uint32Array(1))[0] : input.valueAsNumber;
  input.value = seed;
  const prefix = mode === 'rts' ? 'rts' : 'map';
  const width = Number($(prefix + '-width').value), height = Number($(prefix + '-height').value);
  const world = randomTerrain(width, height, seed);
  if (mode === 'rts') {
    world.rts = new TileMap(world.grid);
    for (const id of world.grid.obstacles()) world.rts.flags[id] = 4;
  }
  worlds.set(mode, { ...world, view: {} });
  switchWorld(mode);
};
$('reroll-map').onclick = () => {
  $('map-seed').value = '';
  $('random-map').requestSubmit();
};
miniCanvas.onpointerdown = event => {
  if (mode === '3d' || (event.button !== 0 && !(mode === 'rts' && event.button === 2))) return;
  const point = minimap.locate(event);
  if (!point) return;
  if (event.button === 2) {
    event.preventDefault();
    void moveSelected({ x: Math.floor(point.x), y: Math.floor(point.y), z: 0 });
    return;
  }
  renderer.focus(point.x, point.y);
  hover = null;
  draw();
};
miniCanvas.oncontextmenu = event => { if (mode === 'rts') event.preventDefault(); };
$('show-rts-navigation').onchange = () => { refreshControls(); draw(); };
for (const [id, key] of Object.entries(parameterInputs)) {
  const input = $(id);
  const apply = () => {
    if (!hierarchical() || !input.validity.valid) return;
    const value = input.type === 'checkbox' ? input.checked : Number(input.value);
    if (settings()[key] === value) return;
    settings()[key] = value;
    if (key === 'show') draw();
    else { invalidate(); refreshParameters(false); }
  };
  input.oninput = apply;
  input.onchange = () => {
    if (hierarchical() && !input.reportValidity()) input.value = settings()[key];
    else apply();
  };
}
$('zoom-in').onclick = () => { renderer.zoom(1.6); draw(); };
$('zoom-out').onclick = () => { renderer.zoom(1 / 1.6); draw(); };
$('fit-map').onclick = () => { renderer.fit(); hover = null; draw(); };
$('pan-map').onclick = () => {
  panMode = !panMode;
  $('pan-map').setAttribute('aria-pressed', String(panMode));
  canvas.dataset.pan = String(panMode);
};
$('run').onclick = async () => {
  if (timer || rtsPlayback) { pause(); update(); return; }
  if ((!run || failure) && !await prepare()) return;
  if (frame === lastFrame() && !run?.active && (!network || lobbyPractice())) {
    frame = 0;
    rtsHistory = mode === 'rts' && lastFrame() > 0;
  }
  play();
};
$('next').onclick = async () => {
  pause();
  if (!run && !await prepare()) return;
  const live = run;
  if ((!network || lobbyPractice()) && frame === lastFrame() && live.active && !await liveStep(live)) return;
  if (run === live) advance(1);
};
$('reset').onclick = () => { pause(); frame = 0; rtsHistory = true; update(); };
$('timeline').oninput = event => { pause(); frame = Number(event.target.value); rtsHistory = frame < lastFrame(); update(); };
$('speed').onchange = () => { if (timer || rtsPlayback) { pause(); play(); } };
window.addEventListener('pagehide', event => {
  if (event.persisted) return;
  if (network) void leaveRoom(network);
  closeNativeRts(run?.session);
});

switchWorld('2d');
void loadRun(null, Infinity);
new ResizeObserver(draw).observe(canvas);

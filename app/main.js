import { searchNative, replayNative } from './native.js';
import { makeTerrain, resizeTerrain, randomTerrain } from './terrain.js';
import { TileMap } from './map-model.js';
import { makeMinimap } from './minimap.js';
import { colors, makeRenderer } from './render.js';
import { makeSequencer } from './sequencer.js';
import './lab.js';

const $ = id => document.getElementById(id);
const canvas = $('map');
const renderer = makeRenderer(canvas);
const miniCanvas = $('minimap');
const minimap = makeMinimap(miniCanvas);
for (const id of ['map-width', 'map-height', 'rts-width', 'rts-height']) {
  for (let size = 1; size <= 4096; size *= 2) $(id).add(new Option(size, size));
}
for (let side = 1; side <= 7; side++) $('collision-side').add(new Option(side + ' × ' + side + ' 格', side));
const algorithms = [
  ['astar', 'A*', '启发式搜索'], ['dijkstra', 'Dijkstra', '最短路径'],
  ['jps', 'JPS', '跳点搜索'], ['flow', '流场', '目标反向传播'],
  ['hpa', 'HPA*', '入口抽象'], ['mma', 'MMA', '连通区抽象'],
];
const baseBrushes = [['wall', '障碍'], ['erase', '擦除'], ['start', '设起点'], ['goal', '设终点']];
const rtsBrushes = [['select', '选择单位'], ['wall', '地面阻挡'], ['erase', '擦除'], ['start', '编组起点'],
  ['cliff', '高地'], ['ramp', '坡道'], ['air', '禁飞'], ['building', '建筑开关']];
const modes = {
  '2d': ['编辑地图，观察搜索如何在网格中展开。', '峡谷通道'],
  '3d': ['在活动高度层编辑体素，观察跨层搜索与路径。', '分层空间'],
  rts: ['观察地面与飞行单位如何穿越不同地形并完成编组移动。', '高地集结'],
};
const worlds = new Map();
let mode = '2d';
let terrain;
let layer = 0;
let algorithm = 'astar';
let gridAlgorithm = 'astar';
let rtsAlgorithm = 'astar';
const selected = new Set();
const footprints = { '2d': 1, rts: 1 };
let preview = null;
let tileEdits = new Map();
let terrainTimer = null;
let displayedTileChanges = new Map();
let replayView = null;
let brush = 'wall';
let run = null;
let frame = 0;
let timer = null;
let rtsPlayback = null;
let hover = null;
let lastPaint = null;
let drag = null;
let marquee = null;
let panMode = false;
let marks;
let markRevisions;
const emptyMarks = new Uint8Array(0);
const emptyPath = [];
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
  update();
});
let markedUntil = 0;
let counters;
let generation = 0;
let working = false;
let failure = '';
const defaultSettings = { sector: 8, portals: 0, wide: 6, stride: 8, representative: 0, crossing: 0,
  trace: 25000, budget: 0, show: true };
const preferences = { hpa: { ...defaultSettings }, mma: { ...defaultSettings } };
const parameterInputs = {
  'sector-size': 'sector', 'portal-policy': 'portals', 'portal-wide': 'wide', 'portal-stride': 'stride',
  'region-representative': 'representative', 'region-crossing': 'crossing',
  'search-budget': 'budget', 'trace-limit': 'trace', 'show-sectors': 'show',
};

function hierarchical() { return algorithm === 'hpa' || algorithm === 'mma'; }
function settings() { return preferences[algorithm] ?? defaultSettings; }

function refreshParameters(populate = true) {
  const visible = mode !== '3d' && hierarchical();
  $('hierarchy-settings').hidden = !visible;
  if (!visible) return;
  const options = settings();
  const hpa = algorithm === 'hpa';
  $('portal-settings').hidden = !hpa;
  $('threshold-settings').hidden = !hpa || options.portals !== 0;
  $('stride-settings').hidden = !hpa || options.portals !== 2;
  $('representative-settings').hidden = hpa;
  $('crossing-settings').hidden = hpa;
  $('settings-summary').textContent = (hpa ? 'HPA*' : 'MMA') + ' · ' + options.sector + ' × ' + options.sector;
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

function refreshControls() {
  const rts = mode === 'rts';
  const { grid, example } = terrain;
  document.querySelectorAll('[data-mode]').forEach(button =>
    button.setAttribute('aria-pressed', String(button.dataset.mode === mode)));
  $('description').textContent = modes[mode][0];
  $('map-name').textContent = example ? modes[mode][1] : '自定义地图';
  $('dimensions').textContent = [grid.width, grid.height, ...(grid.depth > 1 ? [grid.depth] : [])].join(' × ');
  $('layer-tools').hidden = grid.depth === 1;
  $('rts-tools').hidden = !rts;
  $('zoom-tools').hidden = mode === '3d';
  $('map-size').hidden = mode !== '2d';
  $('rts-size').hidden = !rts;
  $('random-map').hidden = mode === '3d';
  $('minimap-section').hidden = mode === '3d';
  $('collision-side').value = collisionSide();
  refreshParameters();
  if (grid.depth > 1) {
    $('layers').replaceChildren(...Array.from({ length: grid.depth }, (_, z) => new Option('Z = ' + z, z, false, z === layer)));
  }
  buttons($('algorithms'), algorithms.filter(([id]) => grid.depth === 1 || !['jps', 'hpa', 'mma'].includes(id)), algorithm, id => {
    algorithm = id;
    if (mode === '2d') gridAlgorithm = id;
    if (rts) rtsAlgorithm = id;
    invalidate();
    refreshControls();
  });
  buttons($('brushes'), rts ? rtsBrushes : baseBrushes, brush, id => {
    brush = id;
    refreshControls();
  });
  $('brush-hint').textContent = brush === 'select' ? '左键单选或拖框，Shift 可追加，右键移动整组。' :
    brush === 'building' ? '点击切换 2 × 2 建筑，可在编组行进时操作。' :
    brush === 'ramp' ? '将高地边缘涂为坡道，连接相差一级的地面。' :
    brush === 'start' || brush === 'goal' ? '点击一个格子放置标记。' :
    mode === '2d' ? '滚轮缩放，按住 Shift 拖动平移。点击小地图定位。' : '在画布上点击或拖动编辑。';
  const entries = [['障碍', colors.wall], ['起点', colors.start], ['目标', colors.goal]];
  if (rts) entries.push(['高地', colors.cliff], ['坡道', colors.ramp], ['建筑占地', colors.building],
    ['禁飞 / 飞行单位', colors.air]);
  else {
    if (hierarchical()) entries.push(['已扩展抽象节点', colors.abstract], ['已细化路径格', colors.refine]);
    else entries.push(['待探索', colors.discover], ['已扩展', colors.expand]);
    entries.push(['最终路径', colors.path]);
    if (algorithm === 'jps') entries.push(['扫描格', colors.scan], ['跳点', colors.jump]);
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

function resetMarks() {
  const replay = Boolean(run?.events?.length);
  marks = replay ? new Uint8Array(terrain.grid.size) : emptyMarks;
  markRevisions = replay && mode === '2d' ? new Uint32Array(terrain.grid.paintRevisions.length) : null;
  counters = { expanded: 0, scanned: 0, jumps: 0, abstract: 0, refined: 0 };
  markedUntil = 0;
}

function invalidate() {
  pause();
  generation++;
  working = false;
  failure = '';
  run = null;
  preview = null;
  clearTimeout(terrainTimer);
  tileEdits.clear();
  displayedTileChanges.clear();
  frame = 0;
  resetMarks();
  update();
}

function switchWorld(next, replace) {
  mode = next;
  if (replace !== undefined || !worlds.has(mode)) {
    const example = replace ?? true;
    worlds.set(mode, { ...makeTerrain(mode, example), example, view: {} });
  }
  terrain = worlds.get(mode);
  layer = 0;
  brush = mode === 'rts' ? 'select' : 'wall';
  selected.clear();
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
  return unit.goal && terrain.grid.id(unit.position) === terrain.grid.id(unit.goal);
}

function update() {
  const count = lastFrame();
  const done = run && frame === count;
  const squad = currentSquad();
  const ordered = squad?.units.filter(unit => unit.goal) ?? [];
  updateUnitControls(squad);
  if (run?.events) paintMarks();
  let status = '等待运行';
  if (working) status = '原生库计算中';
  else if (failure) status = failure;
  else if (done && run.result) status = run.result.budgetExhausted ? '已达到扩展预算' :
    run.result.found ? '已找到路径' : '目标不可达';
  else if (done && squad && run.scenario?.moves.length) {
    if (ordered.length && ordered.every(reached)) {
      status = '已到达编组位';
    } else status = '部分单位未能到达';
  } else if (run && !done) status = timer || rtsPlayback ? '正在回放' : '已暂停';
  else if (mode === 'rts') status = squad?.units.length ? '左键框选，右键移动' : '编组起点空间不足';
  if ($('status').textContent !== status) $('status').textContent = status;
  const result = done && run.result;
  const stats = result?.stats ?? counters;
  const notes = [];
  if (result?.traceTruncated) notes.push('回放已达到记录上限，统计为完整计算结果。');
  if (result?.pathTruncated) notes.push('路径过长，地图只显示前段。');
  if (result?.fieldOmitted) notes.push('大图只显示流场生成的路径。');
  if (result && algorithm === 'jps' && !result.scanTrace && terrain.grid.size > 1024 * 1024) notes.push('大图 JPS 回放跳点和扩展事件。');
  $('result-note').hidden = notes.length === 0;
  $('result-note').textContent = notes.join(' ');
  const occupied = squad?.units.filter(unit => selected.has(unit.id)) ?? [];
  const rows = mode === 'rts' ? [
    ['模拟帧', squad?.tick ?? '—'], ['单位数量', squad?.units.length ?? '—'],
    ['已选择', selected.size], ['到达编组位', ordered.filter(reached).length],
    ...occupied.map(unit => ['单位 ' + unit.id, unit.side + ' × ' + unit.side + ' · ' + (unit.side ** 2) + ' 格', true]),
  ] : [
    ...(hierarchical() ? [['抽象扩展', stats.abstract], ['细化路径格', stats.refined]] : [['已扩展', stats.expanded]]),
    ...(algorithm === 'jps' ? [['已扫描', stats.scanned], ['跳点事件', stats.jumps]] : []),
    ['路径步数', result?.found ? result.steps : '—'],
    ['整数代价', result?.cost ?? '—'],
    ...(result && hierarchical() ? [['抽象节点', result.nodes], ['有向边', result.edges],
      ['建图', result.buildMs.toFixed(2) + ' ms']] : []),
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
    if (row.lastChild.textContent !== String(value)) row.lastChild.textContent = value;
    row.classList.toggle('unit-footprint-count', Boolean(footprint));
  }
  while (statsList.children.length > rows.length) statsList.lastChild.remove();
  const runLabel = timer || rtsPlayback ? 'Ⅱ 暂停' : run && !done ? '▶ 继续' : mode === 'rts' ? '▶ 回放移动' : '▶ 运行寻路';
  if ($('run').textContent !== runLabel) $('run').textContent = runLabel;
  $('run').disabled = working || (mode === 'rts' && !count);
  $('timeline').max = count;
  $('timeline').value = frame;
  $('timeline').disabled = working || count === 0;
  $('progress').value = frame + ' / ' + count;
  $('next').disabled = working || Boolean(done) || (mode === 'rts' && !count);
  $('reset').disabled = working || !frame;
  draw();
}

function updateUnitControls(squad) {
  const rts = mode === 'rts';
  $('footprint-unit-label').hidden = !rts;
  $('show-footprint-label').hidden = !rts;
  $('show-motion-lines-label').hidden = !rts;
  $('unit-performance').hidden = !rts;
  if (!rts) return;
  const field = $('footprint-unit');
  const units = squad?.units ?? [];
  if (field.options.length !== units.length + 1) {
    const old = field.value;
    field.replaceChildren(new Option('新编组默认值', '0'), ...units.map(unit => new Option('单位 ' + unit.id, unit.id)));
    if (units.some(unit => String(unit.id) === old)) field.value = old;
  }
  const actual = units.find(unit => String(unit.id) === field.value);
  $('collision-side').value = actual?.side ?? collisionSide();
  sequencer.setData(run?.performance ?? preview?.units ?? units, run?.frames?.at(-1)?.tick ?? 0);
  sequencer.seek(squad?.tick ?? 0);
}

function draw() {
  if (drawFrame !== null) return;
  drawFrame = requestAnimationFrame(now => {
    drawFrame = null;
    if (rtsPlayback) {
      const next = Math.min(lastFrame(), rtsPlayback.from + (now - rtsPlayback.began) * rtsPlayback.rate / 1000);
      rtsPlayback.cursor = Math.max(frame, next);
      if (Math.floor(rtsPlayback.cursor) > frame) advance(Math.floor(rtsPlayback.cursor) - frame);
    }
    paintView();
    if (rtsPlayback) draw();
  });
}

function paintView() {
  if ($('map-view').hidden) return;
  const result = run?.result;
  const tick = rtsTick();
  if (run?.scenario && (replayView?.run !== run || replayView.tick !== tick)) {
    syncTerrainAt(tick);
    replayView = { run, tick, buildings: buildingsAt(run.scenario, tick),
      goal: run.scenario.moves.findLast(move => move.tick <= tick)?.target };
  } else if (!run?.scenario) {
    replayView = null;
  }
  const buildings = replayView?.buildings ?? terrain.buildings;
  const squad = currentSquad();
  const goal = replayView?.goal ?? terrain.goal;
  renderer.draw({
    ...terrain, goal, buildings, layer, hover, marks, markRevisions, selected, side: collisionSide(),
    showFootprint: $('show-footprint').checked,
    showMotionLines: $('show-motion-lines').checked,
    view: mode !== '3d' ? terrain.view : null,
    sectorSize: hierarchical() && settings().show ? settings().sector : 0,
    flow: result?.field?.next,
    path: result && frame === run.events.length ? result.path : emptyPath,
    squad: visualSquad(squad),
  });
  if (mode !== '3d') minimap.draw(terrain.grid, renderer.bounds(), terrain.start, goal, squad, terrain.rts, buildings);
  const coordinates = hover ? ['X ' + hover.x, 'Y ' + hover.y, ...(mode === '3d' ? ['Z ' + hover.z] : [])].join('  ') : '—';
  if ($('coordinates').textContent !== coordinates) $('coordinates').textContent = coordinates;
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
  const layers = type === 'heavy' ? ['ground', 'ground'] : type === 'air' ? ['air', 'air', 'air'] :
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
  const units = [];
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
  return { ...terrain, rts: { flags: rts.flags.slice() }, buildings: [...buildings], units,
    edits: [], moves: [], changes: [], algorithm, settings: { ...settings() } };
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
  return { ...squad, units: squad.units.map((unit, index) => {
    const p = unit.position, { position: to, path, goal } = next.units[index];
    const moving = p.x !== to.x || p.y !== to.y;
    return { ...unit, goal, path: moving ? [to, ...path] : path,
      visualPosition: { x: p.x + (to.x - p.x) * progress, y: p.y + (to.y - p.y) * progress } };
  }) };
}

async function loadRun(scenario, at = 0) {
  const requestedTick = run?.frames?.[at]?.tick ?? at;
  const requestId = ++generation;
  working = true;
  failure = '';
  update();
  try {
    const result = scenario ? await replayNative(scenario) :
      await searchNative(terrain, algorithm, { ...settings(), side: collisionSide() });
    if (requestId !== generation) return false;
    run = scenario ? { ...result, scenario } : result;
    if (scenario) terrain.buildings = buildingsAt(scenario, Infinity);
    frame = scenario ? Math.max(0, run.frames.findLastIndex(snapshot => snapshot.tick <= requestedTick)) :
      Math.min(at, lastFrame());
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

async function prepare() {
  if (mode !== 'rts') return loadRun(null);
  const scenario = makeScenario();
  if (scenario.units.some(unit => terrain.grid.id(unit.position) < 0)) {
    failure = '编组起点空间不足';
    update();
    return false;
  }
  return loadRun(scenario);
}

function lastFrame() {
  return run?.events?.length ?? Math.max(0, (run?.frames.length ?? 0) - 1);
}

function advance(amount) {
  frame = Math.min(frame + amount, lastFrame());
  if (frame === lastFrame()) pause();
  update();
}

function play() {
  const rate = Number($('speed').value);
  if (mode === 'rts' && frame < lastFrame()) {
    const rates = { 30: 2, 150: 8, 600: 18, 2400: 36 };
    const stride = Math.max(1, Math.ceil((lastFrame() - frame) / 600));
    rtsPlayback = { from: frame, began: performance.now(), rate: rates[rate] * stride, cursor: frame };
  } else if (mode !== 'rts') {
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
    const occupied = currentSquad()?.units.filter(unit => unit.layer === 'ground')
      .flatMap(unit => terrain.rts.footprintCells(unit.position, unit.side)) ?? [];
    if (touched.some(cell => cell < 0 || occupied.includes(cell))) return;
  }
  if (!scenario) {
    if (enabled) terrain.buildings.add(id);
    else terrain.buildings.delete(id);
    invalidate();
    return;
  }
  const resume = Boolean(timer || rtsPlayback);
  pause();
  const edits = [...scenario.edits.filter(edit => edit.tick <= tick), { tick, id, enabled }];
  const moves = scenario.moves.filter(move => move.tick <= tick);
  const changes = scenario.changes.filter(change => change.tick <= tick);
  if (await loadRun({ ...scenario, edits, moves, changes }, frame) && (resume || frame < lastFrame())) play();
}

async function moveSelected(target) {
  if (working || !selected.size) return;
  pause();
  const at = frame;
  const tick = rtsTick();
  const scenario = run?.scenario ?? preview ?? makeScenario();
  if (tick > 50000 || scenario.moves.length >= 512) {
    failure = '回放已达到长度上限，重设地图后可重新开始。';
    update();
    return;
  }
  const mask = [...selected].reduce((bits, id) => bits | (1 << (id - 1)), 0);
  const moves = [...scenario.moves.filter(move => move.tick <= tick), { tick, target, mask }];
  const edits = scenario.edits.filter(edit => edit.tick <= tick);
  const changes = scenario.changes.filter(change => change.tick <= tick);
  if (await loadRun({ ...scenario, moves, edits, changes }, at) && frame < lastFrame()) play();
}

const tileFlags = tile => (tile.height ? 1 : 0) | (tile.ramp ? 2 : 0) | (tile.ground ? 4 : 0) | (tile.air ? 8 : 0);
const decodeTile = bits => ({ height: bits & 1, ramp: Boolean(bits & 2), ground: Boolean(bits & 4), air: Boolean(bits & 8) });

function syncTerrainAt(tick) {
  const scenario = run?.scenario;
  if (!scenario || mode !== 'rts') return;
  const next = new Map();
  const rejected = new Set(run.rejectedChanges);
  scenario.changes.forEach((change, index) => {
    if (change.kind === 0 && change.tick <= tick && !rejected.has(index)) next.set(change.id, change.value);
  });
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
  const scenario = run?.scenario ?? preview ?? makeScenario();
  if (!scenario.units.length) return;
  pause();
  const tick = rtsTick();
  const changes = scenario.changes.filter(change => change.tick <= tick);
  const offset = changes.length;
  changes.push(...items.map(item => ({ ...item, tick })));
  const branch = {
    ...scenario, changes, moves: scenario.moves.filter(move => move.tick <= tick),
    edits: scenario.edits.filter(edit => edit.tick <= tick),
  };
  if (await loadRun(branch, frame)) {
    if (run.rejectedChanges.some(index => index >= offset)) {
      failure = '部分修改会与现有单位或地形重叠，已跳过。';
      update();
    }
    if (frame < lastFrame()) play();
  }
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
  update();
  if (hit && selected.has(hit.id)) {
    $('footprint-unit').value = hit.id;
    updateUnitControls(currentSquad());
  }
}

function clearMarquee() {
  marquee = null;
  $('selection-box').hidden = true;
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

function paint(p, clearReplay = true) {
  const { grid, rts } = terrain;
  const id = grid.id(p);
  if (id < 0) return false;
  if (brush === 'start' || brush === 'goal') {
    if (!grid.open(id) || (rts && !rts.tile(p))) return false;
    terrain[brush] = p;
  } else if (rts && brush === 'building') {
    void editBuilding(id, p);
    return false;
  } else if (rts) {
    const changes = {
      wall: { ground: true }, air: { air: true }, cliff: { height: 1, ramp: false },
      ramp: { height: 1, ramp: true }, erase: { height: 0, ramp: false, ground: false, air: false },
    };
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
  if (event.button !== 0 && !(mode === 'rts' && event.button === 2)) return;
  if (mode === 'rts' && brush === 'select' && event.button === 0) {
    event.preventDefault();
    canvas.focus({ preventScroll: true });
    marquee = { ...canvasPoint(event), pointer: event.pointerId, extend: event.shiftKey, active: false };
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
  if (!['building', 'start', 'goal'].includes(brush)) {
    lastPaint = p;
    canvas.setPointerCapture(event.pointerId);
  }
  draw();
};
canvas.onpointermove = event => {
  if (marquee?.pointer === event.pointerId) {
    const rect = selectionRect(event);
    if (marquee.active) {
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
  const next = p && terrain.grid.id(p) >= 0 ? p : null;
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
  const { active, extend } = marquee;
  clearMarquee();
  if (!active) {
    const p = pointerCell(event);
    if (p) selectUnit(p, extend, event);
    return;
  }
  if (!extend) selected.clear();
  for (const unit of visualSquad().units) {
    const b = renderer.unitBounds(unit);
    if (b.x < rect.x + rect.width && b.x + b.width > rect.x &&
        b.y < rect.y + rect.height && b.y + b.height > rect.y) selected.add(unit.id);
  }
  update();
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
  if ($('unit-type').value === 'heavy') footprints.rts = 3;
  selected.clear(); invalidate(); refreshControls();
};
$('footprint-unit').onchange = () => updateUnitControls(currentSquad());
$('show-footprint').onchange = draw;
$('show-motion-lines').onchange = draw;
$('collision-side').onchange = event => {
  const id = Number($('footprint-unit').value);
  if (mode === 'rts' && id) {
    void applyChanges([{ kind: 1, id, value: Number(event.target.value) }]);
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
    worlds.set('rts', { ...resizeTerrain(terrain, terrain.grid.width, terrain.grid.height, false), view: terrain.view });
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
  worlds.set('rts', { ...resizeTerrain(terrain, width, height), view: {} });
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
  if (event.button !== 0 || mode === '3d') return;
  const point = minimap.locate(event);
  if (!point) return;
  renderer.focus(point.x, point.y);
  hover = null;
  draw();
};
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
  if (frame === lastFrame()) frame = 0;
  play();
};
$('next').onclick = async () => { pause(); if (run || await prepare()) advance(1); };
$('reset').onclick = () => { pause(); frame = 0; update(); };
$('timeline').oninput = event => { pause(); frame = Number(event.target.value); update(); };
$('speed').onchange = () => { if (timer || rtsPlayback) { pause(); play(); } };

switchWorld('2d');
void loadRun(null, Infinity);
new ResizeObserver(draw).observe(canvas);

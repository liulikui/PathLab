const rowHeight = 19;
const rulerHeight = 23;
const inset = 12;
const livePaintInterval = 80;

function milliseconds(ms) {
  return ms.toFixed(ms > 0 && ms < .1 ? 3 : 2) + ' ms';
}

function firstAtOrAfter(samples, tick) {
  let low = 0, high = samples.length;
  while (low < high) {
    const mid = (low + high) >>> 1;
    if (samples[mid][0] < tick) low = mid + 1;
    else high = mid;
  }
  return low;
}

const operationNames = {
  'movement / push': '检查并尝试局部推挤',
  'movement / yield': '被推挤后让出位置',
  'RtsMap::graph': '生成当前碰撞通行图',
  'Graph::neighbors': '检查下一步可通行的邻格',
  'Hierarchy::build': '构建分层索引',
  'Hierarchy::reachable slot': '从落点沿直线投影到可达区域',
  'Hierarchy::replan around blockage': '避开被占用的跨区口，重算抽象路线',
  'Hierarchy::refine replan': '在 3×3 分区内细化绕行后的首段',
  'Hierarchy::straight stage': '检查当前阶段点能否直达',
  'Hierarchy::portal shortcut': '在九宫格内尝试跳过门户',
  'Hierarchy::portal prefetch': '预取跨门户捷径',
  'RtsMap::occupancy_view': '读取预建地形与实时占格',
  'search / local stage repair': '在 3×3 分区内接回原路径阶段点',
  'search / local grid repair': '在局部窗口内接回原网格路径',
  'search / local formation recovery': '在局部区域调整集结位',
  'movement / passage reservation': '检查窄口通行预约',
  'movement / cooperative window': '检查未来四步的占格冲突',
  'RtsMap::can_step': '检查下一步的占格和地形',
  'Hierarchy::plan': '规划抽象路线',
  'Hierarchy::direct corridor': '检查可直达的分段路线',
  'Hierarchy::refine': '细化当前路径分段',
  'Hierarchy::prefetch': '提前细化下一段路径',
  'search / reachable flow': '计算可达区域并选择集结位',
  'search / segment detour': '为当前分段寻找绕行路线',
  'search / segment connectivity': '检查分段目标是否可达',
  'search / blocked segment repair': '修复受阻分段并尝试绕行',
  'search / A* fallback': '使用 A* 重算路径',
  'search / formation recovery': '编队停滞后重算或更换集结位',
};

export function makeSequencer($, onSeek) {
  const labels = $('unit-calls');
  const track = $('sequence-track');
  const scroll = $('sequence-scroll');
  const canvas = $('sequence-canvas');
  const ctx = canvas.getContext('2d');
  const cursor = $('sequence-cursor');
  const output = $('sequence-tick');
  const detail = $('sequence-detail');
  const fit = $('sequence-fit');
  let data, session, first = 0, end = 0, tick = 0, selected, pointer, width = 0;
  let start = 0, span = 1, inspected = null, queued, paintTimer, detailKey;
  const rows = new Map();
  const peaks = new Map();

  const trackWidth = () => Math.max(1, width - 2 * inset);
  const clamp = (value, min, max) => Math.max(min, Math.min(max, value));
  const fullSpan = () => Math.max(1, end - first);

  function xAt(value) {
    return inset + ((value - start) / span) * trackWidth();
  }

  function drawCursor() {
    const shown = queued ? Math.min(tick, end) : tick;
    const hidden = shown < start || shown > start + span;
    if (cursor.hidden !== hidden) cursor.hidden = hidden;
    const position = 'translateX(' + xAt(shown) + 'px)';
    if (cursor.style.transform !== position) cursor.style.transform = position;
    const value = '帧 ' + tick + ' / ' + (queued?.[1] ?? end);
    if (output.value !== value) output.value = value;
    const atFullSpan = span === fullSpan();
    if (fit.disabled !== atFullSpan) fit.disabled = atFullSpan;
  }

  function drawTracks() {
    if (width <= 2 * inset) return;
    const height = rulerHeight + Math.max(1, data?.length ?? 0) * rowHeight;
    const scale = Math.min(2, window.devicePixelRatio || 1);
    const pixelWidth = Math.round(width * scale), pixelHeight = Math.round(height * scale);
    if (canvas.width !== pixelWidth) canvas.width = pixelWidth;
    if (canvas.height !== pixelHeight) canvas.height = pixelHeight;
    if (canvas.style.height !== height + 'px') canvas.style.height = height + 'px';
    ctx.setTransform(scale, 0, 0, scale, 0, 0);
    ctx.fillStyle = '#10181e';
    ctx.fillRect(0, 0, width, height);
    for (let i = 0; i < data.length; i++) {
      ctx.fillStyle = data[i].id === selected ? '#1e3539' : i % 2 ? '#152027' : '#18242b';
      ctx.fillRect(0, rulerHeight + i * rowHeight + 1, width, rowHeight - 1);
    }
    const divisions = Math.max(1, Math.floor(width / 94));
    const spacing = Math.max(1, Math.ceil(span / divisions));
    ctx.font = '11px Consolas, monospace';
    for (let t = Math.ceil(start / spacing) * spacing; t <= Math.min(end, start + span); t += spacing) {
      const x = xAt(t);
      ctx.fillStyle = '#344750';
      ctx.fillRect(Math.round(x), rulerHeight - 4, 1, height - rulerHeight + 4);
      ctx.fillStyle = '#9bafb9';
      ctx.textAlign = t === 0 ? 'left' : x > width - 40 ? 'right' : 'center';
      ctx.fillText(String(t), x, 14);
    }
    for (const [i, group] of data.entries()) {
      const samples = group.samples ?? [];
      const peak = peaks.get(group.id);
      ctx.fillStyle = group.id === selected ? '#9ff6dd' : '#54c5ae';
      let pixel = -1, maxBar = 0;
      const base = rulerHeight + (i + 1) * rowHeight - 3;
      ctx.beginPath();
      for (let s = firstAtOrAfter(samples, start); s < samples.length && samples[s][0] <= start + span; s++) {
        const [at, ms] = samples[s];
        const bar = 2 + (rowHeight - 8) * (peak ? Math.sqrt(ms / peak) : 0);
        const x = Math.floor(xAt(at));
        if (x !== pixel) {
          if (pixel >= 0) ctx.rect(pixel, base - maxBar, 2, maxBar);
          pixel = x;
          maxBar = 0;
        }
        maxBar = Math.max(maxBar, bar);
      }
      if (pixel >= 0) ctx.rect(pixel, base - maxBar, 2, maxBar);
      ctx.fill();
      if (group.id === selected && inspected !== null && inspected >= start && inspected <= start + span) {
        ctx.strokeStyle = '#f5d17d';
        ctx.strokeRect(Math.round(xAt(inspected)) - 3, base - rowHeight + 6, 7, rowHeight - 4);
      }
    }
    drawCursor();
  }

  function select(id, at = null) {
    if (selected !== id) {
      for (const [unit, button] of rows) button.setAttribute('aria-pressed', String(unit === id));
    }
    selected = id;
    inspected = at;
    const group = data.find(item => item.id === selected);
    const calls = group?.calls ?? [];
    let title;
    const lines = [];
    if (at !== null && group) {
      const samples = group.samples ?? [];
      const sample = samples[firstAtOrAfter(samples, at)];
      title = '单位 ' + id + ' · 第 ' + at + ' 帧';
      if (sample?.[0] !== at) {
        lines.push('该帧没有寻路接口调用。');
      } else {
        title += ' · ' + sample[2] + ' 次 · ' + milliseconds(sample[1]);
        for (let i = 3; i + 2 < sample.length; i += 3) {
          const api = group.apis[sample[i]];
          lines.push((operationNames[api] ? operationNames[api] + '（' + api + '）' : api) +
            ' · ' + sample[i + 1] + ' 次 · ' + milliseconds(sample[i + 2] / 1000000));
        }
      }
    } else if (calls.length) {
      for (const call of calls) {
        lines.push(call.api + ' · ' + call.count + ' 次 · ' + milliseconds(call.ms));
      }
    } else {
      lines.push(end ? '该单位在本次回放中没有调用寻路接口。' : '右键下达移动指令后记录寻路调用。');
    }
    const key = [title, ...lines].join('\n');
    if (key !== detailKey) {
      detailKey = key;
      const items = lines.map(line => {
        const item = document.createElement('span');
        item.textContent = line;
        return item;
      });
      if (title) {
        const heading = document.createElement('strong');
        heading.textContent = title;
        items.unshift(heading);
      }
      detail.replaceChildren(...items);
    }
    drawTracks();
  }

  function anchorAt(clientX) {
    const { left } = track.getBoundingClientRect();
    return clamp((clientX - left - inset) / trackWidth(), 0, 1);
  }

  function seekPointer(event, row) {
    const at = start + span * anchorAt(event.clientX);
    // Zoom arithmetic can move an exact half-frame by a few floating-point ulps.
    let target = clamp(Math.round(at + 1e-8), first, end);
    if (row) {
      const samples = row.samples ?? [];
      const i = firstAtOrAfter(samples, at);
      const near = [samples[i - 1], samples[i]]
        .filter(sample => sample && sample[0] >= start && sample[0] <= start + span)
        .sort((a, b) => Math.abs(a[0] - at) - Math.abs(b[0] - at))[0];
      if (near && Math.abs(xAt(near[0]) - xAt(at)) <= 7) target = near[0];
      select(row.id, target);
    }
    onSeek(target);
  }

  track.onpointerdown = event => {
    flushData();
    if (event.button !== 0 || !data?.length) return;
    track.setPointerCapture(event.pointerId);
    pointer = { id: event.pointerId, x: event.clientX, dragged: false };
    const row = Math.floor((event.clientY - track.getBoundingClientRect().top - rulerHeight) / rowHeight);
    seekPointer(event, data[row]);
  };
  track.onpointermove = event => {
    if (pointer?.id !== event.pointerId) return;
    if (!pointer.dragged && Math.abs(event.clientX - pointer.x) < 4) return;
    pointer.dragged = true;
    seekPointer(event);
  };
  track.onlostpointercapture = () => { pointer = undefined; };
  track.addEventListener('wheel', event => {
    flushData();
    const pan = event.shiftKey || event.deltaX;
    if (!pan && !event.ctrlKey && scroll.scrollHeight > scroll.clientHeight) return;
    if (end === first) return;
    event.preventDefault();
    const pixels = (event.deltaX || event.deltaY) * (event.deltaMode === 1 ? 16 : event.deltaMode === 2 ? width : 1);
    if (pan) {
      start = clamp(start + pixels * span / trackWidth(), first, end - span);
    } else {
      const anchor = anchorAt(event.clientX);
      const oldSpan = span;
      span = clamp(oldSpan * Math.exp(clamp(pixels, -400, 400) / 300), Math.min(6, fullSpan()), fullSpan());
      start = clamp(start + (oldSpan - span) * anchor, first, end - span);
    }
    drawTracks();
  }, { passive: false });
  fit.onclick = () => {
    flushData();
    start = first;
    span = fullSpan();
    drawTracks();
  };
  new ResizeObserver(([entry]) => {
    const nextWidth = Math.round(entry.contentRect.width);
    if (width === nextWidth) return;
    width = nextWidth;
    if (data) drawTracks();
  }).observe(track);

  function flushData() {
    clearTimeout(paintTimer);
    paintTimer = undefined;
    if (!queued) return;
    const [groups, lastTick, oldestTick, sessionId] = queued;
    queued = undefined;
    const reset = sessionId !== session || !data;
    const showAll = span === fullSpan();
    const follow = Math.abs(start + span - end) < .001;
    const sameRows = groups.length === rows.size && groups.every(group => rows.has(group.id));
    data = groups;
    session = sessionId;
    first = oldestTick;
    end = lastTick;
    if (reset || showAll || span >= fullSpan()) {
      span = fullSpan();
      start = first;
    } else {
      start = follow ? end - span : clamp(start, first, end - span);
    }
    if (reset || (inspected !== null && inspected < first)) inspected = null;
    peaks.clear();
    if (!sameRows) rows.clear();
    for (const group of groups) {
      const calls = group.calls ?? [];
      peaks.set(group.id, (group.samples ?? []).reduce((peak, sample) => Math.max(peak, sample[1]), 0));
      if (!sameRows) {
        const button = document.createElement('button');
        button.type = 'button';
        button.className = 'sequence-label sequence-unit';
        const name = document.createElement('span');
        name.textContent = '单位 ' + group.id;
        button.append(name, document.createElement('span'));
        button.onclick = () => select(group.id);
        rows.set(group.id, button);
      }
      const row = rows.get(group.id);
      const total = calls.reduce((sum, call) => sum + call.count, 0) + ' 次 · ' +
        milliseconds(calls.reduce((sum, call) => sum + call.ms, 0));
      if (row.lastChild.textContent !== total) row.lastChild.textContent = total;
    }
    if (!sameRows) {
      labels.replaceChildren(...rows.values());
      for (const [id, button] of rows) button.setAttribute('aria-pressed', String(id === selected));
    }
    select(rows.has(selected) ? selected : groups[0]?.id, inspected);
  }

  return {
    setData(groups, lastTick, oldestTick = 0, sessionId) {
      if (!queued && groups === data && lastTick === end && oldestTick === first && sessionId === session) return;
      queued = [groups, lastTick, oldestTick, sessionId];
      if (!data || sessionId !== session || sessionId === undefined) flushData();
      else if (paintTimer === undefined) paintTimer = setTimeout(flushData, livePaintInterval);
    },
    seek(at) {
      if (tick === at) return;
      tick = at;
      drawCursor();
    },
  };
}

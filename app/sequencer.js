const rowHeight = 30;
const rulerHeight = 30;
const inset = 12;

function milliseconds(ms) {
  return ms.toFixed(ms > 0 && ms < .1 ? 3 : 2) + ' ms';
}

export function makeSequencer($, onSeek) {
  const labels = $('unit-calls');
  const track = $('sequence-track');
  const canvas = $('sequence-canvas');
  const ctx = canvas.getContext('2d');
  const cursor = $('sequence-cursor');
  const output = $('sequence-tick');
  const detail = $('sequence-detail');
  let data, end = 0, tick = 0, selected, pointer, width = 0;
  const rows = new Map();

  function xAt(value) {
    return inset + (end ? Math.min(1, value / end) : 0) * Math.max(1, width - 2 * inset);
  }

  function drawCursor() {
    cursor.style.left = xAt(tick) + 'px';
    output.value = '帧 ' + tick + ' / ' + end;
  }

  function drawTracks() {
    width = track.clientWidth;
    if (width <= 2 * inset) return;
    const height = rulerHeight + Math.max(1, data?.length ?? 0) * rowHeight;
    const scale = window.devicePixelRatio || 1;
    canvas.width = Math.round(width * scale);
    canvas.height = Math.round(height * scale);
    canvas.style.height = height + 'px';
    ctx.scale(scale, scale);
    ctx.fillStyle = '#10181e';
    ctx.fillRect(0, 0, width, height);
    for (let i = 0; i < data.length; i++) {
      ctx.fillStyle = data[i].id === selected ? '#1e3539' : i % 2 ? '#152027' : '#18242b';
      ctx.fillRect(0, rulerHeight + i * rowHeight + 1, width, rowHeight - 1);
    }
    const divisions = Math.max(1, Math.floor(width / 94));
    const spacing = Math.max(1, Math.ceil(end / divisions));
    ctx.font = '11px Consolas, monospace';
    for (let t = 0; t <= end; t += spacing) {
      const x = xAt(t);
      ctx.fillStyle = '#344750';
      ctx.fillRect(Math.round(x), 21, 1, height - 21);
      ctx.fillStyle = '#9bafb9';
      ctx.textAlign = t === 0 ? 'left' : x > width - 40 ? 'right' : 'center';
      ctx.fillText(String(t), x, 16);
    }
    for (const [i, group] of data.entries()) {
      const samples = group.samples ?? [];
      let peak = 0;
      for (const [, ms] of samples) peak = Math.max(peak, ms);
      ctx.fillStyle = group.id === selected ? '#9ff6dd' : '#54c5ae';
      for (const [at, ms] of samples) {
        const bar = 2 + (rowHeight - 8) * (peak ? Math.sqrt(ms / peak) : 0);
        ctx.fillRect(Math.floor(xAt(at)), rulerHeight + (i + 1) * rowHeight - bar - 3, 2, bar);
      }
    }
    drawCursor();
  }

  function select(id) {
    selected = id;
    for (const [unit, button] of rows) button.setAttribute('aria-pressed', String(unit === selected));
    const group = data.find(item => item.id === selected);
    const calls = group?.calls ?? [];
    detail.replaceChildren();
    if (calls.length) {
      for (const call of calls) {
        const item = document.createElement('span');
        item.textContent = call.api + ' · ' + call.count + ' 次 · ' + milliseconds(call.ms);
        detail.append(item);
      }
    } else {
      detail.textContent = end ? '该单位在本次回放中没有调用寻路接口。' : '右键下达移动指令后记录寻路调用。';
    }
    drawTracks();
  }

  function seekPointer(event) {
    const { left } = track.getBoundingClientRect();
    const ratio = (event.clientX - left - inset) / Math.max(1, width - 2 * inset);
    onSeek(Math.min(end, Math.max(0, Math.round(end * ratio))));
  }

  track.onpointerdown = event => {
    if (event.button !== 0 || !end) return;
    track.setPointerCapture(event.pointerId);
    pointer = event.pointerId;
    const row = Math.floor((event.clientY - track.getBoundingClientRect().top - rulerHeight) / rowHeight);
    if (data[row] && data[row].id !== selected) select(data[row].id);
    seekPointer(event);
  };
  track.onpointermove = event => { if (pointer === event.pointerId) seekPointer(event); };
  track.onlostpointercapture = () => { pointer = undefined; };
  new ResizeObserver(() => { if (data && track.clientWidth !== width) drawTracks(); }).observe(track);

  return {
    setData(groups, lastTick) {
      if (groups === data && lastTick === end) return;
      data = groups;
      end = lastTick;
      rows.clear();
      labels.replaceChildren(...groups.map(group => {
        const calls = group.calls ?? [];
        const button = document.createElement('button');
        button.type = 'button';
        button.className = 'sequence-label sequence-unit';
        const name = document.createElement('span');
        name.textContent = '单位 ' + group.id;
        const total = document.createElement('span');
        total.textContent = calls.reduce((sum, call) => sum + call.count, 0) + ' 次 · ' +
          milliseconds(calls.reduce((sum, call) => sum + call.ms, 0));
        button.append(name, total);
        button.onclick = () => select(group.id);
        rows.set(group.id, button);
        return button;
      }));
      select(rows.has(selected) ? selected : groups[0]?.id);
    },
    seek(at) {
      if (tick === at) return;
      tick = at;
      drawCursor();
    },
  };
}

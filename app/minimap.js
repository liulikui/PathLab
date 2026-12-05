export function makeMinimap(canvas) {
  const ctx = canvas.getContext('2d');
  const thumbnail = document.createElement('canvas');
  const bitmap = thumbnail.getContext('2d');
  let cachedGrid, revision, terrainRevision, buildingKey, box, lastDraw;

  return {
    draw(grid, view, start, goal, squad, rts, buildings) {
      if (!view || !canvas.clientWidth) return;
      const state = [grid, grid.revision, rts?.revision, buildings, start, goal, squad,
        view.x, view.y, view.width, view.height, canvas.width, canvas.height];
      if (lastDraw && state.every((value, index) => value === lastDraw[index])) return;
      lastDraw = state;
      const nextBuildingKey = rts ? [...buildings].join(',') : '';
      const precise = grid.size <= 65536;
      if (cachedGrid !== grid || revision !== grid.revision || terrainRevision !== rts?.revision ||
          buildingKey !== nextBuildingKey) {
        cachedGrid = grid;
        revision = grid.revision;
        terrainRevision = rts?.revision;
        buildingKey = nextBuildingKey;
        thumbnail.width = precise ? grid.width : grid.blocksWide;
        thumbnail.height = precise ? grid.height : grid.blocksHigh;
        const image = bitmap.createImageData(thumbnail.width, thumbnail.height);
        const obstacle = [74, 98, 112, 255], floor = [24, 44, 52, 255];
        const cliff = [45, 83, 79, 255], ramp = [71, 127, 104, 255], air = [104, 69, 111, 255];
        const both = [113, 71, 81, 255];
        for (let i = 0; i < thumbnail.width * thumbnail.height; i++) {
          const tile = rts && rts.tile(precise ? grid.point(i) :
            { x: (i % grid.blocksWide) * 16, y: Math.floor(i / grid.blocksWide) * 16 });
          const solid = precise ? !grid.open(i) : grid.blockCounts[i] > 0;
          image.data.set(tile?.ground && tile.air ? both : solid ? obstacle :
            tile?.air ? air : tile?.ramp ? ramp : tile?.height ? cliff : floor, i * 4);
        }
        bitmap.putImageData(image, 0, 0);
        if (rts) {
          bitmap.fillStyle = '#95643d';
          for (const id of buildings) {
            const { x, y } = grid.point(id);
            const scale = precise ? 1 : 1 / 16;
            bitmap.fillRect(x * scale, y * scale, Math.max(1, 2 * scale), Math.max(1, 2 * scale));
          }
        }
      }
      const w = canvas.width, h = canvas.height;
      const scale = Math.min((w - 8) / grid.width, (h - 8) / grid.height);
      const x = (w - grid.width * scale) / 2, y = (h - grid.height * scale) / 2;
      box = { x, y, scale, grid };
      ctx.clearRect(0, 0, w, h);
      ctx.imageSmoothingEnabled = false;
      ctx.drawImage(thumbnail, x, y, grid.width * scale, grid.height * scale);
      ctx.save();
      ctx.beginPath();
      ctx.rect(x, y, grid.width * scale, grid.height * scale);
      ctx.clip();
      ctx.strokeStyle = '#f5d17d';
      ctx.lineWidth = 1.5;
      const vw = Math.max(6, view.width * scale), vh = Math.max(6, view.height * scale);
      const vx = x + (view.x + view.width / 2) * scale - vw / 2;
      const vy = y + (view.y + view.height / 2) * scale - vh / 2;
      ctx.strokeRect(vx, vy, vw, vh);
      for (const [point, color] of [[start, '#61efbf'], [goal, '#ff837e']]) {
        if (!point) continue;
        ctx.fillStyle = color;
        ctx.beginPath();
        ctx.arc(x + (point.x + .5) * scale, y + (point.y + .5) * scale, 2.4, 0, Math.PI * 2);
        ctx.fill();
      }
      for (const unit of squad?.units ?? []) {
        ctx.fillStyle = unit.layer === 'air' ? '#9ab4ff' : '#61efbf';
        ctx.fillRect(x + (unit.position.x + .5) * scale - 1, y + (unit.position.y + .5) * scale - 1, 2, 2);
      }
      ctx.restore();
    },
    locate(event) {
      if (!box) return null;
      const rect = canvas.getBoundingClientRect();
      const x = ((event.clientX - rect.left) * canvas.width / rect.width - box.x) / box.scale;
      const y = ((event.clientY - rect.top) * canvas.height / rect.height - box.y) / box.scale;
      if (x < 0 || y < 0 || x >= box.grid.width || y >= box.grid.height) return null;
      return { x, y };
    },
  };
}

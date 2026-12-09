"use strict";

(() => {
  const el = (id) => document.getElementById(id);
  const panel = el("map-panel");
  const stage = el("map-stage");
  const canvas = el("map-canvas");
  const normalPoll = 2000;
  const stalePoseMs = 10000;
  const stampText = (stamp) => new Date(stamp).toLocaleString("zh-CN", {hour12: false});
  let grid = null, pose = null, bitmap = null;
  let semantic = null, stops = [], selectedId = null, selectedStop = null, hits = [];
  let semanticSignature = null;
  let notice = "", lastIntegrationStatus = "";
  let polling = false, timer = null;

  // The PNG is already vertically flipped. Invert the origin transform to get
  // a point in the grid, then account for canvas y increasing downwards.
  function gridPoint(xMetres, yMetres) {
    const dx = xMetres - grid.origin.x, dy = yMetres - grid.origin.y;
    const c = Math.cos(grid.origin.yaw), s = Math.sin(grid.origin.yaw);
    return {x: (c * dx + s * dy) / grid.resolution, y: (-s * dx + c * dy) / grid.resolution};
  }

  function locatePose() {
    if (!pose || !grid) return {message: "小车位姿待接入"};
    if (pose.frame_id !== grid.frame_id || pose.map_version !== grid.map_version) {
      return {message: "位姿的坐标系或地图版本不匹配"};
    }
    const age = Date.now() - Date.parse(pose.stamp);
    if (!Number.isFinite(age) || age < -stalePoseMs) return {message: "位姿时间异常，请核对设备时钟"};
    if (age > stalePoseMs) return {message: "位姿已过期 · 上次采集 " + stampText(pose.stamp)};
    const {x, y} = gridPoint(pose.x, pose.y);
    if (x < 0 || y < 0 || x >= grid.width || y >= grid.height) {
      return {message: "小车位姿位于当前地图边界外 · " + stampText(pose.stamp)};
    }
    return {x, y, heading: grid.origin.yaw - pose.yaw,
      message: "小车位姿：" + pose.x.toFixed(2) + " m，" + pose.y.toFixed(2) + " m · 朝向 " +
        (pose.yaw * 180 / Math.PI).toFixed(0) + "° · " + stampText(pose.stamp)};
  }

  function compatibleGrid() {
    return grid && bitmap && (!semantic || (semantic.map_version === grid.map_version && semantic.frame_id === grid.frame_id));
  }

  function drawGrid(ctx, w, h, point) {
    const scale = Math.min((w - 32) / grid.width, (h - 32) / grid.height);
    const left = (w - grid.width * scale) / 2, top = (h - grid.height * scale) / 2;
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(bitmap, left, top, grid.width * scale, grid.height * scale);
    if (point.x !== undefined && !notice) drawRobot(ctx, left + scale * point.x, top + scale * (grid.height - point.y), point.heading);
    return (xyz) => {
      const cell = gridPoint(xyz[0], xyz[1]);
      if (cell.x < 0 || cell.y < 0 || cell.x >= grid.width || cell.y >= grid.height) return null;
      return {x: left + cell.x * scale, y: top + (grid.height - cell.y) * scale};
    };
  }

  function drawRobot(ctx, x, y, heading) {
    ctx.save();
    ctx.translate(x, y);
    ctx.rotate(heading);
    ctx.beginPath();
    ctx.moveTo(11, 0);
    ctx.lineTo(-7, -6);
    ctx.lineTo(-4, 0);
    ctx.lineTo(-7, 6);
    ctx.closePath();
    ctx.fillStyle = "#087a66";
    ctx.fill();
    ctx.strokeStyle = "white";
    ctx.lineWidth = 1.5;
    ctx.stroke();
    ctx.restore();
  }

  // This is a metric plot when occupancy data is missing. The background
  // makes no claim about free space, obstacles or a traversable path.
  function drawCoordinates(ctx, w, h) {
    let minX = 0, maxX = 0, minY = 0, maxY = 0;
    const positions = semantic.objects.map(obj => obj.map_xyz_m).concat(stops.map(stop => [stop.x, stop.y]));
    for (const [x, y] of positions) {
      minX = Math.min(minX, x); maxX = Math.max(maxX, x);
      minY = Math.min(minY, y); maxY = Math.max(maxY, y);
    }
    const scale = Math.min((w - 80) / Math.max(2, maxX - minX), (h - 72) / Math.max(2, maxY - minY));
    if (!(scale > 0) || !Number.isFinite(scale)) return () => null;
    const midX = minX / 2 + maxX / 2, midY = minY / 2 + maxY / 2;
    const project = ([x, y]) => ({x: w / 2 + (x - midX) * scale, y: h / 2 - (y - midY) * scale});
    const origin = project([0, 0]);
    const step = 2 ** Math.ceil(Math.log2(48 / scale));
    const spacing = step * scale;
    ctx.fillStyle = "#eff5ef"; ctx.fillRect(0, 0, w, h);
    ctx.strokeStyle = "#dce6dc"; ctx.lineWidth = 1; ctx.beginPath();
    if (Number.isFinite(spacing) && spacing > 0) {
      for (let x = origin.x % spacing; x < w; x += spacing) { ctx.moveTo(x, 0); ctx.lineTo(x, h); }
      for (let y = origin.y % spacing; y < h; y += spacing) { ctx.moveTo(0, y); ctx.lineTo(w, y); }
    }
    ctx.stroke();
    ctx.strokeStyle = "#97b3a3"; ctx.beginPath();
    ctx.moveTo(origin.x, 0); ctx.lineTo(origin.x, h); ctx.moveTo(0, origin.y); ctx.lineTo(w, origin.y); ctx.stroke();
    ctx.font = "12px Segoe UI, sans-serif"; ctx.fillStyle = "#40634e";
    ctx.fillText("Y ↑", 10, 19); ctx.fillText("X →", w - 39, h - 12);
    ctx.fillText("每格 " + Number(step.toPrecision(3)) + " m", 10, h - 12);
    return project;
  }

  function draw() {
    hits = [];
    const hasGrid = compatibleGrid();
    const posePoint = locatePose();
    el("map-pose").hidden = !hasGrid;
    el("map-pose").textContent = posePoint.message;
    if (!hasGrid && !semantic) return;
    const w = canvas.clientWidth, h = canvas.clientHeight;
    if (w <= 80 || h <= 72) return;
    const dpr = Math.min(window.devicePixelRatio || 1, 3);
    const width = Math.round(w * dpr), height = Math.round(h * dpr);
    if (canvas.width !== width || canvas.height !== height) {
      canvas.width = width;
      canvas.height = height;
    }
    const ctx = canvas.getContext("2d");
    ctx.setTransform(width / w, 0, 0, height / h, 0, 0);
    ctx.clearRect(0, 0, w, h);
    const project = hasGrid ? drawGrid(ctx, w, h, posePoint) : drawCoordinates(ctx, w, h);
    if (!semantic) return;
    for (const obj of semantic.objects) {
      const point = project(obj.map_xyz_m);
      if (point && Number.isFinite(point.x) && Number.isFinite(point.y)) hits.push({...point, obj});
    }
    for (const stop of stops) {
      const point = project([stop.x, stop.y]);
      if (point && Number.isFinite(point.x) && Number.isFinite(point.y)) hits.push({...point, stop});
    }
    // Draw the selected marker last, even if two physical objects overlap.
    const isSelected = hit => hit.obj ? hit.obj.object_id === selectedId : hit.stop.stop_id === selectedStop;
    hits.sort((a, b) => Number(isSelected(a)) - Number(isSelected(b)));
    const labels = [];
    for (const hit of hits) {
      const {x, y, obj, stop} = hit;
      const active = isSelected(hit);
      if (active) {
        ctx.beginPath(); ctx.arc(x, y, 16, 0, Math.PI * 2);
        ctx.fillStyle = "#cf842452"; ctx.fill(); ctx.strokeStyle = "#985211"; ctx.lineWidth = 1.5; ctx.stroke();
      }
      ctx.beginPath();
      if (stop) {
        ctx.moveTo(x, y - 8); ctx.lineTo(x + 8, y); ctx.lineTo(x, y + 8); ctx.lineTo(x - 8, y); ctx.closePath();
      } else {
        ctx.arc(x, y, active ? 9 : 7, 0, Math.PI * 2);
      }
      ctx.fillStyle = active ? "#8e4c0b" : stop ? "#43668b" : "#21664e"; ctx.fill();
      ctx.strokeStyle = "white"; ctx.lineWidth = 2; ctx.stroke();
      // On dense maps the interactive list provides the complete set of IDs.
      if (hits.length > 80 && !active) continue;
      ctx.font = (active ? "bold " : "") + "12px Segoe UI, sans-serif";
      const label = obj ? "#" + obj.id : String(stop.label || stop.stop_id).slice(0, 22);
      const width = ctx.measureText(label).width;
      const positions = [[x + 10, y - 9], [x - width - 10, y - 9], [x + 10, y + 19], [x - width - 10, y + 19]];
      const place = positions.find(([px, py]) => px >= 2 && py >= 12 && px + width <= w - 2 && py <= h - 2 &&
        !hits.some(other => other !== hit && other.x > px - 9 && other.x < px + width + 9 && other.y > py - 20 && other.y < py + 9) &&
        !labels.some(box => box.x < px + width + 2 && box.right > px - 2 && Math.abs(box.y - py) < 15));
      if (!place && !active) continue;
      const [tx, ty] = place || [Math.max(2, Math.min(w - width - 2, x + 10)), Math.max(12, y - 9)];
      labels.push({x: tx, right: tx + width, y: ty});
      ctx.lineWidth = 3; ctx.strokeText(label, tx, ty);
      ctx.fillStyle = "#213f30"; ctx.fillText(label, tx, ty);
    }
  }

  function selectObject(id) {
    const obj = semantic?.objects.find((item) => item.object_id === id);
    if (!obj) return;
    selectedId = id;
    selectedStop = null;
    for (const button of el("scene-list").children) button.setAttribute("aria-pressed", String(button.dataset.id === id));
    const xyz = obj.map_xyz_m.map(v => v.toFixed(2)).join("，");
    const detail = [(obj.label || obj.category) + " #" + obj.id, "XYZ (" + xyz + ") m"];
    if (Number.isFinite(obj.confidence)) detail.push("置信度 " + Math.round(obj.confidence * 100) + "%");
    if (Number.isInteger(obj.observations)) detail.push(obj.observations + " 次观测");
    if (obj.observed_at) detail.push("最后观测 " + stampText(obj.observed_at));
    el("object-details").textContent = detail.join(" · ");
    draw();
    if (compatibleGrid() && !hits.some(hit => hit.obj?.object_id === id)) el("object-details").append(" · 超出当前栅格范围");
  }

  function selectStop(id) {
    const stop = stops.find(s => s.stop_id === id);
    if (!stop) return;
    selectedId = null;
    selectedStop = id;
    for (const button of el("scene-list").children) button.setAttribute("aria-pressed", String(button.dataset.stop === id));
    el("object-details").textContent = (stop.label || stop.stop_id) + " · XY (" + stop.x.toFixed(2) + "，" +
      stop.y.toFixed(2) + ") m · 朝向 " + (stop.yaw * 180 / Math.PI).toFixed(0) + "° · 仅预览停靠点";
    draw();
    if (compatibleGrid() && !hits.some(hit => hit.stop?.stop_id === id)) el("object-details").append(" · 超出当前栅格范围");
  }

  function showObjects({semantic: snapshot, waypoints}) {
    const signature = JSON.stringify([snapshot, waypoints]);
    if (signature === semanticSignature) return;
    semanticSignature = signature;
    const sameRun = semantic && semantic.map_version === snapshot?.map_version && semantic.frame_id === snapshot?.frame_id;
    const oldId = sameRun ? selectedId : null, oldStop = sameRun ? selectedStop : null;
    const focused = document.activeElement;
    const focusKey = el("scene-list").contains(focused) ? {...focused.dataset} : null;
    semantic = snapshot;
    stops = semantic && waypoints?.map_version === semantic.map_version && waypoints.frame_id === semantic.frame_id ? waypoints.stops : [];
    selectedId = null;
    selectedStop = null;
    el("scene-objects").hidden = !semantic;
    const list = el("scene-list");
    list.replaceChildren();
    for (const obj of semantic?.objects || []) {
      const btn = document.createElement("button");
      btn.className = "scene-choice"; btn.type = "button";
      btn.textContent = (obj.label || obj.category) + " #" + obj.id;
      btn.dataset.id = obj.object_id;
      btn.setAttribute("aria-pressed", "false");
      btn.addEventListener("click", () => selectObject(obj.object_id));
      list.append(btn);
    }
    for (const stop of stops) {
      const btn = document.createElement("button");
      btn.className = "scene-choice"; btn.type = "button";
      btn.textContent = "◇ " + (stop.label || stop.stop_id);
      btn.dataset.stop = stop.stop_id;
      btn.setAttribute("aria-pressed", "false");
      btn.addEventListener("click", () => selectStop(stop.stop_id));
      list.append(btn);
    }
    el("scene-count").textContent = (semantic?.objects.length ?? 0) + " 个物体" + (stops.length ? " · " + stops.length + " 个停靠点" : "");
    el("object-details").textContent = semantic?.objects.length ? "选择物体查看坐标和观测记录。" : "本次地图没有记录物体。";
    show();
    if (oldId !== null) selectObject(oldId);
    else if (oldStop !== null) selectStop(oldStop);
    if (sameRun && focusKey) {
      const key = focusKey.id ? "id" : "stop";
      Array.from(list.children).find(btn => btn.dataset[key] === focusKey[key])?.focus({preventScroll: true});
    }
  }

  function show() {
    const hasGrid = Boolean(compatibleGrid());
    const hasMap = Boolean(hasGrid || semantic);
    const status = el("map-status");
    let label = "待接入";
    if (hasGrid) label = Date.now() - Date.parse(grid.stamp) > 30000 ? "上次地图" : "已收到地图";
    if (semantic) label = hasGrid ? "语义叠加" : "物体坐标图";
    if (notice && !semantic) label = "等待更新";
    status.textContent = label;
    status.className = "badge " + (semantic || label === "已收到地图" ? "success" : "pending");
    el("map-empty").hidden = hasMap;
    canvas.hidden = !hasMap;
    el("grid-legend").hidden = !hasGrid;
    el("map-notice").hidden = !notice;
    el("map-notice").textContent = notice;
    el("map-meta").textContent = hasGrid ?
      "版本 " + grid.map_version + " · 坐标系 " + grid.frame_id + " · " + grid.width + " × " +
      grid.height + " 格 · " + grid.resolution + " 米/格 · 地图采集 " + stampText(grid.stamp) :
      semantic ? "版本 " + semantic.map_version + " · 坐标系 " + semantic.frame_id +
        (grid ? " · 栅格与语义地图版本或坐标系不匹配，单独显示物体坐标" : " · 导入同版本占据栅格可查看教室平面") :
        "等待建图端的二维占据栅格";
    draw();
  }

  function setIntegrationStatus() {
    const mapState = grid ? "received" : "waiting";
    const poseState = pose ? "received" : "waiting";
    const key = [mapState, poseState].join("/");
    if (key !== lastIntegrationStatus) {
      lastIntegrationStatus = key;
      window.dispatchEvent(new CustomEvent("sense-map-status", {detail: {map: mapState, pose: poseState}}));
    }
  }

  function assignMap(nextGrid, nextPose, nextBitmap) {
    if (bitmap && bitmap !== nextBitmap) bitmap.close();
    grid = nextGrid;
    pose = nextPose;
    bitmap = nextBitmap;
    notice = "";
    setIntegrationStatus();
    show();
  }

  async function refresh() {
    if (polling || document.hidden) return;
    clearTimeout(timer);
    polling = true;
    try {
      const signal = AbortSignal.timeout(6500);
      const res = await fetch("/api/map", {cache: "no-store", signal});
      if (!res.ok) throw new Error();
      const state = await res.json();
      const next = state.grid;
      if (next === null) {
        assignMap(null, null, null);
      } else if (grid && next.revision === grid.revision && next.stamp === grid.stamp &&
                 next.map_version === grid.map_version && next.frame_id === grid.frame_id) {
        assignMap(next, state.pose, bitmap);
      } else {
        const frame = await fetch("/api/map/image?revision=" + encodeURIComponent(next.revision),
          {cache: "no-store", signal});
        if (frame.status === 409) {
          notice = grid ? "正在同步新版本，暂时保留上一帧地图。" : "地图已更新，正在获取最新版本。";
          show();
        } else {
          if (!frame.ok) throw new Error();
          const image = await createImageBitmap(await frame.blob());
          if (image.width !== next.width || image.height !== next.height) {
            image.close();
            throw new Error();
          }
          assignMap(next, state.pose, image);
        }
      }
    } catch {
      notice = grid ? "地图数据暂不可用，当前保留上一帧，正在重试。" : "未能取得地图数据，正在重试。";
      show();
    } finally {
      polling = false;
      if (!document.hidden) timer = setTimeout(refresh, normalPoll);
    }
  }

  el("map-expand").addEventListener("click", () => {
    const expanded = panel.classList.toggle("is-expanded");
    el("map-expand").setAttribute("aria-expanded", String(expanded));
    el("map-expand").textContent = expanded ? "收起视图" : "展开视图";
  });
  window.addEventListener("sense-scene-loaded", ({detail}) => { if (!detail.frameOnly) showObjects(detail); });
  window.addEventListener("sense-grid-imported", refresh);
  window.addEventListener("sense-select-object", ({detail}) => {
    if (semantic && detail.version === semantic.map_version) selectObject(detail.objectId);
  });
  window.addEventListener("sense-select-stop", ({detail}) => {
    if (semantic && detail.version === semantic.map_version) selectStop(detail.id);
  });
  canvas.addEventListener("click", (event) => {
    const rect = canvas.getBoundingClientRect();
    const x = event.clientX - rect.left, y = event.clientY - rect.top;
    let nearest = null, best = 17;
    for (const hit of hits) {
      const distance = Math.hypot(hit.x - x, hit.y - y);
      if (distance <= best) { nearest = hit; best = distance; }
    }
    if (nearest?.obj) selectObject(nearest.obj.object_id);
    else if (nearest?.stop) selectStop(nearest.stop.stop_id);
  });
  new ResizeObserver(draw).observe(stage);
  document.addEventListener("visibilitychange", () => {
    clearTimeout(timer);
    if (!document.hidden) refresh();
  });
  refresh();
})();

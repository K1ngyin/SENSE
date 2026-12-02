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
  let notice = "", lastIntegrationStatus = "";
  let polling = false, timer = null;

  // The PNG is already vertically flipped. Invert the origin transform to get
  // a point in the grid, then account for canvas y increasing downwards.
  function locatePose() {
    if (!pose || !grid) return {message: "小车位姿待接入"};
    if (pose.frame_id !== grid.frame_id || pose.map_version !== grid.map_version) {
      return {message: "位姿的坐标系或地图版本不匹配"};
    }
    const age = Date.now() - Date.parse(pose.stamp);
    if (!Number.isFinite(age) || age < -stalePoseMs) return {message: "位姿时间异常，请核对设备时钟"};
    if (age > stalePoseMs) return {message: "位姿已过期 · 上次采集 " + stampText(pose.stamp)};
    const dx = pose.x - grid.origin.x, dy = pose.y - grid.origin.y;
    const c = Math.cos(grid.origin.yaw), s = Math.sin(grid.origin.yaw);
    const x = (c * dx + s * dy) / grid.resolution;
    const y = (-s * dx + c * dy) / grid.resolution;
    if (x < 0 || y < 0 || x >= grid.width || y >= grid.height) {
      return {message: "小车位姿位于当前地图边界外 · " + stampText(pose.stamp)};
    }
    return {x, y, heading: grid.origin.yaw - pose.yaw,
      message: "小车位姿：" + pose.x.toFixed(2) + " m，" + pose.y.toFixed(2) + " m · 朝向 " +
        (pose.yaw * 180 / Math.PI).toFixed(0) + "° · " + stampText(pose.stamp)};
  }

  function draw() {
    const point = locatePose();
    el("map-pose").textContent = point.message;
    if (!grid || !bitmap) return;
    const w = canvas.clientWidth, h = canvas.clientHeight;
    if (w <= 32 || h <= 32) return;
    const dpr = Math.min(window.devicePixelRatio || 1, 3);
    const width = Math.round(w * dpr), height = Math.round(h * dpr);
    if (canvas.width !== width || canvas.height !== height) {
      canvas.width = width;
      canvas.height = height;
    }
    const ctx = canvas.getContext("2d");
    ctx.setTransform(width / w, 0, 0, height / h, 0, 0);
    ctx.clearRect(0, 0, w, h);
    const scale = Math.min((w - 32) / grid.width, (h - 32) / grid.height);
    const left = (w - grid.width * scale) / 2, top = (h - grid.height * scale) / 2;
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(bitmap, left, top, grid.width * scale, grid.height * scale);
    if (point.x === undefined || notice) return;
    ctx.save();
    ctx.translate(left + scale * point.x, top + scale * (grid.height - point.y));
    ctx.rotate(point.heading);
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

  function show() {
    const hasMap = Boolean(grid);
    const status = el("map-status");
    let label = "待接入";
    if (hasMap) label = Date.now() - Date.parse(grid.stamp) > 30000 ? "上次地图" : "已收到地图";
    if (notice) label = "等待更新";
    status.textContent = label;
    status.className = "badge " + (label === "已收到地图" ? "success" : "pending");
    el("map-empty").hidden = hasMap;
    canvas.hidden = !hasMap;
    el("map-notice").hidden = !notice;
    el("map-notice").textContent = notice;
    el("map-meta").textContent = hasMap ?
      "版本 " + grid.map_version + " · 坐标系 " + grid.frame_id + " · " + grid.width + " × " +
      grid.height + " 格 · " + grid.resolution + " 米/格 · 地图采集 " + stampText(grid.stamp) :
      "数据源：建图端二维占据栅格";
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
  new ResizeObserver(draw).observe(stage);
  document.addEventListener("visibilitychange", () => {
    clearTimeout(timer);
    if (!document.hidden) refresh();
  });
  refresh();
})();

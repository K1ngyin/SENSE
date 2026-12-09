"use strict";

(() => {
  const el = (id) => document.getElementById(id);
  const actions = ["scene-sample", "scene-import", "grid-import", "stops-import"];
  let requestSequence = 0;
  let revision = null;
  let lastState = null;
  let timer, checking = false, importing = false, reloadAfterImport = false;
  let cameraUpdating = false;
  const pollDelay = () => cameraUpdating ? 1000 : 3000;

  function feedback(text, failed = false) {
    const note = el("scene-feedback");
    note.hidden = !text;
    note.classList.toggle("failed", failed);
    note.textContent = text;
  }

  async function read(url, options = {}) {
    const response = await fetch(url, {cache: "no-store", signal: AbortSignal.timeout(10000), ...options});
    const data = await response.json();
    if (!response.ok) throw new Error(data.error || "服务未能接收文件。");
    return data;
  }

  function publish(state, replace, frameOnly = false) {
    if (!Object.hasOwn(state, "semantic") || !Object.hasOwn(state, "frame")) {
      throw new Error("服务返回的记录格式不完整。");
    }
    revision = state.revision;
    lastState = state;
    window.dispatchEvent(new CustomEvent("sense-scene-loaded", {detail: {...state, replace, frameOnly}}));
  }

  async function importData(url, file) {
    if (importing) return;
    const sequence = ++requestSequence;
    importing = true;
    actions.forEach((id) => { el(id).disabled = true; });
    feedback("正在读取记录…");
    try {
      const isGrid = url === "/api/map/archive";
      if (file && file.size > (isGrid ? 6 : 4) * 1024 * 1024) {
        throw new Error("文件过大，请选择单次运行的 JSON 记录。");
      }
      // Forward the original JSON text to preserve board nanosecond timestamps.
      const body = file ? (await file.text()).replace(/^\uFEFF/, "") : "{}";
      const state = await read(url, {method: "POST", headers: {"Content-Type": "application/json"}, body});
      if (isGrid) {
        window.dispatchEvent(new Event("sense-grid-imported"));
        feedback("占据栅格已接收。");
      } else {
        if (sequence === requestSequence) publish(state, true);
        feedback(url.endsWith("/waypoints") ? "已载入本次地图的 " + state.waypoints.stops.length + " 个过道停靠点。" :
          "已载入建图记录 " + state.semantic.map_version + " · " + state.semantic.objects.length + " 个地图对象");
      }
    } catch (error) {
      feedback("载入失败 · " + (error instanceof SyntaxError ? "请检查文件和服务响应格式。" : error.message), true);
    } finally {
      importing = false;
      actions.forEach((id) => { el(id).disabled = false; });
      if (reloadAfterImport) {
        reloadAfterImport = false;
        reload();
      }
    }
  }
  el("scene-sample").addEventListener("click", () => importData("/api/scene/sample", null));
  for (const [buttonId, inputId, path] of [
    ["scene-import", "scene-file", "/api/scene/semantic"], ["grid-import", "grid-file", "/api/map/archive"],
    ["stops-import", "stops-file", "/api/scene/waypoints"],
  ]) {
    el(buttonId).addEventListener("click", () => el(inputId).click());
    el(inputId).addEventListener("change", (event) => {
      const file = event.target.files[0];
      event.target.value = "";
      if (file) importData(path, file);
    });
  }
  async function reload() {
    if (importing) {
      reloadAfterImport = true;
      return;
    }
    const sequence = ++requestSequence;
    try {
      const state = await read("/api/scene");
      if (sequence === requestSequence) publish(state, false);
    } catch {
      if (sequence === requestSequence) feedback("暂时无法读取建图记录，可以重新载入样例或导入文件。", true);
    }
  }
  async function checkVersion() {
    if (checking || document.hidden) return;
    checking = true;
    clearTimeout(timer);
    let failed = false;
    try {
      if (!importing) {
        const base = revision;
        const sequence = requestSequence;
        const latest = await read("/api/scene/version" + (base === null ? "" : "?after=" + encodeURIComponent(base)));
        if (!document.hidden && !importing && sequence === requestSequence && revision === base && latest.revision !== base) {
          if (lastState && Object.hasOwn(latest, "frame")) publish({...lastState, ...latest}, false, true);
          else await reload();
        }
      }
    } catch {
      failed = true;
    } finally {
      checking = false;
      if (!document.hidden) timer = setTimeout(checkVersion, failed ? 6000 : pollDelay());
    }
  }
  document.addEventListener("visibilitychange", () => {
    clearTimeout(timer);
    if (!document.hidden) checkVersion();
  });
  window.addEventListener("sense-reload-scene", reload);
  window.addEventListener("sense-camera-status", ({detail}) => {
    cameraUpdating = detail.state === "first" || detail.state === "updating";
  });
  window.addEventListener("sense-frame-updated", () => {
    requestSequence++;
    reload();
  });
  reload().finally(() => { if (!document.hidden) timer = setTimeout(checkVersion, pollDelay()); });
})();

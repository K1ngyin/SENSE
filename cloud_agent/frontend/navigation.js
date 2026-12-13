const page = document.querySelector("[data-navigation]").dataset.navigation;
const mapSelect = document.getElementById("slam-map");
const error = document.getElementById("error");
let catalog;

function notice(text = "") {
  error.textContent = text;
  error.hidden = !text;
}

function logEvent(action, fields = {}) {
  void api("/api/navigation/events", {action, ...fields}).catch(() => {});
}

async function loadMaps() {
  catalog = await api("/api/navigation/maps");
  const maps = catalog.maps.filter(map => page === "language" || map.can_navigate);
  mapSelect.replaceChildren(new Option(maps.length ? "选择 SLAM 地图" : "没有可用地图", ""));
  for (const map of maps) mapSelect.add(new Option(map.name, map.id));
  mapSelect.disabled = !maps.length;
}

function manualNavigation() {
  const start = document.getElementById("start-navigation");
  const stop = document.getElementById("stop-navigation");
  const badge = document.getElementById("navigation-state");
  const labels = {starting: "启动中", running: "导航已启动", stopping: "结束中", stopped: "已结束", failed: "启动失败"};
  let session = null;
  let connected = false;
  let pending = false;
  let polling = false;

  function render() {
    const run = session?.mode === "navigation" ? session : null;
    if (run?.active) mapSelect.value = run.selected_map;
    const blocked = !catalog?.motion_enabled;
    mapSelect.disabled = !catalog || Boolean(session?.active) || mapSelect.options.length <= 1;
    start.disabled = !connected || pending || blocked || Boolean(session?.active) || !mapSelect.value;
    stop.disabled = !connected || pending || !run?.active || run.phase === "stopping";
    const text = connected ? labels[run?.phase] || (blocked ? "运动权限关闭" : session?.active ? "其他功能运行中" : "待启动") : "连接中";
    if (badge.textContent !== text) badge.textContent = text;
    badge.dataset.active = String(Boolean(run?.active));
    badge.dataset.phase = run?.phase || "";
  }

  function showSession(run) {
    if (run?.mode === "navigation" && run.phase === "failed" && session?.phase !== "failed") notice(run.message);
    session = run;
  }

  async function refresh() {
    if (pending || polling) return;
    polling = true;
    try {
      if (!catalog) await loadMaps();
      const run = await api("/api/bags/state");
      if (pending) return;
      showSession(run);
      if (!connected && session?.phase !== "failed") notice();
      connected = true;
    } catch (failure) {
      if (pending) return;
      connected = false;
      notice(failure.message);
    } finally {
      polling = false;
      render();
    }
  }

  async function changeSession(path, payload) {
    if (pending) return;
    pending = true;
    notice();
    render();
    try {
      showSession(await api(path, payload));
    } catch (failure) {
      notice(failure.message);
    } finally {
      pending = false;
      render();
    }
  }

  mapSelect.addEventListener("change", () => {
    logEvent("select_manual_map", {map_id: mapSelect.value});
    render();
  });
  start.addEventListener("click", () => changeSession("/api/navigation/start", {map_id: mapSelect.value}));
  stop.addEventListener("click", () => changeSession("/api/navigation/stop", {run_id: session.id}));
  logEvent("open_manual_navigation");
  void refresh();
  setInterval(refresh, 1250);
}

function languageNavigation() {
  const image = document.getElementById("semantic-image");
  const imageStatus = document.getElementById("semantic-status");
  const input = document.getElementById("instruction");
  const send = document.getElementById("send-command");
  const conversation = document.getElementById("conversation");

  image.addEventListener("load", () => {
    image.hidden = false;
    imageStatus.hidden = true;
  });
  image.addEventListener("error", () => {
    image.hidden = true;
    imageStatus.hidden = false;
    imageStatus.textContent = "语义预览加载失败";
  });
  mapSelect.addEventListener("change", () => {
    const map = catalog.maps.find(item => item.id === mapSelect.value);
    logEvent("select_language_map", {map_id: mapSelect.value});
    image.hidden = true;
    imageStatus.hidden = false;
    send.disabled = !map;
    if (map?.has_preview) {
      imageStatus.textContent = "正在读取语义地图…";
      image.src = "/api/navigation/preview?" + new URLSearchParams({map_id: map.id});
    } else {
      image.removeAttribute("src");
      imageStatus.textContent = map ? "此地图没有语义 PNG" : "请选择地图";
    }
  });
  document.getElementById("command-form").addEventListener("submit", event => {
    event.preventDefault();
    const instruction = input.value.trim();
    if (!instruction || !mapSelect.value) return;
    const message = document.createElement("p");
    message.className = "command-message";
    message.textContent = instruction;
    conversation.append(message);
    conversation.scrollTop = conversation.scrollHeight;
    logEvent("preview_navigation_command", {map_id: mapSelect.value, instruction});
    input.value = "";
    input.focus();
  });
  logEvent("open_language_navigation");
  void loadMaps().catch(failure => notice(failure.message));
}

if (page === "manual") manualNavigation();
else languageNavigation();

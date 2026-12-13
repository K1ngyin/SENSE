const panes = [...document.querySelectorAll("[data-mode]")].map(section => ({
  mode: section.dataset.mode,
  select: section.querySelector("select"),
  start: section.querySelector("[data-start]"),
  stop: section.querySelector("[data-stop]"),
  status: section.querySelector(".status"),
  map: section.querySelector(".map-path"),
  recording: section.querySelector(".recording-path"),
}));
const error = document.getElementById("error");
const labels = {
  starting: "启动中", running: "运行中", saving: "保存地图中",
  stopping: "结束中", stopped: "已结束", complete: "已完成", failed: "运行失败",
};

let current = null;
let loaded = false;
let exploreEnabled = false;
let connected = false;
let pending = false;
let polling = false;

async function api(path, body) {
  const options = {cache: "no-store"};
  if (body !== undefined) {
    options.method = "POST";
    options.headers = {"Content-Type": "application/json"};
    options.body = JSON.stringify(body);
  }
  const response = await fetch(path, options);
  if (!response.ok) {
    const detail = await response.json().catch(() => ({}));
    throw new Error(typeof detail.detail === "string" ? detail.detail : "请求失败");
  }
  return response.status === 204 ? null : response.json();
}

function notice(text = "") {
  error.textContent = text;
  error.hidden = !text;
}

function render() {
  const active = Boolean(current?.active);
  for (const pane of panes) {
    const run = current?.mode === pane.mode ? current : null;
    if (pane.select && run?.active && pane.select.value !== run.bag) {
      if (![...pane.select.options].some(option => option.value === run.bag)) {
        pane.select.add(new Option(run.bag, run.bag));
      }
      pane.select.value = run.bag;
    }
    const ready = connected && loaded && !pending;
    const motionLocked = pane.mode === "explore" && !exploreEnabled;
    if (pane.select) pane.select.disabled = !ready || active || pane.select.options.length <= 1;
    pane.start.disabled = !ready || active || motionLocked || (pane.select !== null && !pane.select.value);
    pane.stop.disabled = !ready || !run?.active || run.phase === "stopping";
    let status = labels[run?.phase] || "待启动";
    if (run?.phase === "running" && pane.mode === "record") status = "录制中";
    if (run?.phase === "running" && pane.mode === "explore") status = "探索与录制中";
    if (!run && motionLocked) status = "运动权限关闭";
    const text = connected ? status : "连接中";
    if (pane.status.textContent !== text) pane.status.textContent = text;
    pane.status.dataset.active = String(Boolean(run?.active));
    pane.status.dataset.phase = run?.phase || "";
    if (pane.recording) {
      pane.recording.hidden = !run?.recording_path;
      pane.recording.textContent = run?.recording_path ? "Rosbag " + run.recording_path : "";
    }
    if (pane.map) {
      pane.map.hidden = !run?.map_path;
      if (run?.semantic_map_path) {
        const directory = run.semantic_map_path.slice(0, run.semantic_map_path.lastIndexOf("/") + 1);
        pane.map.textContent = "栅格与语义地图已保存到 " + directory;
      } else {
        pane.map.textContent = run?.map_path ? "地图已保存到 " + run.map_path : "";
      }
    }
  }
}

function showBags(bags) {
  for (const pane of panes) {
    if (!pane.select) continue;
    const selected = pane.select.value;
    const options = bags.filter(bag => pane.mode === "playback" || bag.can_rebuild);
    const prompt = options.length ? "选择 rosbag" : "没有可用的 rosbag";
    pane.select.replaceChildren(new Option(prompt, ""));
    for (const bag of options) {
      const minutes = Math.floor(bag.duration / 60);
      const seconds = String(bag.duration % 60).padStart(2, "0");
      pane.select.add(new Option(bag.name + " · " + minutes + ":" + seconds, bag.name));
    }
    if (options.some(bag => bag.name === selected)) pane.select.value = selected;
  }
}

async function refresh() {
  if (polling || pending) return;
  polling = true;
  try {
    if (!loaded) {
      const catalog = await api("/api/bags");
      exploreEnabled = catalog.explore_enabled;
      showBags(catalog.bags);
      loaded = true;
    }
    const run = await api("/api/bags/state");
    if (!pending) {
      if (!connected || (run?.phase === "failed" && current?.phase !== "failed")) {
        notice(run?.message);
      }
      if (current?.active && !run?.active && run?.recording_path) loaded = false;
      current = run;
      connected = true;
    }
  } catch {
    connected = false;
    notice("无法连接计算板");
  } finally {
    polling = false;
    render();
  }
}

async function action(path, body) {
  pending = true;
  notice();
  render();
  try {
    current = await api(path, body);
  } catch (failure) {
    notice(failure.message);
  } finally {
    pending = false;
    render();
  }
}

for (const pane of panes) {
  pane.select?.addEventListener("change", () => {
    render();
    void api("/api/bags/events", {action: "select_bag", mode: pane.mode, bag: pane.select.value}).catch(() => {});
  });
  pane.start.addEventListener("click", () => {
    const body = {mode: pane.mode};
    if (pane.select) body.bag = pane.select.value;
    return action("/api/bags/start", body);
  });
  pane.stop.addEventListener("click", () => action("/api/bags/stop", {run_id: current.id}));
}

void api("/api/bags/events", {action: "page_opened"}).catch(() => {});
void refresh();
setInterval(refresh, 1250);

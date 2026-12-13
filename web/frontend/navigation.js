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
  const labels = {starting: "启动中", building: "构建 ROS 节点中", running: "导航已启动", stopping: "结束中", stopped: "已结束", failed: "启动失败"};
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
  const finish = document.getElementById("finish-command");
  const conversation = document.getElementById("conversation");
  const candidateBox = document.getElementById("candidate-box");
  const candidateList = document.getElementById("candidate-list");
  const choose = document.getElementById("choose-target");
  const detail = document.getElementById("command-status");
  const selectedTarget = document.getElementById("selected-target");
  const queryResult = document.getElementById("query-result");
  const navResult = document.getElementById("nav-result");
  const queries = {parsing:"查询中", matched:"匹配成功", choose:"待选目标", not_found:"未匹配",
    clarify:"需要补充", error:"查询失败", cancelled:"已取消"};
  const states = {idle:"未启动", building:"构建 ROS 节点中", localizing:"定位中", planning:"规划中", navigating:"导航中",
    succeeded:"导航成功", failed:"导航失败", cancelled:"已取消", cancelling:"结束中"};
  const shown = new Set();
  let command = null;
  let signature = "";
  let previewed = null;
  let pending = false;
  let polling = false;
  let connected = false;

  function showImage() {
    if (previewed === mapSelect.value) return;
    previewed = mapSelect.value;
    const map = catalog?.maps.find(item => item.id === mapSelect.value);
    image.hidden = true;
    imageStatus.hidden = false;
    if (map?.has_preview) {
      imageStatus.textContent = "正在读取语义地图…";
      image.src = "/api/navigation/preview?" + new URLSearchParams({map_id: map.id});
    } else {
      image.removeAttribute("src");
      imageStatus.textContent = map ? "此地图没有语义 PNG" : "请选择地图";
    }
  }

  function renderCandidates(result) {
    const choosing = result?.query === "choose";
    const show = choosing || result?.query === "matched" && result.navigation === "idle";
    candidateBox.hidden = !show;
    choose.hidden = !choosing;
    const key = show ? result.id + ":" + result.query : "";
    if (signature === key) return;
    signature = key;
    candidateList.replaceChildren();
    for (const item of show ? result.candidates : []) {
      const row = document.createElement("li");
      const label = document.createElement(choosing ? "label" : "div");
      label.className = "candidate-option";
      if (choosing) {
        const radio = document.createElement("input");
        radio.type = "radio";
        radio.name = "semantic-target";
        radio.value = item.id;
        radio.addEventListener("change", () => { choose.disabled = pending || !connected; });
        label.append(radio);
      }
      const text = document.createElement("span");
      const heading = document.createElement("strong");
      heading.textContent = item.caption + " #" + item.id;
      const metrics = document.createElement("small");
      const parts = item.map_xyz_m.slice(0, 2).map(value => value.toFixed(2));
      metrics.textContent = "(" + parts.join(", ") + ") 米" + (item.region ? " · " + item.region : "")
        + (item.confidence == null ? "" : " · 置信度 " + Math.round(item.confidence * 100) + "%");
      text.append(heading, metrics);
      label.append(text);
      row.append(label);
      candidateList.append(row);
    }
  }

  function render() {
    if (command && (command.active || previewed === null && !mapSelect.value)) mapSelect.value = command.map_id;
    const result = command?.map_id === mapSelect.value ? command : null;
    showImage();
    mapSelect.disabled = !catalog || pending || command?.active || mapSelect.options.length < 2;
    send.disabled = !connected || pending || command?.active || !mapSelect.value;
    finish.hidden = !command?.active;
    finish.disabled = !connected || pending || command?.navigation === "cancelling";
    finish.textContent = command?.navigation === "succeeded" ? "结束导航会话" : "取消";
    queryResult.textContent = queries[result?.query] || "未执行";
    navResult.textContent = states[result?.navigation] || "未执行";
    queryResult.dataset.active = String(result?.query === "matched");
    navResult.dataset.active = String(result?.navigation === "succeeded");
    detail.textContent = (result?.message || "") + (result?.navigation === "navigating" && result.distance != null
      ? " 剩余 " + result.distance + " 米。" : "");
    const landmark = result?.candidates.find(item => item.id === result.selected);
    selectedTarget.hidden = !landmark;
    selectedTarget.textContent = landmark ? "目标 " + landmark.caption + " #" + landmark.id : "";
    if (command && !shown.has(command.id)) {
      shown.add(command.id);
      const row = document.createElement("p");
      row.className = "command-message";
      row.textContent = command.instruction;
      conversation.append(row);
      conversation.scrollTop = conversation.scrollHeight;
    }
    renderCandidates(result);
    candidateBox.disabled = !connected || pending;
    choose.disabled = !connected || pending || !candidateList.querySelector("input:checked");
  }

  async function refresh() {
    if (polling || pending) return;
    polling = true;
    try {
      if (!catalog) await loadMaps();
      const state = await api("/api/language-navigation/state");
      if (pending) return;
      command = state;
      if (!connected) notice();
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

  async function change(path, body) {
    if (pending) return false;
    pending = true;
    notice();
    render();
    try {
      command = await api("/api/language-navigation/" + path, body);
      return true;
    } catch (failure) {
      notice(failure.message);
      return false;
    } finally {
      pending = false;
      render();
    }
  }

  image.addEventListener("load", () => {
    if (!image.hasAttribute("src")) return;
    image.hidden = false;
    imageStatus.hidden = true;
  });
  image.addEventListener("error", () => {
    if (!image.hasAttribute("src")) return;
    image.hidden = true;
    imageStatus.hidden = false;
    imageStatus.textContent = "语义预览加载失败";
  });
  mapSelect.addEventListener("change", () => {
    logEvent("select_language_map", {map_id: mapSelect.value});
    render();
  });
  document.getElementById("command-form").addEventListener("submit", async event => {
    event.preventDefault();
    const instruction = input.value.trim();
    if (instruction && mapSelect.value && await change("start", {map_id: mapSelect.value, instruction})) {
      input.value = "";
    }
  });
  choose.addEventListener("click", () => {
    const picked = candidateList.querySelector("input:checked");
    if (picked) void change("choose", {task_id: command.id, object_id: Number(picked.value)});
  });
  finish.addEventListener("click", () => change("finish", {task_id: command.id}));
  logEvent("open_language_navigation");
  void refresh();
  setInterval(refresh, 1250);
}

if (page === "manual") manualNavigation();
else languageNavigation();

const byId = id => document.getElementById(id);
const statuses = {
  PARSING: "解析中", CONFIRM: "待确认", RUNNING: "执行中", CANCELLING: "取消中",
  SUCCESS: "已完成", CANCELLED: "已取消", EXPIRED: "已过期", ERROR: "异常",
  TIMEOUT: "超时", NOT_FOUND: "未找到", NO_WAYPOINT: "缺少停靠点", NO_MAP: "缺少地图",
  STALE_MAP: "地图不可用", MODEL_ERROR: "模型错误", FAILED: "执行失败", REJECTED: "已拒绝",
  UNKNOWN: "状态待核实", STOP_UNCONFIRMED: "停止待核实", NEEDS_CLARIFICATION: "需补充指令",
  UNREACHABLE: "不可到达", LOCALIZATION_LOST: "定位失效", ACTION_UNAVAILABLE: "动作不可用",
  MOTION_DISABLED: "运动关闭", MOTION_LOCKED: "运动锁定", SAFETY_NOT_READY: "安全许可缺失",
  ODOMETRY_NOT_READY: "车轮状态不可用"
};
let gridUrl;
let lastMapRefresh = 0;
let busy = false;
let lastRendered = "";

function element(tag, text, css) {
  const item = document.createElement(tag);
  item.textContent = text;
  if (css) item.className = css;
  return item;
}

async function api(path, body) {
  const options = {headers: {}, cache: "no-store"};
  if (body !== undefined) {
    options.method = "POST";
    options.headers["Content-Type"] = "application/json";
    options.body = JSON.stringify(body);
  }
  const response = await fetch(path, options);
  if (!response.ok) {
    const error = await response.json().catch(() => ({}));
    throw Error(typeof error.detail === "string" ? error.detail : "请求失败，请检查连接。");
  }
  return response;
}

function notice(message = "") { byId("notice").textContent = message; }
function dateTime(value) { return new Date(value).toLocaleTimeString("zh-CN"); }

function logConsoleEvent(action, value = "") {
  return fetch("/api/console/events", {
    method: "POST",
    headers: {"Content-Type": "application/json"},
    body: JSON.stringify({action, value}),
    keepalive: true,
  }).catch(() => {});
}

function showStatus(status) {
  byId("robot-status").replaceChildren(...[
    ["地图", status.map_source === "live" ? ("实时 · " + status.map_version)
      : status.map_source === "saved" ? ("存档 · " + status.map_version) : "无地图"],
    ["定位", status.pose ? "有效" : "等待 TF"],
    ["运动", status.motion_locked ? "已锁定" : status.motion_enabled ? "已启用" : "已关闭"],
    ["安全许可", status.safety_ready ? "有效" : "等待板端"],
    ["导航 Action", status.navigate_ready ? "可用" : "未就绪"],
    ["探索 Action", status.explore_ready ? "可用" : "未就绪"],
    ["地图目标", String(status.objects)],
    ["实时栅格", status.live_grid ? "已接收" : "等待地图"]
  ].map(([name, value]) => {
    const group = document.createElement("div");
    group.append(element("dt", name), element("dd", value));
    return group;
  }));
}

function showHistory(tasks, motionEnabled) {
  const serialized = JSON.stringify([tasks, motionEnabled]);
  if (lastRendered === serialized) return;
  lastRendered = serialized;
  const history = byId("history");
  history.replaceChildren();
  if (!tasks.length) history.append(element("p", "暂无任务", "empty"));
  for (const task of tasks) {
    const row = element("article", "", "task");
    const head = element("div", "", "task-head");
    head.append(element("h3", task.instruction), element("span", statuses[task.status] || task.status, "badge"),
      element("time", dateTime(task.created_at)));
    row.append(head, element("p", task.message, "task-message"));
    const data = task.data;
    if (data.phase) {
      const distance = Number.isFinite(data.distance_remaining) ? " · 剩余 " + data.distance_remaining + " 米" : "";
      row.append(element("p", ({planning: "正在规划", navigating: "正在导航"}[data.phase] || data.phase) + distance, "task-message"));
    }
    if (data.next) row.append(element("p", data.next, "task-message"));
    if (data.objects?.length) {
      const list = document.createElement("ul");
      for (const object of data.objects) {
        list.append(element("li", object.category + " #" + object.id + " · " +
          object.map_xyz_m.slice(0, 2).map(n => n.toFixed(2)).join(", ") + " 米"));
      }
      row.append(list);
    }
    if (data.waypoints?.length) {
      const list = document.createElement("ul");
      for (const point of data.waypoints) list.append(element("li", point.label + (point.region ? " · " + point.region : "")));
      row.append(list);
    }
    if (data.options || ["PARSING", "RUNNING", "CANCELLING", "CONFIRM"].includes(task.status)) {
      const actions = element("div", "", "actions");
      for (const option of data.options || []) {
        const button = element("button", "确认" + option.label + (option.region ? " · " + option.region : ""), "primary");
        button.disabled = !motionEnabled;
        button.onclick = () => send(button, "/api/tasks/" + task.id + "/confirm", {target_id: option.id});
        actions.append(button);
      }
      if (task.status !== "CANCELLING") {
        const cancel = element("button", "取消任务");
        cancel.onclick = () => send(cancel, "/api/tasks/" + task.id + "/cancel", {});
        actions.append(cancel);
      }
      row.append(actions);
    }
    history.append(row);
  }
}

async function refresh() {
  if (busy) return;
  busy = true;
  try {
    const [status, history, stack] = await Promise.all([
      api("/api/status"), api("/api/tasks"), api("/api/ros/status")
    ]);
    const data = await status.json();
    const gridChanged = byId("map-note").dataset.live !== String(data.live_grid);
    showStatus(data);
    showHistory(await history.json(), data.motion_enabled && !data.motion_locked);
    showStack(await stack.json());
    byId("connection").textContent = "已连接计算板";
    if (gridChanged || data.live_grid && !document.hidden && Date.now() - lastMapRefresh > 4000) {
      await refreshMap();
    }
  } catch (error) {
    byId("connection").textContent = "连接异常";
    notice(error.message);
  } finally {
    busy = false;
  }
}

async function refreshMap(manual = false) {
  const note = byId("map-note");
  lastMapRefresh = Date.now();
  try {
    const response = await api(manual ? "/api/map.png?manual=1" : "/api/map.png");
    const next = URL.createObjectURL(await response.blob());
    if (gridUrl) URL.revokeObjectURL(gridUrl);
    gridUrl = next;
    byId("grid").src = next;
    byId("grid").hidden = false;
    note.textContent = "ROS 2 /map · " + dateTime(Date.now());
    note.dataset.live = "true";
  } catch {
    byId("grid").hidden = true;
    note.textContent = "等待板端地图";
    note.dataset.live = "false";
  }
}

async function send(button, path, body) {
  button.disabled = true;
  notice();
  try {
    const response = await api(path, body);
    const result = await response.json();
    await refresh();
    return result;
  } catch (error) {
    notice(error.message);
  } finally {
    button.disabled = false;
  }
}


function showStack(state) {
  byId("stack-state").textContent = state.running
    ? state.mode === "navigation" ? "导航运行中" : "建图运行中"
    : "未启动";
  byId("stack-description").textContent = state.running
    ? state.mode === "navigation" ? "地图定位与 Nav2 已启动。" : "实时建图与语义地图已启动。"
    : "机器人栈当前停止。选择一种模式后手动启动。";
  byId("mapping").disabled = state.running;
  byId("navigation").disabled = state.running || !byId("database").value;
  byId("stop-stack").disabled = !state.running;
}

async function loadMaps() {
  try {
    const response = await api("/api/ros/maps");
    const data = await response.json();
    const select = byId("database");
    select.replaceChildren(new Option(data.maps.length ? "选择已保存地图…" : "没有已保存地图", ""));
    for (const path of data.maps) select.add(new Option(path, path));
  } catch (error) {
    notice(error.message);
  }
}

async function refreshStack() {
  const response = await api("/api/ros/status");
  showStack(await response.json());
}

byId("database").onchange = () => {
  void logConsoleEvent("select_map", byId("database").value);
  return refreshStack();
};
byId("mapping").onclick = async event => {
  const result = await send(event.currentTarget, "/api/ros/start", {mode: "mapping"});
  if (result) notice("实时建图栈启动中。");
};
byId("navigation").onclick = async event => {
  const database = byId("database").value;
  if (!database) return notice("请先选择一张地图。");
  const result = await send(event.currentTarget, "/api/ros/start", {mode: "navigation", database});
  if (result) notice("地图导航栈启动中。");
};
byId("stop-stack").onclick = async event => {
  const result = await send(event.currentTarget, "/api/ros/stop", {});
  if (result) notice("机器人栈已停止。");
};

byId("task-form").onsubmit = async event => {
  event.preventDefault();
  const input = byId("instruction");
  if (await send(event.submitter, "/api/tasks", {instruction: input.value})) input.value = "";
};
document.querySelectorAll(".examples button").forEach(button => {
  button.onclick = () => {
    void logConsoleEvent("select_example", button.textContent);
    byId("instruction").value = button.textContent;
    byId("instruction").focus();
  };
});
byId("stop").onclick = async event => {
  const result = await send(event.currentTarget, "/api/stop", {});
  if (result) notice(result.message);
};
byId("refresh-map").onclick = () => refreshMap(true);
void logConsoleEvent("page_opened");
loadMaps();
refresh();
let timer = setInterval(refresh, 1500);
window.addEventListener("pagehide", () => {
  clearInterval(timer);
  if (gridUrl) URL.revokeObjectURL(gridUrl);
});
window.addEventListener("pageshow", event => {
  if (!event.persisted) return;
  void logConsoleEvent("page_resumed");
  byId("map-note").dataset.live = "";
  refresh();
  timer = setInterval(refresh, 1500);
});


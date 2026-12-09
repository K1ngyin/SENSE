"use strict";

(() => {
  const byId = (id) => document.getElementById(id);
  const make = (tag, text, className) => {
    const node = document.createElement(tag);
    if (text != null) node.textContent = text;
    if (className) node.className = className;
    return node;
  };
  const views = ["overview", "vision", "connections"];
  let connected = false;
  let running = false;
  let integrationRows = [];
  let mapStatus = null;
  let workspace = null;
  let semantic = null;
  let frame = null;
  let cameraStatus = null;
  let waypoints = null;

  function recordedMode() {
    return byId("task-mode").value === "recorded";
  }

  function showView(focusHeading = false) {
    const key = location.hash.slice(1);
    const name = views.includes(key) ? key : "overview";
    for (const view of views) byId("view-" + view).hidden = view !== name;
    for (const link of document.querySelectorAll(".main-nav a")) {
      if (link.hash === "#" + name) link.setAttribute("aria-current", "page");
      else link.removeAttribute("aria-current");
    }
    const title = byId(name + "-title");
    document.title = title.textContent + " · SENSE";
    if (focusHeading) {
      title.tabIndex = -1;
      title.focus({preventScroll: true});
      window.scrollTo(0, 0);
    }
  }

  function controls() {
    byId("run-task").disabled = running || !connected || !byId("task-input").value.trim();
    byId("task-input").disabled = running;
    byId("task-mode").disabled = running;
    for (const button of byId("presets").children) button.disabled = running || !connected;
  }

  function records(items) {
    const list = make("dl", null, "key-values");
    for (const [key, value] of items) {
      list.append(make("dt", key), make("dd", String(value)));
    }
    return list;
  }

  function details(label, child, opened = false) {
    const block = document.createElement("details");
    block.open = opened;
    block.append(make("summary", label), child);
    return block;
  }

  const timeText = (iso) => new Date(iso).toLocaleString("zh-CN", {hour12: false});
  function renderSnapshot(snapshot) {
    const summary = byId("snapshot-summary");
    const panel = byId("snapshot-detail");
    if (!snapshot) {
      const note = "尚未导入实机巡检记录。";
      summary.replaceChildren(make("p", note, "muted"));
      panel.replaceChildren(make("p", note, "muted"));
      return;
    }
    const stamp = timeText(snapshot.observed_at);
    const nodeCount = make("p", null, "node-count");
    nodeCount.append(make("strong", snapshot.nodes.length), make("span", "个可见节点"));
    summary.replaceChildren(nodeCount, records([["主机", snapshot.host], ["巡检时间", stamp]]));
    const nodeNames = make("ul", null, "node-names");
    for (const node of snapshot.nodes) nodeNames.append(make("li", node));
    const samples = Object.entries(snapshot.samples);
    const sampleList = make("dl", null, "key-values sample-counts");
    for (const [topic, count] of samples) {
      sampleList.append(make("dt", topic), make("dd", count + " 条"));
    }
    panel.replaceChildren(records([["记录时间", stamp], ["主机", snapshot.host], ["ROS Domain ID", snapshot.domain]]),
      details("节点名称（" + snapshot.nodes.length + "）", nodeNames),
      details("采样话题（" + samples.length + "）", sampleList),
      make("p", "数量为当次采样窗口内收到的消息数。", "muted"));
  }

  function renderIntegrations() {
    const list = byId("integrations");
    const pending = byId("pending-items");
    list.replaceChildren();
    pending.replaceChildren();
    function append(label, badge, note, received, current = received) {
      const item = make("section", null, "integration");
      const header = make("div", null, "row-head");
      header.append(make("h3", label), make("span", badge, current ? "badge success" : "badge pending"));
      item.append(header, make("p", note));
      list.append(item);
      if (!received) {
        const link = make("a", label);
        link.href = "#connections";
        link.title = note;
        pending.append(link);
      }
    }
    for (const row of integrationRows) {
      if (row.id === "camera") {
        const ros = frame?.source === "ros";
        const badge = ros ? (cameraStatus?.revision === frame.revision ? cameraStatus.label : "已收到 ROS 图像") :
          (frame ? "已导入回放画面" : "待接入");
        const note = frame ? [frame.image_name || "相机帧", frame.width + " × " + frame.height,
          ros ? frame.frame_id : "", frame.captured_at ? "采集于 " + timeText(frame.captured_at) : "采集时间未知"].filter(Boolean).join(" · ") : row.needs;
        append("相机画面", badge, note, Boolean(frame), Boolean(frame) && (!ros ||
          (cameraStatus?.revision === frame.revision && cameraStatus.state === "updating")));
      } else if (row.id === "yolo") {
        const detected = Array.isArray(frame?.detections);
        append("同帧 YOLO 检测", detected ? "已载入检测列表" : "待接入",
          detected ? "本帧有 " + frame.detections.length + " 个画面内目标。" :
          (frame ? "当前画面缺少同帧的结构化检测结果。" : row.needs), detected);
      } else {
        const received = (mapStatus?.[row.id] ?? row.status) === "received";
        append(row.label, received ? "已收到" : "待接入", row.needs, received);
      }
    }
    append("语义地图对象", semantic ? "已载入记录" : "待导入",
      semantic ? semantic.map_version + " · " + semantic.objects.length + " 个地图对象" : "导入语义地图或载入板端样例。", Boolean(semantic));
    append("排号与过道停靠点", waypoints ? "已载入标注" : "待导入",
      waypoints ? waypoints.map_version + " · " + waypoints.stops.length + " 个停靠点，仅用于预览。" : "导入与当前地图版本一致的停靠点标注。", Boolean(waypoints));
    byId("pending-summary").hidden = !pending.childElementCount;
  }

  const toolLabels = {
    get_robot_state: "读取小车状态", get_map_summary: "读取地图摘要", query_semantic_map: "查询语义地图",
    detect_objects: "查询当前目标", request_reobservation: "请求重新观测", start_exploration: "发起探索",
    get_exploration_status: "检查探索进度", pause_exploration: "暂停探索", generate_navigation_goal: "生成导航目标",
    navigate_to_pose: "提交导航目标", get_navigation_status: "检查导航进度", stop_robot: "请求停止",
    query_row_stops: "查询过道停靠点",
  };
  const statusLabels = {
    RUNNING: "进行中", SUCCESS: "已完成", NOT_FOUND: "未找到目标", MODEL_ERROR: "解析失败",
    NEEDS_CLARIFICATION: "需要补充指令", NEEDS_CONFIRMATION: "待选择目标", UNREACHABLE: "目标不可达",
    TIMEOUT: "超时", STALE_MAP: "地图已更新", LOCALIZATION_LOST: "定位丢失",
    NO_DATA: "缺少记录", NAVIGATION_UNAVAILABLE: "导航待接入", PREVIEW_ONLY: "仅预览",
  };

  const recordPresets = [
    {label: "地图物体", instruction: "这次地图里有哪些物体？"},
    {label: "查椅子", instruction: "这次地图里有几把椅子？"},
    {label: "查看镜头", instruction: "当前镜头里有哪些物体？"},
    {label: "去第三排", instruction: "去第三排左侧过道"},
  ];
  function renderMode() {
    const recorded = recordedMode();
    byId("run-label").textContent = recorded ? "查询记录" : "运行模拟";
    byId("task-input").placeholder = recorded ? "例如：这次地图里有几把椅子？" : "例如：探索会议室，找到会议桌并到桌旁";
    byId("task-help").textContent = recorded
      ? (semantic || frame ? "查询已载入的记录，仅预览目标。" : "先载入板端样例或导入自己的记录。")
      : (workspace?.model_configured ? "任务模型解析指令，模拟网关执行。" : "内置示例可离线模拟运行。");
    const presets = byId("presets");
    presets.replaceChildren();
    for (const preset of recorded ? recordPresets : (workspace?.presets || [])) {
      const button = make("button", preset.label);
      button.type = "button";
      button.title = preset.instruction;
      button.addEventListener("click", () => {
        byId("task-input").value = preset.instruction;
        byId("task-input").focus();
        controls();
      });
      presets.append(button);
    }
    controls();
  }

  function clearReceipt(note) {
    taskStatus("待查询");
    byId("task-receipt").replaceChildren(make("p", note, "working-note"));
  }
  function taskStatus(text, tone = "") {
    byId("task-state").className = "badge " + tone;
    byId("task-state").textContent = text;
  }
  function showReceipt(payload) {
    if (payload.mode !== byId("task-mode").value || !Array.isArray(payload.trace) ||
        typeof payload.status !== "string" || typeof payload.message !== "string") {
      throw new Error("任务回执格式异常。");
    }
    const receipt = byId("task-receipt");
    taskStatus(statusLabels[payload.status] || payload.status, payload.status === "SUCCESS" ? "success" : "pending");
    const report = make("div", null, "task-report");
    const recorded = payload.mode === "recorded";
    const data = payload.data || {};
    if (recorded && data.map_version) report.dataset.mapVersion = data.map_version;
    let source = "模拟任务";
    if (recorded) {
      source = data.source === "frame" ? "相机帧记录" : "建图记录";
      if (data.map_version) source += " · " + data.map_version;
      if (data.frame_revision) source += " · 帧 " + data.frame_revision;
      if (data.captured_at) source += " · " + timeText(data.captured_at);
    }
    report.append(make("p", source + " · " + payload.instruction, "task-instruction"), make("p", payload.message, "task-message"));
    if (recorded && data.source === "map" && data.map_version === semantic?.map_version && Array.isArray(data.objects)) {
      const choices = make("div", null, "receipt-choices");
      for (const obj of data.objects) {
        if (!obj.object_id) continue;
        const choice = make("button", (obj.label || obj.category) + " #" + obj.id, "scene-choice");
        choice.type = "button";
        choice.dataset.id = obj.object_id;
        choice.title = "在地图中定位";
        choice.addEventListener("click", () => {
          window.dispatchEvent(new CustomEvent("sense-select-object", {detail: {objectId: obj.object_id, version: data.map_version}}));
          byId("map-panel").scrollIntoView({block: "nearest"});
        });
        choices.append(choice);
      }
      if (choices.childElementCount) report.append(choices);
    }
    if (recorded && Array.isArray(data.stops) && data.map_version === semantic?.map_version) {
      const choices = make("div", null, "receipt-choices");
      for (const stop of data.stops) {
        const choice = make("button", stop.label || stop.stop_id, "scene-choice");
        choice.type = "button";
        choice.dataset.stop = stop.stop_id;
        choice.title = "预览停靠点";
        choice.addEventListener("click", () => {
          window.dispatchEvent(new CustomEvent("sense-select-stop", {detail: {id: stop.stop_id, version: data.map_version}}));
          byId("map-panel").scrollIntoView({block: "nearest"});
        });
        choices.append(choice);
      }
      if (choices.childElementCount) report.append(choices);
    }
    if (payload.trace.length) {
      const timeline = make("ol", null, "task-timeline");
      for (const step of payload.trace) {
        const row = make("li");
        const line = make("div", null, "timeline-line");
        line.append(make("span", toolLabels[step.tool] || step.tool), make("small", statusLabels[step.status] || step.status));
        row.append(line, make("code", step.tool));
        timeline.append(row);
      }
      report.append(details("工具调用（" + payload.trace.length + "）", timeline, true));
    }
    const raw = make("pre", JSON.stringify(payload, null, 2), "raw-receipt");
    report.append(details(recorded ? "查看查询数据" : "完整模拟回执", raw));
    receipt.replaceChildren(report);
  }

  async function runTask(event) {
    event.preventDefault();
    if (byId("run-task").disabled) return;
    const text = byId("task-input").value.trim();
    const recorded = recordedMode();
    const request = {instruction: text};
    if (recorded) {
      request.mode = "recorded";
      if (semantic) request.map_version = semantic.map_version;
      if (frame) request.frame_revision = frame.revision;
    }
    running = true;
    controls();
    byId("task-form").setAttribute("aria-busy", "true");
    taskStatus("运行中", "pending");
    const receipt = byId("task-receipt");
    receipt.replaceChildren(make("p", recorded ? "正在查询记录…" : "正在模拟执行「" + text + "」…", "working-note"));
    try {
      const response = await fetch("/api/task", {
        method: "POST", headers: {"Content-Type": "application/json"}, body: JSON.stringify(request),
      });
      const payload = await response.json();
      if (recorded && response.status === 409) window.dispatchEvent(new Event("sense-reload-scene"));
      if (!response.ok) throw new Error(payload.error || "任务请求失败。");
      showReceipt(payload);
    } catch (err) {
      taskStatus("请求失败", "pending");
      receipt.replaceChildren(make("p", err instanceof TypeError ? "本机服务连接中断。恢复后可重新运行。" : err.message, "working-note"));
    } finally {
      running = false;
      byId("task-form").setAttribute("aria-busy", "false");
      controls();
    }
  }

  async function loadWorkspace() {
    const status = byId("service-status");
    const notices = document.querySelectorAll(".workspace-error");
    status.textContent = "正在连接本机服务";
    status.classList.remove("ready");
    notices.forEach((notice) => { notice.hidden = true; });
    connected = false;
    controls();
    try {
      const response = await fetch("/api/workspace", {cache: "no-store"});
      if (!response.ok) throw new Error();
      const info = await response.json();
      workspace = info;
      renderSnapshot(info.snapshot);
      integrationRows = info.integrations;
      renderIntegrations();
      renderMode();
      status.textContent = "本机服务就绪";
      status.classList.add("ready");
      connected = true;
    } catch {
      status.textContent = "本机服务不可用";
      notices.forEach((notice) => { notice.hidden = false; });
      for (const id of ["snapshot-summary", "snapshot-detail", "integrations"]) {
        byId(id).replaceChildren(make("p", "数据暂不可用，请重新连接本机服务。", "muted"));
      }
    }
    controls();
  }

  byId("task-form").addEventListener("submit", runTask);
  byId("task-mode").addEventListener("change", () => {
    clearReceipt(recordedMode() ? "选择一个问题，查询已载入的记录。" : "运行模拟指令后可查看工具调用。");
    renderMode();
  });
  window.addEventListener("sense-scene-loaded", ({detail}) => {
    const hadRecords = Boolean(semantic || frame);
    semantic = detail.semantic;
    frame = detail.frame;
    waypoints = detail.waypoints;
    if (detail.replace && recordedMode()) clearReceipt("地图记录已更新，可以重新查询。");
    if (hadRecords !== Boolean(semantic || frame)) renderMode();
    const oldReport = byId("task-receipt").querySelector("[data-map-version]");
    if (oldReport) {
      const ids = new Set(semantic?.objects.map(obj => obj.object_id));
      const stopIds = new Set(detail.waypoints?.stops.map(stop => stop.stop_id));
      for (const button of oldReport.querySelectorAll(".receipt-choices button")) {
        button.disabled = oldReport.dataset.mapVersion !== semantic?.map_version ||
          !(button.dataset.id ? ids.has(button.dataset.id) : stopIds.has(button.dataset.stop));
      }
    }
    if (connected) renderIntegrations();
  });
  window.addEventListener("sense-frame-updated", ({detail}) => {
    frame = detail;
    if (recordedMode()) clearReceipt("相机记录已更新，可以重新查询。");
    renderMode();
    if (connected) renderIntegrations();
  });
  window.addEventListener("sense-camera-status", ({detail}) => {
    cameraStatus = detail;
    if (connected) renderIntegrations();
  });
  byId("task-input").addEventListener("input", controls);
  window.addEventListener("sense-map-status", (event) => {
    mapStatus = event.detail;
    if (connected) renderIntegrations();
  });
  document.querySelectorAll(".retry-workspace").forEach((button) => button.addEventListener("click", loadWorkspace));
  window.addEventListener("hashchange", () => showView(true));
  showView();
  loadWorkspace();
})();

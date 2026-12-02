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
    for (const row of integrationRows) {
      const status = mapStatus?.[row.id] ?? row.status;
      const item = make("section", null, "integration");
      const header = make("div", null, "row-head");
      const received = status === "received";
      header.append(make("h3", row.label), make("span", received ? "已收到" : "待接入", received ? "badge success" : "badge pending"));
      item.append(header, make("p", row.needs));
      list.append(item);
      if (!received) {
        const link = make("a", row.label);
        link.href = "#connections";
        link.title = row.needs;
        pending.append(link);
      }
    }
    byId("pending-summary").hidden = !pending.childElementCount;
  }

  const toolLabels = {
    get_robot_state: "读取小车状态", get_map_summary: "读取地图摘要", query_semantic_map: "查询语义地图",
    detect_objects: "查询当前目标", request_reobservation: "请求重新观测", start_exploration: "发起探索",
    get_exploration_status: "检查探索进度", pause_exploration: "暂停探索", generate_navigation_goal: "生成导航目标",
    navigate_to_pose: "提交导航目标", get_navigation_status: "检查导航进度", stop_robot: "请求停止",
  };
  const statusLabels = {
    RUNNING: "进行中", SUCCESS: "已完成", NOT_FOUND: "未找到目标", MODEL_ERROR: "解析失败",
    NEEDS_CLARIFICATION: "需要补充指令", NEEDS_CONFIRMATION: "待选择目标", UNREACHABLE: "目标不可达",
    TIMEOUT: "超时", STALE_MAP: "地图已更新", LOCALIZATION_LOST: "定位丢失",
  };
  function taskStatus(text, tone = "") {
    byId("task-state").className = "badge " + tone;
    byId("task-state").textContent = text;
  }
  function showReceipt(payload) {
    if (payload.mode !== "simulation" || !Array.isArray(payload.trace) ||
        typeof payload.status !== "string" || typeof payload.message !== "string") {
      throw new Error("任务回执格式异常。");
    }
    const receipt = byId("task-receipt");
    taskStatus(statusLabels[payload.status] || payload.status, payload.status === "SUCCESS" ? "success" : "pending");
    const report = make("div", null, "task-report");
    report.append(make("p", "模拟任务 · " + payload.instruction, "task-instruction"), make("p", payload.message, "task-message"));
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
    report.append(details("完整模拟回执", raw));
    receipt.replaceChildren(report);
  }

  async function runTask(event) {
    event.preventDefault();
    if (byId("run-task").disabled) return;
    const text = byId("task-input").value.trim();
    running = true;
    controls();
    byId("task-form").setAttribute("aria-busy", "true");
    taskStatus("运行中", "pending");
    const receipt = byId("task-receipt");
    receipt.replaceChildren(make("p", "正在模拟执行「" + text + "」…", "working-note"));
    try {
      const response = await fetch("/api/task", {
        method: "POST", headers: {"Content-Type": "application/json"}, body: JSON.stringify({instruction: text}),
      });
      const payload = await response.json();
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
      renderSnapshot(info.snapshot);
      integrationRows = info.integrations;
      renderIntegrations();
      const presets = byId("presets");
      presets.replaceChildren();
      for (const preset of info.presets) {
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
      byId("task-help").textContent = info.model_configured ? "自由指令可使用已配置的任务模型解析。" : "内置示例可离线运行。";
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

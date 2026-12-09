"use strict";

const el = (id) => document.getElementById(id);
const MAX_IMAGE_BYTES = 8 * 1024 * 1024;
const state = {
  providers: [], image: null, imageVersion: 0, reading: false, busy: false, statusReady: false,
  sampleReport: false, readingReport: false,
};

function element(tag, className, value) {
  const node = document.createElement(tag);
  if (className) node.className = className;
  if (value !== undefined) node.textContent = String(value);
  return node;
}

function symbol(name) {
  const ns = "http://www.w3.org/2000/svg";
  const svg = document.createElementNS(ns, "svg");
  const use = document.createElementNS(ns, "use");
  use.setAttribute("href", "#" + name + "-icon");
  svg.setAttribute("class", "icon");
  svg.setAttribute("aria-hidden", "true");
  svg.append(use);
  return svg;
}

function placeholder(title, text, status = "") {
  const block = element("div", "result-placeholder " + status);
  const emblem = element("span", "result-emblem");
  emblem.append(symbol(status === "loading" ? "scan" : "results"));
  block.append(emblem, element("h3", "", title), element("p", "", text));
  el("result-tag").hidden = true;
  el("results").replaceChildren(block);
}

function clearReport() {
  placeholder("等待识别", state.image ? "点击「开始识别」分析这张图片。" : "选择图像后，点击「开始识别」。");
}

function currentProvider() {
  return state.providers.find((p) => p.id === el("provider").value);
}

function updateControls() {
  const available = !!currentProvider()?.available;
  el("analyze-btn").disabled = !available || !state.image || !el("question").value.trim() || state.reading || state.busy;
  el("analyze-label").textContent = state.busy && !state.readingReport ? "正在识别…" : "开始识别";
  el("choose-btn").disabled = state.busy;
  el("replace-btn").disabled = state.busy;
  el("sample-btn").disabled = state.busy;
  el("sample-report-btn").hidden = !state.sampleReport || !state.image?.isSample;
  el("sample-report-btn").disabled = state.busy || state.reading;
  el("file-input").disabled = state.busy;
  el("provider").disabled = !state.statusReady || !state.providers.length || state.busy;
  el("question").disabled = state.busy;
  el("analysis-form").setAttribute("aria-busy", String(state.busy));
}

function setError(message) {
  el("image-error").textContent = message;
  el("image-error").hidden = !message;
}

async function readStatus() {
  try {
    const response = await fetch("/api/status", {cache: "no-store"});
    if (!response.ok) throw new Error();
    const data = await response.json();
    if (!Array.isArray(data.providers)) throw new Error();
    state.providers = data.providers;
    const select = el("provider");
    select.replaceChildren();
    for (const provider of state.providers) {
      const option = element("option", "", provider.label + (provider.available ? "" : "（未就绪）"));
      option.value = provider.id;
      select.append(option);
    }
    const preferred = state.providers.find((p) => p.id === data.default_provider && p.available) ||
      state.providers.find((p) => p.available) || state.providers[0];
    if (preferred) select.value = preferred.id;
    else select.append(element("option", "", "未检测到模型服务"));
    const ready = state.providers.some((p) => p.available);
    el("provider-detail").textContent = preferred?.detail || "";
    el("connection").className = "connection " + (ready ? "ready" : "warning");
    el("connection-text").textContent = ready ? "识别服务就绪" : "模型待配置";
    el("sample-btn").hidden = !data.sample_available;
    state.sampleReport = Boolean(data.sample_report_available);
    if (data.sample_available) {
      const overviewPhoto = el("overview-sample");
      overviewPhoto.onload = () => {
        if (el("sample-tag").dataset.frameSource) return;
        overviewPhoto.hidden = false;
        el("sample-empty").hidden = true;
        el("sample-tag").textContent = "历史样片";
        el("sample-description").textContent = "已保存的 RGB 帧 · 实时流待接入";
      };
      overviewPhoto.src = "/api/sample";
    }
    state.statusReady = true;
    if (data.sample_available && state.imageVersion === 0) loadSample();
  } catch {
    el("connection").className = "connection warning";
    el("connection-text").textContent = "服务连接失败";
    el("provider").replaceChildren(element("option", "", "服务信息不可用"));
    el("provider-detail").textContent = "请确认本机服务已启动，再刷新页面。";
  }
  updateControls();
}

async function imageType(blob) {
  const data = new Uint8Array(await blob.slice(0, 8).arrayBuffer());
  if (data[0] === 0xff && data[1] === 0xd8 && data[2] === 0xff) return "image/jpeg";
  const png = [137, 80, 78, 71, 13, 10, 26, 10];
  if (png.every((byte, i) => data[i] === byte)) return "image/png";
  throw new Error("请选择有效的 JPEG 或 PNG 图片。");
}

// One token covers both reading a file and fetching a sample. An older, slower
// decode must never replace the user's latest selection or relabel its result.
async function chooseImage(load, name, isSample = false) {
  if (state.busy) return;
  const version = ++state.imageVersion;
  state.reading = true;
  setError("");
  updateControls();
  let url = null;
  try {
    const file = await load();
    if (!file || !file.size) throw new Error("图片为空，请重新选择。");
    if (file.size > MAX_IMAGE_BYTES) throw new Error("图片超过 8 MiB，请缩小后重试。");
    const type = await imageType(file);
    const blob = file.slice(0, file.size, type);
    url = URL.createObjectURL(blob);
    const decoded = new Image();
    decoded.src = url;
    try {
      await decoded.decode();
    } catch {
      throw new Error("图片无法解码，请重新选择。");
    }
    if (version !== state.imageVersion) return;
    if (state.image) URL.revokeObjectURL(state.image.url);
    state.image = {blob, url, name, isSample};
    el("photo").src = url;
    url = null;
    el("photo").hidden = false;
    el("empty-preview").hidden = true;
    el("replace-btn").hidden = false;
    const size = (blob.size / 1024 / 1024).toFixed(2) + " MiB";
    el("file-meta").textContent = [name, decoded.naturalWidth + " × " + decoded.naturalHeight, size].join("  ·  ");
    el("file-meta").hidden = false;
    clearReport();
    return true;
  } catch (error) {
    if (version === state.imageVersion) setError(error.message || "无法读取图片。");
  } finally {
    if (url) URL.revokeObjectURL(url);
    if (version === state.imageVersion) {
      state.reading = false;
      updateControls();
    }
  }
}

function pickFile(file) {
  if (file) chooseImage(() => Promise.resolve(file), file.name);
}

function openFrameForAnalysis(blob, name) {
  if (state.busy) return false;
  location.hash = "vision";
  chooseImage(() => Promise.resolve(blob), name);
  return true;
}

function dataURL(blob) {
  return new Promise((resolve, reject) => {
    const reader = new FileReader();
    reader.onload = () => resolve(reader.result);
    reader.onerror = () => reject(new Error("图片读取失败，请重新选择。"));
    reader.readAsDataURL(blob);
  });
}

function renderReport(payload, historical = false) {
  const report = payload.result;
  if (!report || typeof report.summary !== "string" || !Array.isArray(report.objects) ||
      !Array.isArray(report.uncertainties)) throw new Error("模型返回的数据格式无效。");
  const panel = element("div", "report");
  const summary = element("section", "summary");
  summary.append(element("h3", "", "场景摘要"), element("p", "", report.summary));
  const objects = element("section");
  objects.append(element("h3", "", "可见物体"));
  const list = element("ul", "object-list");
  for (const object of report.objects) {
    const row = element("li");
    const head = element("div", "object-title");
    const count = Number.isInteger(object.count) && object.count >= 0 ? "数量 " + object.count : "数量未确定";
    head.append(element("strong", "", object.name), element("span", "", count));
    row.append(head, element("p", "", object.evidence));
    list.append(row);
  }
  objects.append(list.children.length ? list : element("p", "empty-list", "未返回可确认的物体。"));
  panel.append(summary, objects);
  if (report.uncertainties.length) {
    const notes = element("section");
    notes.append(element("h3", "", "不确定之处"));
    const items = element("ul", "notes");
    for (const entry of report.uncertainties) items.append(element("li", "", entry));
    notes.append(items);
    panel.append(notes);
  }
  const label = state.providers.find((p) => p.id === payload.provider)?.label || payload.provider;
  panel.append(element("p", "report-meta", [label, payload.model].filter(Boolean).join(" · ")));
  el("results").replaceChildren(panel);
  el("result-tag").textContent = historical ? "历史记录" : "识别完成";
  if (historical && payload.observed_at) {
    const stamp = new Date(payload.observed_at);
    panel.prepend(element("p", "report-time", "样片识别时间 · " + (Number.isNaN(stamp.getTime()) ?
      payload.observed_at : stamp.toLocaleString("zh-CN", {hour12: false}))));
  }
  el("result-tag").hidden = false;
}

async function analyze(event) {
  event.preventDefault();
  if (el("analyze-btn").disabled) return;
  const image = state.image;
  const provider = currentProvider().id;
  const question = el("question").value.trim();
  state.busy = true;
  updateControls();
  placeholder("正在识别画面", "模型正在根据图片和问题整理观察结果。", "loading");
  try {
    const output = await fetch("/api/analyze", {
      method: "POST",
      headers: {"Content-Type": "application/json"},
      body: JSON.stringify({provider, image: await dataURL(image.blob), question}),
    });
    let payload;
    try { payload = await output.json(); } catch { throw new Error("服务返回了无法读取的结果，请重试。"); }
    if (!output.ok) throw new Error(payload.error || "识别服务暂时不可用。");
    renderReport(payload);
  } catch (error) {
    const message = error instanceof TypeError ? "与识别服务的连接中断，请重试。" : error.message;
    placeholder("识别未完成", message || "请检查模型配置后重试。", "failed");
  } finally {
    state.busy = false;
    updateControls();
  }
}

el("choose-btn").addEventListener("click", () => el("file-input").click());
el("replace-btn").addEventListener("click", () => el("file-input").click());
el("file-input").addEventListener("change", () => {
  pickFile(el("file-input").files[0]);
  el("file-input").value = "";
});
function loadSample() {
  return chooseImage(async () => {
    const response = await fetch("/api/sample", {cache: "no-store"});
    if (!response.ok) throw new Error("本机样片不可用，请选择其他图片。");
    return response.blob();
  }, "本机样片", true);
}
el("sample-btn").addEventListener("click", loadSample);
el("sample-report-btn").addEventListener("click", async () => {
  if (state.busy || state.reading || !state.image?.isSample || !state.sampleReport) return;
  if (!await loadSample()) return;
  state.busy = true;
  state.readingReport = true;
  updateControls();
  placeholder("正在读取记录", "正在加载本机样片的历史识别结果。");
  try {
    const response = await fetch("/api/sample-report", {cache: "no-store"});
    if (!response.ok) throw new Error("样片识别记录暂不可用。");
    renderReport(await response.json(), true);
  } catch (error) {
    placeholder("读取失败", error.message || "请稍后重试。", "failed");
  } finally {
    state.busy = false;
    state.readingReport = false;
    updateControls();
  }
});

const zone = el("dropzone");
let entered = 0;
zone.addEventListener("dragenter", (event) => {
  event.preventDefault();
  if (++entered && !state.busy) zone.classList.add("is-dragging");
});
zone.addEventListener("dragleave", () => {
  if (--entered <= 0) {
    entered = 0;
    zone.classList.remove("is-dragging");
  }
});
zone.addEventListener("dragover", (event) => event.preventDefault());
zone.addEventListener("drop", (event) => {
  event.preventDefault();
  entered = 0;
  zone.classList.remove("is-dragging");
  if (state.busy) return;
  if (event.dataTransfer.files.length !== 1) {
    setError("请一次选择一张图片。");
    return;
  }
  pickFile(event.dataTransfer.files[0]);
});
el("provider").addEventListener("change", () => {
  el("provider-detail").textContent = currentProvider()?.detail || "";
  clearReport();
  updateControls();
});
el("question").addEventListener("input", () => {
  if (el("result-tag").hidden === false || el("results").querySelector(".failed")) clearReport();
  updateControls();
});
el("analysis-form").addEventListener("submit", analyze);
readStatus();

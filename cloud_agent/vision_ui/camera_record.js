"use strict";

(() => {
  const mount = document.getElementById("camera-record");
  if (!mount) return;
  document.getElementById("camera-command").textContent =
    "python -m cloud_agent.camera_link 用户名@板子地址 --port " + (location.port || "80");
  const card = mount.closest("article");
  const tag = document.getElementById("sample-tag");
  const node = (tag, text, className) => {
    const item = document.createElement(tag);
    if (text != null) item.textContent = text;
    if (className) item.className = className;
    return item;
  };
  const shot = node("div", null, "camera-shot");
  const photo = node("img");
  photo.alt = "导入的相机回放帧";
  const svgNS = "http://www.w3.org/2000/svg";
  const overlay = document.createElementNS(svgNS, "svg");
  overlay.setAttribute("aria-hidden", "true");
  const box = document.createElementNS(svgNS, "rect");
  box.setAttribute("vector-effect", "non-scaling-stroke");
  overlay.append(box);
  shot.append(photo, overlay);
  const info = node("div", null, "camera-info");
  const origin = node("p", null, "camera-origin");
  const tally = node("p", null, "camera-tally");
  const listLabel = node("label", "查看检测框");
  const list = node("select");
  list.id = "camera-detection";
  listLabel.htmlFor = list.id;
  const useFrame = node("button", "用此帧进行图像识别", "quiet");
  useFrame.type = "button";
  info.append(origin, tally, listLabel, list, useFrame);

  const upload = node("div", null, "camera-import");
  const choose = node("button", "导入相机回放", "quiet");
  choose.type = "button";
  const picker = node("input");
  picker.type = "file";
  picker.accept = ".jpg,.jpeg,.png,.json";
  picker.multiple = true;
  picker.hidden = true;
  choose.addEventListener("click", () => picker.click());
  const help = node("p", "选择一张图片。要查看数量，请同时选择同名带框 JPG 和检测 JSON。");
  const feedback = node("p", null, "camera-feedback");
  feedback.setAttribute("role", "status");
  feedback.hidden = true;
  upload.append(choose, picker, help, feedback);
  mount.append(shot, info, upload);
  shot.hidden = info.hidden = true;
  let current = null;
  let loading = false;
  let changes = 0;
  let imageUrl = null;
  let displayedBlob = null;
  let latest = null, fetchingRevision = null;
  let expiryTimer, retryTimer, lastArrival = 0, advancing = false, needsPair = false;
  const staleMs = 8000;
  function updateStatus() {
    clearTimeout(expiryTimer);
    if (!current) return;
    let state = "replay", label = "已导入回放帧";
    if (current.source === "ros") {
      const age = Date.now() - Date.parse(current.captured_at);
      const remaining = staleMs - Math.max(age, performance.now() - lastArrival);
      if (!Number.isFinite(age) || age < -staleMs) {
        state = "clock"; label = "ROS 采集时钟待核对";
      } else if (remaining <= 0) {
        state = "stale"; label = "ROS 画面已过期";
      } else {
        state = advancing ? "updating" : "first";
        label = advancing ? "ROS 画面连续更新" : "已收到 ROS 帧 · 等待下一帧";
        if (!document.hidden) expiryTimer = setTimeout(updateStatus, Math.ceil(remaining) + 1);
      }
    }
    tag.dataset.frameSource = current.source;
    tag.dataset.cameraState = state;
    tag.textContent = label;
    tag.className = "badge " + (state === "updating" || state === "replay" ? "success" : "pending");
    tag.title = current.source === "ros" ? "连续收到采集时间递增的同源帧后显示更新状态。超过 8 秒保留最后画面并标为过期。" : "本机导入的图片记录";
    tag.hidden = false;
    window.dispatchEvent(new CustomEvent("sense-camera-status", {detail: {state, label, revision: current.revision}}));
  }
  useFrame.addEventListener("click", () => {
    if (!displayedBlob || !current) return;
    const name = current.image_name || "相机帧";
    if (!openFrameForAnalysis(displayedBlob, name)) notify("请等待当前图像识别完成。");
  });

  function notify(message, error = false) {
    feedback.textContent = message;
    feedback.classList.toggle("error", error);
    feedback.hidden = !message;
  }

  function mark() {
    const row = current?.detections?.[Number(list.value)];
    overlay.style.display = list.value !== "" && row ? "" : "none";
    if (!row || list.value === "") return;
    const [x1, y1, x2, y2] = row.bbox_xyxy;
    box.setAttribute("x", x1);
    box.setAttribute("y", y1);
    box.setAttribute("width", x2 - x1);
    box.setAttribute("height", y2 - y1);
  }
  list.addEventListener("change", mark);

  async function render(frame) {
    latest = frame;
    if (!frame) {
      if (!current && fetchingRevision === null) return;
      ++changes;
      clearTimeout(expiryTimer); clearTimeout(retryTimer);
      current = displayedBlob = fetchingRevision = null;
      if (imageUrl) URL.revokeObjectURL(imageUrl);
      imageUrl = null; photo.removeAttribute("src");
      shot.hidden = info.hidden = true;
      for (const el of card.querySelectorAll("[data-camera-sample]")) el.hidden = false;
      delete tag.dataset.frameSource; delete tag.dataset.cameraState;
      tag.textContent = document.getElementById("overview-sample").naturalWidth ? "历史样片" : "实时流待接入";
      tag.className = "badge pending"; tag.removeAttribute("title");
      window.dispatchEvent(new CustomEvent("sense-camera-status", {detail: {state: "empty"}}));
      return;
    }
    if (document.hidden || current?.revision === frame.revision || fetchingRevision === frame.revision) return;
    clearTimeout(retryTimer);
    const change = ++changes;
    fetchingRevision = frame.revision;
    let data;
    try {
      const res = await fetch("/api/scene/frame/image?revision=" + encodeURIComponent(frame.revision),
        {cache: "no-store", signal: AbortSignal.timeout(8000)});
      if (!res.ok) throw new Error("图像正在更新，正在重新获取。");
      data = await res.blob();
    } catch {
      if (change === changes && !document.hidden) {
        notify("正在重新获取相机画面。");
        retryTimer = setTimeout(() => window.dispatchEvent(new Event("sense-reload-scene")), 1800);
      }
      return;
    } finally {
      if (change === changes) fetchingRevision = null;
    }
    if (change !== changes || document.hidden) return;
    if (feedback.textContent === "正在重新获取相机画面。") notify("");
    const now = performance.now();
    advancing = !needsPair && current?.source === "ros" && frame.source === "ros" && current.frame_id === frame.frame_id &&
      frame.captured_at > current.captured_at && now - lastArrival < staleMs &&
      Date.parse(frame.captured_at) - Date.parse(current.captured_at) <= staleMs;
    lastArrival = now;
    needsPair = false;
    const oldUrl = imageUrl;
    imageUrl = URL.createObjectURL(data);
    photo.src = imageUrl;
    if (oldUrl) URL.revokeObjectURL(oldUrl);
    current = frame;
    displayedBlob = data;
    const fromRos = frame.source === "ros";
    photo.alt = fromRos ? "ROS 桥接收到的相机帧" : "导入的相机回放帧";
    const time = frame.captured_at ? new Date(frame.captured_at).toLocaleString("zh-CN", {hour12: false}) : "未提供采集时间";
    origin.textContent = [frame.image_name, fromRos ? frame.frame_id : null, frame.width + " × " + frame.height, time].filter(Boolean).join(" · ");
    const rows = frame.detections;
    list.replaceChildren(new Option("选择目标", ""));
    listLabel.hidden = list.hidden = !rows?.length;
    if (Array.isArray(rows)) {
      const counts = new Map();
      rows.forEach((row, index) => {
        const name = row.label || row.category;
        counts.set(name, (counts.get(name) || 0) + 1);
        list.append(new Option((index + 1) + " · " + name + " · " + Math.round(row.confidence * 100) + "%", String(index)));
      });
      const categories = [...counts].map(([name, count]) => name + " " + count);
      tally.textContent = categories.length ? "本帧检测 " + rows.length + " 个目标 · " + categories.join("，") : "本帧检测到 0 个目标";
      if (frame.outside_count) tally.textContent += "（另有 " + frame.outside_count + " 个框在画面外）";
    } else {
      tally.textContent = "本帧未附检测列表，无法统计目标数量";
    }
    overlay.setAttribute("viewBox", "0 0 " + frame.width + " " + frame.height);
    mark();
    for (const el of card.querySelectorAll("[data-camera-sample]")) el.hidden = true;
    updateStatus();
    shot.hidden = info.hidden = false;
  }

  function imageData(file) {
    return new Promise((resolve, reject) => {
      const reader = new FileReader();
      reader.onload = () => {
        const prefix = /\.png$/i.test(file.name) ? "image/png" : "image/jpeg";
        resolve("data:" + prefix + ";base64," + reader.result.split(",")[1]);
      };
      reader.onerror = () => reject(new Error("读取图片失败，请重新选择。"));
      reader.readAsDataURL(file);
    });
  }

  picker.addEventListener("change", async () => {
    if (loading || !picker.files.length) return;
    const files = [...picker.files];
    picker.value = "";
    loading = true;
    choose.disabled = true;
    try {
      const images = files.filter(f => /\.(jpe?g|png)$/i.test(f.name));
      const reports = files.filter(f => /\.json$/i.test(f.name));
      if (images.length !== 1 || reports.length > 1 || files.length !== 1 + reports.length) {
        throw new Error("请选择一张 JPG/PNG，可同时选择其检测 JSON。");
      }
      const [picture] = images, [report] = reports;
      if (!picture.size || picture.size > 8 * 1024 * 1024) throw new Error("图片须非空且不超过 8 MiB。");
      if (report && (!report.name.endsWith(".detections.json") ||
          picture.name !== report.name.slice(0, -".detections.json".length) + ".detected.jpg")) {
        throw new Error("请选择同名的 *.detected.jpg 和 *.detections.json。");
      }
      if (report && report.size > 512 * 1024) throw new Error("检测 JSON 最大为 512 KiB。");
      notify("正在读取回放帧…");
      const body = {image_name: picture.name, image: await imageData(picture)};
      if (report) {
        try { body.report = JSON.parse(await report.text()); }
        catch { throw new Error("检测文件不是有效的 JSON。"); }
        body.report_name = report.name;
      }
      const res = await fetch("/api/scene/frame", {
        method: "POST", headers: {"Content-Type": "application/json"}, body: JSON.stringify(body),
      });
      const result = await res.json();
      if (!res.ok || !result.frame) throw new Error(result.error || "导入回放帧失败。");
      window.dispatchEvent(new CustomEvent("sense-frame-updated", {detail: result.frame}));
      await render(result.frame);
      notify("已载入本机回放帧。");
    } catch (error) {
      notify(error instanceof TypeError ? "连接中断，请检查工作台后重试。" : error.message, true);
    } finally {
      loading = false;
      choose.disabled = false;
    }
  });

  window.addEventListener("sense-scene-loaded", (event) => {
    if (!loading) render(event.detail?.frame).catch(error => notify(error.message, true));
  });
  document.addEventListener("visibilitychange", () => {
    clearTimeout(retryTimer);
    clearTimeout(expiryTimer);
    if (document.hidden) {
      advancing = false;
      needsPair = true;
    } else {
      updateStatus();
      if (latest) render(latest).catch(error => notify(error.message, true));
    }
  });
})();

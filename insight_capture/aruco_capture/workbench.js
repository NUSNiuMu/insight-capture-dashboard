import { Trajectory, poseFromState } from "./trajectory.js";
import { DevicePanel } from "./devices.js";
import { LerobotPlayer } from "./lerobot.js";
import { DataManager } from "./datamanager.js";
const $ = (id) => document.getElementById(id),
  sides = ["left", "right"];
const names = {
  head: "Insight9 观察相机",
  stereo: "Insight9 双目（红外，绿框 = 已定位）",
  rgb_left_up: "左手上侧 RGB",
  rgb_left_down: "左手下侧 RGB",
  rgb_right_up: "右手上侧 RGB",
  rgb_right_down: "右手下侧 RGB",
  left: "左手",
  right: "右手",
  both: "双手",
};
const reasonText = {
  marker_not_detected: "未检测到 cube",
  not_enough_markers_visible: "可见标记数量不足",
  pnp_solve_failed: "位姿求解失败",
  low_inlier_ratio: "内点比例过低",
  insufficient_face_support: "有效标记面不足，几何不稳定",
  degenerate_geometry: "标记共面/退化，无法求解",
  depth_out_of_range: "推算深度超出合理范围",
  reprojection_too_high: "重投影误差过大",
  pose_jump: "位姿跳变，当前帧无效",
  head_vio_reset: "VIO 重置，请重新录制",
  missing_head_pose: "等不到这一帧的 VIO 位姿",
  missing_calibration: "缺少相机标定或外参",
  missing_head_pose_or_calibration: "缺少同步 VIO 或标定",
  image_decode_failed: "画面解码失败",
  teleop_stream_missing: "没有机械臂状态",
  teleop_arm_missing: "状态流中缺少这条手臂",
  teleop_pose_invalid: "机械臂位姿无效",
  missing_head_frame: "此时刻缺少头部画面",
};
// Functions, not inline reads: armCards has a local named status.
const teleopMode = () => status?.capture_mode === "teleop";
const liveTeleop = () => status?.teleop || {};
// With the trail on, the live 3D view keeps only this many recent seconds.
const TRAIL_SECONDS = 3;
let mode = "capture",
  status = null,
  records = [],
  selectedName = "",
  review = null,
  parts = [],
  dirty = false,
  // The segments are a generated draft (pause boundaries or the model's) that
  // no one has edited yet: not saved, but nothing is lost by leaving, since the
  // draft is on disk and loads again. Only edits make the segments `dirty`.
  generated = false,
  // A 模型逐段标注 request is being queued / a 中文转英文 request is running.
  labelBusy = false,
  translateBusy = false,
  // The segment object open in the editor: labels typed there go straight into
  // it (applyLabels), so leaving it is when its Chinese gets translated.
  openPart = null,
  // Model jobs of every recording (GET /api/jobs), for the queue panel.
  jobList = [],
  editing = -1,
  // Segments picked for merging on the timeline, held by object so they
  // survive re-sorting; `anchor` is where a Shift-click range starts.
  selection = new Set(),
  anchor = null,
  playing = false,
  currentTime = 0,
  frameVersion = 0,
  liveRows = [],
  trailMode = true,
  cursor = 0,
  epoch = -1,
  liveStreams = [],
  renderedStreams = "",
  lastPoseTime = 0,
  actionBusy = false,
  exportBusy = false,
  reviewBusy = false,
  editorDirty = false,
  lastRenderedFrame = "",
  exportSelection = new Set(),
  datasets = [],
  poseInfo = null,
  poseTimer = null,
  poseFilterTimer = null,
  // Shared task/subtask vocabulary; segments keep its ids next to free text.
  actionTable = { version: "", tasks: [] },
  // Pre-annotation service status and the open session's draft / job.
  service = null,
  draftInfo = null,
  draftTimer = null,
  // Subtask labelling (子任务标注): the shared list (subtask_table.py), this
  // recording's episodes [{start_s, task, spans: [{end_s, index, text}]}] in
  // time order (the one space just started may have no span yet), the steps
  // Backspace / Ctrl+Z go back through, and the autosave.
  subtaskTable = { task: "", subtasks: [] },
  chains = [],
  undoSteps = [],
  // Each recording keeps its own undo steps while the page is open.
  undoBySession = new Map(),
  labelsFor = "",
  labelSave = { timer: null, version: 0, saved: 0, busy: false, again: false, state: "", error: "" },
  tableSaveTimer = null,
  qualityTimer = null,
  // The recording-mode switch while the workbench restarts into the new mode:
  // {target, since, down} (down: the service was seen gone, i.e. restarting).
  modeSwitch = null,
  modeNoteShown = false;
const CJK = /[㐀-鿿]/;
const scene = new Trajectory($("scene"), $("sceneEmpty"));
const lerobot = new LerobotPlayer(notice);
const devicePanel = new DevicePanel(api);
const dataManager = new DataManager({
  api,
  notice: (...args) => notice(...args),
  el: (...args) => el(...args),
  onChange: () => renderDatasetFolders(),
  removeFromDataset: (dataset, session) => deleteDatasetSession(dataset, session),
  // A dataset in the player at the foot of 数据管理; with a recording, only
  // the episodes it contributed.
  playDataset: async (name, session) => {
    await lerobot.open(name);
    if (session) await lerobot.playSession(session, false);
  },
  // 其他位置: the player's added folders.
  addFolder: () => lerobot.pickFolder(),
  removeFolder: (path) => lerobot.removeFolder(path),
  loadFolders: () => lerobot.loadFolders(),
  // A recording in 回放与标注.
  playRecording: (name) => {
    location.hash = "#review?session=" + encodeURIComponent(name);
  },
  deleteDatasets: (names) => deleteDatasetFolders(names),
  deleteRecordings: (names) => deleteRecordings(names),
  refreshDatasets: () => refreshDatasets(),
  refreshRecords: () => refresh(),
  confirmDelete: (title, body) => confirmDelete(title, body),
});
lerobot.onFolders = (folders) => dataManager.setFolders(folders);
// Live rates as whole numbers: a jumping decimal makes the chips change width.
const hz = (value) => `${Math.round(Number(value) || 0)} Hz`;
const el = (tag, text, cls) => {
  const x = document.createElement(tag);
  if (text !== undefined) x.textContent = text;
  if (cls) x.className = cls;
  return x;
};
// Messages float over the page (see #message in the CSS): showing, growing or
// hiding one never shifts the layout under the timeline or the video.
// The toast at the top of the page fades out on its own: plain messages after
// 4 s, errors after 8 s, an 撤销 offer after 10 s; one that asks for a choice
// (填入结果 / 不用了, 恢复 / 丢弃) stays until answered or closed. The pointer on
// it holds it. Callers append their action buttons right after notice(), so the
// timeout is chosen once those are in.
const toast = { timer: 0, fade: 0, error: false };
const TOAST_FADE_MS = 600;
function notice(text, error = false) {
  const box = $("message");
  clearTimeout(toast.timer);
  clearTimeout(toast.fade);
  box.classList.remove("fading");
  // The same error again (status polls repeat it): keep it up, no flicker.
  // (Not for plain messages: those may get a fresh 撤销 button appended.)
  const same = error && !!text && !box.hidden && box.dataset.text === text && box.classList.contains("error");
  if (!same) {
    box.textContent = text;
    box.className = error ? "error" : "";
    box.dataset.text = text;
    if (text) {
      const close = el("button", "×", "quiet toast-close");
      close.type = "button";
      close.setAttribute("aria-label", "关闭提示");
      close.onclick = () => notice("");
      box.append(close);
    }
  }
  box.hidden = !text;
  toast.error = error;
  if (!text) return;
  queueMicrotask(() => scheduleToastFade(error));
}
function scheduleToastFade(error) {
  const box = $("message");
  if (box.hidden) return;
  const actions = [...box.querySelectorAll("button:not(.toast-close)")];
  if (actions.some((b) => !b.textContent.startsWith("撤销"))) return; // waits for an answer
  const ms = actions.length ? 10000 : error ? 8000 : 4000;
  clearTimeout(toast.timer);
  toast.timer = setTimeout(function fadeOut() {
    // Held only while the pointer is really on it (asked now, not tracked
    // with enter/leave events: a toast replaced under the pointer never
    // gets its leave event, and the hold used to stick for good).
    if (box.matches(":hover")) {
      toast.timer = setTimeout(fadeOut, 1000);
      return;
    }
    box.classList.add("fading");
    toast.fade = setTimeout(() => {
      box.hidden = true;
      box.classList.remove("fading");
    }, TOAST_FADE_MS);
  }, ms);
}
$("message").addEventListener("pointerenter", () => {
  // Back under the pointer while fading: show it again and wait.
  if (!$("message").classList.contains("fading")) return;
  $("message").classList.remove("fading");
  clearTimeout(toast.fade);
  scheduleToastFade(toast.error);
});
async function api(path, method = "GET", body) {
  const r = await fetch(path, {
    method,
    headers: body === undefined ? {} : { "Content-Type": "application/json" },
    body: body === undefined ? undefined : JSON.stringify(body),
  });
  const text = await r.text();
  let data;
  try {
    data = JSON.parse(text);
  } catch {
    throw Error(
      r.ok
        ? "服务器返回了无法读取的数据"
        : `请求失败（${r.status}），请检查服务连接`,
    );
  }
  if (!r.ok) throw Error(data.error || `请求失败（${r.status}）`);
  return data;
}
function base() {
  if (!selectedName) throw Error("请先选择一条已停止的录制");
  return "/api/sessions/" + encodeURIComponent(selectedName);
}
function seconds(t, precision = 2) {
  const n = Math.max(0, Number(t) || 0);
  return `${String(Math.floor(n / 60)).padStart(2, "0")}:${(n % 60).toFixed(precision).padStart(precision + 3, "0")}`;
}
function title(name) {
  return names[name] || name;
}
// Status key whose age / rate belongs to a live tile: the infrared tile shows
// the stereo pair, every other tile an image source.
function sourceKey(name) {
  return name === "stereo" ? "stereo/head" : "image/" + name;
}
// Live tiles: with stereo tracking the infrared pair follows the head camera.
// It only localises and is never recorded, so review never shows it.
function captureStreams() {
  if (status?.tracking !== "stereo") return liveStreams;
  const i = liveStreams.indexOf("head") + 1;
  return [...liveStreams.slice(0, i), "stereo", ...liveStreams.slice(i)];
}
function setDirty(value) {
  dirty = value;
  generated = false;
  $("dirty").hidden = !value;
  clearTimeout(wipTimer);
  if (value && review && selectedName) wipTimer = setTimeout(saveWip, 2000);
}
// Segments replaced by a generated draft: an untouched replacement of nothing
// (no segments, or an earlier untouched draft) is not an edit.
function installGenerated(next) {
  const replacing = dirty || (parts.length > 0 && !generated);
  parts = next;
  setDirty(replacing);
  generated = !replacing;
  return replacing;
}
// The 有未保存修改 tag in the recordings list, without reloading the list.
function markWip(name, on) {
  const r = records.find((x) => x.name === name);
  if (r && r.wip !== on) {
    r.wip = on;
    renderDrawer();
  }
}
// Unsaved edits are stashed on the server (segments_wip.json) two seconds after
// the last change, so a reload or a crashed browser does not lose them;
// 保存全部标注 still writes segments.json and clears the stash.
let wipTimer = null;
async function saveWip() {
  if (!dirty || !review || !selectedName) return;
  const name = selectedName;
  try {
    await api(base() + "/wip", "POST", { segments: parts });
    markWip(name, true);
  } catch (e) {
    if (name === selectedName) notice("未保存的修改暂存失败：" + e.message, true);
  }
}
async function offerWip(name) {
  let wip;
  try {
    wip = await api(base() + "/wip");
  } catch {
    return;
  }
  if (!wip || name !== selectedName || dirty) return;
  const when = new Date(wip.saved_unix_ns / 1e6).toLocaleString("zh-CN", { hour12: false, timeZone: "Asia/Shanghai" });
  notice(`这条录制有 ${when} 暂存的未保存修改（${wip.segments.length} 段）。`);
  const restore = el("button", "恢复", "quiet"),
    drop = el("button", "丢弃", "quiet");
  restore.onclick = () => {
    if (name !== selectedName) return;
    const previous = parts.map((p) => ({ ...p }));
    parts = wip.segments;
    selection = new Set();
    resetEditor();
    renderParts();
    setDirty(true);
    notice("已恢复暂存的修改，确认后点「保存全部标注」");
    offerUndo("撤销恢复", previous);
    applyPendingTranslations();
  };
  drop.onclick = async () => {
    await api(base() + "/wip", "DELETE").catch(() => {});
    markWip(name, false);
    notice("已丢弃暂存的修改");
  };
  $("message").append(restore, drop);
}
function bind(id, fn) {
  $(id).addEventListener("click", async () => {
    const b = $(id);
    b.disabled = true;
    try {
      await fn();
    } catch (e) {
      notice(e.message, true);
    } finally {
      b.disabled = false;
      updateControls();
    }
  });
}
function updateControls() {
  updateModelButtons();
  const active = !!status?.recording;
  $("start").hidden = active;
  $("stop").hidden = !active;
  $("start").disabled =
    actionBusy || exportBusy || !status || status?.reconfiguring || !!modeSwitch;
  $("stop").disabled = actionBusy;
  $("play").disabled = !review;
  for (const id of ["prevFrame", "nextFrame", "qc", "save", "add", "autoSegment", "splitPart", "moveBoundary"])
    $(id).disabled = !review || reviewBusy;
  $("sessions").disabled = reviewBusy || exportBusy;
  for (const id of ["from", "to", "task", "taskId", "subtask", "hands"])
    $(id).disabled = reviewBusy;
  $("subtaskId").disabled = reviewBusy || !tableTask($("taskId").value);
  $("undoLabel").disabled = !review || !undoSteps.length;
  $("clearLabels").disabled = !review || (!chains.length && !parts.length);
  for (const id of ["poseSource", "poseFilter", "poseRecompute"])
    $(id).disabled = !review || reviewBusy || !!poseInfo?.job?.running;
  updateMerge();
  renderDraft();
  updateSessionNav();
  updateBatchExport();
}
const FULLSCREEN_ICON =
  '<svg viewBox="0 0 24 24" aria-hidden="true"><path d="M8 3H5a2 2 0 0 0-2 2v3M16 3h3a2 2 0 0 1 2 2v3M8 21H5a2 2 0 0 1-2-2v-3M16 21h3a2 2 0 0 0 2-2v-3"/></svg>';
function videoCards(streams) {
  const key = streams.join("|");
  if (renderedStreams === key) return;
  renderedStreams = key;
  for (const img of $("videos").querySelectorAll("img[data-object]"))
    URL.revokeObjectURL(img.dataset.object);
  $("videos").replaceChildren();
  for (const name of streams) {
    const card = el("div", undefined, "video-card");
    card.dataset.stream = name;
    const wrap = el("div", undefined, "image-wrap"),
      image = el("img");
    image.width = 640;
    image.height = 360;
    if (name === "stereo") {
      // Left | right side by side: a full-width row, sized like the server's
      // preview (two 320 px images and the status line).
      card.style.gridColumn = "1 / -1";
      image.width = 642;
      image.height = 294;
    }
    image.alt = title(name) + "画面";
    image.hidden = true;
    const empty = el("div", undefined, "video-empty");
    empty.innerHTML =
      '<svg viewBox="0 0 32 32" aria-hidden="true"><rect x="3" y="7" width="19" height="18" rx="3"/><path d="m22 13 7-4v14l-7-4"/><circle cx="12.5" cy="16" r="4"/></svg>';
    empty.append(el("span", "等待相机画面"));
    wrap.append(image, empty);
    const label = el("div", undefined, "video-label");
    label.append(el("strong", title(name)), el("span", "未连接", "video-rate"));
    const expand = el("button", undefined, "quiet");
    expand.innerHTML = FULLSCREEN_ICON;
    expand.setAttribute("aria-label", "全屏查看" + title(name));
    expand.dataset.fullscreen = "";
    expand.onclick = () => toggleFullscreen(card);
    label.append(expand);
    card.append(wrap, label);
    $("videos").append(card);
  }
  $("cameraCount").textContent = `${streams.length} 路视频`;
}
async function loadImage(card, url, valid = true, signal) {
  const img = card.querySelector("img"),
    empty = card.querySelector(".video-empty");
  if (!valid) {
    img.hidden = true;
    empty.hidden = false;
    empty.querySelector("span").textContent =
      mode === "capture" ? "等待相机画面" : "此时刻图像缺失";
    return;
  }
  try {
    const response = await fetch(url, { signal });
    if (!response.ok) throw Error();
    const object = URL.createObjectURL(await response.blob());
    const image = new Image();
    image.src = object;
    await image.decode();
    return { card, object };
  } catch {
    // A deliberately cancelled request is not a missing frame: return
    // nothing so the card keeps showing its current picture.
    if (signal?.aborted) return null;
    return { card, object: null };
  }
}
function applyImages(results, version) {
  for (const value of results) {
    if (!value) continue;
    const { card, object } = value;
    if (version !== frameVersion) {
      if (object) URL.revokeObjectURL(object);
      continue;
    }
    const img = card.querySelector("img"),
      empty = card.querySelector(".video-empty");
    if (img.dataset.object) URL.revokeObjectURL(img.dataset.object);
    if (object) {
      img.src = object;
      img.dataset.object = object;
      img.hidden = false;
      empty.hidden = true;
    } else {
      img.hidden = true;
      empty.hidden = false;
      empty.querySelector("span").textContent = "此时刻图像缺失";
    }
  }
}
// The live 3D view's empty-state and frame texts: the pose source differs
// between handheld UMI (ArUco cube seen by Insight9) and teleop (arm stream).
function liveSceneText() {
  const teleop = teleopMode(),
    empty = $("sceneEmpty");
  empty.querySelector("strong").textContent = teleop ? "等待机械臂状态" : "等待双臂定位";
  empty.querySelector("span").textContent = teleop
    ? "直接读取机械臂控制器；读不到时用遥操作程序转发的状态"
    : "Insight9 识别夹爪上的 cube 后显示轨迹";
}
function armCards(arms = {}, grippers = {}, rates = {}) {
  $("armCards").replaceChildren();
  for (const side of sides) {
    const p = arms[side],
      g = grippers[side],
      rate =
        mode === "capture" && teleopMode()
          ? liveTeleop().source === "direct"
            ? liveTeleop().direct.rate_hz
            : liveTeleop().rate_hz
          : rates["gripper/" + side],
      card = el("section", undefined, "arm-card " + side),
      heading = el("div", undefined, "arm-title"),
      status = el("div", undefined, "arm-status-group");
    status.append(
      el(
        "span",
        p?.valid ? "定位有效" : reasonText[p?.reason] || "等待有效定位",
        "status" + (p?.valid ? " valid" : ""),
      ),
      el("span", rate ? hz(rate) : "—", "rate"),
    );
    heading.append(el("strong", title(side) + " TCP"), status);
    const values = el("div", undefined, "arm-values"),
      coords = el("div", undefined, "coordinates");
    ["X", "Y", "Z"].forEach((axis, i) => {
      const c = el("div");
      c.append(
        el("span", axis + " / m"),
        el("strong", p?.valid ? p.position[i].toFixed(3) : "—"),
      );
      coords.append(c);
    });
    const grip = el("div", undefined, "gripper-value");
    grip.append(
      el("span", "开合度 / mm"),
      el("strong", g?.valid ? (g.width_m * 1000).toFixed(1) : "—"),
    );
    const meter = el("div", undefined, "gripper-meter"),
      fill = el("i");
    fill.style.width = g?.valid ? `${Math.min(100, g.width_m * 1000)}%` : "0";
    meter.append(fill);
    grip.append(meter);
    values.append(coords, grip);
    // Stereo tracking: observe() saw exact points, so the error that means
    // something is the stereo solve's, over the views that saw the cube.
    const px = p?.stereo?.stereo_reprojection_px ?? p?.reprojection_px,
      views = p?.stereo
        ? p.stereo.views === 2
          ? " · 左右红外"
          : " · 单侧红外"
        : "";
    const detail =
      p?.valid && p.marker_ids
        ? `标记 ${p.marker_ids.join(", ")} · ${p.single_face ? "单面定位" : "多面定位"}${views} · 重投影 ${px != null ? px.toFixed(2) : "—"} px`
        : mode === "capture" && teleopMode()
          ? liveTeleop().source
            ? `机械臂指尖 · ${liveTeleop().source === "direct" ? "直读控制器" : "遥操作转发"}` +
              (liveTeleop().connected && liveTeleop().stage ? ` · 阶段 ${liveTeleop().stage}` : "") +
              ` · 开口${g?.valid ? (g.direct ? "来自夹爪电机反馈" : g.measured ? "来自遥操作转发的反馈" : "暂无反馈，按下发指令") : "无数据"}`
            : "没有机械臂状态"
          : mode === "capture"
            ? "等待 cube 观测及串口开合度"
            : "与当前回放时刻同步";
    card.append(heading, values, el("p", detail, "arm-detail"));
    $("armCards").append(card);
  }
}
function liveArms(s) {
  return Object.fromEntries(
    sides.map((side) => {
      const p = s.arms[s.arm_bindings[side]];
      return [
        side,
        p?.matrix
          ? {
              ...p,
              position: p.matrix.slice(0, 3).map((r) => r[3]),
              rotation: p.matrix.slice(0, 3).map((r) => r.slice(0, 3)),
            }
          : p,
      ];
    }),
  );
}
function teleopReadiness(s) {
  const age = (k) => s.sources_age_s[k] ?? Infinity,
    t = s.teleop || {},
    d = t.direct || {},
    arm = (side) => s.arms[s.arm_bindings[side]];
  return [
    [
      "Insight9 图像",
      age("image/head") < 2,
      age("image/head") < 2 ? hz(s.source_rates_hz["image/head"]) : "等待接入",
    ],
    // Joints and grippers read straight off the controller link; the teleop
    // program's stream stands in when that is unavailable.
    [
      "机械臂反馈",
      !!t.source,
      d.connected
        ? `${hz(d.rate_hz)} · 直读控制器` + (d.query?.active ? ` · 夹爪查询 ${hz(d.query.rate_hz)}` : "")
        : t.connected
          ? `来自遥操作程序（直读：${d.error || "无数据"}）`
          : `等待控制器 ${d.robot_ip || ""}${d.error ? "：" + d.error : ""}`,
    ],
    // Only needed for the controller's Y button (and the teleop stage).
    [
      "遥操作程序",
      !!t.connected,
      t.error
        ? t.error
        : t.connected
          ? `${hz(t.rate_hz)} · ${t.stage || "—"}`
          : "未运行（手柄 Y 键录制不可用）",
    ],
    ...sides.map((side) => {
      const g = s.grippers[side];
      return [
        title(side) + "臂",
        !!arm(side)?.valid,
        !t.source
          ? "无数据"
          : !arm(side)?.valid
            ? reasonText[arm(side)?.reason] || "未就绪"
            : g?.valid
              ? `就绪 · 夹爪${g.direct ? "电机反馈" : g.measured ? "反馈（遥操作转发）" : "仅指令"}`
              : "就绪 · 夹爪无数据",
      ];
    }),
  ];
}
let lastRecordEvent; // undefined until the first status poll
function followRecordEvent(event) {
  // Recordings started or stopped from the controller (or the HTTP API):
  // the page did not ask, so say what happened. The first poll only notes
  // where the sequence is; a restarted server starts it again.
  const seq = event?.seq ?? 0;
  if (lastRecordEvent === undefined || seq === lastRecordEvent) {
    lastRecordEvent = seq;
    return;
  }
  lastRecordEvent = seq;
  if (!event) return;
  const who = { controller: "手柄", http: "接口", watchdog: "系统" }[event.source] || event.source;
  if (event.error) notice(`${who}${event.action === "start" ? "开始" : "结束"}录制被拒绝：${event.error}`, true);
  else if (event.source === "watchdog") notice(`${event.reason || "已自动结束录制"}：${event.session}`, true);
  else if (event.action === "start") notice(`${who}已开始录制 ${event.session}`);
  else notice(`${who}已结束录制，${event.session} 已保存，可在回放与标注中查看`);
  refresh().catch(() => {});
}
// Edge mode (capture.json "edge"): every input comes from the RDK X5 board,
// which also records. Shown: link latency (board receive -> here), how many
// MB/s of samples the link carries, the cable's speed when it is under
// 1000 Mb/s full duplex, board load, images the link had to drop since
// connecting, the board's free space (and how many minutes of recording that
// is), and the copy of finished sessions to this host. A slow cable or a
// latency over 1 s turns the item amber. Why it is not connected is in the
// alerts line.
function edgeItem(e) {
  if (!e.connected) return ["RDK 板子", false, "未连接"];
  const parts = [],
    r = e.record || {},
    s = e.sync || {},
    cable = e.link || {};
  const slowCable =
    (cable.speed_mbps != null && cable.speed_mbps < 1000) ||
    (cable.duplex != null && cable.duplex !== "full");
  const lagging = !!e.latency_ms && e.latency_ms.p50 > 1000;
  // Frames the board drops right now (sent too late or not at all), from the
  // change in its counters over the last second.
  const dropping = (e.dropped_s ?? 0) >= 1;
  // Rows the board's recorder had to drop in the recording under way (its
  // buffer was full: the card fell behind), and that buffer once it grows.
  const recDrops = r.recording ? Object.values(r.drops || {}).reduce((a, b) => a + b, 0) : 0;
  if (e.latency_ms) parts.push(`延迟 ${e.latency_ms.p50} ms`);
  if (e.board_mb_s != null && e.sent_mb_s != null)
    parts.push(`板子收 ${e.board_mb_s} MB/s · 发 ${e.sent_mb_s} MB/s`);
  else if (e.sent_mb_s != null) parts.push(`链路 ${e.sent_mb_s} MB/s`);
  if (slowCable)
    parts.push(
      `网口只有 ${cable.speed_mbps ?? "?"} Mb/s${cable.duplex && cable.duplex !== "full" ? " 半双工" : ""}`,
    );
  if (e.cpu_percent != null) parts.push(`CPU ${Math.round(e.cpu_percent)}%`);
  if (e.temperature_c != null) parts.push(`${Math.round(e.temperature_c)}°C`);
  if (dropping) parts.push(`正在丢帧 ${Math.round(e.dropped_s)} 帧/秒`);
  else if (e.dropped) parts.push(`传输丢 ${e.dropped} 帧`);
  if (recDrops) parts.push(`录制丢了 ${recDrops} 条`);
  else if (r.recording && (r.queue_mb ?? 0) >= 64) parts.push(`录制缓冲 ${Math.round(r.queue_mb)} MB`);
  if (r.free_bytes != null) {
    const rate = r.write_rate > 1e6 ? r.write_rate : 15e6;
    parts.push(
      `剩余 ${(r.free_bytes / 1e9).toFixed(1)} GB（约 ${Math.floor(r.free_bytes / rate / 60)} 分钟）`,
    );
  }
  if (s.current) parts.push(`拷贝 ${s.current} ${s.percent ?? 0}%`);
  else if (r.unsynced) parts.push(`待拷贝 ${r.unsynced} 条`);
  return ["RDK 板子", !slowCable && !lagging && !dropping && !recDrops, parts.join(" · ") || "已连接"];
}
// The table marker (table_marker.py): calibrated, collecting or not in view.
function tableItem(t) {
  if (t.problem) return ["桌面码", false, t.problem];
  const size = Math.round(t.size_m * 1000);
  if (t.state === "calibrated")
    return [
      "桌面码",
      true,
      `ID ${t.id} · 离相机 ${t.distance_m ?? "?"} m · 散布 ${t.spread_mm} mm / ${t.spread_deg}°` +
        // measured on the infrared pair only; the stereo frame does not depend on size_m
        (t.side_mm
          ? ` · 边长 ${t.side_mm} mm` + (Math.abs(t.side_mm / size - 1) > 0.05 ? `（设置是 ${size} mm）` : "")
          : "") +
        (t.tilt_deg > 10 ? ` · 码倾斜 ${t.tilt_deg}°` : ""),
    ];
  if (t.state === "collecting")
    return [
      "桌面码",
      false,
      `标定中 ${t.collected} / ${t.needed} 帧` + (t.rejected ? ` · 跳过 ${t.rejected} 帧：${t.skipped}` : ""),
    ];
  return [
    "桌面码",
    false,
    (t.vio_reset ? "VIO 重置过，" : "") +
      `没看到 ID ${t.id}（${size / 10} cm）` +
      (t.note ? `：${t.note}` : ""),
  ];
}
function readyChips(items) {
  return items.map(([label, ok, value]) => {
    const d = el("div", undefined, "ready-item" + (ok ? " ok" : ""));
    d.append(el("i"), el("strong", label), el("span", value));
    return d;
  });
}
function hoursText(hours) {
  const minutes = Math.round(Number(hours) * 60);
  return minutes < 60
    ? `${minutes} 分钟`
    : `${Math.floor(minutes / 60)} 小时 ${minutes % 60} 分`;
}
// Edge mode: Insight9 as the board sees it through Insight9's own HTTP API
// (the endpoints of its web page): its camera program on or off ("Device
// Sleep"), ROS_DOMAIN_ID against the board's, topic prefix, version,
// temperature and uptime, and what the board found or did when its data
// stopped. The buttons have the board wake it, put it to sleep, restart its
// camera program or reboot it; all but waking are refused while recording.
let insightBusy = false;
function insightPanel(s) {
  const panel = $("insightPanel");
  if (!panel) return; // an index.html from before the panel
  panel.hidden = mode !== "capture" || !s?.edge;
  if (panel.hidden) return;
  const e = s.edge,
    i = e.connected ? e.insight : null,
    ok = !!i && !i.error;
  $("insightSummary").textContent = !e.connected
    ? "板子未连接"
    : !i
      ? "等待板子报告 Insight9 的状态…"
      : i.error
        ? i.error
        : i.enabled === true
          ? "相机程序运行中"
          : i.enabled === false
            ? "休眠中（相机程序已停止）"
            : "相机程序状态未知";
  const facts = [];
  if (ok) {
    // Head frames as the board gets them from Insight9 (its own counters,
    // every second): that is Insight9's health. Whether they also reach this
    // page is the link's business (the "RDK 板子" item).
    const boardHz = e.head_hz,
      pageAge = s.sources_age_s?.["image/head"] ?? Infinity,
      pageHz = s.source_rates_hz?.["image/head"] || 0,
      sameDomain = i.domain == null || i.domain === i.board_domain;
    facts.push(
      ["相机程序", i.enabled === true, i.enabled === true ? "运行中" : i.enabled === false ? "已停止（休眠）" : "未知"],
      [
        "头部画面",
        boardHz > 0,
        boardHz == null
          ? "等待板子统计"
          : boardHz > 0
            ? `板子收 ${hz(boardHz)}` + (pageAge < 2 ? `，页面 ${hz(pageHz)}` : "，没到页面（看「RDK 板子」一项）")
            : "板子没收到",
      ],
    );
    if (i.domain != null)
      facts.push(["ROS 域", sameDomain, sameDomain ? String(i.domain) : `${i.domain}（板子在 ${i.board_domain}）`]);
    if (i.prefix) facts.push(["话题前缀", true, i.prefix]);
    if (i.version) facts.push(["版本", true, String(i.version)]);
    if (i.temperature_c != null)
      facts.push(["温度", Number(i.temperature_c) < 75, `${Number(i.temperature_c).toFixed(1)}°C`]);
    if (i.uptime_h != null) facts.push(["已运行", true, hoursText(i.uptime_h)]);
  }
  if (i?.camera) facts.push(["地址", ok, i.camera]);
  else if (i?.link) facts.push(["网卡", false, `${i.link.interface}：${i.link.address || "没有 IP"}`]);
  $("insightFacts").replaceChildren(...readyChips(facts));
  $("insightHint").textContent = i?.note
    ? "板子：" + i.note
    : "板子通过 Insight9 自带网页的接口读取和控制它；Insight9 的数据断了，板子会自动唤醒或重启它。";
  const blocked = insightBusy || !ok,
    recording = !!s.recording;
  $("insightRefresh").disabled = insightBusy || !e.connected;
  $("insightWake").disabled = blocked || i.enabled === true; // already running: nothing to wake
  $("insightRestart").disabled = blocked || recording;
  $("insightReboot").disabled = blocked || recording;
  $("insightSleep").disabled = blocked || recording || i.enabled === false;
}
const insightWorking = {
  refresh: "正在刷新…",
  wake: "正在唤醒…",
  sleep: "正在让它休眠…",
  restart: "正在重启相机程序（约 5 秒）…",
  reboot: "正在让它整机重启…",
};
async function insightAction(action, question) {
  if (question && !window.confirm(question)) return;
  insightBusy = true;
  $("insightMessage").textContent = insightWorking[action];
  insightPanel(status);
  try {
    const r = await api("/api/edge/insight", "POST", { action });
    $("insightMessage").textContent = r.message;
  } catch (err) {
    $("insightMessage").textContent = err.message;
  } finally {
    insightBusy = false;
    insightPanel(status);
  }
}
if ($("insightPanel")) {
  $("insightRefresh").onclick = () => insightAction("refresh");
  $("insightWake").onclick = () => insightAction("wake");
  $("insightRestart").onclick = () =>
    insightAction("restart", "重启 Insight9 的相机程序？头部数据会中断几秒到十几秒。");
  $("insightReboot").onclick = () =>
    insightAction("reboot", "让 Insight9 整机重启？大约 1～2 分钟没有头部数据。");
  $("insightSleep").onclick = () =>
    insightAction(
      "sleep",
      "让 Insight9 休眠（停止它的相机程序）？之后板子不会自动唤醒它，要在这里点「唤醒」。",
    );
}
function readiness(s) {
  if (s.capture_mode === "teleop") {
    $("readiness").replaceChildren(...readyChips(teleopReadiness(s)));
    return;
  }
  const age = (k) => s.sources_age_s[k] ?? Infinity,
    stereo = s.tracking === "stereo",
    c = s.calibration;
  const items = [
    ...(s.edge ? [edgeItem(s.edge)] : []),
    [
      "Insight9 图像",
      age("image/head") < 2,
      age("image/head") < 2
        ? hz(s.source_rates_hz["image/head"])
        : "等待接入",
    ],
    // Stereo tracking localises on the infrared pair (counted in pairs).
    ...(stereo
      ? [
          [
            "红外双目",
            age("stereo/head") < 2,
            age("stereo/head") < 2
              ? hz(s.source_rates_hz["stereo/head"])
              : "等待接入",
          ],
        ]
      : []),
    s.vio_enabled
      ? [
          "VIO",
          age("vio/head") < 2,
          age("vio/head") < 2
            ? hz(s.source_rates_hz["vio/head"])
            : "等待接入",
        ]
      : ["VIO", true, "已禁用（固定相机模式）"],
    [
      "内参 / 外参",
      s.calibrated,
      s.calibrated
        ? "就绪"
        : !c.intrinsic
          ? "缺少相机内参"
          : !c.extrinsic
            ? "缺少 IMU→RGB 外参"
            : stereo && !c.stereo_intrinsic
              ? "缺少红外双目内参"
              : "缺少 IMU→左红外外参",
    ],
    ...sides.map((side) => [
      title(side) + "编码器",
      !!s.grippers[side]?.valid,
      s.grippers[side]?.valid ? "就绪" : s.peripherals_released ? "已释放给其他程序" : "未就绪",
    ]),
    ...(s.table_marker?.enabled || s.table_marker?.problem ? [tableItem(s.table_marker)] : []),
  ];
  $("readiness").replaceChildren(...readyChips(items));
}
// Polling runs inside the capture service's process, so every request costs it
// time it needs for the cameras. The trajectory gets a row every 0.1 s, so it
// and the camera tiles are polled at 10 Hz; status (readiness, rates, arm
// cards) at 5 Hz, and once a second while the tab is hidden.
const LIVE_PERIOD_MS = 100;
function statusPeriodMs() {
  return document.hidden ? 1000 : 200;
}
// When pollLive last got trajectory rows (performance.now()).
let lastRowAt = -Infinity;
// Edge mode: how many sessions had been copied from the board at the last
// status poll; a new one is added to the session lists.
let lastSynced = null;
// How many background recomputes / drafts the server had started or finished
// at the last status poll; a change reloads the list tags and the open
// recording.
let lastJobEvents = null;
const sampleRateEdit = { until: 0, pending: false, committedAt: 0 };
const trackingEdit = { pending: false, committedAt: 0 };
const tableEdit = { pending: false };
function syncTracking(s, requested) {
  const select = $("tracking"),
    stereoOption = select.querySelector('option[value="stereo"]'),
    unavailable = !s.stereo_configured && s.tracking !== "stereo";
  // Same rules as the sample rate: never overwrite the control while it is
  // focused, while a change is in flight, or with a response older than it.
  if (
    document.activeElement !== select &&
    !trackingEdit.pending &&
    requested >= trackingEdit.committedAt
  )
    select.value = s.tracking;
  select.disabled = !!s.recording || trackingEdit.pending;
  if (stereoOption.disabled !== unavailable) {
    stereoOption.disabled = unavailable;
    stereoOption.textContent = unavailable
      ? "红外双目（capture.json 未配置红外话题）"
      : "红外双目";
  }
}
// 录制方式: 分离式 (split) — the RDK X5 board records onto its TF card and this
// computer detects and solves; 一体式 (integrated) — the devices hang off this
// computer, which does everything. Switching restarts the workbench (app.py), so
// the page waits for the service to come back and then reloads.
const RECORD_MODES = {
  split: {
    label: "分离式",
    detail: "RDK 板子接设备并录到它的 TF 卡上，这台电脑做检测和解算，停止后录制自动拷过来",
  },
  integrated: { label: "一体式", detail: "设备直接接这台电脑，检测、解算和录制都在这台电脑上" },
};
function syncRecordMode(s) {
  // The 一体式录制 checkbox: ticked = 一体式, not ticked = 分离式.
  const box = $("recordMode"),
    label = box.parentElement;
  if (modeSwitch) {
    if (s && (modeSwitch.down || s.record_mode === modeSwitch.target)) {
      location.reload();
      return;
    }
    if (performance.now() - modeSwitch.since < 120000) {
      box.checked = modeSwitch.target === "integrated";
      box.disabled = true;
      label.title = `正在切换到${RECORD_MODES[modeSwitch.target].label}录制，工作台重启中…`;
      return;
    }
    notice(
      `工作台 2 分钟内没有重新起来：看一下日志（docker compose -f deploy/aruco/compose.yml logs --tail=100）`,
      true,
    );
    modeSwitch = null;
  }
  const current = RECORD_MODES[s?.record_mode];
  box.disabled = !current || !!s.recording || !!s.edge?.record?.recording;
  if (!current) return;
  if (document.activeElement !== box) box.checked = s.record_mode === "integrated";
  const other = RECORD_MODES[s.record_mode === "split" ? "integrated" : "split"];
  label.title = `现在是${current.label}录制：${current.detail}。${s.record_mode === "split" ? "勾选" : "取消勾选"}切换到${other.label}录制（工作台会重启，约 10 秒），录制中不能切换`;
  if (s.record_mode_note && !modeNoteShown) {
    modeNoteShown = true;
    const failed = RECORD_MODES[s.record_mode_note.mode]?.label || s.record_mode_note.mode;
    notice(`上次切换到${failed}录制没有启动起来（${s.record_mode_note.error}），已改回${current.label}录制`, true);
  }
}
$("recordMode").addEventListener("change", async () => {
  const s = status,
    box = $("recordMode");
  if (!s?.record_mode || modeSwitch) return;
  const target = box.checked ? "integrated" : "split";
  if (target === s.record_mode) return;
  const question =
    target === "integrated"
      ? "切换到一体式录制？\n\nInsight9、鱼眼相机和编码器要直接接到这台电脑上，检测、解算和录制都在这台电脑上。" +
        "第一次切过来要在「设备连接与端口」里扫描、绑定一次这台电脑上的设备，之后来回切换各自记住。\n\n工作台会重启，约 10 秒。"
      : `切换到分离式录制？\n\n设备接到 RDK 板子（${s.record_board}）上，板子把数据录到它的 TF 卡里，这台电脑做检测和解算，` +
        "停止录制后录制自动拷过来。\n\n工作台会重启，约 10 秒。";
  if (!confirm(question)) {
    box.checked = s.record_mode === "integrated";
    return;
  }
  box.disabled = true;
  try {
    await api("/api/record-mode", "POST", { mode: target });
    modeSwitch = { target, since: performance.now(), down: false };
    notice(`正在切换到${RECORD_MODES[target].label}录制，工作台重启中…`);
    syncRecordMode(null);
    updateControls();
  } catch (e) {
    notice(e.message, true);
    box.checked = s.record_mode === "integrated";
    box.disabled = false;
  }
});
async function pollStatus() {
  const started = performance.now();
  try {
    const requested = performance.now();
    const s = await api("/api/status");
    status = s;
    liveStreams = s.streams;
    // UMI-only controls and texts are hidden by CSS in teleop mode.
    document.body.dataset.captureMode = s.capture_mode || "umi";
    lockControlsHeight();
    // The head camera's pose is in the ArUco reference frame, not the arms'
    // frame W: teleop keeps the default viewpoint.
    if (mode === "capture") scene.setCameraView(s.capture_mode === "teleop" ? null : s.camera_view);
    $("connection").textContent = "服务已连接";
    $("connectionDot").className = "online";
    $("elapsed").textContent = seconds(s.elapsed_s, 1);
    $("recordingState").textContent = s.recording ? "正在录制" : "未录制";
    $("recordingState").className = "badge" + (s.recording ? " recording" : "");
    // Never let the poll overwrite the field mid-edit, while a commit is in
    // flight, or with a response that was requested before that commit.
    const editingRate =
      document.activeElement === $("sampleRate") ||
      sampleRateEdit.pending ||
      performance.now() < sampleRateEdit.until ||
      requested < sampleRateEdit.committedAt;
    if (!editingRate) $("sampleRate").value = s.fps;
    $("sampleRate").disabled = !!s.recording;
    $("recordName").disabled = !!s.recording;
    if (document.activeElement !== $("vioEnabled")) $("vioEnabled").checked = s.vio_enabled;
    $("vioEnabled").disabled = !!s.recording;
    $("vioEnabled").parentElement.hidden = s.capture_mode === "teleop";
    for (const b of document.querySelectorAll("button[data-capture-mode]")) {
      b.setAttribute("aria-pressed", String(b.dataset.captureMode === s.capture_mode));
      b.disabled = !!s.recording;
    }
    syncRecordName(s);
    followRecordEvent(s.record_event);
    // 分离式: no robot next to this host, so no 遥操作 (CSS hides its button).
    document.body.dataset.edge = s.record_mode === "split" ? "1" : "0";
    $("poseSourceNote").innerHTML =
      s.capture_mode === "teleop"
        ? "遥操作 · 直读机械臂控制器<br />头部坐标系（云台 + VIO 俯仰，指尖 168 mm）"
        : "ArUco cube 定位<br />Insight9 VIO 参考系";
    const table = s.table_marker || {},
      recordingNow = !!s.recording || !!s.edge?.record?.recording;
    if (document.activeElement !== $("tableMarker") && !tableEdit.pending)
      $("tableMarker").checked = !!table.enabled;
    $("tableMarker").disabled = recordingNow || tableEdit.pending || !!table.problem;
    $("tableCalibrate").disabled = !table.enabled || recordingNow;
    syncTracking(s, requested);
    syncRecordMode(s);
    readiness(s);
    devicePanel.update(s);
    insightPanel(s);
    const synced = s.edge?.sync?.synced;
    if (synced !== undefined && synced !== lastSynced) {
      if (lastSynced !== null) refresh().catch(() => {});
      lastSynced = synced;
    }
    // A background recompute or draft started or finished (after a board
    // recording is copied nobody clicks anything): the list's tags and the
    // open recording.
    if (s.job_events !== undefined && s.job_events !== lastJobEvents) {
      if (lastJobEvents !== null) {
        refresh().catch(() => {});
        refreshSelected().catch((e) => notice(e.message, true));
      }
      lastJobEvents = s.job_events;
    }
    $("footerState").textContent = s.recording
      ? `正在保存 ${s.recording}`
      : s.capture_mode === "teleop"
        ? "采集服务运行中 · 遥操作（左手柄 Y 键开始/结束录制）"
        : s.calibrated
        ? "采集服务运行中"
        : "采集服务运行中，等待设备数据";
    if (mode === "capture") {
      videoCards(captureStreams());
      liveSceneText();
      armCards(liveArms(s), s.grippers, s.source_rates_hz);
      liveFrameLabel();
      for (const card of $("videos").children) {
        const key = sourceKey(card.dataset.stream);
        card.querySelector(".video-rate").textContent =
          (s.sources_age_s[key] ?? Infinity) < 2
            ? hz(s.source_rates_hz[key])
            : "未连接";
      }
      // The cursor follows the trajectory rows (pollLive, 10 Hz); status only
      // drives it while no rows come in, e.g. to clear it once localisation
      // frames stop arriving (status then sends no arms).
      if (performance.now() - lastRowAt > 500) scene.cursor({ arms: liveArms(s) });
    }
    if (s.error) notice(s.error, true);
    updateControls();
  } catch (e) {
    console.warn("status poll failed:", e);
    status = null;
    if (modeSwitch) modeSwitch.down = true;
    syncRecordMode(null);
    devicePanel.update(null);
    insightPanel(null);
    $("connection").textContent = "服务连接中断";
    $("connectionDot").className = "";
    $("footerState").textContent = "连接中断，请检查服务是否运行";
    if (mode === "capture") {
      armCards();
      scene.cursor(null);
      for (const card of $("videos").children) loadImage(card, "", false);
    }
    updateControls();
  }
  setTimeout(pollStatus, Math.max(100, statusPeriodMs() - (performance.now() - started)));
}
function recentRows(rows, seconds) {
  if (!trailMode || !rows.length) return rows;
  const now = rows[rows.length - 1].t;
  const cutoff = rows.findIndex((r) => now - r.t <= seconds);
  return cutoff <= 0 ? rows : rows.slice(cutoff);
}
async function pollLive() {
  const started = performance.now();
  if (mode === "capture" && status && !document.hidden) {
    try {
      if (epoch !== status.history_epoch) {
        epoch = status.history_epoch;
        cursor = 0;
        liveRows = [];
        lastPoseTime = 0;
        scene.setData([]);
      }
      const data = await api("/api/live/trajectory?after=" + cursor);
      if (data.epoch !== epoch) {
        epoch = data.epoch;
        cursor = 0;
        liveRows = [];
      } else if (data.rows.length && mode === "capture") {
        for (const r of data.rows) {
          cursor = Math.max(cursor, r.seq);
          const arms = liveArms({ ...status, arms: r.arms });
          liveRows.push({ t: r.t, arms });
        }
        liveRows = liveRows.slice(-2400);
        scene.setData(recentRows(liveRows, TRAIL_SECONDS), lastPoseTime === 0);
        lastPoseTime = cursor;
        scene.cursor({ arms: liveRows[liveRows.length - 1].arms });
        lastRowAt = performance.now();
      }
      refreshTiles();
    } catch (e) {
      notice("实时视图更新失败：" + e.message, true);
    }
  }
  // The period counts from the start of this round; rounds never overlap, and
  // a slow round is still followed by a short pause rather than an immediate
  // retry.
  setTimeout(pollLive, Math.max(20, LIVE_PERIOD_MS - (performance.now() - started)));
}
function timeoutSignal(ms) {
  if (AbortSignal.timeout) return AbortSignal.timeout(ms);
  const controller = new AbortController();
  setTimeout(() => controller.abort(), ms);
  return controller.signal;
}
// Camera tiles whose picture is being fetched right now.
const tileLoading = new WeakSet();
// Each camera tile loads on its own: pollLive starts the fetches and goes on,
// so a slow image (the service busy) holds up neither the trajectory nor the
// other tiles, and a request that hangs is given up after 3 s (the tile keeps
// its last picture).
function refreshTiles() {
  if (mode !== "capture" || !status) return;
  const version = frameVersion;
  for (const card of $("videos").children) {
    if (tileLoading.has(card)) continue;
    tileLoading.add(card);
    loadImage(
      card,
      "/api/preview/" + encodeURIComponent(card.dataset.stream),
      (status.sources_age_s[sourceKey(card.dataset.stream)] ?? Infinity) < 2,
      timeoutSignal(3000),
    )
      .then((result) => applyImages([result], version))
      .catch((e) => notice("相机画面更新失败：" + e.message, true))
      .finally(() => tileLoading.delete(card));
  }
}
// 处理与导出: 采集质量 sits beside the recordings list (right), collapsible and
// resizable; 回放与标注 keeps it in its own place below the playback.
const qualityHome = { parent: $("qualityPanel").parentNode, next: $("qualityPanel").nextSibling },
  QUALITY_WIDTH = 520,
  QUALITY_MIN = 380;
function stored(key, fallback) {
  try {
    return localStorage.getItem(key) ?? fallback;
  } catch {
    return fallback;
  }
}
function store(key, value) {
  try {
    localStorage.setItem(key, value);
  } catch {
    /* private window: the layout just is not remembered */
  }
}
function placeQuality() {
  const panel = $("qualityPanel");
  if (mode === "quality") {
    if (panel.parentNode !== $("qualitySlot")) $("qualitySlot").append(panel);
  } else if (panel.parentNode !== qualityHome.parent)
    qualityHome.parent.insertBefore(panel, qualityHome.next);
  $("qualityCollapse").hidden = true;
  $("qualityToggle").hidden = mode !== "quality";
  document.body.classList.toggle("quality-drawer", mode === "quality");
  setQualityCollapsed(stored("qualityCollapsed", "0") === "1");
  setQualityWidth(Number(stored("qualityWidth", QUALITY_WIDTH)));
}
// 采集质量 on 处理与导出 is a drawer on the right edge like 模型任务: the
// arrow tab folds it away, its left edge resizes it (both remembered).
function setQualityCollapsed(collapsed) {
  $("exportSplit").classList.toggle("quality-collapsed", collapsed);
  document.body.classList.toggle("quality-closed", collapsed);
  $("qualityToggle").textContent = collapsed ? "‹" : "›";
  $("qualityToggle").title = collapsed ? "展开采集质量" : "收起采集质量";
  $("qualityExpand").hidden = true;
  store("qualityCollapsed", collapsed ? "1" : "0");
}
function setQualityWidth(width) {
  const value = Math.round(Math.max(QUALITY_MIN, Math.min(width || QUALITY_WIDTH, window.innerWidth * 0.6)));
  document.documentElement.style.setProperty("--quality-width", value + "px");
  return value;
}
$("qualityToggle").onclick = () => setQualityCollapsed(!document.body.classList.contains("quality-closed"));
$("qualityExpand").onclick = () => setQualityCollapsed(false);
$("qualityResizer").addEventListener("pointerdown", (e) => {
  e.preventDefault();
  const handle = $("qualityResizer");
  handle.setPointerCapture(e.pointerId);
  handle.classList.add("dragging");
  document.body.classList.add("drawer-resizing");
  const move = (ev) => setQualityWidth(window.innerWidth - ev.clientX);
  const up = (ev) => {
    handle.releasePointerCapture(ev.pointerId);
    handle.classList.remove("dragging");
    document.body.classList.remove("drawer-resizing");
    handle.removeEventListener("pointermove", move);
    handle.removeEventListener("pointerup", up);
    store("qualityWidth", parseInt(getComputedStyle(document.documentElement).getPropertyValue("--quality-width")));
  };
  handle.addEventListener("pointermove", move);
  handle.addEventListener("pointerup", up);
});
$("qualityResizer").addEventListener("dblclick", () => store("qualityWidth", setQualityWidth(QUALITY_WIDTH)));
$("qualityResizer").addEventListener("keydown", (e) => {
  if (e.key !== "ArrowLeft" && e.key !== "ArrowRight") return;
  e.preventDefault();
  const now = parseInt(getComputedStyle(document.documentElement).getPropertyValue("--quality-width")) || QUALITY_WIDTH;
  store("qualityWidth", setQualityWidth(now + (e.key === "ArrowLeft" ? 20 : -20)));
});
// The side drawers begin under the page heading and slide up to the top as
// it scrolls away (see "One page frame" in the CSS).
let drawerTopFrame = 0;
function syncDrawerTop() {
  drawerTopFrame = 0;
  const hero = $("pageHero");
  const top = hero.hidden ? 0 : Math.max(0, Math.round(hero.getBoundingClientRect().bottom + 16));
  document.documentElement.style.setProperty("--drawer-top", top + "px");
}
function queueDrawerTop() {
  if (!drawerTopFrame) drawerTopFrame = requestAnimationFrame(syncDrawerTop);
}
window.addEventListener("scroll", queueDrawerTop, { passive: true });
window.addEventListener("resize", queueDrawerTop);
new ResizeObserver(queueDrawerTop).observe($("pageHero"));
// 采集控件 keeps one height in both capture modes: laid out once as 手持 UMI
// and once as 遥操作 (synchronously, nothing is painted in between) and held
// at the taller of the two.
let controlsLockKey = "";
function lockControlsHeight(force = false) {
  const bar = document.querySelector(".context-bar");
  if (mode !== "capture") {
    bar.style.minHeight = "";
    controlsLockKey = "";
    return;
  }
  const key = `${window.innerWidth}:${document.body.dataset.edge || ""}`;
  if (!force && key === controlsLockKey) return;
  controlsLockKey = key;
  const body = document.body,
    was = body.dataset.captureMode,
    vio = $("vioEnabled").parentElement,
    vioHidden = vio.hidden;
  bar.style.minHeight = "";
  vio.hidden = false;
  body.dataset.captureMode = "umi";
  const umi = bar.offsetHeight;
  vio.hidden = true;
  body.dataset.captureMode = "teleop";
  const teleop = bar.offsetHeight;
  body.dataset.captureMode = was;
  vio.hidden = vioHidden;
  bar.style.minHeight = Math.max(umi, teleop) + "px";
}
window.addEventListener("resize", () => requestAnimationFrame(() => lockControlsHeight()));
function changeMode() {
  const requested = location.hash.slice(1).split("?")[0];
  mode = ["capture", "review", "quality", "data"].includes(requested)
    ? requested
    : "capture";
  playing = false;
  updatePlay();
  frameVersion++;
  document.querySelectorAll("a[data-mode]").forEach((a) => {
    if (a.dataset.mode === mode) a.setAttribute("aria-current", "page");
    else a.removeAttribute("aria-current");
  });
  document.body.dataset.mode = mode;
  lastRenderedFrame = "";
  $("pageTitle").textContent = {
    capture: "实时采集",
    review: "回放与标注",
    quality: "处理与导出",
    data: "数据管理",
  }[mode];
  $("contextHint").textContent = {
    capture: "检查视频、定位和开合度，准备一次完整采集。",
    review: "在同一时间轴检查画面与位姿，划分动作并填写任务。",
    quality: "选择录制和导出内容，生成或追加 LeRobot 训练集。",
    data: "查看本机录制与数据集，回放 LeRobot，上传到 NAS 并管理 NAS 上的文件。",
  }[mode];
  // Page heading on 回放与标注 / 处理与导出 / 数据管理 (实时采集 keeps its top bar).
  const HERO = {
    capture: ["◉", "STEP 01", "实时采集", "检查各路相机、定位和开合度是否就绪，设定采集方式与录制方式，然后开始一次完整采集。"],
    review: ["▷", "STEP 02", "回放与标注", "逐条检查录制的画面、位姿和开合度，在同一时间轴上划分片段、填写任务与子任务。左侧选录制，右侧是模型预标注的任务队列。"],
    quality: ["▥", "STEP 03", "处理与导出", "按采集质量挑选录制、选择导出的图像视角，把标注好的片段生成或追加为 LeRobot v3.0 / v2.1 训练集。右侧是所选录制的采集质量。"],
    data: ["▤", "STEP 04", "数据管理", "管理本机的原始录制与 LeRobot 数据集并回放；用 ssh + rsync 与公司 NAS 双向传输，直接整理 NAS 上的文件。"],
  }[mode];
  $("pageHero").hidden = !HERO;
  if (HERO) {
    [$("pageHeroIcon").textContent, $("pageHeroStep").textContent, $("pageHeroTitle").textContent, $("pageHeroDesc").textContent] = HERO;
    for (const a of document.querySelectorAll("a[data-flow]")) {
      if (a.dataset.flow === mode) a.setAttribute("aria-current", "step");
      else a.removeAttribute("aria-current");
    }
  }
  $("contextHint").hidden = !!HERO;
  queueDrawerTop();
  requestAnimationFrame(() => lockControlsHeight(true));
  $("readiness").hidden = mode !== "capture";
  $("devicePanel").hidden = mode !== "capture";
  if ($("insightPanel")) $("insightPanel").hidden = mode !== "capture" || !status?.edge;
  $("sourceAlerts").hidden =
    mode !== "capture" || !$("sourceAlerts").textContent;
  $("sessionBar").hidden = mode !== "review";
  $("sessionDrawer").hidden = $("drawerToggle").hidden = mode !== "review";
  $("jobDrawer").hidden = $("jobToggle").hidden = mode !== "review";
  if (mode === "review") pollJobs();
  $("poseTools").hidden = mode !== "review";
  $("trailToggle").hidden = mode !== "capture";
  $("clearTrail").hidden = mode !== "capture";
  const tablePage = mode === "quality" || mode === "data";
  $("stage").hidden = tablePage;
  $("armCards").hidden = tablePage;
  $("reviewPanel").hidden = mode !== "review";
  $("qualityPanel").hidden = mode === "capture" || mode === "data";
  $("exportPanel").hidden = mode !== "quality";
  $("dataPanel").hidden = mode !== "data";
  $("cameraTitle").textContent = mode === "capture" ? "相机画面" : "同步视频";
  scene.setVisible(!tablePage);
  lerobot.setVisible(mode === "data");
  placeQuality();
  if (mode === "capture") {
    videoCards(captureStreams());
    scene.setCameraView(teleopMode() ? null : status?.camera_view);
    scene.setData(recentRows(liveRows, TRAIL_SECONDS), true);
    liveSceneText();
    liveFrameLabel();
  } else {
    videoCards(review?.streams || liveStreams);
    scene.setCameraView(review?.camera_view);
    scene.setData(review?.rows || [], true);
    $("sceneEmpty").querySelector("strong").textContent = review
      ? "此录制暂无有效定位"
      : "选择录制查看 3D 轨迹";
    $("sceneEmpty").querySelector("span").textContent = "";
    if (!review) $("frameLabel").textContent = "录制参考坐标系 · 米";
    if (review) seek(currentTime);
    else {
      armCards();
      $("frameLabel").textContent = "录制参考系 · 米";
    }
  }
  if (mode === "quality") {
    renderQualitySessions();
    refreshDatasets().catch((e) => notice(e.message, true));
    loadExportCatalog().catch((e) => notice(e.message, true));
  }
  if (mode === "data") {
    refreshDatasets().catch((e) => notice(e.message, true));
    lerobot.loadFolders().catch((e) => notice(e.message, true));
    dataManager.show();
  } else dataManager.hide();
  if (mode === "review") {
    pollRecomputeAll();
    pollDraftAll();
    // #review?session=<name> (数据管理 → 回放): open that recording, then
    // drop the parameter so going back and forth does not reopen it.
    const wanted = new URLSearchParams(location.hash.split("?")[1] || "").get("session");
    if (wanted) {
      history.replaceState(null, "", "#review");
      (records.some((r) => r.name === wanted) ? Promise.resolve() : refresh())
        .then(() => selectSession(wanted))
        .catch((e) => notice(e.message, true));
    }
  }
  updateControls();
}
function sessionStatusSuffix(r) {
  return r.status !== "stopped" ? " · 未结束" : !r.annotated ? " · 未标注" : "";
}
function sessionTimestamp(r) {
  return r.started_unix_ns
    ? new Date(r.started_unix_ns / 1e6).toLocaleString("zh-CN", { hour12: false, timeZone: "Asia/Shanghai" })
    : "";
}
function sessionLabel(r) {
  return `${r.name} · ${seconds(r.duration_s, 1)}` + sessionStatusSuffix(r);
}
async function refresh() {
  records = await api("/api/sessions");
  $("sessions").replaceChildren(
    new Option(records.length ? "选择一条录制…" : "暂无录制，请先开始采集", ""),
  );
  for (const r of records) {
    const option = new Option(sessionLabel(r), r.name);
    option.disabled = r.status !== "stopped";
    $("sessions").add(option);
  }
  $("sessions").value = selectedName;
  updateSessionNav();
  renderQualitySessions();
  renderDrawer();
}
// ---- 模型任务队列（右侧，回放与标注） ----
let jobsOpen = true,
  jobTimer = null,
  jobSeen = {}; // "kind:session" -> running, to notice a job of the open recording finish
try {
  jobsOpen = localStorage.getItem("jobDrawer") !== "closed";
} catch {}
if (window.innerWidth < 900) jobsOpen = false;
function applyJobsDrawer() {
  document.body.classList.toggle("jobs-closed", !jobsOpen);
  const active = jobList.filter((j) => j.running).length;
  $("jobToggle").textContent = (jobsOpen ? "›" : "‹") + (!jobsOpen && active ? ` ${active}` : "");
  $("jobToggle").classList.toggle("busy", active > 0);
}
$("jobToggle").onclick = () => {
  jobsOpen = !jobsOpen;
  try {
    localStorage.setItem("jobDrawer", jobsOpen ? "open" : "closed");
  } catch {}
  applyJobsDrawer();
};
const JOB_KIND = { draft: "预标注", label: "逐段标注", pause: "静止检测", translate: "中文转英文" };
function jobState(j) {
  if (j.running && j.cancel) return "取消中…（当前一步做完后停止）";
  if (j.running && j.queued) return `排队中 · 第 ${j.position || "?"} 位`;
  if (j.running) return j.kind === "pause" || j.kind === "translate" ? "进行中" : `进行中 ${j.done} / ${j.total || "…"}`;
  const at = j.finished ? new Date(j.finished * 1000).toLocaleTimeString("zh-CN", { hour12: false, timeZone: "Asia/Shanghai" }) : "";
  if (j.cancelled) return `已取消 ${at}`;
  if (j.error) return `失败 ${at}：${j.error}`;
  return `完成 ${at}` + (j.kind === "label" ? (j.applied ? " · 已处理" : " · 待填入") : "");
}
function renderJobs() {
  const active = jobList.filter((j) => j.running).length;
  $("jobCount").textContent = active ? `${active} 个进行或排队` : "空闲";
  $("jobList").replaceChildren(
    ...(jobList.length
      ? jobList.map((j) => {
          const row = el("div", undefined, "job-item" + (j.running ? (j.queued ? " queued" : " running") : j.error ? " failed" : " done"));
          row.setAttribute("role", "listitem");
          const open = el("button", undefined, "job-open" + (j.session === selectedName ? " active" : ""));
          open.type = "button";
          open.title = "打开这条录制";
          open.append(
            el("strong", j.session),
            el("small", `${JOB_KIND[j.kind] || j.kind}${j.count ? ` · ${j.count} ${j.kind === "translate" ? "条" : "段"}` : ""} · ${jobState(j)}`),
          );
          if (j.running && !j.queued && j.total)
            open.append(Object.assign(el("span", undefined, "job-bar"), { style: `--p:${(100 * j.done) / j.total}%` }));
          open.onclick = () => j.session && selectSession(j.session).catch((e) => notice(e.message, true));
          row.append(open);
          if (j.running && (j.kind === "draft" || j.kind === "label") && !j.cancel) {
            const cancel = el("button", "取消", "quiet job-cancel");
            cancel.type = "button";
            cancel.onclick = async () => {
              try {
                await api(`/api/jobs/${j.kind}/${encodeURIComponent(j.session)}`, "DELETE");
              } catch (e) {
                notice(e.message, true);
              }
              pollJobs();
            };
            row.append(cancel);
          }
          return row;
        })
      : [el("div", "还没有模型任务。点「预标注」或「模型逐段标注」后会出现在这里。", "empty-state")]),
  );
  applyJobsDrawer();
}
async function pollJobs() {
  clearTimeout(jobTimer);
  jobTimer = null;
  try {
    jobList = (await api("/api/jobs")).jobs;
  } catch {
    jobList = [];
  }
  // A job of the open recording that just finished: bring its result in.
  for (const j of jobList) {
    const key = `${j.kind}:${j.session}`,
      was = jobSeen[key];
    jobSeen[key] = j.running;
    if (!was || j.running || j.session !== selectedName || !review) continue;
    if (j.kind === "label") api(base() + "/label").then((job) => applyLabelJob(job, false)).catch(() => {});
    else if (j.kind === "draft") loadDraft(selectedName, true);
    else if (j.kind === "translate") applyPendingTranslations();
  }
  renderJobs();
  updateModelButtons();
  if (mode === "review") jobTimer = setTimeout(pollJobs, jobList.some((j) => j.running) ? 2000 : 8000);
}
applyJobsDrawer();
// Drag the queue's left edge to resize it, like the recordings list; remembered.
const JOBS_MIN = 200,
  JOBS_MAX = 560,
  JOBS_DEFAULT = 260;
function setJobsWidth(px, save) {
  const w = Math.round(Math.max(JOBS_MIN, Math.min(JOBS_MAX, px)));
  document.documentElement.style.setProperty("--jobs-w", w + "px");
  if (save)
    try {
      localStorage.setItem("jobDrawerWidth", String(w));
    } catch {}
}
try {
  const saved = Number(localStorage.getItem("jobDrawerWidth"));
  if (saved) setJobsWidth(saved, false);
} catch {}
$("jobResize").addEventListener("pointerdown", (e) => {
  e.preventDefault();
  const right = $("jobDrawer").getBoundingClientRect().right,
    handle = $("jobResize");
  handle.setPointerCapture(e.pointerId);
  document.body.classList.add("drawer-resizing");
  const move = (ev) => setJobsWidth(right - ev.clientX, false);
  const up = (ev) => {
    setJobsWidth(right - ev.clientX, true);
    document.body.classList.remove("drawer-resizing");
    handle.removeEventListener("pointermove", move);
    handle.removeEventListener("pointerup", up);
  };
  handle.addEventListener("pointermove", move);
  handle.addEventListener("pointerup", up);
});
$("jobResize").ondblclick = () => setJobsWidth(JOBS_DEFAULT, true);
// ---- 录制记录侧边栏 ----
let drawerOpen = true,
  drawerSelection = new Set(); // recordings ticked for batch processing
try {
  drawerOpen = localStorage.getItem("sessionDrawer") !== "closed";
} catch {}
// On a narrow screen the drawers would cover the page: start them folded
// (not remembered, so a desktop keeps its own choice).
const NARROW_SCREEN = window.innerWidth < 900;
if (NARROW_SCREEN) drawerOpen = false;
function applyDrawer() {
  document.body.classList.toggle("drawer-closed", !drawerOpen);
  $("drawerToggle").textContent = drawerOpen ? "‹" : "›";
}
$("drawerToggle").onclick = () => {
  drawerOpen = !drawerOpen;
  try {
    localStorage.setItem("sessionDrawer", drawerOpen ? "open" : "closed");
  } catch {}
  applyDrawer();
};
$("drawerFilter").oninput = () => renderDrawer();
function drawerShown() {
  const filter = $("drawerFilter").value.trim().toLowerCase();
  return records.filter((r) => !filter || r.name.toLowerCase().includes(filter));
}
$("drawerSelectShown").onclick = () => {
  for (const r of drawerShown()) if (r.status === "stopped") drawerSelection.add(r.name);
  renderDrawer();
};
$("drawerSelectNone").onclick = () => {
  drawerSelection.clear();
  renderDrawer();
};
function updateBatchLabels() {
  const n = drawerSelection.size;
  $("drawerSelected").textContent = n ? `已选 ${n} 条` : "勾选录制可批量处理";
  $("recomputeAll").textContent = n ? `离线重算选中 ${n} 条` : "全部离线重算";
  $("draftAll").textContent = n ? `预标注选中 ${n} 条` : "全部预标注";
}
function renderDrawer() {
  const shown = drawerShown();
  for (const name of [...drawerSelection])
    if (!records.some((r) => r.name === name)) drawerSelection.delete(name);
  $("drawerCount").textContent =
    shown.length < records.length ? `${shown.length} / ${records.length}` : `${records.length} 条`;
  updateBatchLabels();
  $("drawerList").replaceChildren(
    ...shown.map((r) => {
      const b = el("button", undefined, "drawer-item" + (r.name === selectedName ? " active" : ""));
      b.type = "button";
      b.disabled = r.status !== "stopped";
      const tags = el("span", undefined, "tags");
      const tag = (text, cls) => tags.append(el("i", text, cls));
      if (r.status !== "stopped") tag("录制中", "todo");
      else if (r.annotated) tag(`已完成 · ${r.segment_count} 段`, "done");
      else tag(r.drafted ? "有草稿" : "未标注", "todo");
      if (r.status === "stopped" && r.wip) tag("有未保存修改", "todo");
      if (r.capture_mode === "teleop") tag("遥操作");
      if (r.recomputing) tag("重算中", "todo");
      else if (r.pose_offline) tag("已重算");
      if (r.exported_to?.length) tag("已导出");
      b.append(el("strong", r.name), el("small", `${sessionTimestamp(r)} · ${seconds(r.duration_s, 1)}`), tags);
      b.onclick = (e) => {
        if (e.ctrlKey || e.metaKey) return toggle(!drawerSelection.has(r.name));
        selectSession(r.name).catch((err) => notice(err.message, true));
      };
      const row = el("div", undefined, "drawer-row" + (drawerSelection.has(r.name) ? " checked" : "")),
        check = document.createElement("input");
      check.type = "checkbox";
      check.checked = drawerSelection.has(r.name);
      check.disabled = r.status !== "stopped";
      check.setAttribute("aria-label", "勾选批量处理 " + r.name);
      const toggle = (on) => {
        if (on) drawerSelection.add(r.name);
        else drawerSelection.delete(r.name);
        renderDrawer();
      };
      check.onchange = () => toggle(check.checked);
      row.append(check, b);
      return row;
    }),
  );
  revealIn($("drawerList"), $("drawerList").querySelector(".active"));
}
// Drag the drawer's right edge to resize it; the width is remembered.
const DRAWER_MIN = 200,
  DRAWER_MAX = 640,
  DRAWER_DEFAULT = 280;
function setDrawerWidth(px, save) {
  const w = Math.round(Math.max(DRAWER_MIN, Math.min(DRAWER_MAX, px)));
  document.documentElement.style.setProperty("--drawer-w", w + "px");
  if (save)
    try {
      localStorage.setItem("sessionDrawerWidth", String(w));
    } catch {}
}
try {
  const saved = Number(localStorage.getItem("sessionDrawerWidth"));
  if (saved) setDrawerWidth(saved, false);
} catch {}
$("drawerResize").addEventListener("pointerdown", (e) => {
  e.preventDefault();
  const left = $("sessionDrawer").getBoundingClientRect().left,
    handle = $("drawerResize");
  handle.setPointerCapture(e.pointerId);
  document.body.classList.add("drawer-resizing");
  const move = (ev) => setDrawerWidth(ev.clientX - left, false);
  const up = (ev) => {
    setDrawerWidth(ev.clientX - left, true);
    document.body.classList.remove("drawer-resizing");
    handle.removeEventListener("pointermove", move);
    handle.removeEventListener("pointerup", up);
  };
  handle.addEventListener("pointermove", move);
  handle.addEventListener("pointerup", up);
});
$("drawerResize").ondblclick = () => setDrawerWidth(DRAWER_DEFAULT, true);
applyDrawer();
function stoppedRecords() {
  return records.filter((r) => r.status === "stopped");
}
function updateSessionNav() {
  const stopped = stoppedRecords();
  const index = stopped.findIndex((r) => r.name === selectedName);
  $("prevSession").disabled = index <= 0;
  $("nextSession").disabled = index === -1 || index >= stopped.length - 1;
  $("deleteSession").disabled = index === -1 || reviewBusy || exportBusy;
}
bind("prevSession", async () => {
  const stopped = stoppedRecords();
  const index = stopped.findIndex((r) => r.name === selectedName);
  if (index > 0) await selectSession(stopped[index - 1].name);
});
bind("nextSession", async () => {
  const stopped = stoppedRecords();
  const index = stopped.findIndex((r) => r.name === selectedName);
  if (index !== -1 && index < stopped.length - 1)
    await selectSession(stopped[index + 1].name);
});
async function deleteRecordings(names) {
  const list = names
    .map((name) => records.find((r) => r.name === name))
    .filter(Boolean);
  if (!list.length) return;
  const exported = list.filter((r) => r.exported_to.length).length;
  const ok = await confirmDelete(
    "删除录制",
    (list.length === 1
      ? `将永久删除录制 ${list[0].name}`
      : `将永久删除选中的 ${list.length} 条录制`) +
      " 的原始视频、位姿、开合度和标注，不可撤销。" +
      (exported
        ? `其中 ${exported} 条已导出过，数据集文件夹里的副本不受影响。`
        : "") +
      "确定继续吗？",
  );
  if (!ok) return;
  const deleted = new Set(),
    failed = [];
  for (const r of list) {
    try {
      await api("/api/sessions/" + encodeURIComponent(r.name), "DELETE");
      deleted.add(r.name);
      exportSelection.delete(r.name);
    } catch (e) {
      failed.push(`${r.name}：${e.message}`);
    }
  }
  if (deleted.has(selectedName)) {
    setDirty(false);
    editorDirty = false;
    await selectSession("");
  }
  await refresh();
  notice(
    failed.length
      ? `已删除 ${deleted.size} 条；未删除：${failed.join("；")}`
      : `已删除 ${deleted.size} 条录制`,
    failed.length > 0,
  );
}
bind("deleteSession", () => deleteRecordings([selectedName]));
bind("deleteSelected", () => deleteRecordings([...exportSelection]));
function discardApproval() {
  return new Promise((resolve) => {
    const d = $("discardDialog");
    d.showModal();
    const finish = (value) => {
      d.close();
      resolve(value);
    };
    $("keepEditing").onclick = () => finish(false);
    $("discardChanges").onclick = () => finish(true);
    d.oncancel = () => resolve(false);
  });
}
async function selectSession(name) {
  if (name === selectedName) return;
  await flushLabels();
  if ((dirty || editorDirty) && !(await discardApproval())) {
    $("sessions").value = selectedName;
    return;
  }
  if (dirty && selectedName) {
    // Discarded on purpose: do not offer the stash back next time.
    clearTimeout(wipTimer);
    api(base() + "/wip", "DELETE").catch(() => {});
    markWip(selectedName, false);
  }
  playing = false;
  updatePlay();
  frameVersion++;
  selectedName = name;
  $("sessions").value = name;
  renderDrawer();
  editorDirty = false;
  review = null;
  parts = [];
  chains = [];
  clearTimeout(qualityTimer);
  setDirty(false);
  editing = -1;
  currentTime = 0;
  clearTimeout(poseTimer);
  poseTimer = null;
  clearTimeout(draftTimer);
  draftTimer = null;
  draftInfo = null;
  renderPose(null);
  scene.setData([]);
  scene.cursor(null);
  armCards();
  resetEditor();
  renderParts();
  renderQuality();
  renderQualitySessions();
  for (const card of $("videos").children) loadImage(card, "", false);
  if (!name) {
    renderParts();
    renderQuality();
    updateControls();
    return;
  }
  $("sessionMeta").textContent = "正在加载录制…";
  updateControls();
  const token = name;
  try {
    const data = await api(base() + "/review");
    if (selectedName !== token) return;
    installReview(data);
    loadService();
    if (labelMode() === "quick") {
      // 快速子任务: drafts fed the segment editor; they are not loaded here.
      loadDraft(name, false);
    } else {
      // A finished labelling job is offered once the draft is in: its labels
      // go onto segments by their bounds, and its notice must not be replaced.
      // In order, each after the one before: the draft first (its 已自动载入
      // notice used to land last and wipe the 恢复 button of the stash offer),
      // then a finished labelling job, the stash, and translations that came
      // back meanwhile (they land on restored text too, see the 恢复 button).
      loadDraft(name, true)
        .then(() => (name === selectedName ? api(base() + "/label") : null))
        .then((job) => applyLabelJob(job, true))
        .then(() => (name === selectedName ? offerWip(name) : null))
        .then(() => (name === selectedName ? applyPendingTranslations() : null))
        .catch(() => {});
    }
    renderJobs();
    $("sessionMeta").textContent =
      `${seconds(data.duration_s, 1)} · ${data.streams.length} 路视频 · ${data.fps} Hz`;
    notice("");
    const url = new URL(location);
    url.searchParams.set("session", name);
    history.replaceState(null, "", url);
  } catch (e) {
    notice(e.message, true);
    $("sessionMeta").textContent = "加载失败，请刷新后重选";
  }
  updateControls();
}
function installReview(data) {
  review = data;
  lastRenderedFrame = "";
  editorDirty = false;
  const keepLabels = labelsFor === selectedName && labelSave.version !== labelSave.saved;
  if (!keepLabels) {
    // An episode start just set has no subtask yet, so it is not saved: keep
    // it when the same recording is reloaded (pose recompute, re-evaluate).
    const started = labelsFor === selectedName ? chains.find((c) => !c.spans.length) : undefined;
    parts = data.segments.map((p) => ({
      ...p,
      subtask: p.subtask || "",
      task_id: p.task_id || "",
      subtask_id: p.subtask_id || "",
      hands: p.hands || "both",
    }));
    chains = chainsFromParts(parts);
    if (started && !isLegacy() && !coveringChain(started.start_s))
      chains = [...chains, started].sort((a, b) => a.start_s - b.start_s);
    // A recording opens in the way it was labelled; an unlabelled one in the
    // last choice.
    setLabelMode(chains.length ? "quick" : isLegacy() ? "segments" : preferredLabelMode(), false);
  }
  if (labelsFor !== selectedName) {
    labelsFor = selectedName;
    if (!undoBySession.has(selectedName)) undoBySession.set(selectedName, []);
    undoSteps = undoBySession.get(selectedName);
    labelSave = { timer: null, version: 0, saved: 0, busy: false, again: false, state: "", error: "" };
  }
  selection = new Set();
  anchor = null;
  review.rows = data.samples.map((row) => ({
    t: row[0],
    arms: {
      left: { ...poseFromState(row, 5, !!row[1]), reason: row[25] },
      right: { ...poseFromState(row, 15, !!row[2]), reason: row[26] },
    },
    grippers: {
      left: { valid: !!row[3], width_m: row[14] },
      right: { valid: !!row[4], width_m: row[24] },
    },
  }));
  setDirty(keepLabels);
  $("time").max = data.duration_s;
  $("time").step = 1 / data.fps;
  $("from").step = $("to").step = "any";
  $("to").value = data.duration_s.toFixed(3);
  if (mode !== "capture") videoCards(data.streams);
  renderParts();
  renderQuality();
  renderPose(data.pose);
  if (mode !== "capture") {
    scene.setCameraView(data.camera_view);
    scene.setData(data.rows, true);
  }
  seek(Math.min(currentTime, data.duration_s));
  $("playbackNote").textContent =
    "TCP 与开合度随拖动即时更新；视频画面速率受浏览器解码限制，可能略有滞后";
  $("timelineMarks").replaceChildren(
    ...Array.from({ length: 6 }, (_, i) =>
      el("span", seconds((data.duration_s * i) / 5, 1)),
    ),
  );
}
async function reloadReview() {
  const t = currentTime,
    keep = generated ? parts : null;
  installReview(await api(base() + "/review"));
  if (keep && !parts.length) {
    parts = keep;
    generated = true;
    renderParts();
  }
  seek(t);
}
function renderPose(pose) {
  poseInfo = pose;
  const job = pose?.job,
    running = !!job?.running;
  $("poseSource").value = pose?.source || "live";
  $("poseSource").options[1].disabled = !pose?.offline;
  if (document.activeElement !== $("poseFilter") && !poseFilterTimer)
    $("poseFilter").value = pose ? pose.filter_hz : "";
  $("poseStatus").className = !running && job?.error ? "muted error" : "muted";
  $("poseStatus").textContent = !pose
    ? ""
    : running
      ? job.queued
        ? "离线重算排队中…"
        : `离线重算中 ${job.done} / ${job.total || "…"} 帧`
      : job?.error
        ? `离线重算失败：${job.error}`
        : pose.offline
          ? `离线结果 ${new Date(pose.offline.created_unix_ns / 1e6).toLocaleString("zh-CN", { hour12: false, timeZone: "Asia/Shanghai" })} · 用时 ${pose.offline.elapsed_s} s` +
            tableText(pose.offline.table_marker)
          : "尚未离线重算";
  if (running && !poseTimer)
    poseTimer = setTimeout(() => pollPose(selectedName), 1000);
  updateControls();
}
function tableText(t) {
  if (!t) return "";
  return t.found
    ? ` · 桌面坐标系（ID ${t.id}，${t.frames} 帧` +
        (t.rejected ? `，跳过 ${t.rejected} 帧` : "") +
        `，散布 ${t.spread_mm} mm / ${t.spread_deg}°` +
        (t.side_mm ? `，边长 ${t.side_mm} mm` : "") +
        "）"
    : ` · 桌面码 ID ${t.id} 没用上（${t.reason || "没找到"}），仍用重力参考系`;
}
async function pollPose(name) {
  poseTimer = null;
  if (name !== selectedName) return;
  let pose;
  try {
    pose = await api(base() + "/pose");
  } catch (e) {
    notice(e.message, true);
    return;
  }
  if (name !== selectedName) return;
  const finished = !!poseInfo?.job?.running && !pose.job?.running;
  if (finished && !pose.job.error && !dirty && !editorDirty) {
    try {
      await reloadReview();
      notice("离线重算完成，已切换为离线轨迹；回放、静止分段与导出都使用此轨迹");
    } catch (e) {
      notice(e.message, true);
    }
    return;
  }
  renderPose(pose);
  if (finished)
    notice(
      pose.job.error
        ? `离线重算失败：${pose.job.error}`
        : "离线重算完成；请先保存标注，再切换到离线轨迹查看",
      !!pose.job.error,
    );
}
// A background job started or finished (a board recording is recomputed and
// drafted with nobody clicking): show its progress on the open recording, and
// switch to the offline trajectory once it is done.
async function refreshSelected() {
  const name = selectedName;
  if (!name || !review) return;
  // While a recompute is shown as running, pollPose() follows it instead.
  if (!poseTimer && !poseInfo?.job?.running) {
    const pose = await api(base() + "/pose");
    if (name !== selectedName) return;
    const created = (p) => p?.offline?.created_unix_ns;
    const fresh = !pose.job?.running && pose.source === "offline" && created(pose) && created(pose) !== created(poseInfo);
    if (fresh && !dirty && !editorDirty) {
      await reloadReview();
      notice("离线重算完成，已切换为离线轨迹；回放、静止分段与导出都使用此轨迹");
    } else {
      renderPose(pose);
      if (fresh) notice("离线重算完成；请先保存标注，再切换到离线轨迹查看");
    }
  }
  if (name === selectedName && !draftTimer) loadDraft(name, !draftInfo?.draft);
}
async function changePose(values) {
  if (dirty || editorDirty) {
    renderPose(poseInfo);
    notice("请先保存标注，再切换轨迹来源或低通设置", true);
    return;
  }
  reviewBusy = true;
  updateControls();
  try {
    await api(base() + "/pose", "POST", values);
    await reloadReview();
    notice(
      values.source
        ? values.source === "offline"
          ? "已切换为离线重算轨迹"
          : "已切换为实时录制轨迹"
        : values.filter_hz
          ? `低通截止频率已设为 ${values.filter_hz} Hz`
          : "已关闭低通，显示原始位姿",
    );
  } catch (e) {
    notice(e.message, true);
    renderPose(poseInfo);
  } finally {
    reviewBusy = false;
    updateControls();
  }
}
function commitPoseFilter() {
  clearTimeout(poseFilterTimer);
  poseFilterTimer = null;
  const text = $("poseFilter").value,
    value = Number(text);
  if (!poseInfo || text === "" || value === poseInfo.filter_hz) return;
  changePose({ filter_hz: value });
}
$("poseSource").addEventListener("change", () =>
  changePose({ source: $("poseSource").value }),
);
$("poseFilter").addEventListener("change", () => {
  clearTimeout(poseFilterTimer);
  poseFilterTimer = setTimeout(commitPoseFilter, 600);
});
$("poseFilter").addEventListener("keydown", (e) => {
  if (e.key === "Enter") commitPoseFilter();
});
bind("poseRecompute", async () => {
  if (!review) throw Error("请先选择一条已停止的录制");
  renderPose(await api(base() + "/pose/recompute", "POST"));
  notice(
    "已开始离线重算，完成后自动切换为离线轨迹；录制可照常进行，期间重算自动降速",
  );
});
function seek(t) {
  if (!review) return;
  currentTime = Math.max(0, Math.min(Number(t), review.duration_s));
  $("time").value = currentTime;
  $("playTime").textContent =
    `${seconds(currentTime)} / ${seconds(review.duration_s)}`;
  displayPose(currentTime);
  highlightParts();
}
// The 3D view's frame in capture mode: the live trajectory is in the table
// frame once it is calibrated (capture.py), else in the gravity frame set at
// the first head pose. A review labels its own frame (displayPose).
function liveFrameLabel() {
  $("frameLabel").textContent = teleopMode()
    ? "头部坐标系 · 实时 · 米"
    : `${status?.table_marker?.in_use ? "桌面坐标系" : "重力参考系"} · 实时 · 米`;
}
function displayPose(t) {
  if (!review) return;
  const row =
    review.rows[Math.min(review.rows.length - 1, Math.round(t * review.fps))];
  scene.cursor(row);
  armCards(row?.arms, row?.grippers);
  $("frameLabel").textContent = `${review.table_frame ? "桌面坐标系" : "录制参考系"} · ${seconds(t)} · 米`;
}
let replayAbort = null,
  replaySeq = 0;
const replayPending = new WeakSet(),
  replayShown = new WeakMap();
function renderReplay() {
  if (
    review &&
    mode === "review" &&
    !document.hidden &&
    lastRenderedFrame !== selectedName + ":" + currentTime
  ) {
    // Scrubbing: a newer position always wins, so cancel whatever is still
    // in flight. Playing: never cancel — that would leave no frame finished
    // whenever a fetch takes longer than one tick — instead skip a card
    // whose previous frame is still loading and show the newest that lands.
    if (!playing || !replayAbort || replayAbort.signal.aborted) {
      replayAbort?.abort();
      replayAbort = new AbortController();
    }
    const version = frameVersion,
      time = currentTime,
      signal = replayAbort.signal;
    lastRenderedFrame = selectedName + ":" + time;
    for (const card of $("videos").children) {
      card.querySelector(".video-rate").textContent = seconds(time);
      if (playing && replayPending.has(card)) continue;
      const seq = ++replaySeq;
      replayPending.add(card);
      loadImage(
        card,
        base() + "/frame/" + encodeURIComponent(card.dataset.stream) + "?t=" + time,
        true,
        signal,
      ).then((result) => {
        replayPending.delete(card);
        if (!result) return;
        if (version !== frameVersion || seq < (replayShown.get(card) || 0)) {
          if (result.object) URL.revokeObjectURL(result.object);
          return;
        }
        replayShown.set(card, seq);
        applyImages([result], version);
        // Stopped while this card was still catching up: redraw every card
        // at the exact paused time.
        if (!playing && time !== currentTime) lastRenderedFrame = "";
      });
    }
  }
  setTimeout(renderReplay, 40);
}
let playbackClock = performance.now();
function tick(now) {
  if (playing && review && mode === "review" && !document.hidden) {
    seek(
      currentTime + ((now - playbackClock) / 1000) * Number($("speed").value),
    );
    if (currentTime >= review.duration_s) {
      playing = false;
      updatePlay();
    }
  }
  playbackClock = now;
  requestAnimationFrame(tick);
}
function updatePlay() {
  $("play").textContent = playing ? "Ⅱ 暂停" : "▶ 播放";
}
// Leaving a segment (another one opened, or the editor closed) translates any
// Chinese typed into it.
function leavePart(next) {
  const left = openPart;
  openPart = next;
  if (left && left !== next && parts.includes(left)) autoTranslate(left);
}
function resetEditor() {
  leavePart(null);
  editing = -1;
  editorDirty = false;
  $("editorTitle").textContent = "添加动作片段";
  $("add").textContent = "添加片段";
  $("cancelEdit").hidden = true;
  $("formError").textContent = "";
  $("task").placeholder = "例如：左手拿起杯子，交给右手…";
  highlightParts();
  renderGuide();
}
// `keepTime`: leave the playhead where it is (boundary moved to it) instead of
// jumping to the segment's start.
function editPart(i, keepTime = false) {
  const p = parts[i];
  leavePart(p);
  editing = i;
  editorDirty = false;
  $("from").value = p.start_s;
  $("to").value = p.end_s;
  $("task").value = p.task;
  $("subtask").value = p.subtask || "";
  fillTaskOptions(p.task_id || "");
  fillSubtaskOptions(p.subtask_id || "");
  $("hands").value = p.hands || "both";
  $("editorTitle").textContent = "编辑动作片段";
  $("add").textContent = "更新片段";
  $("cancelEdit").hidden = false;
  $("formError").textContent = "";
  $("task").placeholder = unfilled(p)
    ? "填写后按回车：更新本段并跳到下一段未填写"
    : "例如：左手拿起杯子，交给右手…";
  if (!keepTime) seek(p.start_s);
  renderGuide();
  revealRow(i);
}
// Bring segment row `i` into view inside the list's own scroll box only:
// scrollIntoView would also scroll the page, pulling the view away from the
// video and timeline the segment was picked on.
function revealRow(i) {
  revealIn($("segments"), $("segments").querySelector(`.segment-row[data-index="${i}"]`));
}
function revealIn(list, row) {
  if (!list || !row) return;
  const box = list.getBoundingClientRect(),
    r = row.getBoundingClientRect();
  if (r.top < box.top) list.scrollTop -= box.top - r.top;
  else if (r.bottom > box.bottom) list.scrollTop += r.bottom - box.bottom;
}
function unfilled(p) {
  return !p?.task?.trim();
}
const LOW_CONFIDENCE = 0.6,
  SHORT_SEGMENT_S = 0.3;
// Checks computed from the list itself (never stored): a very short segment is
// often a mis-cut, and within one task a subtask that comes before the previous
// one in the action table, other than the group starting over, is out of order.
function hints(p, i) {
  const out = [];
  if (p.end_s - p.start_s < SHORT_SEGMENT_S)
    out.push(`片段短于 ${SHORT_SEGMENT_S} 秒，可能是误切，考虑合并（M / Shift+M）`);
  const before = parts[i - 1],
    task = tableTask(p.task_id);
  if (task && before && before.task_id === p.task_id && p.subtask_id && before.subtask_id) {
    const at = task.subtasks.findIndex((x) => x.id === p.subtask_id),
      prev = task.subtasks.findIndex((x) => x.id === before.subtask_id);
    if (at >= 0 && prev >= 0 && at < prev && at !== 0)
      out.push(`顺序存疑：动作表中「${task.subtasks[at].text}」应在「${task.subtasks[prev].text}」之前`);
  }
  return out;
}
// A segment still waiting for a person: no task yet, flagged by the model or
// the checks, or labelled with low model confidence. Opening it and confirming
// (Enter / 更新片段) writes a fresh segment without flags or confidence.
function needsReview(p, i) {
  return (
    unfilled(p) ||
    !!p.flags?.length ||
    hints(p, i).length > 0 ||
    (p.confidence != null && p.confidence < LOW_CONFIDENCE)
  );
}
// Next segment to review: by time after `after` (wrapping), or, with
// 按把握排序 on, the least confident one left.
function nextReview(after = -Infinity, skip = -1) {
  const pending = parts
    .map((p, i) => i)
    .filter((i) => i !== skip && needsReview(parts[i], i));
  if (!pending.length) return -1;
  if ($("reviewByConfidence")?.checked)
    return pending.reduce((a, b) =>
      (parts[b].confidence ?? 0) < (parts[a].confidence ?? 0) ? b : a,
    );
  return pending.find((i) => parts[i].start_s > after) ?? pending[0];
}
function focusReview(after, skip) {
  const i = nextReview(after, skip);
  if (i < 0) {
    notice("没有待复核的片段了，确认无误后点「保存全部标注」");
    return false;
  }
  editPart(i);
  return true;
}
// Enter outside a text field: confirm the open segment as it stands and open
// the next one to review.
function confirmAndNext() {
  if (!review || reviewBusy) return;
  if (editing < 0) {
    focusReview(currentTime);
    return;
  }
  const at = parts[editing].start_s,
    p = commitEditor();
  if (!p) return;
  focusReview(at, parts.indexOf(p));
}
// Digit keys pick the n-th subtask of the chosen task, or the n-th task when
// none is chosen yet.
function pickByNumber(n) {
  if (editing < 0 || !actionTable.tasks.length) return;
  const task = tableTask($("taskId").value);
  if (task) {
    const sub = task.subtasks[n - 1];
    if (!sub) return;
    $("subtaskId").value = sub.id;
    $("subtaskId").onchange();
  } else {
    const t = actionTable.tasks[n - 1];
    if (!t) return;
    $("taskId").value = t.id;
    $("taskId").onchange();
  }
}
// [ / ] move the open segment's start / end to the playhead, pushing the
// neighbour's edge along so the two never overlap.
function edgeToPlayhead(start) {
  if (!review || reviewBusy) return;
  if (editorDirty) {
    notice("请先更新正在编辑的片段，再用 [ / ] 调整边界", true);
    return;
  }
  const i =
    editing >= 0
      ? editing
      : parts.findIndex((p) => currentTime >= p.start_s && currentTime < p.end_s);
  if (i < 0) {
    notice("先打开一个片段，或把播放头移到片段内", true);
    return;
  }
  const p = parts[i],
    t = Math.round(currentTime * 1000) / 1000,
    prev = parts[i - 1],
    next = parts[i + 1];
  if (start ? t >= p.end_s : t <= p.start_s) {
    notice(start ? "起点须早于本段终点" : "终点须晚于本段起点", true);
    return;
  }
  if (start && prev && t <= prev.start_s) {
    notice("会吞掉整个上一段：请先合并（M）", true);
    return;
  }
  if (!start && next && t >= next.end_s) {
    notice("会吞掉整个下一段：请先合并（Shift+M）", true);
    return;
  }
  const previous = parts.map((x) => ({ ...x }));
  if (start) {
    p.start_s = t;
    if (prev && prev.end_s > t) prev.end_s = t;
  } else {
    p.end_s = t;
    if (next && next.start_s < t) next.start_s = t;
  }
  setDirty(true);
  renderParts();
  editPart(i, true);
  offerUndo(start ? "撤销调整起点" : "撤销调整终点", previous);
}
// ---- 模型逐段标注 / 中文转英文 -------------------------------------------
const hasChinese = (p) => CJK.test(p.task || "") || CJK.test(p.subtask || "");
// Which segments 模型逐段标注 works on: the picked ones (relabelled), else
// those without a task yet.
function labelTargets() {
  return selection.size ? selectedParts() : parts.filter(unfilled);
}
function updateModelButtons() {
  const configured = !!service?.configured,
    up = !!service?.health,
    targets = review ? labelTargets() : [],
    chinese = parts.filter(hasChinese).length;
  $("labelParts").hidden = !configured || !review;
  // This recording's own labelling job, if one is queued or running.
  const mine = jobList.find((j) => j.kind === "label" && j.session === selectedName && j.running);
  $("labelParts").disabled = !up || reviewBusy || labelBusy || !!mine || !targets.length;
  $("labelParts").textContent = mine
    ? mine.queued
      ? `逐段标注排队中（第 ${mine.position || "?"} 位）`
      : `逐段标注中 ${mine.done} / ${mine.total || "…"}`
    : selection.size
      ? `模型标注选中的 ${targets.length} 段`
      : `模型标注空白的 ${targets.length} 段`;
  $("labelParts").title = mine
    ? "这条录制的逐段标注在右侧「模型任务」队列里，完成后自动填入"
    : !targets.length
      ? "所有片段都已填写：先 Ctrl / Shift 点击选中要重标的片段"
      : "分段不动，让模型逐段填写 task / subtask：有选中的片段（Ctrl / Shift 点击）就标选中的并覆盖，否则只标还没填写的。加入右侧队列，不用等待";
  $("translateParts").hidden = !configured || !review || !chinese;
  const waiting = parts.filter((p) => hasChinese(p) && !translating.has(p)).length;
  $("translateParts").disabled = !up || reviewBusy || !waiting;
  $("translateParts").textContent =
    `中文转英文（${waiting} 段）` + (translating.size ? ` · ${translating.size} 段翻译中` : "");
  $("translateForm").hidden =
    !configured || !(CJK.test($("task").value) || CJK.test($("subtask").value));
}
bind("labelParts", async () => {
  if (editorDirty) throw Error("请先添加或更新正在编辑的片段，再让模型标注");
  const targets = labelTargets();
  if (!targets.length) throw Error("没有要标注的片段：先选中片段，或留空任务文本");
  // The task the person already chose for most segments; else the model names it.
  const counts = {};
  for (const p of parts) if (p.task_id) counts[p.task_id] = (counts[p.task_id] || 0) + 1;
  const taskId = Object.keys(counts).sort((a, b) => counts[b] - counts[a])[0] || "";
  labelBusy = true;
  updateModelButtons();
  try {
    const job = await api(base() + "/label", "POST", {
      segments: targets.map((p) => ({ start_s: p.start_s, end_s: p.end_s })),
      task_id: taskId,
      // Labels already on the page: the one before each group is the model's context.
      context: parts
        .filter((p) => !targets.includes(p) && p.subtask)
        .map((p) => ({ start_s: p.start_s, end_s: p.end_s, subtask: p.subtask })),
    });
    notice(
      `已把 ${targets.length} 段加入右侧「模型任务」队列` +
        (job.queued ? "，前面还有任务在跑" : "") +
        "；可以继续标别的录制，完成后回到这条录制会填入结果。",
    );
    await pollJobs();
  } finally {
    labelBusy = false;
    updateModelButtons();
  }
});
// A finished labelling job of the open recording: fill its labels in (only
// segments whose bounds still match), once. `offer`: ask first instead.
async function applyLabelJob(job, offer) {
  if (!job || job.running || job.applied || job.error || !job.labels || job.session !== selectedName) return;
  const name = selectedName;
  const acknowledge = () => api(base() + "/label/applied", "POST").catch(() => {});
  const apply = () => {
    if (name !== selectedName) return;
    const previous = parts.map((p) => ({ ...p })),
      near = (a, b) => Math.abs(a - b) < 2e-3;
    let applied = 0;
    for (const label of job.labels) {
      const p = parts.find((x) => near(x.start_s, label.start_s) && near(x.end_s, label.end_s));
      if (!p) continue;
      Object.assign(p, {
        task: label.task || p.task,
        task_id: label.task ? label.task_id : p.task_id,
        subtask: label.subtask || p.subtask,
        subtask_id: label.subtask ? label.subtask_id : p.subtask_id,
        confidence: label.confidence ?? null,
        flags: label.flags || [],
      });
      applied++;
    }
    acknowledge();
    job.applied = true;
    if (!applied) {
      notice("模型逐段标注已完成，但这些片段的起止已经改过，没有可填入的");
      return;
    }
    setDirty(true);
    resetEditor();
    renderParts();
    notice(`模型已标注 ${applied} 段（标为待复核）：按 Enter 逐段核对，全部确认后点「保存全部标注」。`);
    offerUndo("撤销模型标注", previous);
  };
  if (!offer && !editorDirty) return apply();
  notice(`这条录制的模型逐段标注已完成（${job.labels.length} 段）。`);
  const yes = el("button", "填入结果", "quiet"),
    no = el("button", "不用了", "quiet");
  yes.onclick = () => (editorDirty ? notice("请先更新正在编辑的片段", true) : apply());
  no.onclick = () => {
    acknowledge();
    job.applied = true;
    notice("");
  };
  $("message").append(yes, no);
}
// Translations run side by side (each is one short model request). The
// server keeps each result with the segments it is for (bounds + the text
// sent); applyPendingTranslations() fills in whatever has come back — on
// return, after a save, when a recording is opened, after a reload — so a
// late result is never lost because the page moved on meanwhile.
const translating = new Set(); // segments with a translation in flight (for the button)
async function translateItems(items, targets = []) {
  const request = api("/api/annotation/translate", "POST", { items, targets, session: selectedName });
  translateBusy = true;
  updateModelButtons();
  setTimeout(pollJobs, 300);
  try {
    return (await request).items;
  } finally {
    pollJobs();
  }
}
function translationDone() {
  translateBusy = translating.size > 0;
  updateModelButtons();
}
// Write a translation onto segment `p` (when its text is still `sent`).
function applyTranslation(p, sent, r) {
  if (!parts.includes(p) || (p.task || "") !== sent.task || (p.subtask || "") !== sent.subtask) return false;
  p.task = r.task;
  p.subtask = r.subtask;
  if (r.task_id) p.task_id = r.task_id;
  if (r.subtask_id) p.subtask_id = r.subtask_id;
  if (r.flags?.length) p.flags = [...new Set([...(p.flags || []), ...r.flags])];
  return true;
}
let pendingRun = Promise.resolve();
function applyPendingTranslations() {
  // One at a time, so two callers never fill the same result in twice.
  pendingRun = pendingRun.then(fillPendingTranslations, fillPendingTranslations);
  return pendingRun;
}
async function fillPendingTranslations() {
  if (!review || !selectedName) return;
  const name = selectedName;
  let pending;
  try {
    pending = await api(base() + "/translations");
  } catch {
    return;
  }
  if (name !== selectedName || !pending.length) return;
  const previous = parts.map((p) => ({ ...p })),
    near = (a, b) => Math.abs(a - b) < 2e-3;
  let applied = 0;
  const done = [];
  for (const job of pending) {
    let all = true;
    for (const t of job.targets) {
      const r = job.results[t.item];
      if (!r) continue;
      const sent = { task: t.task || "", subtask: t.subtask || "" };
      // The segment by its bounds; or, if they moved, the only one still
      // holding exactly the text that was sent.
      const same = parts.filter((p) => (p.task || "") === sent.task && (p.subtask || "") === sent.subtask);
      const p = same.find((x) => near(x.start_s, t.start_s) && near(x.end_s, t.end_s)) || (same.length === 1 ? same[0] : null);
      if (p && applyTranslation(p, sent, r)) applied++;
      else all = false;
    }
    // Kept until every segment got its English: text that is not there now
    // (edits discarded, then the stash restored) can still match later. A
    // segment already filled in never matches again (its text is English now).
    if (all) done.push(job.id);
  }
  if (done.length) api(base() + "/translations", "POST", { ids: done }).catch(() => {});
  if (!applied) return;
  const changed = 0;
  setDirty(true);
  const keep = editing;
  renderParts();
  editing = keep;
  // The open segment got its English: show it unless something is being typed.
  if (editing >= 0 && !editorDirty) editPart(editing, true);
  else highlightParts();
  notice(
    `已把 ${applied} 段中文自动翻译成英文` + (changed ? `（${changed} 段期间改过，未覆盖）` : "") + "，保存后生效",
  );
  offerUndo("撤销翻译", previous);
}
// Not bind(): that disables the button until the request returns, and these
// buttons are shared by every segment, so one translation blocked the rest.
function fire(id, fn) {
  $(id).addEventListener("click", () => fn().catch((e) => notice(e.message, true)));
}
const targetOf = (p, item) => ({ start_s: p.start_s, end_s: p.end_s, task: p.task || "", subtask: p.subtask || "", item });
fire("translateParts", async () => {
  if (editorDirty) throw Error("请先添加或更新正在编辑的片段，再翻译");
  const targets = parts.filter((p) => hasChinese(p) && !translating.has(p));
  if (!targets.length) throw Error("含中文的片段都已在翻译中");
  // Each distinct (task, subtask, task_id) once: drafts repeat the same text a lot.
  const keyOf = (p) => JSON.stringify([p.task || "", p.subtask || "", p.task_id || ""]);
  const keys = [...new Set(targets.map(keyOf))];
  const items = keys.map((k) => {
    const [task, subtask, task_id] = JSON.parse(k);
    return { task, subtask, task_id };
  });
  targets.forEach((p) => translating.add(p));
  notice(`正在翻译 ${targets.length} 段（${keys.length} 种）中文标注，可继续翻译或编辑其他片段…`);
  try {
    await translateItems(items, targets.map((p) => targetOf(p, keys.indexOf(keyOf(p)))));
  } finally {
    targets.forEach((p) => translating.delete(p));
    translationDone();
  }
  await applyPendingTranslations();
});
// Translate one saved segment in the background; the English is filled in
// when it returns (applyPendingTranslations), wherever the page is by then.
async function translatePart(target) {
  if (!target || translating.has(target) || !hasChinese(target)) return;
  translating.add(target);
  updateModelButtons();
  try {
    await translateItems(
      [{ task: target.task || "", subtask: target.subtask || "", task_id: target.task_id || "" }],
      [targetOf(target, 0)],
    );
  } finally {
    translating.delete(target);
    translationDone();
  }
  await applyPendingTranslations();
}
// Every segment saved with Chinese in it is translated right away (when the
// service is up): no button to press.
function autoTranslate(p) {
  if (p && service?.health && hasChinese(p)) translatePart(p).catch((e) => notice("自动翻译失败：" + e.message, true));
}
fire("translateForm", async () => {
  // An existing segment: keep what was typed (as 更新片段 would; that also
  // starts the translation) so the editor is free for the next one at once.
  if (editing >= 0) {
    const target = editorDirty ? commitEditor() : parts[editing];
    if (target && !editorDirty) translatePart(target);
    return;
  }
  // A segment being added: translate the form fields in place.
  const sent = { task: $("task").value, subtask: $("subtask").value };
  const [r] = await translateItems([{ ...sent, task_id: $("taskId").value }]).finally(translationDone);
  if (editing >= 0 || $("task").value !== sent.task || $("subtask").value !== sent.subtask) {
    notice("翻译回来时编辑区已经换了内容，没有填入", true);
    return;
  }
  if (r.task_id) fillTaskOptions(r.task_id);
  if (r.subtask_id) fillSubtaskOptions(r.subtask_id);
  $("task").value = r.task;
  $("subtask").value = r.subtask;
  editorDirty = true;
  notice("已翻译成英文" + (r.subtask_id || r.task_id ? "，并对上了动作表条目" : "") + "：确认后点「添加片段」");
});
for (const id of ["task", "subtask"]) $(id).addEventListener("input", () => updateModelButtons());
// B: the first segment boundary after the playhead moves back onto it;
// Shift+B: the last one before it moves forward. A boundary shared by two
// touching segments moves for both; it may not pass the far edge of either
// neighbour (that would swallow a segment: merge first).
function nearestBoundaryToPlayhead(before = false) {
  if (!review || reviewBusy) return;
  if (editorDirty) {
    notice("请先更新正在编辑的片段，再移动分隔点", true);
    return;
  }
  if (!parts.length) {
    notice("还没有片段，没有可移动的分隔点", true);
    return;
  }
  const t = Math.round(currentTime * 1000) / 1000,
    // 2 ms: drafts written before both ends were rounded alike are 1 ms apart.
    near = (a, b) => Math.abs(a - b) < 2e-3;
  // Each boundary: the segment ending there (left) and / or starting there (right).
  const bounds = [];
  parts.forEach((p, i) => {
    const touching = i > 0 && near(parts[i - 1].end_s, p.start_s);
    if (!touching) bounds.push({ at: p.start_s, left: -1, right: i });
    const next = parts[i + 1];
    if (next && near(p.end_s, next.start_s)) bounds.push({ at: p.end_s, left: i, right: i + 1 });
    else bounds.push({ at: p.end_s, left: i, right: -1 });
  });
  const side = bounds.filter((x) => (before ? x.at < t - 2e-3 : x.at > t + 2e-3));
  if (!side.length) {
    notice(before ? "播放头之前没有分隔点" : "播放头之后没有分隔点", true);
    return;
  }
  const b = side.reduce((best, x) => (Math.abs(x.at - t) < Math.abs(best.at - t) ? x : best));
  const L = parts[b.left],
    R = parts[b.right],
    frame = 1 / (review.fps || 30),
    lo = L ? L.start_s : (parts[b.right - 1]?.end_s ?? 0),
    hi = R ? R.end_s : (parts[b.left + 1]?.start_s ?? review.duration_s);
  if (!(t > lo + (L ? frame : 0) - 1e-9 && t < hi - (R ? frame : 0) + 1e-9)) {
    notice(
      `${before ? "之前" : "之后"}最近的分隔点在 ${seconds(b.at)}，移到 ${seconds(t)} 会越过相邻片段的另一端：请先合并（M / Shift+M）或把播放头移近一些`,
      true,
    );
    return;
  }
  const previous = parts.map((x) => ({ ...x }));
  if (L) L.end_s = t;
  if (R) R.start_s = t;
  setDirty(true);
  renderParts();
  if (editing >= 0) editPart(editing, true);
  else highlightParts();
  notice(`已把${before ? "之前" : "之后"} ${seconds(b.at)} 处的分隔点${before ? "后移" : "前移"}到 ${seconds(t)}`);
  offerUndo("撤销移动分隔点", previous);
}
// One colour per subtask on the timeline, so mis-cuts and gaps stand out.
function labelHue(p) {
  const key = p.subtask_id || p.subtask || p.task || "";
  let h = 0;
  for (const c of key) h = (h * 31 + c.codePointAt(0)) % 360;
  return h;
}
// Next segment without a task, searching forward from `after` (seconds) and
// wrapping around; -1 when every segment is filled.
function nextUnfilled(after = -Infinity) {
  const i = parts.findIndex((p) => unfilled(p) && p.start_s > after);
  return i >= 0 ? i : parts.findIndex(unfilled);
}
function focusUnfilled(after) {
  const i = nextUnfilled(after);
  if (i < 0) return false;
  editPart(i);
  $("task").focus({ preventScroll: true });
  return true;
}
// Three independent states: unfilled (amber, set when rendering), active =
// open in the editor, current = under the playhead.
function highlightParts() {
  for (const node of document.querySelectorAll(
    "#segments .segment-row, #segmentTrack button[data-index]",
  )) {
    const i = Number(node.dataset.index),
      p = parts[i];
    node.classList.toggle("active", i === editing);
    node.classList.toggle("selected", selection.has(p));
    node.classList.toggle(
      "current",
      !!p && currentTime >= p.start_s && currentTime < p.end_s,
    );
  }
  highlightSpans();
  updateMerge();
  updateModelButtons();
}
function updateMerge() {
  const picked = selectedParts().length;
  $("mergeParts").disabled = !review || reviewBusy || picked < 2;
  $("mergeParts").textContent = picked >= 2 ? `合并 ${picked} 段` : "合并";
}
function selectedParts() {
  return parts.filter((p) => selection.has(p));
}
// Plain click opens the segment in the editor; Ctrl/Cmd toggles it in the
// merge selection and Shift selects the range from the last clicked one.
function pickPart(i, e) {
  const p = parts[i];
  if (e.ctrlKey || e.metaKey) {
    if (!selection.delete(p)) selection.add(p);
    anchor = p;
  } else if (e.shiftKey && parts.includes(anchor)) {
    const a = parts.indexOf(anchor);
    selection = new Set(parts.slice(Math.min(a, i), Math.max(a, i) + 1));
  } else {
    // Moving to another segment keeps what was typed in the open one (and so
    // translates it if it is Chinese) instead of dropping it.
    if (editorDirty && editing >= 0 && parts[editing] !== p && !commitEditor()) return;
    selection = new Set([p]);
    anchor = p;
    editPart(parts.indexOf(p));
  }
  highlightParts();
}
function renderGuide() {
  $("segmentGuide").hidden = !review;
  $("save").classList.remove("attention");
  $("fillAll").hidden = true;
  if (!review) return;
  const total = parts.length,
    missing = parts.filter(unfilled).length,
    step = !total ? 1 : missing ? (editing >= 0 ? 3 : 2) : dirty || generated ? 4 : 5;
  [...$("guideSteps").children].forEach((li, i) => {
    li.className = i + 1 < step ? "done" : i + 1 === step ? "current" : "";
  });
  $("guideBar").style.width = total
    ? `${((total - missing) / total) * 100}%`
    : "0";
  const current = parts[editing];
  $("guideText").textContent =
    step === 1
      ? "点「静止分段」或「预标注」生成片段草稿，或拖动时间轴、用「设为当前」设置起止后添加"
      : step === 2
        ? `已填写 ${total - missing} / ${total} 段，还有 ${missing} 段未填写任务（虚线标出）`
        : step === 3
          ? unfilled(current)
            ? `正在填写第 ${editing + 1} 段：播放核对后输入任务，按回车进入下一段（剩 ${missing} 段）`
            : `正在修改第 ${editing + 1} 段，改完点「更新片段」；还有 ${missing} 段未填写`
          : step === 4
            ? `全部 ${total} 段已填写，点「保存全部标注」后生效`
            : `${total} 段标注已保存`;
  $("nextUnfilled").hidden = !missing;
  $("save").classList.toggle("attention", step === 4);
  const others = parts.filter((p, i) => unfilled(p) && i !== editing).length;
  if (editing >= 0 && others) {
    $("fillAll").hidden = false;
    $("fillAll").textContent = `把此任务文本也填到其余 ${others} 段未填写片段`;
  }
}
function renderParts() {
  $("segments").replaceChildren();
  $("segmentTrack").replaceChildren();
  const outside = parts.filter(offTable).length;
  const flagged = parts.filter((p) => p.flags?.length).length,
    pending = parts.filter(needsReview).length;
  $("segmentCount").textContent =
    `${parts.length} 个片段` +
    (pending ? ` · ${pending} 段待复核` : "") +
    (flagged ? ` · ${flagged} 段存疑` : "") +
    (outside ? ` · ${outside} 段未关联动作表` : "");
  if (!parts.length)
    $("segments").append(
      el("div", "拖动时间轴，设置起止点，添加第一个动作片段。", "empty-state"),
    );
  parts.forEach((p, i) => {
    const row = el("div", undefined, "segment-row"),
      b = el("button");
    row.dataset.index = i;
    row.classList.toggle("unfilled", unfilled(p));
    b.type = "button";
    // The subtask is what the row is about; the task it belongs to goes below.
    const heading = el("p", p.subtask || p.task || "未填写任务");
    if (offTable(p)) {
      const tag = el("span", "表外", "off-table");
      tag.title = p.task_id
        ? `task_id ${p.task_id} 不在当前动作表中`
        : "未关联动作表中的 task";
      heading.append(tag);
    }
    if (p.flags?.length) {
      const tag = el("span", "存疑", "off-table flagged");
      tag.title = p.flags.join("\n");
      heading.append(tag);
    }
    const warnings = hints(p, i);
    if (warnings.length) {
      const tag = el("span", "提示", "off-table hint");
      tag.title = warnings.join("\n");
      heading.append(tag);
    }
    if (p.confidence != null) {
      const tag = el(
        "span",
        "把握 " + p.confidence.toFixed(2),
        "off-table confidence" + (p.confidence < LOW_CONFIDENCE ? " low" : ""),
      );
      tag.title = "模型自评把握（0–1），低于 " + LOW_CONFIDENCE + " 计入待复核";
      heading.append(tag);
    }
    b.append(
      heading,
      el(
        "small",
        `#${i + 1} · ${seconds(p.start_s)} — ${seconds(p.end_s)} · ${title(p.hands || "both")}`,
      ),
    );
    if (p.subtask && p.task) b.append(el("small", "task：" + p.task, "subtask"));
    if (p.note) b.append(el("small", "模型：" + p.note, "note"));
    if (p.task_id)
      b.append(
        el(
          "small",
          "动作表：" + p.task_id + (p.subtask_id ? " / " + p.subtask_id : ""),
          "subtask",
        ),
      );
    b.onclick = (e) => pickPart(i, e);
    const remove = el("button", "移除", "quiet");
    remove.type = "button";
    remove.onclick = () => {
      const removed = parts.splice(i, 1)[0];
      setDirty(true);
      resetEditor();
      renderParts();
      notice("片段已移除，保存后生效。");
      const undo = el("button", "撤销", "quiet");
      undo.onclick = () => {
        parts.push(removed);
        parts.sort((a, b) => a.start_s - b.start_s);
        renderParts();
        notice("已撤销移除");
      };
      $("message").append(undo);
    };
    row.append(b, remove);
    $("segments").append(row);
    if (review && (labelMode() === "segments" || isLegacy())) {
      // 片段编辑: the segments, picked by a click. 快速子任务 shows segments
      // labelled the old way (动作片段) as they are; a click jumps there.
      const block = el("button", p.subtask || p.task || "未填写", p.hands || "both");
      block.dataset.index = i;
      block.classList.toggle("unfilled", unfilled(p));
      if (!unfilled(p)) block.style.setProperty("--seg-hue", labelHue(p));
      block.classList.toggle("hued", !unfilled(p));
      block.classList.toggle("pending", needsReview(p, i));
      block.style.left = (p.start_s / review.duration_s) * 100 + "%";
      block.style.width =
        ((p.end_s - p.start_s) / review.duration_s) * 100 + "%";
      block.title = `#${i + 1} ${p.task || "未填写任务"}${p.subtask ? " / " + p.subtask : ""}：${seconds(p.start_s)} 至 ${seconds(p.end_s)}`;
      block.onclick = labelMode() === "segments" ? (e) => pickPart(i, e) : () => seek(p.start_s);
      $("segmentTrack").append(block);
    }
  });
  renderChainTrack();
  highlightParts();
  renderGuide();
  renderQuality();
  renderLabels();
}
// ---- 标注方式 ----------------------------------------------------------
// Two ways to label a recording, switched on the review page: 片段编辑 (the
// segment editor, pre-annotation drafts, model labels, the review queue) and
// 快速子任务 (Space starts an episode, 1-9 label its subtasks, autosaved).
// Both save to segments.json and export alike; a recording labelled the quick
// way stays in it (the segment editor would not move its subtask nodes).
const LABEL_MODE_KEY = "aruco.labelMode";
function preferredLabelMode() {
  try {
    return localStorage.getItem(LABEL_MODE_KEY) === "quick" ? "quick" : "segments";
  } catch {
    return "segments";
  }
}
function labelMode() {
  return document.body.dataset.labelMode === "quick" ? "quick" : "segments";
}
function setLabelMode(value, remember = true) {
  document.body.dataset.labelMode = value;
  for (const b of document.querySelectorAll("button[data-label-mode]"))
    b.setAttribute("aria-pressed", String(b.dataset.labelMode === value));
  if (remember)
    try {
      localStorage.setItem(LABEL_MODE_KEY, value);
    } catch {}
}
for (const b of document.querySelectorAll("button[data-label-mode]"))
  b.addEventListener("click", () => {
    const target = b.dataset.labelMode;
    if (target === labelMode()) return;
    if (target === "segments" && chains.some((c) => c.spans.length)) {
      notice("这条录制是按快速子任务标的；要改用片段编辑，先在右侧「清空本条标注」", true);
      return;
    }
    if (target === "quick" && (dirty || editorDirty)) {
      notice("片段编辑还有未保存的修改，先保存或放弃，再切换到快速子任务", true);
      return;
    }
    setLabelMode(target);
    if (review) {
      renderParts();
      if (target === "segments") loadDraft(selectedName, true).catch(() => {});
    }
    updateControls();
  });
setLabelMode(preferredLabelMode(), false);
// ---- Subtask labelling (子任务标注) ------------------------------------
// A recording holds several episodes, each a chain of subtasks. Space starts
// an episode at the playhead (the labelled ones stay). Digit n labels, in the
// episode right before the playhead, the span from its last node to the
// playhead as subtask n of the shared list (the same subtask as the span
// before it just extends that span); the playhead becomes the episode's last
// node. Each episode is saved as one segment with its nodes (`subtasks`, see
// dataset.py) and exported as one episode. Saved after every change;
// Backspace / Ctrl+Z step back through the changes.
const MAX_UNDO = 300;
const EPS = 1e-6;
const spanClass = (index) => "span-" + (((Math.max(1, index) - 1) % 9) + 1);
// Episodes from saved segments: [] when there are none, or when they were
// labelled the old way (动作片段, no subtasks: isLegacy()).
function chainsFromParts(list) {
  if (!list.length || !list.every((p) => Array.isArray(p.subtasks) && p.subtasks.length)) return [];
  return list
    .map((p) => ({
      start_s: p.start_s,
      task: p.task,
      spans: p.subtasks.map((s) => ({ end_s: s.end_s, index: s.index || 0, text: s.text })),
    }))
    .sort((a, b) => a.start_s - b.start_s);
}
function isLegacy() {
  return !chains.length && parts.length > 0;
}
function lastNode(c) {
  return c.spans.length ? c.spans[c.spans.length - 1].end_s : c.start_s;
}
function chainSegment(c) {
  return {
    start_s: c.start_s,
    end_s: lastNode(c),
    task: c.task,
    subtask: "",
    task_id: "",
    subtask_id: "",
    hands: "both",
    subtasks: c.spans.map((s) => ({ ...s })),
  };
}
// What is saved: the episodes with at least one subtask, in time order.
function syncParts() {
  parts = chains.filter((c) => c.spans.length).map(chainSegment);
}
// The labelled episode time t lies in: [start, last node) for a new start;
// with `after_start` only past its start, since a span may end right where
// the next episode starts.
function coveringChain(t, after_start = false) {
  return chains.find(
    (c) => c.spans.length && t > c.start_s + (after_start ? EPS : -EPS) && t < lastNode(c) - EPS,
  );
}
// The episode a digit at time t extends: its last node is the latest one
// before t (on a tie the later episode: one started where another ended).
function targetChain(t) {
  let best;
  for (const c of chains)
    if (lastNode(c) < t - EPS && (!best || lastNode(c) >= lastNode(best))) best = c;
  return best;
}
// Another labelled episode the span lastNode(c) -> t would run into.
function blockingChain(c, t) {
  return chains.find(
    (o) => o !== c && o.spans.length && o.start_s < t - EPS && lastNode(o) > lastNode(c) + EPS,
  );
}
function episodeText(c) {
  return `第 ${chains.indexOf(c) + 1} 个 episode（${seconds(c.start_s)} – ${seconds(lastNode(c))}）`;
}
// The playhead on the recording's frame grid, which the export cuts on, and
// never past the end of the recording (its length is not on the grid).
function playhead() {
  const fps = review.fps;
  return Math.min(Math.round(currentTime * fps), Math.floor(review.duration_s * fps + 1e-6)) / fps;
}
function remember(what) {
  undoSteps.push({ chains: structuredClone(chains), parts: structuredClone(parts), what });
  if (undoSteps.length > MAX_UNDO) undoSteps.shift();
}
function startChain() {
  const task = subtaskTable.task.trim();
  if (!task) {
    notice("先在右边「子任务表」填任务名，再按空格", true);
    $("taskName").focus();
    return;
  }
  const t = playhead(),
    legacy = isLegacy();
  if (legacy) {
    if (
      !confirm(
        `这条录制有 ${parts.length} 段旧方式（动作片段）的标注，要按 episode 和子任务重新标，得先清掉它们（之后按 Backspace 可撤回）。清掉吗？`,
      )
    )
      return;
  } else {
    const inside = coveringChain(t);
    if (inside) {
      notice(`${seconds(t)} 在${episodeText(inside)}里面：新 episode 的起点要放在已标的 episode 之外`, true);
      return;
    }
  }
  const pending = chains.find((c) => !c.spans.length);
  remember(
    legacy
      ? `清掉旧标注，新 episode 起点 ${seconds(t)}`
      : pending
        ? `起点从 ${seconds(pending.start_s)} 挪到 ${seconds(t)}`
        : `新 episode 起点 ${seconds(t)}`,
  );
  if (legacy) parts = [];
  // An episode still without subtasks gives way to the new start.
  const added = { start_s: t, task, spans: [] };
  chains = [...chains.filter((c) => c.spans.length), added].sort((a, b) => a.start_s - b.start_s);
  syncParts();
  labelsChanged(
    `第 ${chains.indexOf(added) + 1} 个 episode 起点 ${seconds(t)}：拖到第一个子任务结束处，按它的编号`,
  );
}
function labelSpan(n) {
  const text = (subtaskTable.subtasks[n - 1] || "").trim();
  if (!text) {
    notice(`子任务表里还没有 ${n} 号：先在右边「新建子任务」`, true);
    return;
  }
  if (isLegacy()) {
    notice("这条录制是旧方式标的：先按空格（会问要不要清掉旧标注）", true);
    return;
  }
  const t = playhead();
  if (chains.some((c) => Math.abs(lastNode(c) - t) <= EPS)) {
    notice(`要拖到上一个节点 ${seconds(t)} 之后再按`, true);
    return;
  }
  const inside = coveringChain(t, true);
  if (inside) {
    notice(`${seconds(t)} 已经在${episodeText(inside)}里面：要接着标就拖到它最后一个节点之后`, true);
    return;
  }
  const c = targetChain(t);
  if (!c) {
    notice("先拖到这个 episode 的起点，按空格", true);
    return;
  }
  const blocking = blockingChain(c, t);
  if (blocking) {
    notice(`会和${episodeText(blocking)}重叠：先拖回它的起点之前`, true);
    return;
  }
  const from = lastNode(c),
    last = c.spans[c.spans.length - 1];
  if (last && last.index === n && last.text === text) {
    remember(`「${n} ${text}」从 ${seconds(from)} 延长到 ${seconds(t)}`);
    last.end_s = t;
    syncParts();
    labelsChanged(`「${n} ${text}」延长到 ${seconds(t)}`);
    return;
  }
  remember(`「${n} ${text}」${seconds(from)} – ${seconds(t)}`);
  c.spans.push({ end_s: t, index: n, text });
  syncParts();
  labelsChanged(
    `第 ${chains.indexOf(c) + 1} 个 episode：${seconds(from)} – ${seconds(t)} 记为「${n} ${text}」`,
  );
}
function undoLabel() {
  if (!review) return;
  const step = undoSteps.pop();
  if (!step) {
    notice("没有可以回退的操作");
    return;
  }
  chains = step.chains;
  parts = step.parts;
  labelsChanged("已回退：" + step.what);
}
function deleteChain(c) {
  const what = episodeText(c);
  remember("删除" + what);
  chains = chains.filter((o) => o !== c);
  syncParts();
  labelsChanged(`已删除${what}（Backspace 可撤回）`);
}
function clearLabels() {
  if (!review || (!chains.length && !parts.length)) return;
  remember("清空本条标注");
  chains = [];
  parts = [];
  labelsChanged("已清空本条录制的标注（Backspace 可撤回）");
}
function labelsChanged(message) {
  labelSave.version++;
  setDirty(true);
  clearTimeout(labelSave.timer);
  labelSave.timer = setTimeout(saveLabels, 300);
  renderParts();
  updateControls();
  if (message) notice(message);
}
// One save at a time, so an older list can never land after a newer one.
async function saveLabels() {
  clearTimeout(labelSave.timer);
  labelSave.timer = null;
  if (labelSave.busy) {
    labelSave.again = true;
    return;
  }
  if (!review || labelSave.version === labelSave.saved) return;
  const version = labelSave.version,
    name = selectedName,
    state = labelSave;
  state.busy = true;
  renderLabelState();
  try {
    const payload = parts.map(({ note, flags, ...p }) => p);
    await api(base() + "/segments", "POST", payload);
    state.saved = version;
    state.error = "";
    state.state = "";
    if (name === selectedName && state.version === version) setDirty(false);
    if (name === selectedName) scheduleQuality();
    // The recordings list marks labelled ones: refresh it when that flips.
    const record = records.find((r) => r.name === name);
    if (record && record.annotated !== payload.length > 0) refresh().catch(() => {});
  } catch (e) {
    state.state = "failed";
    state.error = e.message;
    if (name === selectedName) notice("标注保存失败：" + e.message, true);
  } finally {
    state.busy = false;
    if (state === labelSave) {
      renderLabelState();
      if (state.again || (state.state !== "failed" && state.version !== state.saved)) {
        state.again = false;
        saveLabels();
      }
    }
  }
}
// Before leaving a recording: wait for its labels to be saved.
async function flushLabels() {
  clearTimeout(labelSave.timer);
  labelSave.timer = null;
  for (let i = 0; i < 100 && labelSave.version !== labelSave.saved && labelSave.state !== "failed"; i++) {
    if (!labelSave.busy) await saveLabels();
    else await new Promise((r) => setTimeout(r, 100));
  }
}
// The export plan in the quality panel follows the saved labels.
function scheduleQuality() {
  clearTimeout(qualityTimer);
  const name = selectedName;
  qualityTimer = setTimeout(async () => {
    try {
      const data = await api(base() + "/review");
      if (name !== selectedName || !review) return;
      review.quality = data.quality;
      renderQuality();
    } catch {
      // the panel keeps the previous plan
    }
  }, 1500);
}
function renderChainTrack() {
  if (!review || !chains.length) return;
  const d = review.duration_s,
    track = $("segmentTrack");
  chains.forEach((c, e) => {
    let from = c.start_s;
    c.spans.forEach((s, k) => {
      const block = el("button", `${s.index} ${s.text}`, "span " + spanClass(s.index)),
        start = from;
      block.type = "button";
      block.dataset.chain = e;
      block.dataset.span = k;
      block.style.left = (start / d) * 100 + "%";
      block.style.width = ((s.end_s - start) / d) * 100 + "%";
      block.title = `第 ${e + 1} 个 episode · ${s.index} ${s.text}：${seconds(start)} – ${seconds(s.end_s)}`;
      block.onclick = () => seek(start);
      track.append(block);
      from = s.end_s;
    });
    [c.start_s, ...c.spans.map((s) => s.end_s)].forEach((t, k) => {
      const node = el("i", undefined, k ? "node" : "node start");
      node.style.left = (t / d) * 100 + "%";
      if (!k) node.title = `第 ${e + 1} 个 episode 起点 ${seconds(t)}`;
      track.append(node);
    });
  });
  const pending = el("i", undefined, "pending");
  pending.id = "pendingSpan";
  track.append(pending);
}
// The span under the playhead, and (dashed) what a digit would label now.
function highlightSpans() {
  if (!review) return;
  let chain = -1,
    span = -1;
  chains.forEach((c, e) => {
    let from = c.start_s;
    c.spans.forEach((s, k) => {
      if (currentTime >= from && currentTime < s.end_s) [chain, span] = [e, k];
      from = s.end_s;
    });
  });
  for (const node of document.querySelectorAll("#segmentTrack button[data-span], #spanList li[data-span]"))
    node.classList.toggle(
      "current",
      Number(node.dataset.chain) === chain && Number(node.dataset.span) === span,
    );
  for (const node of document.querySelectorAll("#spanList li.episode"))
    node.classList.toggle("current", Number(node.dataset.chain) === chain);
  const pending = $("pendingSpan");
  if (!pending) return;
  const t = playhead(),
    c = isLegacy() || coveringChain(t, true) ? undefined : targetChain(t),
    shown = !!c && !blockingChain(c, t);
  pending.hidden = !shown;
  if (!shown) return;
  pending.style.left = (lastNode(c) / review.duration_s) * 100 + "%";
  pending.style.width = ((t - lastNode(c)) / review.duration_s) * 100 + "%";
}
function renderLabels() {
  const list = $("spanList");
  list.replaceChildren();
  let text;
  if (!review) text = "选择一条录制后开始标注";
  else if (isLegacy())
    text = `这条录制是旧方式（动作片段）标的 ${parts.length} 段，时间轴上照常显示、照常导出；按空格会先问要不要清掉它们、改按 episode 标`;
  else if (!chains.length) text = "还没有标注：拖到第一个 episode 的起点，按空格";
  else {
    const labelled = chains.filter((c) => c.spans.length),
      total = labelled.reduce((sum, c) => sum + lastNode(c) - c.start_s, 0);
    text =
      `${labelled.length} 个 episode，共 ${total.toFixed(2)} s` +
      (labelled.length < chains.length ? " · 有一个刚设了起点、还没标子任务" : "");
    chains.forEach((c, e) => {
      const item = el("li", undefined, "episode"),
        head = el("div", undefined, "episode-head"),
        name = el("button", `第 ${e + 1} 个 episode · ${c.task}`, "quiet episode-title"),
        remove = el("button", "删除", "quiet delete-action"),
        spans = el("ol", undefined, "span-list");
      item.dataset.chain = e;
      name.type = remove.type = "button";
      name.title = "跳到这个 episode 的起点";
      name.onclick = () => seek(c.start_s);
      remove.title = "删除这个 episode 的全部子任务（Backspace 可撤回）";
      remove.onclick = () => deleteChain(c);
      head.append(
        name,
        el(
          "small",
          c.spans.length
            ? `${seconds(c.start_s)} – ${seconds(lastNode(c))} · ${(lastNode(c) - c.start_s).toFixed(2)} s`
            : `起点 ${seconds(c.start_s)}，还没标子任务（只有起点不保存）`,
        ),
        remove,
      );
      let from = c.start_s;
      c.spans.forEach((s, k) => {
        const row = el("li"),
          start = from;
        row.dataset.chain = e;
        row.dataset.span = k;
        row.append(
          el("b", String(s.index), "tag " + spanClass(s.index)),
          el("span", s.text),
          el("small", `${seconds(start)} – ${seconds(s.end_s)} · ${(s.end_s - start).toFixed(2)} s`),
        );
        row.title = "跳到这段的起点";
        row.onclick = () => seek(start);
        spans.append(row);
        from = s.end_s;
      });
      item.append(head, spans);
      list.append(item);
    });
  }
  $("chainSummary").textContent = text;
  highlightSpans();
  renderLabelState();
}
function renderLabelState() {
  const badge = $("labelState");
  const state = !review
    ? ""
    : labelSave.state === "failed"
      ? "failed"
      : labelSave.version !== labelSave.saved
        ? "saving"
        : labelSave.saved
          ? "saved"
          : "";
  badge.hidden = !state;
  badge.textContent = { saving: "保存中…", saved: "已保存", failed: "保存失败" }[state] || "";
  badge.className = "badge" + (state === "failed" ? " recording" : "");
  badge.title = state === "failed" ? labelSave.error : "";
}
$("undoLabel").onclick = () => undoLabel();
$("clearLabels").onclick = () => clearLabels();
// The shared list: rebuilt on add / remove / load only, so typing keeps focus.
function renderSubtaskTable() {
  if (document.activeElement !== $("taskName")) $("taskName").value = subtaskTable.task;
  const list = $("subtaskList");
  list.replaceChildren();
  subtaskTable.subtasks.forEach((text, k) => {
    const row = el("li"),
      input = el("input"),
      remove = el("button", "删除", "quiet delete-action");
    input.value = text;
    input.placeholder = "子任务名，例如：把毛巾铺平";
    input.autocomplete = "off";
    input.setAttribute("aria-label", `子任务 ${k + 1} 的名字`);
    input.addEventListener("input", () => {
      subtaskTable.subtasks[k] = input.value;
      saveTableSoon();
    });
    remove.type = "button";
    remove.title = "删掉后，后面的编号往前挪；已经标好的录制不变";
    remove.onclick = () => {
      subtaskTable.subtasks.splice(k, 1);
      renderSubtaskTable();
      saveTableSoon();
    };
    row.append(el("b", String(k + 1), "tag " + spanClass(k + 1)), input, remove);
    list.append(row);
  });
  const full = subtaskTable.subtasks.length >= 9;
  $("addSubtask").disabled = full;
  $("addSubtask").textContent = full ? "最多 9 个（按键 1–9）" : "＋ 新建子任务";
}
function tableProblem() {
  const names = subtaskTable.subtasks.map((s) => s.trim());
  const empty = names.findIndex((s) => !s);
  if (empty >= 0) return `子任务 ${empty + 1} 还没有名字（有名字才保存）`;
  const twice = names.findIndex((s, i) => names.indexOf(s) !== i);
  if (twice >= 0) return `子任务 ${twice + 1} 和前面的重名`;
  return "";
}
function tableState(text, bad) {
  $("tableState").textContent = text;
  $("tableState").className = bad ? "error-text" : "muted";
}
function saveTableSoon() {
  clearTimeout(tableSaveTimer);
  const problem = tableProblem();
  if (problem) {
    tableState(problem, true);
    return;
  }
  tableState("保存中…");
  tableSaveTimer = setTimeout(async () => {
    try {
      const saved = await api("/api/subtask-table", "POST", subtaskTable);
      tableState(`已保存：任务「${saved.task || "未填写"}」，${saved.subtasks.length} 个子任务`);
    } catch (e) {
      tableState("保存失败：" + e.message, true);
    }
  }, 500);
}
$("addSubtask").onclick = () => {
  if (subtaskTable.subtasks.length >= 9) return;
  subtaskTable.subtasks.push("");
  renderSubtaskTable();
  $("subtaskList").lastElementChild.querySelector("input").focus();
  tableState(`子任务 ${subtaskTable.subtasks.length}：输入名字，回车确认`);
};
$("taskName").addEventListener("input", () => {
  subtaskTable.task = $("taskName").value;
  saveTableSoon();
});
// Enter / Esc leave a name field, so the next keys label again.
$("subtaskPanel").addEventListener("keydown", (e) => {
  if ((e.key === "Enter" || e.key === "Escape") && e.target.tagName === "INPUT") {
    e.preventDefault();
    e.target.blur();
  }
});
function metricLabel(key) {
  return (
    {
      "left.position": "左手位置",
      "left.rotation": "左手姿态",
      "left.gripper": "左手开合度",
      "right.position": "右手位置",
      "right.rotation": "右手姿态",
      "right.gripper": "右手开合度",
      all_required: "全部必需维度",
    }[key] || (key.startsWith("video.") ? title(key.slice(6)) : key)
  );
}
function jumpMissing(t) {
  location.hash = "review";
  seek(t);
}
const PAIRED_QUALITY_METRICS = [
  ["left.position", "right.position", "位置"],
  ["left.rotation", "right.rotation", "姿态"],
  ["left.gripper", "right.gripper", "开合度"],
  ["video.rgb_left_up", "video.rgb_right_up", "上侧 RGB"],
  ["video.rgb_left_down", "video.rgb_right_down", "下侧 RGB"],
];
function qualityBar(v) {
  const bar = el("div", undefined, "bar"),
    fill = el("i");
  fill.style.width = v * 100 + "%";
  if (v < 0.95) fill.style.background = "#dfb27d";
  bar.append(fill);
  return bar;
}
function gapButton(gaps) {
  const jump = el("button", gaps.length ? "检查缺失" : "无缺失", "quiet");
  jump.disabled = !gaps.length;
  jump.onclick = () => jumpMissing(gaps[0][0]);
  return jump;
}
function qualitySingleRow(key, v, q) {
  const row = el("div", undefined, "quality-row" + (v < 0.95 ? " low" : ""));
  row.append(
    el("span", metricLabel(key)),
    qualityBar(v),
    el("strong", (v * 100).toFixed(1) + "%"),
    gapButton(q.missing_intervals[key] || []),
  );
  return row;
}
function qualityPairRow(label, leftKey, leftV, rightKey, rightV, q) {
  // Per-side "low" coloring is applied directly on each bar by qualityBar();
  // the row itself skips .low so the shared `.quality-row.low .bar i` rule
  // doesn't force the OTHER (fine) side's bar amber too.
  const row = el("div", undefined, "quality-row paired");
  const gaps = [...(q.missing_intervals[leftKey] || []), ...(q.missing_intervals[rightKey] || [])].sort(
    (a, b) => a[0] - b[0],
  );
  row.append(
    el("span", label),
    el("span", "左", "side-tag left"),
    qualityBar(leftV),
    el("strong", (leftV * 100).toFixed(1) + "%"),
    el("span", "右", "side-tag right"),
    qualityBar(rightV),
    el("strong", (rightV * 100).toFixed(1) + "%"),
    gapButton(gaps),
  );
  return row;
}
// Quality scope: all segments (default), one pinned segment, or the whole recording.
let qualityScope = "segments",
  qualitySegment = 0;
function mergeRanges(ranges) {
  const out = [];
  for (const [a, b] of [...ranges].sort((x, y) => x[0] - y[0])) {
    const last = out[out.length - 1];
    if (last && a <= last[1]) last[1] = Math.max(last[1], b);
    else out.push([a, b]);
  }
  return out;
}
// The report restricted to `ranges` (seconds): missing intervals clipped to
// them and every valid ratio recomputed over their total length.
function scopeQuality(q, ranges) {
  ranges = mergeRanges(ranges);
  const span = ranges.reduce((n, [a, b]) => n + b - a, 0),
    missing = {},
    ratios = { ...q.valid_ratios };
  for (const [key, intervals] of Object.entries(q.missing_intervals)) {
    const clipped = [];
    for (const [a, b] of intervals)
      for (const [lo, hi] of ranges) {
        const x = Math.max(a, lo),
          y = Math.min(b, hi);
        if (y > x) clipped.push([x, y]);
      }
    clipped.sort((x, y) => x[0] - y[0]);
    missing[key] = clipped;
    if (key in ratios)
      ratios[key] = span
        ? Math.max(0, 1 - clipped.reduce((n, [a, b]) => n + b - a, 0) / span)
        : 0;
  }
  return { ...q, valid_ratios: ratios, missing_intervals: missing, span_s: span };
}
function partName(p, i) {
  return `#${i + 1} ${p.subtask || p.task || "未填写"}`;
}
// The weakest metric of a scoped report, for the per-segment list.
function weakest(sq) {
  let worst = null;
  for (const [key, v] of Object.entries(sq.valid_ratios))
    if (key !== "all_required" && (!worst || v < worst[1])) worst = [key, v];
  return worst;
}
for (const b of document.querySelectorAll("button[data-scope]"))
  b.onclick = () => {
    if (b.dataset.scope === "segment" && qualityScope !== "segment" && editing >= 0)
      qualitySegment = editing;
    qualityScope = b.dataset.scope;
    renderQuality();
  };
$("qualitySegment").onchange = () => {
  qualitySegment = Number($("qualitySegment").value);
  renderQuality();
};
function renderSegmentQuality(q, segs) {
  $("segmentQuality").replaceChildren(
    ...segs.map(([p, i]) => {
      const sq = scopeQuality(q, [[p.start_s, p.end_s]]),
        v = sq.valid_ratios.all_required,
        worst = weakest(sq),
        b = el("button", undefined, "segment-quality-row" + (v < 0.95 ? " low" : ""));
      b.type = "button";
      b.classList.toggle("active", qualityScope === "segment" && i === qualitySegment);
      b.append(
        el("span", partName(p, i)),
        el("small", `${seconds(p.start_s)} — ${seconds(p.end_s)}`),
        qualityBar(v),
        el("strong", (v * 100).toFixed(1) + "%"),
        el("small", worst && worst[1] < 1 ? `最低：${metricLabel(worst[0])} ${(worst[1] * 100).toFixed(0)}%` : "全部有效"),
      );
      b.onclick = () => {
        qualityScope = "segment";
        qualitySegment = i;
        seek(p.start_s);
        renderQuality();
      };
      return b;
    }),
  );
}
function renderQuality() {
  const full = review?.quality;
  $("quality").replaceChildren();
  $("qualitySummary").replaceChildren();
  $("dimensions").replaceChildren();
  $("validityTrack").replaceChildren();
  $("segmentQualityPanel").hidden = true;
  $("qualitySegment").hidden = true;
  if (!full) {
    $("quality").append(
      el(
        "div",
        mode === "quality"
          ? "在下方录制列表点「查看质量」，或在回放页选择录制。"
          : "选择一条录制，查看质量报告。",
        "empty-state",
      ),
    );
    return;
  }
  const segs = parts.map((p, i) => [p, i]).filter(([p]) => p.end_s > p.start_s);
  let scope = qualityScope;
  if (scope !== "video" && !segs.length) scope = "video";
  qualitySegment = Math.min(Math.max(0, qualitySegment), Math.max(0, parts.length - 1));
  for (const b of document.querySelectorAll("button[data-scope]")) {
    b.classList.toggle("active", b.dataset.scope === scope);
    b.setAttribute("aria-checked", String(b.dataset.scope === scope));
    b.disabled = b.dataset.scope !== "video" && !segs.length;
  }
  const pinned = parts[qualitySegment];
  const q =
    scope === "video"
      ? full
      : scopeQuality(
          full,
          scope === "segment"
            ? [[pinned.start_s, pinned.end_s]]
            : segs.map(([p]) => [p.start_s, p.end_s]),
        );
  $("qualityScopeNote").textContent =
    scope === "video"
      ? (qualityScope !== "video" ? "这条录制还没有分段，显示全部视频；" : "") +
        "按整次录制的预期帧数评估；无效数据不会补齐成有效帧。"
      : scope === "segments"
        ? `只统计 ${segs.length} 个分段覆盖的时间（${dirty ? "含未保存的修改" : "已保存的分段"}），分段之外的时段不计入。`
        : `只统计 ${partName(pinned, qualitySegment)}（${seconds(pinned.start_s)} — ${seconds(pinned.end_s)}）。`;
  if (scope === "segment") {
    $("qualitySegment").hidden = false;
    $("qualitySegment").replaceChildren(
      ...segs.map(([p, i]) => new Option(`${partName(p, i)} · ${seconds(p.start_s)}`, String(i))),
    );
    $("qualitySegment").value = String(qualitySegment);
  }
  if (scope !== "video") {
    $("segmentQualityPanel").hidden = false;
    renderSegmentQuality(full, segs);
  }
  $("dimensionsBox").hidden = scope !== "video";
  const span = scope === "video" ? q.duration_s : q.span_s;
  const metrics = [
    [
      "完整有效率",
      (q.valid_ratios.all_required * 100).toFixed(1) + "%",
      "全部必需维度同时有效",
    ],
    scope === "video"
      ? ["预期采样帧", q.expected_frames.toLocaleString(), "包含缺失时段"]
      : ["分段采样帧", Math.round(span * q.fps).toLocaleString(), scope === "segments" ? `${segs.length} 个分段合计` : "本分段"],
    [scope === "video" ? "录制时长" : "分段时长", seconds(span, 1), `${q.fps} Hz 统一采样`],
    [
      "可导出帧",
      q.export_plan.frames.toLocaleString(),
      `${q.export_plan.episodes} 个 episode（按已保存的标注）` +
        (q.export_plan.interpolated_frames
          ? `，其中 ${q.export_plan.interpolated_frames} 帧无效、导出时插值`
          : ""),
    ],
  ];
  for (const [label, value, sub] of metrics) {
    const d = el("div", undefined, "quality-stat");
    d.append(el("span", label), el("strong", value), el("small", sub));
    $("qualitySummary").append(d);
  }
  const ratios = q.valid_ratios,
    handled = new Set();
  for (const [leftKey, rightKey, label] of PAIRED_QUALITY_METRICS) {
    if (!(leftKey in ratios) || !(rightKey in ratios)) continue;
    handled.add(leftKey);
    handled.add(rightKey);
    $("quality").append(
      qualityPairRow(label, leftKey, ratios[leftKey], rightKey, ratios[rightKey], q),
    );
  }
  for (const [key, v] of Object.entries(ratios)) {
    if (handled.has(key)) continue;
    $("quality").append(qualitySingleRow(key, v, q));
  }
  for (const [key, v] of Object.entries(q.state_dimension_valid_ratios)) {
    const d = el("div");
    d.append(el("span", key), el("span", (v * 100).toFixed(1) + "%"));
    $("dimensions").append(d);
  }
  for (const [start, end] of full.missing_intervals.all_required) {
    const b = el("button");
    b.style.left = (start / full.duration_s) * 100 + "%";
    b.style.width =
      (Math.min(end - start, full.duration_s - start) / full.duration_s) * 100 + "%";
    b.title = `缺失 ${seconds(start)} 至 ${seconds(Math.min(end, full.duration_s))}`;
    b.setAttribute("aria-label", b.title);
    b.onclick = () => seek(start);
    $("validityTrack").append(b);
  }
}
// 录制记录 on 处理与导出: a details list (one line per recording, columns
// like a file manager). Clicking a row picks it (its quality shows in the
// drawer); the boxes pick recordings to export or delete.
function renderQualitySessions() {
  const list = $("qualitySessions");
  list.replaceChildren();
  const stopped = stoppedRecords();
  if (!stopped.length) {
    list.append(el("div", "暂无已完成的录制。", "empty-state"));
    updateBatchExport();
    return;
  }
  const head = el("div", undefined, "qs-row qs-head");
  const all = document.createElement("input");
  all.type = "checkbox";
  all.setAttribute("aria-label", "全选");
  all.checked = stopped.every((r) => exportSelection.has(r.name));
  all.indeterminate = !all.checked && stopped.some((r) => exportSelection.has(r.name));
  all.onchange = () => {
    for (const r of stopped) all.checked ? exportSelection.add(r.name) : exportSelection.delete(r.name);
    renderQualitySessions();
  };
  head.append(all, ...["名称", "开始时间", "时长", "标注", "导出", "其他"].map((t) => el("span", t)));
  list.append(head);
  for (const r of stopped) {
    const row = el("div", undefined, "qs-row" + (r.name === selectedName ? " active" : ""));
    row.setAttribute("role", "row");
    row.title = "点击查看这条录制的采集质量";
    const check = document.createElement("input");
    check.type = "checkbox";
    check.checked = exportSelection.has(r.name);
    check.setAttribute("aria-label", "选中 " + r.name);
    check.onclick = (e) => e.stopPropagation();
    check.onchange = () => {
      if (check.checked) exportSelection.add(r.name);
      else exportSelection.delete(r.name);
      row.classList.toggle("checked", check.checked);
      updateBatchExport();
      all.checked = stopped.every((x) => exportSelection.has(x.name));
      all.indeterminate = !all.checked && stopped.some((x) => exportSelection.has(x.name));
    };
    row.classList.toggle("checked", check.checked);
    const label = r.annotated
      ? el("span", `已标注 ${r.segment_count} 段`, "qs-chip ok")
      : r.drafted
        ? el("span", "有预标注草稿", "qs-chip warn")
        : el("span", "未标注", "qs-chip");
    const exported = r.exported_to.length
      ? el("span", r.exported_to.join("、"), "qs-chip ok")
      : el("span", "尚未导出", "qs-chip");
    const extras = [r.capture_mode === "teleop" ? "遥操作" : "", r.pose_offline ? "已离线重算" : "", r.wip ? "有未保存修改" : ""]
      .filter(Boolean)
      .join(" · ");
    const name = el("span", r.name, "qs-name");
    name.title = r.name;
    exported.title = r.exported_to.length ? "已导出到：" + r.exported_to.join("、") : "";
    row.append(
      check,
      name,
      el("span", sessionTimestamp(r), "qs-muted"),
      el("span", seconds(r.duration_s, 1), "qs-muted"),
      label,
      exported,
      el("span", extras || "—", "qs-muted"),
    );
    row.onclick = () =>
      selectSession(r.name)
        .then(() => renderQualitySessions())
        .catch((err) => notice(err.message, true));
    list.append(row);
  }
  updateBatchExport();
}
function updateBatchExport() {
  updateSelectionCount();
  $("batchExport").disabled =
    exportSelection.size === 0 || exportBusy || !!status?.recording;
  $("deleteSelected").disabled = exportSelection.size === 0 || exportBusy;
}
$("datasetTarget").onchange = () => {
  $("newDatasetName").hidden = $("datasetTarget").value !== "__new__";
  syncDatasetVersion();
  syncDatasetFrame();
  adoptDatasetViews($("datasetTarget").value).catch((e) => notice(e.message, true));
};
// LeRobot format: a new folder takes the one picked here, an existing folder
// keeps its own (shown, not changeable).
let newDatasetVersion = "v3.0";
function syncDatasetVersion() {
  const existing = datasets.find((d) => d.name === $("datasetTarget").value),
    select = $("datasetVersion");
  select.disabled = !!existing;
  select.value = existing ? existing.version || "v3.0" : newDatasetVersion;
  select.title = existing
    ? `${existing.name} 是 LeRobot ${select.value} 格式，往里追加都沿用它`
    : "新文件夹用这个格式，之后往里追加都沿用它";
}
$("datasetVersion").onchange = () => {
  if (!$("datasetVersion").disabled) newDatasetVersion = $("datasetVersion").value;
};
// Pose frame, like the format: a new folder takes the one picked here, an
// existing folder keeps its own. Choices and conventions come from the
// export catalog (frame_info.py), so page and info.json say the same.
let newDatasetFrame = "head";
function syncDatasetFrame() {
  const existing = datasets.find((d) => d.name === $("datasetTarget").value),
    select = $("datasetFrame"),
    choices = exportCatalog?.frames || [];
  if (choices.length) select.replaceChildren(...choices.map((c) => new Option(c.label, c.value)));
  select.disabled = !!existing;
  select.value = existing ? existing.frame_choice || "head" : newDatasetFrame;
  const choice = choices.find((c) => c.value === select.value);
  select.title = existing
    ? `${existing.name} 用的是${choice?.label || select.value}，往里追加都沿用它`
    : choice?.description || "";
  const items = [];
  if (choice) items.push([choice.label + "：", choice.description]);
  const f = existing?.frame;
  if (f)
    items.push([
      `${existing.name} 的 frame：`,
      `name ${f.name} · 原点 ${f.origin} · W_R_frame ${JSON.stringify(f.W_R_frame)} · yaw ${f.yaw} · 夹爪轴 ${f.tool_convention}`,
    ]);
  else if (existing) items.push([`${existing.name}：`, "导出于加入 frame 字段之前，只有 coordinate_frame 文字说明"]);
  const summary = exportCatalog?.frame_summary;
  if (summary) for (const k of ["tool", "gripper", "fields"]) items.push(["", summary[k]]);
  $("exportFrameNote").replaceChildren(
    ...items.map(([head, text]) => {
      const li = el("li");
      if (head) li.append(el("strong", head));
      li.append(text);
      return li;
    }),
  );
}
$("datasetFrame").onchange = () => {
  if (!$("datasetFrame").disabled) newDatasetFrame = $("datasetFrame").value;
  syncDatasetFrame();
};
async function refreshDatasets() {
  datasets = await api("/api/datasets");
  const select = $("datasetTarget"),
    previous = select.value;
  select.replaceChildren(new Option("+ 新建文件夹…", "__new__"));
  for (const d of datasets)
    select.add(new Option(`${d.name}（${d.version} · ${d.episode_count} 段）`, d.name));
  select.value = datasets.some((d) => d.name === previous) ? previous : "__new__";
  $("newDatasetName").hidden = select.value !== "__new__";
  lerobot.setDatasets(datasets);
  syncDatasetVersion();
  syncDatasetFrame();
  renderDatasetFolders();
}
// The dataset list lives in 数据管理's LeRobot 数据集 tab (datamanager.js).
function renderDatasetFolders() {
  dataManager.setDatasets(datasets);
}
function confirmDelete(title, body) {
  return new Promise((resolve) => {
    const d = $("deleteDialog");
    $("deleteDialogTitle").textContent = title;
    $("deleteDialogBody").textContent = body;
    d.showModal();
    const finish = (value) => {
      d.close();
      resolve(value);
    };
    $("confirmDelete").onclick = () => finish(true);
    $("cancelDelete").onclick = () => finish(false);
    d.oncancel = () => resolve(false);
  });
}
async function deleteDatasetFolders(names) {
  if (!names.length) return;
  if (
    !(await confirmDelete(
      "删除数据集",
      (names.length === 1 ? `将永久删除数据集 ${names[0]}` : `将永久删除选中的 ${names.length} 个数据集`) +
        " 及其全部导出数据（原始录制不受影响），不可撤销。确定继续吗？",
    ))
  )
    return;
  const failed = [];
  let deleted = 0;
  for (const name of names) {
    try {
      await api("/api/datasets/" + encodeURIComponent(name), "DELETE");
      deleted++;
    } catch (e) {
      failed.push(`${name}：${e.message}`);
    }
  }
  notice(failed.length ? `已删除 ${deleted} 个；未删除：${failed.join("；")}` : `已删除 ${deleted} 个数据集`, failed.length > 0);
  await refreshDatasets();
  await refresh();
}
async function deleteDatasetSession(datasetName, sessionName) {
  if (
    !(await confirmDelete(
      "从数据集移除这条录制",
      `将从 ${datasetName} 中移除 ${sessionName} 贡献的全部片段（原始录制不受影响），不可撤销，确定继续吗？`,
    ))
  )
    return false;
  try {
    await api(
      `/api/datasets/${encodeURIComponent(datasetName)}/sessions/${encodeURIComponent(sessionName)}`,
      "DELETE",
    );
    notice(`已从 ${datasetName} 移除 ${sessionName}`);
    await refresh();
    await refreshDatasets();
    return true;
  } catch (e) {
    notice(e.message, true);
    return false;
  }
}
// Arrow/spin steps fire `change` on every press; commit once the user pauses
// instead of racing one request per step against the status poll.
let sampleRateTimer = null;
async function commitSampleRate() {
  clearTimeout(sampleRateTimer);
  sampleRateTimer = null;
  const input = $("sampleRate"),
    fps = Number(input.value);
  if (!Number.isInteger(fps) || fps < 1 || fps > 120) {
    notice("采样率须为 1–120 的整数", true);
    if (status) input.value = status.fps;
    sampleRateEdit.until = 0;
    return;
  }
  if (status && fps === status.fps) {
    sampleRateEdit.until = 0;
    return;
  }
  sampleRateEdit.pending = true;
  try {
    await api("/api/settings", "POST", { fps });
    sampleRateEdit.committedAt = performance.now();
    if (status) status.fps = fps;
    notice(`采样率已改为 ${fps} Hz，下次开始录制起生效`);
  } catch (e) {
    notice(e.message, true);
    if (status) input.value = status.fps;
  } finally {
    sampleRateEdit.pending = false;
    sampleRateEdit.until = 0;
  }
}
$("sampleRate").addEventListener("input", () => {
  sampleRateEdit.until = performance.now() + 1500;
});
$("sampleRate").addEventListener("change", () => {
  sampleRateEdit.until = performance.now() + 1500;
  clearTimeout(sampleRateTimer);
  sampleRateTimer = setTimeout(commitSampleRate, 600);
});
$("sampleRate").addEventListener("keydown", (e) => {
  if (e.key === "Enter") commitSampleRate();
});
$("sampleRate").addEventListener("blur", () => {
  if (sampleRateTimer) commitSampleRate();
});
$("vioEnabled").addEventListener("change", async () => {
  const input = $("vioEnabled"),
    vioEnabled = input.checked;
  try {
    await api("/api/settings", "POST", { vio_enabled: vioEnabled });
    notice(
      vioEnabled
        ? "已启用 VIO，下次开始录制起生效"
        : "已关闭 VIO，位姿将按固定相机计算，下次开始录制起生效",
    );
  } catch (e) {
    notice(e.message, true);
    if (status) input.checked = status.vio_enabled;
  }
});
let recordNameSynced = false;
function syncRecordName(s) {
  // The server keeps the name for recordings started from the controller.
  const input = $("recordName");
  if (!recordNameSynced) {
    recordNameSynced = true;
    if (!s.record_name && input.value.trim()) return pushRecordName();
  }
  if (document.activeElement !== input && s.record_name && input.value !== s.record_name)
    input.value = s.record_name;
}
async function pushRecordName() {
  const name = $("recordName").value.trim();
  if (name && !/^[A-Za-z0-9_-]+$/.test(name)) return;
  try {
    await api("/api/settings", "POST", { record_name: name });
    if (status) status.record_name = name;
  } catch (e) {
    notice(e.message, true);
  }
}
$("recordName").addEventListener("change", pushRecordName);
for (const b of document.querySelectorAll("button[data-capture-mode]"))
  b.addEventListener("click", async () => {
    const target = b.dataset.captureMode;
    if (status?.capture_mode === target) return;
    try {
      await api("/api/settings", "POST", { capture_mode: target });
      if (status) status.capture_mode = target;
      notice(
        target === "teleop"
          ? "已切换到遥操作：位姿、开合度和关节来自机械臂状态流，左手柄 Y 键可开始/结束录制"
          : "已切换到手持 UMI：位姿来自 cube，开合度来自编码器",
      );
      pollStatus();
    } catch (e) {
      notice(e.message, true);
    }
  });
$("tableMarker").addEventListener("change", async () => {
  const input = $("tableMarker"),
    enabled = input.checked;
  tableEdit.pending = true;
  input.disabled = true;
  try {
    const t = await api("/api/table-marker", "POST", { enabled });
    if (status) status.table_marker = t;
    notice(
      enabled
        ? `已启用桌面坐标系：画面里看到 ID ${t.id} 约 1 秒后自动标定，之后的录制以它为原点`
        : "已关闭桌面坐标系，实时画面和之后的录制回到重力参考系",
    );
  } catch (e) {
    notice(e.message, true);
    input.checked = !enabled;
  } finally {
    tableEdit.pending = false;
    input.disabled = !!status?.recording;
  }
});
bind("tableCalibrate", async () => {
  const t = await api("/api/table-marker", "POST", { calibrate: true });
  if (status) status.table_marker = t;
  notice(`正在用接下来约 1 秒的画面标定桌面码 ID ${t.id}`);
});
$("tracking").addEventListener("change", async () => {
  const input = $("tracking"),
    tracking = input.value;
  trackingEdit.pending = true;
  input.disabled = true;
  try {
    await api("/api/settings", "POST", { tracking });
    trackingEdit.committedAt = performance.now();
    if (status) status.tracking = tracking;
    notice(
      tracking === "stereo"
        ? "已改为红外双目定位：约 1–2 秒后接入左右红外图，RGB 彩色图照常录制"
        : "已改为 RGB 彩色图定位，红外图已停止接收",
    );
  } catch (e) {
    notice(e.message, true);
    if (status) input.value = status.tracking;
  } finally {
    trackingEdit.pending = false;
    input.disabled = !!status?.recording;
  }
});
bind("start", async () => {
  const name = $("recordName").value.trim();
  if (name && !/^[A-Za-z0-9_-]+$/.test(name))
    throw Error("录制名称只能包含字母、数字、下划线和短横线");
  actionBusy = true;
  try {
    await api("/api/start", "POST", { name });
    notice("已开始录制");
    await refresh();
  } finally {
    actionBusy = false;
  }
});
bind("stop", async () => {
  actionBusy = true;
  try {
    const r = await api("/api/stop", "POST");
    if (r.syncing) {
      // Edge mode: saved on the board; it shows up here once copied over.
      notice(
        "录制已保存在板子上，正在拷到笔记本；拷完自动离线重算，之后可在回放与标注中查看。",
      );
      await refresh();
      return;
    }
    notice("录制已保存，可进入回放与标注。");
    await refresh();
    if (r.stopped) {
      location.hash = "review";
      await selectSession(r.stopped);
      $("sessions").value = r.stopped;
    }
  } finally {
    actionBusy = false;
  }
});
bind("refresh", refresh);
bind("refreshQualitySessions", refresh);
$("sessions").onchange = () =>
  selectSession($("sessions").value).catch((e) => notice(e.message, true));
bind("play", () => {
  playing = !playing;
  if (playing && currentTime >= review.duration_s) seek(0);
  playbackClock = performance.now();
  updatePlay();
});
bind("prevFrame", () => {
  playing = false;
  updatePlay();
  seek(currentTime - 1 / review.fps);
});
bind("nextFrame", () => {
  playing = false;
  updatePlay();
  seek(currentTime + 1 / review.fps);
});
$("time").oninput = () => {
  playing = false;
  updatePlay();
  frameVersion++;
  seek($("time").value);
};
$("markStart").onclick = () => {
  $("from").value = currentTime.toFixed(3);
  editorDirty = true;
};
$("markEnd").onclick = () => {
  $("to").value = currentTime.toFixed(3);
  editorDirty = true;
};
$("cancelEdit").onclick = resetEditor;
$("segmentForm").addEventListener("input", (e) => {
  // Picking an action-table file or typing the service address is not an
  // edit of the open segment.
  if (
    e.target === $("actionFile") ||
    e.target === $("serviceUrl") ||
    e.target.closest("#segParams")
  )
    return;
  // Labels apply to the open segment as typed; only times wait for 更新片段.
  if (
    editing >= 0 &&
    ["task", "subtask", "taskId", "subtaskId", "hands"].includes(e.target.id)
  ) {
    applyLabels();
    return;
  }
  editorDirty = true;
});
// Validate the editor and write it into `parts`; returns the stored part, or
// null with the reason shown under the form.
function commitEditor() {
  if (!review || reviewBusy) return null;
  const p = {
    start_s: Number($("from").value),
    end_s: Number($("to").value),
    task: $("task").value.trim(),
    subtask: $("subtask").value.trim(),
    task_id: $("taskId").value,
    subtask_id: $("subtaskId").value,
    hands: $("hands").value,
  };
  const others = parts.filter((_, i) => i !== editing);
  let error = "";
  if (!p.task) error = "请填写任务文本";
  else if (
    !(
      p.start_s >= 0 &&
      p.start_s < p.end_s &&
      p.end_s <= review.duration_s + 1e-6
    )
  )
    error = "起止时间须在录制范围内，且终点晚于起点";
  else if (others.some((o) => p.start_s < o.end_s && p.end_s > o.start_s))
    error = "片段与已有标注重叠，请调整起止时间";
  if (error) {
    $("formError").textContent = error;
    (p.task ? $("from") : $("task")).focus({ preventScroll: true });
    return null;
  }
  if (editing >= 0) parts[editing] = p;
  else parts.push(p);
  parts.sort((a, b) => a.start_s - b.start_s);
  setDirty(true);
  resetEditor();
  renderParts();
  autoTranslate(p);
  return p;
}
$("segmentForm").onsubmit = (e) => {
  e.preventDefault();
  const reviewing = editing >= 0 && needsReview(parts[editing], editing),
    p = commitEditor();
  if (p && reviewing) focusReview(p.start_s, parts.indexOf(p));
};
$("nextUnfilled").onclick = () => {
  const from = editing >= 0 ? parts[editing].start_s : currentTime;
  // Keep what was typed for the open segment instead of dropping it.
  if (editorDirty && editing >= 0 && !commitEditor()) return;
  focusUnfilled(from);
};
$("fillAll").onclick = () => {
  const task = $("task").value.trim(),
    taskId = $("taskId").value;
  if (!task) {
    $("formError").textContent = "请先在上面填写任务文本";
    $("task").focus({ preventScroll: true });
    return;
  }
  const previous = parts.map((p) => ({ ...p }));
  if (editing >= 0 && !commitEditor()) return;
  let count = 0;
  for (const p of parts)
    if (unfilled(p)) {
      p.task = task;
      p.task_id = taskId;
      count++;
    }
  setDirty(true);
  resetEditor();
  renderParts();
  notice(
    `已把“${task}”同时填到其余 ${count} 段；可点任一段单独修改，确认后保存全部标注`,
  );
  const undo = el("button", "撤销批量填写", "quiet");
  undo.type = "button";
  undo.onclick = () => {
    parts = previous;
    setDirty(true);
    resetEditor();
    renderParts();
    notice("已撤销批量填写");
  };
  $("message").append(undo);
};
// Restore `previous` (a copy of parts taken before an edit) from the notice.
function offerUndo(label, previous) {
  const undo = el("button", label, "quiet");
  undo.type = "button";
  undo.onclick = () => {
    parts = previous;
    selection = new Set();
    setDirty(true);
    resetEditor();
    renderParts();
    notice("已" + label);
  };
  $("message").append(undo);
}
$("moveBoundary").onclick = (e) => nearestBoundaryToPlayhead(e.shiftKey);
$("splitPart").onclick = () => {
  if (!review || reviewBusy) return;
  if (editorDirty) {
    notice("请先添加或更新正在编辑的片段，再分隔", true);
    return;
  }
  const t = Number(currentTime.toFixed(3)),
    frame = 1 / review.fps,
    i = parts.findIndex(
      (p) => t - p.start_s >= frame && p.end_s - t >= frame,
    );
  if (i < 0) {
    notice("请把播放位置移到要分隔的片段内部（离起止点至少 1 帧）", true);
    return;
  }
  const previous = parts.map((p) => ({ ...p })),
    p = parts[i];
  parts.splice(
    i,
    1,
    { ...p, end_s: t },
    {
      start_s: t,
      end_s: p.end_s,
      task: "",
      subtask: "",
      task_id: "",
      subtask_id: "",
      hands: "both",
    },
  );
  selection = new Set();
  setDirty(true);
  resetEditor();
  renderParts();
  editPart(i + 1);
  notice(
    `已在 ${seconds(t)} 把第 ${i + 1} 段分成两段：前段保留原属性，后段待填写，保存后生效。`,
  );
  offerUndo("撤销分隔", previous);
};
$("mergeParts").onclick = () => {
  if (!review || reviewBusy) return;
  if (editorDirty) {
    notice("请先添加或更新正在编辑的片段，再合并", true);
    return;
  }
  const picked = selectedParts();
  if (picked.length < 2) return;
  const first = parts.indexOf(picked[0]),
    last = parts.indexOf(picked[picked.length - 1]);
  if (last - first + 1 !== picked.length) {
    notice("只能合并相邻的片段：中间不能隔着未选中的片段", true);
    return;
  }
  const previous = parts.map((p) => ({ ...p }));
  parts.splice(first, picked.length, {
    ...parts[first],
    end_s: parts[last].end_s,
  });
  selection = new Set();
  setDirty(true);
  resetEditor();
  renderParts();
  notice(
    `已把第 ${first + 1}–${last + 1} 段合并为一段，保留第 ${first + 1} 段的属性，保存后生效。`,
  );
  offerUndo("撤销合并", previous);
};
// M merges the current segment (open in the editor, else under the playhead)
// into the previous one, Shift+M with the next one. The merged segment keeps
// the current segment's labels when it has a task, else the neighbour's.
function mergeNeighbour(forward) {
  if (!review || reviewBusy) return;
  if (editorDirty) {
    notice("请先更新正在编辑的片段的起止时间，再合并", true);
    return;
  }
  const i =
    editing >= 0
      ? editing
      : parts.findIndex((p) => currentTime >= p.start_s && currentTime < p.end_s);
  if (i < 0) {
    notice("播放头不在任何片段上：先点选一段，或把播放头移到片段内", true);
    return;
  }
  const j = forward ? i - 1 : i + 1;
  if (j < 0 || j >= parts.length) {
    notice(forward ? "已是第一段，前面没有可合并的片段" : "已是最后一段，后面没有可合并的片段", true);
    return;
  }
  const previous = parts.map((p) => ({ ...p })),
    [first, last] = forward ? [j, i] : [i, j],
    keep = unfilled(parts[i]) ? parts[j] : parts[i];
  const merged = {
    ...keep,
    start_s: parts[first].start_s,
    end_s: parts[last].end_s,
  };
  parts.splice(first, 2, merged);
  selection = new Set();
  setDirty(true);
  resetEditor();
  renderParts();
  editPart(first);
  notice(
    `已把第 ${first + 1}、${last + 1} 段合并（${forward ? "向前" : "向后"}），保存后生效。`,
  );
  offerUndo("撤销合并", previous);
}
function tableTask(id) {
  return id ? actionTable.tasks.find((t) => t.id === id) : undefined;
}
// Filled segments with no task id, or one the current table no longer has.
function offTable(p) {
  return actionTable.tasks.length > 0 && !unfilled(p) && !tableTask(p.task_id);
}
function entryLabel(x) {
  return (x.zh ? `${x.zh} · ` : "") + x.text;
}
// Rebuild a select from `entries`, keeping `value` selectable even when the
// table no longer has it so editing an old segment does not drop its id.
function fillSelect(select, entries, value, blank) {
  select.replaceChildren(el("option", blank));
  select.firstChild.value = "";
  for (const x of entries) {
    const option = el("option", entryLabel(x));
    option.value = x.id;
    option.title = [x.id, x.description].filter(Boolean).join("：");
    select.append(option);
  }
  if (value && !entries.some((x) => x.id === value)) {
    const option = el("option", `${value}（当前动作表中已无）`);
    option.value = value;
    select.append(option);
  }
  select.value = value;
  select.hidden = !actionTable.tasks.length && !value;
}
function fillTaskOptions(value = $("taskId").value) {
  fillSelect(
    $("taskId"),
    actionTable.tasks,
    value,
    "— 从动作表选择 task（不选则为表外动作）—",
  );
}
function fillSubtaskOptions(value = $("subtaskId").value) {
  const task = tableTask($("taskId").value);
  fillSelect(
    $("subtaskId"),
    task?.subtasks || [],
    value,
    task ? "— 从动作表选择 subtask（可不选）—" : "— 先选择 task —",
  );
  $("subtaskId").disabled = reviewBusy || !task;
}
function renderActionTable() {
  const tasks = actionTable.tasks,
    subtasks = tasks.reduce((n, t) => n + t.subtasks.length, 0);
  $("actionTableInfo").textContent = tasks.length
    ? `动作表 ${actionTable.version} · ${tasks.length} 个 task · ${subtasks} 个 subtask`
    : "未导入动作表，task / subtask 手动填写";
  $("actionTableInfo").title = actionTable.imported_at
    ? `导入于 ${actionTable.imported_at}，来源 ${actionTable.source || "未知"}`
    : "";
  fillTaskOptions();
  fillSubtaskOptions();
  renderParts();
}
// Picking an entry always writes its text into the box, replacing whatever was
// typed: the pick is the annotator's latest choice.
function prefill(input, entry) {
  if (entry) input.value = entry.text;
}
// The segment open in the editor follows its task / subtask / hands fields as
// they change: no "更新片段" click needed. Start and end still go through
// 更新片段, which checks them against the other segments.
function applyLabels() {
  if (editing < 0 || !parts[editing] || !review || reviewBusy) return;
  const p = parts[editing],
    next = {
      task: $("task").value.trim(),
      subtask: $("subtask").value.trim(),
      task_id: $("taskId").value,
      subtask_id: $("subtaskId").value,
      hands: $("hands").value,
    };
  if (Object.keys(next).every((k) => (p[k] || "") === next[k])) return;
  Object.assign(p, next);
  setDirty(true);
  const keep = editing;
  renderParts();
  editing = keep;
  highlightParts();
  renderGuide();
}
$("taskId").onchange = () => {
  const task = tableTask($("taskId").value);
  prefill($("task"), task);
  if (!task?.subtasks.some((x) => x.id === $("subtaskId").value)) {
    // The old subtask belonged to another task; drop its text too.
    $("subtask").value = "";
    fillSubtaskOptions("");
  } else {
    fillSubtaskOptions();
    // Same subtask id, but this task may word it differently.
    prefill(
      $("subtask"),
      task.subtasks.find((x) => x.id === $("subtaskId").value),
    );
  }
  applyLabels();
};
$("subtaskId").onchange = () => {
  const task = tableTask($("taskId").value);
  prefill(
    $("subtask"),
    task?.subtasks.find((x) => x.id === $("subtaskId").value),
  );
  applyLabels();
};
$("importActions").onclick = () => $("actionFile").click();
$("actionFile").onchange = async () => {
  const file = $("actionFile").files[0];
  $("actionFile").value = "";
  if (!file) return;
  try {
    const bytes = await file.arrayBuffer();
    let content;
    try {
      content = new TextDecoder("utf-8", { fatal: true }).decode(bytes);
    } catch {
      // CSV saved from Excel on a Chinese Windows is GBK, not UTF-8.
      content = new TextDecoder("gb18030").decode(bytes);
    }
    actionTable = await api("/api/action-table", "POST", {
      filename: file.name,
      content,
    });
    renderActionTable();
    const outside = parts.filter(offTable).length;
    notice(
      `已导入动作表 ${actionTable.version}（${actionTable.tasks.length} 个 task），所有录制共用` +
        (outside ? `；当前录制有 ${outside} 段未关联动作表` : ""),
    );
  } catch (e) {
    notice("导入动作表失败：" + e.message, true);
  }
};
// Pre-annotation: the service status, this session's draft and its job.
async function loadService() {
  try {
    service = await api("/api/annotation/service");
  } catch {
    service = null;
  }
  renderDraft();
}
function renderDraft() {
  const job = draftInfo?.job,
    draft = draftInfo?.draft,
    running = !!job?.running,
    configured = !!service?.configured,
    up = !!service?.health;
  let text;
  if (!review) text = "预标注：选择录制后显示";
  else if (running)
    text =
      job.stage === "pause"
        ? "录制已结束，静止检测中…"
        : job.queued
          ? "预标注排队中…"
          : `预标注中 ${job.done} / ${job.total || "…"} 段`;
  else if (job?.error) text = "预标注失败：" + job.error;
  else if (draft?.source === "pause")
    text =
      `静止分段草稿 ${draft.segments.length} 段（任务待填写）` +
      (up ? " · 可点「预标注」生成任务文本" : "") +
      " · " +
      new Date(draft.created_unix_ns / 1e6).toLocaleString("zh-CN", { hour12: false, timeZone: "Asia/Shanghai" });
  else if (draft) {
    const flagged = draft.segments.filter((s) => s.flags?.length).length;
    text =
      `预标注草稿 ${draft.segments.length} 段` +
      (flagged ? ` · ${flagged} 段存疑` : "") +
      (draft.task?.task_id ? ` · task ${draft.task.task_id}` : "") +
      ` · ${draft.model || "模型未知"} · ` +
      new Date(draft.created_unix_ns / 1e6).toLocaleString("zh-CN", {
        timeZone: "Asia/Shanghai",
        hour12: false,
      });
  } else if (!service) text = "预标注：检查推理服务…";
  else if (!configured) text = "未配置推理服务，不做预标注（点「服务设置」填写地址）";
  else if (!up) text = `推理服务 ${service.url} 连不上，录制停止后不会预标注`;
  else text = "这条录制还没有预标注草稿";
  $("draftInfo").textContent = text;
  $("draftInfo").title = service?.url ? "推理服务 " + service.url : "";
  $("loadDraft").hidden = !draft || running;
  $("loadDraft").disabled = reviewBusy;
  $("runDraft").hidden = !configured;
  $("runDraft").disabled = !review || reviewBusy || running || !up;
  $("runDraft").textContent = draft && draft.source !== "pause" ? "重新预标注" : "预标注";
  updateModelButtons();
  $("runDraft").title = up
    ? `用推理服务（${service.health.model}）重新生成这条录制的预标注草稿`
    : `推理服务未启动或连不上：${service?.url || ""}`;
}
// `apply`: install the draft when the session has no segments yet.
async function loadDraft(name, apply) {
  clearTimeout(draftTimer);
  draftTimer = null;
  let state;
  try {
    state = await api(base() + "/draft");
  } catch {
    return;
  }
  if (name !== selectedName) return;
  const finished = !!draftInfo?.job?.running && !state.job?.running;
  draftInfo = state;
  renderDraft();
  if (state.job?.running) {
    draftTimer = setTimeout(() => loadDraft(name, false), 2000);
    return;
  }
  if (finished && state.job.error) {
    notice("预标注失败：" + state.job.error, true);
    return;
  }
  // Labels come from the subtask keys now: a draft is not installed by itself.
  if (apply && state.draft && !parts.length && !dirty && !editorDirty) applyDraft(true);
}
function applyDraft(auto) {
  const draft = draftInfo?.draft;
  if (!draft) return;
  const previous = parts.map((p) => ({ ...p }));
  installGenerated(draft.segments.map((s) => ({
    start_s: s.start_s,
    end_s: s.end_s,
    task: s.task || "",
    subtask: s.subtask || "",
    task_id: s.task_id || "",
    subtask_id: s.subtask_id || "",
    hands: s.hands || "both",
    note: s.description || "",
    flags: s.flags || [],
    confidence: s.confidence ?? null,
  })));
  selection = new Set();
  resetEditor();
  renderParts();
  const flagged = parts.filter((p) => p.flags.length).length;
  notice(
    draft.source === "pause"
      ? `${auto ? "已自动载入" : "已载入"}录制结束时静止检测的分段草稿 ${parts.length} 段：逐段填写任务，全部填完后点「保存全部标注」才生效。`
      : `${auto ? "已自动载入" : "已载入"}预标注草稿 ${parts.length} 段` +
          (flagged ? `，其中 ${flagged} 段存疑（红色标记）` : "") +
          "。逐段核对，打开并「更新片段」即视为确认；全部核对后点「保存全部标注」才生效。",
  );
  offerUndo("撤销载入草稿", previous);
}
$("serviceSettings").onclick = () => {
  const open = $("serviceForm").hidden;
  $("serviceForm").hidden = !open;
  if (open) {
    $("serviceUrl").value = service?.url || "";
    $("serviceUrl").focus();
  }
};
$("serviceUrl").addEventListener("keydown", (e) => {
  if (e.key !== "Enter") return;
  e.preventDefault(); // would submit the segment form
  $("saveService").click();
});
bind("saveService", async () => {
  service = await api("/api/annotation/service", "POST", {
    url: $("serviceUrl").value,
  });
  $("serviceUrl").value = service.url;
  renderDraft();
  if (!service.url) notice("已清空推理服务地址：之后的录制不再预标注");
  else if (service.health) {
    $("serviceForm").hidden = true;
    notice(`已连接推理服务 ${service.url}（${service.health.model}）`);
  } else
    notice(
      `已保存 ${service.url}，但目前连不上；服务启动后，新的录制会自动预标注`,
      true,
    );
});
$("loadDraft").onclick = () => {
  if (editorDirty) {
    notice("请先添加或更新正在编辑的片段，再载入草稿", true);
    return;
  }
  applyDraft(false);
};
bind("runDraft", async () => {
  draftInfo = await api(base() + "/draft", "POST");
  renderDraft();
  notice("已开始预标注，完成后可载入草稿");
  draftTimer = setTimeout(() => loadDraft(selectedName, false), 1500);
});
bind("save", async () => {
  if (editorDirty) throw Error("请先添加或更新正在编辑的片段，再保存全部标注");
  const missing = parts.filter(unfilled).length;
  if (missing) {
    focusUnfilled();
    throw Error(`还有 ${missing} 段未填写任务，已定位到第 ${editing + 1} 段`);
  }
  reviewBusy = true;
  updateControls();
  try {
    await api(
      base() + "/segments",
      "POST",
      parts.map(({ note, flags, confidence, ...p }) => p),
    );
    const t = currentTime;
    const data = await api(base() + "/review");
    installReview(data);
    seek(t);
    notice("标注已保存");
    // The list shows 已完成 · N 段 right away, not after the next reload.
    refresh().catch(() => {});
    // Translations of text that was saved in Chinese land on the saved segments.
    applyPendingTranslations();
  } finally {
    reviewBusy = false;
    updateControls();
  }
});
bind("autoSegment", async () => {
  if (!review) throw Error("请先选择一条已停止的录制");
  if (editorDirty) throw Error("请先添加或更新正在编辑的片段，再静止分段");
  reviewBusy = true;
  updateControls();
  let suggestions;
  try {
    suggestions = await api(base() + "/segments/auto");
  } finally {
    // Re-enable the form before focusing the task box below.
    reviewBusy = false;
    updateControls();
  }
  const previous = parts,
    wasDirty = dirty,
    wasGenerated = generated;
  installGenerated(suggestions);
  resetEditor();
  renderParts();
  focusUnfilled();
  notice(
    suggestions.length
      ? `已按双臂静止检测生成 ${suggestions.length} 个片段草稿，并打开第 1 段：输入任务后按回车依次填写，全部填完再保存。`
      : "没有检测到可用片段：录制中可能缺少连续有效的位姿，请手动添加。",
  );
  const undo = el("button", "撤销静止分段", "quiet");
  undo.type = "button";
  undo.onclick = () => {
    parts = previous;
    setDirty(wasDirty);
    generated = wasGenerated;
    resetEditor();
    renderParts();
    notice("已撤销静止分段");
  };
  $("message").append(undo);
});
bind("qc", async () => {
  if (dirty || editorDirty) throw Error("请先保存标注，再重新评估");
  reviewBusy = true;
  updateControls();
  try {
    const data = await api(base() + "/review");
    installReview(data);
    notice("质量报告已更新");
  } finally {
    reviewBusy = false;
    updateControls();
  }
});
// ---- 处理与导出: export image picker, selection helpers -------------------
let exportCatalog = null,
  exportChoice = new Map(), // view id -> { on, key }
  recomputeAllTimer = null,
  draftAllTimer = null;
async function loadExportCatalog() {
  exportCatalog = await api("/api/export/catalog");
  if (!exportChoice.size)
    for (const v of exportCatalog.views)
      exportChoice.set(v.id, { on: v.default, key: v.key });
  $("handCropM").value = $("handCropM").value || exportCatalog.hand_crop_m;
  $("exportFields").replaceChildren(
    ...exportCatalog.fields.map((f) => {
      const li = el("li");
      li.append(el("code", f.key), el("span", " " + f.label));
      return li;
    }),
  );
  renderExportViews();
  syncDatasetFrame();
}
function renderExportViews() {
  const wrap = $("exportViews");
  wrap.replaceChildren();
  if (!exportCatalog) return;
  let group = "";
  for (const v of exportCatalog.views) {
    if (v.group !== group) {
      group = v.group;
      wrap.append(el("h4", group));
    }
    const choice = exportChoice.get(v.id),
      row = el("div", undefined, "export-view-row" + (choice.on ? " on" : "")),
      check = document.createElement("input"),
      key = document.createElement("input");
    check.type = "checkbox";
    check.checked = choice.on;
    check.setAttribute("aria-label", "导出 " + v.label);
    check.onchange = () => {
      choice.on = check.checked;
      renderExportViews();
    };
    key.value = choice.key;
    key.disabled = !choice.on;
    key.setAttribute("aria-label", v.label + " 的视频名称");
    key.oninput = () => {
      choice.key = key.value.trim();
      updateExportSummary();
    };
    const info = el("div", undefined, "export-view-info");
    info.append(el("strong", v.label), el("small", v.description));
    row.append(check, info, key);
    wrap.append(row);
  }
  updateExportSummary();
}
function selectedViews() {
  return exportCatalog.views
    .filter((v) => exportChoice.get(v.id).on)
    .map((v) => ({ id: v.id, key: exportChoice.get(v.id).key }));
}
function updateExportSummary() {
  if (!exportCatalog) return;
  const views = selectedViews();
  $("exportViewsSummary").textContent = `· ${views.length} 路图像：${views.map((v) => v.key).join("、") || "未选择"}`;
}
// Appending to an existing dataset needs the same videos: adopt its set.
async function adoptDatasetViews(name) {
  if (!exportCatalog || name === "__new__") return;
  const detail = await api(`/api/datasets/${encodeURIComponent(name)}`);
  if (!detail.video_keys?.length) return;
  for (const choice of exportChoice.values()) choice.on = false;
  const missing = [];
  for (const key of detail.video_keys) {
    const id =
      detail.video_views?.[key]?.view ||
      (key === "head" ? "head_raw" : `rgb_raw:${key}`);
    const choice = exportChoice.get(id);
    if (choice) Object.assign(choice, { on: true, key });
    else missing.push(key);
  }
  renderExportViews();
  notice(
    `已按数据集 ${name} 套用导出图像：${detail.video_keys.join("、")}` +
      (missing.length ? `（无法识别：${missing.join("、")}）` : ""),
    missing.length > 0,
  );
}
function updateSelectionCount() {
  const unexported = stoppedRecords().filter((r) => !r.exported_to.length).length;
  $("selectionCount").textContent = `已勾选 ${exportSelection.size} 条 · 尚未导出 ${unexported} 条`;
}
$("selectUnexported").onclick = () => {
  exportSelection = new Set(
    stoppedRecords().filter((r) => !r.exported_to.length && r.annotated).map((r) => r.name),
  );
  renderQualitySessions();
  const skipped = stoppedRecords().filter((r) => !r.exported_to.length && !r.annotated).length;
  if (skipped) notice(`已勾选尚未导出且已标注的录制；另有 ${skipped} 条尚未标注，未勾选`);
};
$("selectAllSessions").onclick = () => {
  exportSelection = new Set(stoppedRecords().map((r) => r.name));
  renderQualitySessions();
};
$("clearSelection").onclick = () => {
  exportSelection.clear();
  renderQualitySessions();
};

// ---- 回放与标注: batch processing ----------------------------------------
async function pollRecomputeAll() {
  clearTimeout(recomputeAllTimer);
  let s;
  try {
    s = await api("/api/pose/recompute-all");
  } catch {
    return;
  }
  const job = s.job;
  $("recomputeAll").disabled = s.running;
  $("recomputeAllStatus").className = s.failed.length ? "muted error" : "muted";
  $("recomputeAllStatus").textContent = s.running
    ? `离线重算 ${s.done + 1} / ${s.total}：${s.current}` +
      (job ? (job.queued ? "（排队中）" : ` ${job.done} / ${job.total || "…"} 帧`) : "") +
      (status?.recording ? " · 录制中，已降速" : "")
    : s.total
      ? `离线重算完成 ${s.total - s.failed.length} / ${s.total} 条` +
        (s.skipped ? `，跳过 ${s.skipped} 条` : "") +
        (s.failed.length ? `；失败：${s.failed.map((f) => `${f.name}（${f.error}）`).join("；")}` : "")
      : "";
  if (s.running) recomputeAllTimer = setTimeout(pollRecomputeAll, 2000);
  else if (s.total) {
    await refresh().catch(() => {});
    if (selectedName && !dirty && !editorDirty) await reloadReview().catch(() => {});
  }
}
bind("recomputeAll", async () => {
  const s = await api("/api/pose/recompute-all", "POST", {
    only_missing: $("recomputeOnlyMissing").checked,
    fast: $("recomputeFast").checked,
    sessions: [...drawerSelection],
  });
  notice(
    s.total
      ? `开始依次离线重算 ${s.total} 条录制` + (s.skipped ? `（跳过 ${s.skipped} 条）` : "") +
          "；录制可照常进行，期间重算自动降速"
      : `没有需要离线重算的录制（跳过 ${s.skipped} 条）`,
  );
  pollRecomputeAll();
});
async function pollDraftAll() {
  clearTimeout(draftAllTimer);
  let s;
  try {
    s = await api("/api/drafts");
  } catch {
    return;
  }
  if (s.running) {
    const running = Object.entries(s.jobs).find(([, j]) => !j.queued);
    $("draftAllStatus").textContent =
      `预标注进行中，剩 ${s.running} 条` + (running ? `：${running[0]} ${running[1].done} / ${running[1].total || "…"} 段` : "");
    draftAllTimer = setTimeout(pollDraftAll, 3000);
  } else if ($("draftAllStatus").textContent) {
    $("draftAllStatus").textContent = "预标注全部完成，打开录制即可载入草稿核对";
    refresh().catch(() => {});
  }
}
bind("draftAll", async () => {
  const s = await api("/api/drafts/run-all", "POST", {
    only_missing: $("draftOnlyMissing").checked,
    sessions: [...drawerSelection],
  });
  $("draftAllStatus").textContent = s.queued.length ? `已排队 ${s.queued.length} 条` : "";
  notice(
    s.queued.length
      ? `已为 ${s.queued.length} 条录制排队预标注` + (s.skipped ? `（跳过 ${s.skipped} 条）` : "") + "，完成后打开录制即可载入草稿核对"
      : `没有需要预标注的录制（跳过 ${s.skipped} 条）`,
  );
  pollDraftAll();
});

// ---- 静止分段参数 ---------------------------------------------------------
async function loadSegParams(values) {
  const d = values || (await api("/api/segment-settings"));
  $("segParamFields").replaceChildren(
    ...d.fields.map((f) => {
      const label = el("label", undefined, "seg-param");
      const input = document.createElement("input");
      Object.assign(input, { type: "number", min: f.min, max: f.max, step: "any", value: f.value });
      input.dataset.key = f.key;
      label.title = `默认 ${f.default} ${f.unit}，范围 ${f.min}–${f.max}`;
      label.append(el("span", f.label), input, el("small", f.unit));
      return label;
    }),
  );
  const changed = d.fields.filter((f) => f.value !== f.default).length;
  $("segParamsSummary").textContent = changed ? `· 已修改 ${changed} 项` : "· 默认";
}
bind("saveSegParams", async () => {
  const values = {};
  for (const input of $("segParamFields").querySelectorAll("input"))
    values[input.dataset.key] = Number(input.value);
  await loadSegParams(await api("/api/segment-settings", "POST", values));
  notice("静止分段参数已保存，之后的“静止分段”和预标注都按新参数切分");
});
bind("resetSegParams", async () => {
  await loadSegParams(await api("/api/segment-settings", "POST", { reset: true }));
  notice("静止分段参数已恢复默认");
});
bind("batchExport", async () => {
  const target = $("datasetTarget").value;
  let name = target;
  if (target === "__new__") {
    name = $("newDatasetName").value.trim();
    if (!/^[A-Za-z0-9_-]+$/.test(name)) {
      $("exportResult").textContent =
        "数据集文件夹名只能包含字母、数字、下划线和短横线";
      return;
    }
  }
  const chosen = [...exportSelection];
  if (!chosen.length) return;
  exportBusy = true;
  updateBatchExport();
  const bar = exportProgressBar(chosen.length);
  let polling = true;
  (async () => {
    while (polling) {
      try {
        const p = await api("/api/export/progress");
        if (polling && p.running) bar.set(p);
      } catch {
        /* the export request itself reports failures */
      }
      await new Promise((r) => setTimeout(r, 400));
    }
  })();
  try {
    if (!exportCatalog) await loadExportCatalog();
    const views = selectedViews();
    if (!views.length) throw Error("请至少勾选一路导出图像");
    const r = await api(`/api/datasets/${encodeURIComponent(name)}/export`, "POST", {
      sessions: chosen,
      views,
      hand_crop_m: Number($("handCropM").value) || undefined,
      version: $("datasetVersion").value,
      frame: $("datasetFrame").value,
    });
    const interpolated = r.results.reduce((n, x) => n + (x.interpolated_frames || 0), 0);
    $("exportResult").replaceChildren(
      el("strong", "导出完成"),
      el(
        "p",
        `本次 ${r.results.reduce((n, x) => n + x.episodes_added, 0)} 个 episode` +
          (interpolated ? `（其中 ${interpolated} 帧无效，已插值）` : "") +
          ` · LeRobot ${r.detail.version} · 累计 ${r.detail.episode_count} 个 episode · ${r.detail.total_frames} 帧，来自 ${r.detail.sessions.length} 条录制`,
      ),
      el("p", r.detail.name),
    );
    exportSelection.clear();
    showExportDone(r, chosen.length, interpolated);
    await refresh();
    await refreshDatasets();
  } catch (e) {
    $("exportResult").textContent = e.message;
    throw e;
  } finally {
    polling = false;
    exportBusy = false;
    updateBatchExport();
  }
});
// The progress bar under 导出选中记录: sessions done plus the share of the
// current one's video frames rendered (/api/export/progress).
function exportProgressBar(total) {
  const wrap = el("div", undefined, "export-progress"),
    label = el("div", `正在导出 ${total} 条记录…`, "export-progress-label"),
    track = el("div", undefined, "progress"),
    fill = el("div", undefined, "progress-fill");
  track.setAttribute("role", "progressbar");
  track.setAttribute("aria-valuemin", "0");
  track.setAttribute("aria-valuemax", "100");
  track.append(fill);
  wrap.append(label, track);
  $("exportResult").replaceChildren(wrap);
  return {
    set(p) {
      const percent = Math.round((p.fraction || 0) * 100);
      fill.style.width = percent + "%";
      track.setAttribute("aria-valuenow", String(percent));
      label.textContent = `正在导出 ${p.index + 1} / ${p.total} · ${p.current} · ${percent}%`;
    },
  };
}
let exportDoneDataset = "";
function showExportDone(r, sessions, interpolated) {
  const episodes = r.results.reduce((n, x) => n + x.episodes_added, 0);
  exportDoneDataset = r.detail.name;
  const body = $("exportDoneBody");
  body.replaceChildren(
    el("p", `${sessions} 条录制已导出到数据集 ${r.detail.name}，本次新增 ${episodes} 个 episode` +
      (interpolated ? `（其中 ${interpolated} 帧无效，已插值）` : "") + "。"),
    el("p", `LeRobot ${r.detail.version} · 累计 ${r.detail.episode_count} 个 episode · ${r.detail.total_frames} 帧 · 来自 ${r.detail.sessions.length} 条录制`),
  );
  $("exportDoneDialog").showModal();
}
$("exportDoneOk").onclick = () => $("exportDoneDialog").close();
$("exportDoneView").onclick = () => {
  $("exportDoneDialog").close();
  location.hash = "#data";
  requestAnimationFrame(() => {
    if (exportDoneDataset) dataManager.showDataset(exportDoneDataset);
    document.querySelector(".raw-panel")?.scrollIntoView({ behavior: "smooth", block: "start" });
  });
};
document
  .querySelectorAll("[data-view]")
  .forEach((b) => (b.onclick = () => scene.view(b.dataset.view)));
$("zoomIn").onclick = () => scene.zoom(0.8);
$("zoomOut").onclick = () => scene.zoom(1.25);
$("trailMode").onchange = () => {
  trailMode = $("trailMode").checked;
  if (mode === "capture") scene.setData(recentRows(liveRows, TRAIL_SECONDS));
};
$("clearTrail").onclick = () => {
  liveRows = [];
  scene.setData([]);
};
async function toggleFullscreen(node) {
  try {
    if (document.fullscreenElement) await document.exitFullscreen();
    else await node.requestFullscreen();
  } catch {
    notice("浏览器暂不支持全屏查看", true);
  }
}
$("sceneFullscreen").onclick = () =>
  toggleFullscreen(document.querySelector(".scene-panel"));
document.addEventListener("fullscreenchange", () => {
  const sceneActive =
    document.fullscreenElement === document.querySelector(".scene-panel");
  $("sceneFullscreen").textContent = sceneActive ? "退出全屏" : "全屏";
  $("sceneFullscreen").setAttribute(
    "aria-label",
    sceneActive ? "退出三维轨迹全屏" : "全屏查看三维轨迹",
  );
  for (const card of $("videos").children) {
    const b = card.querySelector("[data-fullscreen]");
    const active = document.fullscreenElement === card;
    b.innerHTML = active ? "退出全屏" : FULLSCREEN_ICON;
    b.setAttribute(
      "aria-label",
      active ? "退出相机全屏" : "全屏查看" + title(card.dataset.stream),
    );
  }
});
window.addEventListener("hashchange", changeMode);
window.addEventListener("beforeunload", (e) => {
  if (dirty || editorDirty) {
    e.preventDefault();
    e.returnValue = "";
  }
});
// Del removes the picked segments (or the one open in the editor). Checked
// before the button guard below: a clicked segment leaves focus on its button.
function deletePickedParts() {
  const targets = selection.size ? selectedParts() : editing >= 0 ? [parts[editing]] : [];
  if (!targets.length) {
    notice("先点击要删除的片段（Ctrl / Shift 点击可多选），再按 Del", true);
    return;
  }
  const previous = parts.map((p) => ({ ...p })),
    numbers = targets.map((p) => parts.indexOf(p) + 1);
  parts = parts.filter((p) => !targets.includes(p));
  selection = new Set();
  anchor = null;
  setDirty(true);
  resetEditor();
  renderParts();
  notice(`已删除第 ${numbers.join("、")} 段，保存后生效。`);
  offerUndo("撤销删除", previous);
}
// Text entry, where Space and letters belong to the field.
function typing(target) {
  if (target.isContentEditable || target.tagName === "TEXTAREA") return true;
  return (
    target.tagName === "INPUT" &&
    !["range", "checkbox", "radio", "button", "submit", "file", "color"].includes(target.type)
  );
}
// A focused button activates on Space keyup; swallow that so the keydown
// handler's play / pause is not followed by a stray click.
document.addEventListener("keyup", (e) => {
  if (e.code === "Space" && (mode === "review" || (mode === "data" && lerobot.loaded)) && !typing(e.target))
    e.preventDefault();
});
// 处理与导出: Space / ← → drive the LeRobot player once an episode is loaded.
document.addEventListener("keydown", (e) => {
  if (mode !== "data" || !lerobot.loaded || typing(e.target) || e.target.tagName === "SELECT") return;
  if (e.target.id === "qualityResizer") return; // arrows resize the quality column there
  if ($("deleteDialog").open || $("lrBrowser").open || e.ctrlKey || e.metaKey || e.altKey) return;
  if (e.code === "Space") {
    e.preventDefault();
    if (e.repeat) return;
    if (e.target !== document.body) e.target.blur?.();
    lerobot.toggle();
  } else if (e.key === "ArrowLeft" || e.key === "ArrowRight") {
    if (e.target.type === "range") return; // the slider steps by itself
    e.preventDefault();
    lerobot.step(e.key === "ArrowLeft" ? -1 : 1);
  }
});
document.addEventListener("keydown", (e) => {
  if (
    e.key === "Delete" &&
    mode === "review" &&
    review &&
    !reviewBusy &&
    !["INPUT", "TEXTAREA", "SELECT"].includes(e.target.tagName) &&
    !e.target.isContentEditable &&
    !$("discardDialog").open &&
    labelMode() === "segments"
  ) {
    e.preventDefault();
    deletePickedParts();
    return;
  }
  if (mode !== "review" || !review || $("discardDialog").open || labelMode() === "quick") return;
  // Space plays / pauses even when a button, select or slider has focus (after
  // a click it usually does): there Space would otherwise press that control
  // instead. Only text fields keep Space for typing.
  if (e.code === "Space" && !typing(e.target)) {
    e.preventDefault();
    if (e.repeat) return;
    if (e.target !== document.body) e.target.blur?.();
    $("play").click();
    return;
  }
  // Shortcuts work over buttons and the timeline slider too, but not while
  // typing, inside a dropdown, or for Enter on a button (that presses it).
  if (
    typing(e.target) ||
    e.target.tagName === "SELECT" ||
    (e.key === "Enter" && e.target.tagName === "BUTTON")
  )
    return;
  const plain = !e.ctrlKey && !e.metaKey && !e.altKey;
  if (e.key.toLowerCase() === "m" && plain) {
    e.preventDefault();
    mergeNeighbour(!e.shiftKey);
  } else if (e.key === "Enter" && plain) {
    e.preventDefault();
    confirmAndNext();
  } else if (/^[1-9]$/.test(e.key) && plain) {
    e.preventDefault();
    pickByNumber(Number(e.key));
  } else if ((e.key === "[" || e.key === "]") && plain) {
    e.preventDefault();
    edgeToPlayhead(e.key === "[");
  } else if (e.key.toLowerCase() === "b" && plain) {
    e.preventDefault();
    nearestBoundaryToPlayhead(e.shiftKey);
  } else if (e.key === "ArrowLeft") {
    e.preventDefault();
    $("prevFrame").click();
  } else if (e.key === "ArrowRight") {
    e.preventDefault();
    $("nextFrame").click();
  } else if (e.key.toLowerCase() === "i") $("markStart").click();
  else if (e.key.toLowerCase() === "o") $("markEnd").click();
});
// Review keys in 快速子任务 (子任务标注). They work right after dragging the timeline (its
// slider keeps the focus) or clicking a button, but not while typing a name.
document.addEventListener("keydown", (e) => {
  const target = e.target;
  if (
    mode !== "review" ||
    !review ||
    labelMode() !== "quick" ||
    $("discardDialog").open ||
    target.isContentEditable ||
    (["INPUT", "TEXTAREA", "SELECT"].includes(target.tagName) && target.id !== "time")
  )
    return;
  const key = e.key;
  if ((e.ctrlKey || e.metaKey) && !e.altKey && !e.shiftKey && key.toLowerCase() === "z") {
    e.preventDefault();
    if (!e.repeat) undoLabel();
    return;
  }
  if (e.ctrlKey || e.metaKey || e.altKey) return;
  if (e.code === "Space") {
    if (!e.repeat) startChain();
  } else if (/^[1-9]$/.test(key)) {
    if (!e.repeat) labelSpan(Number(key));
  } else if (key === "Backspace") {
    if (!e.repeat) undoLabel();
  } else if (key === "p" || key === "P") {
    if (!e.repeat) $("play").click();
  } else if (key === "ArrowLeft") $("prevFrame").click();
  else if (key === "ArrowRight") $("nextFrame").click();
  else return;
  e.preventDefault();
  // A focused button would also take the space or arrow as its own click.
  if (target.tagName === "BUTTON") target.blur();
});
// Space on a focused button clicks it when the key comes back up.
document.addEventListener("keyup", (e) => {
  if (mode === "review" && review && e.code === "Space" && e.target.tagName === "BUTTON") e.preventDefault();
});
armCards();
changeMode();
pollStatus();
pollLive();
renderReplay();
requestAnimationFrame(tick);
api("/api/action-table")
  .then((table) => {
    actionTable = table;
    renderActionTable();
  })
  .catch((e) => notice("动作表加载失败：" + e.message, true));
api("/api/subtask-table")
  .then((table) => {
    subtaskTable = table;
    renderSubtaskTable();
  })
  .catch((e) => tableState("子任务表加载失败：" + e.message, true));
refresh()
  .then(() => {
    const session = new URL(location).searchParams.get("session");
    if (
      session &&
      records.some((r) => r.name === session && r.status === "stopped")
    ) {
      $("sessions").value = session;
      return selectSession(session);
    }
  })
  .catch((e) => notice(e.message, true));
loadSegParams().catch(() => {});
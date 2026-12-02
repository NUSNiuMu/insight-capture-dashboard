// LeRobot dataset playback on the 数据管理 page: pick a dataset folder (or
// a path on the server, or one found in an added folder), pick an episode, and play its camera videos, the
// two-arm trajectory and the state curves on one clock — laid out like
// 回放与标注. Read-only: nothing here writes to the dataset.
import { Trajectory, poseFromState } from "./trajectory.js";

const $ = (id) => document.getElementById(id);
function el(tag, text, cls) {
  const node = document.createElement(tag);
  if (text !== undefined) node.textContent = text;
  if (cls) node.className = cls;
  return node;
}
async function api(url, method = "GET", body) {
  const response = await fetch(url, {
    method,
    headers: body === undefined ? {} : { "Content-Type": "application/json" },
    body: body === undefined ? undefined : JSON.stringify(body),
  });
  const reply = await response.json().catch(() => ({}));
  if (!response.ok) throw Error(reply.error || `HTTP ${response.status}`);
  return reply;
}
function clock(t) {
  const n = Math.max(0, t || 0);
  return `${String(Math.floor(n / 60)).padStart(2, "0")}:${(n % 60).toFixed(2).padStart(5, "0")}`;
}
const CAMERA_NAMES = {
  head: "头部相机",
  rgb_left_up: "左腕 · 上",
  rgb_left_down: "左腕 · 下",
  rgb_right_up: "右腕 · 上",
  rgb_right_down: "右腕 · 下",
};
// Curves drawn for the 20-dim two-arm state; other datasets get their first dims.
const ARM_CURVES = [
  { index: 9, label: "左夹爪开合", color: "#83abff" },
  { index: 19, label: "右夹爪开合", color: "#ffb77d" },
  { index: 2, label: "左 z", color: "#69cde4", dash: [4, 3] },
  { index: 12, label: "右 z", color: "#f3c46b", dash: [4, 3] },
];
const PALETTE = ["#83abff", "#ffb77d", "#7cd8b2", "#ff9b9b", "#f3c46b", "#69cde4"];
// A playing video further than this from the page clock is moved to it.
const DRIFT_S = 0.15;
// A camera without data for this long holds the clock (shorter dips are normal).
const STALL_MS = 350;

export class LerobotPlayer {
  constructor(notice) {
    this.notice = notice;
    this.dataset = null; // summary from /api/lerobot
    this.source = ""; // the path= query value
    this.episode = null; // /api/lerobot/episode reply
    this.frame = 0;
    this.playing = false;
    this.token = 0;
    this.scene = null;
    $("lrDataset").onchange = () => {
      $("lrPath").hidden = $("lrDataset").value !== "__path__";
      if (!$("lrPath").hidden) $("lrPath").focus({ preventScroll: true });
    };
    $("lrPath").addEventListener("keydown", (e) => {
      if (e.key === "Enter") this.openSelected();
    });
    $("lrOpen").onclick = () => this.openSelected();
    this.localList = []; // datasets under lerobot_datasets (/api/datasets)
    this.folders = []; // added folders and the datasets found in them (/api/lerobot/folders)
    this.picker = new FolderPicker();
    $("lrBrowse").onclick = () => {
      const typed = $("lrDataset").value === "__path__" ? $("lrPath").value.trim() : "";
      this.picker.show(typed || this.dataset?.path || "", "dataset", (path) => {
        if (![...$("lrDataset").options].some((o) => o.value === path)) {
          $("lrDataset").value = "__path__";
          $("lrPath").hidden = false;
          $("lrPath").value = path;
        }
        this.open(path);
      });
    };
    $("lrAddFolder").onclick = () => this.pickFolder();
    this.session = ""; // the recording played ("" = every episode)
    $("lrSession").onchange = () => this.playSession($("lrSession").value, this.playing);
    $("lrEpisodeNo").onchange = () => {
      const e = this.filtered()[Number($("lrEpisodeNo").value) - 1];
      if (e) this.load(e.index, this.playing);
      else this.renderPicker();
    };
    // 播完接着放下一个: on unless the viewer turned it off (remembered).
    try {
      $("lrAutoNext").checked = localStorage.getItem("lerobot.autoNext") !== "0";
    } catch {
      $("lrAutoNext").checked = true;
    }
    $("lrAutoNext").onchange = () => {
      try {
        localStorage.setItem("lerobot.autoNext", $("lrAutoNext").checked ? "1" : "0");
      } catch {}
      if ($("lrAutoNext").checked) this.prepareNext();
    };
    $("lrPlay").onclick = () => this.toggle();
    $("lrPrev").onclick = () => this.step(-1);
    $("lrNext").onclick = () => this.step(1);
    $("lrPrevEpisode").onclick = () => this.neighbour(-1);
    $("lrNextEpisode").onclick = () => this.neighbour(1);
    $("lrSpeed").onchange = () => {
      for (const v of this.videos()) v.playbackRate = this.speed();
    };
    $("lrSeek").oninput = () => {
      const frame = Number($("lrSeek").value); // pause() moves the slider back
      this.pause();
      this.seek(frame);
    };
    new ResizeObserver(() => this.drawChart()).observe($("lrChart"));
  }
  get loaded() {
    return !!this.episode;
  }
  speed() {
    return Number($("lrSpeed").value) || 1;
  }
  videos() {
    return [...$("lrVideos").querySelectorAll("video")];
  }
  // Folders the page already lists under 数据集文件夹管理.
  setDatasets(list) {
    this.localList = list;
    this.renderSelect();
  }
  // Added folders: each is scanned on the server for LeRobot datasets, which
  // then appear in the 数据集 list under the folder's name.
  async loadFolders() {
    this.folders = await api("/api/lerobot/folders");
    this.renderFolders();
    this.renderSelect();
  }
  pickFolder() {
    this.picker.show(this.folders.at(-1)?.path || "", "folder", (path) => this.addFolder(path));
  }
  async addFolder(path) {
    const before = new Set(this.folders.map((f) => f.path));
    this.folders = await api("/api/lerobot/folders", "POST", { path });
    this.renderFolders();
    this.renderSelect();
    const added = this.folders.find((f) => !before.has(f.path)) || this.folders.find((f) => f.path === path);
    if (!added) return;
    if (added.error) this.notice(`${added.path}：${added.error}`, true);
    else if (!added.datasets.length) this.notice(`${added.path} 里没有找到 LeRobot 数据集（向下找了 4 层）`, true);
    else this.notice(`${added.path}：识别到 ${added.datasets.length} 个 LeRobot 数据集，已列进“数据集”下拉框`);
  }
  async removeFolder(path) {
    this.folders = await api("/api/lerobot/folders", "DELETE", { path });
    this.renderFolders();
    this.renderSelect();
  }
  renderFolders() {
    this.onFolders?.(this.folders);
    const wrap = $("lrFolders");
    wrap.replaceChildren();
    if (!this.folders.length) wrap.append(el("span", "（未添加，只列出本机导出的数据集）", "muted"));
    for (const f of this.folders) {
      const chip = el("span", undefined, "lr-folder-chip" + (f.error ? " error" : ""));
      chip.title = f.error || f.datasets.map((d) => d.name).join("\n") || "没有找到数据集";
      chip.append(
        el("span", f.path, "lr-folder-path"),
        el("small", f.error ? "读取失败" : `${f.datasets.length} 个数据集`),
      );
      const remove = el("button", "×", "quiet");
      remove.type = "button";
      remove.title = "不再列出这个文件夹（不删除任何文件）";
      remove.setAttribute("aria-label", "移除文件夹 " + f.path);
      remove.onclick = () => this.removeFolder(f.path).catch((e) => this.notice(e.message, true));
      chip.append(remove);
      wrap.append(chip);
    }
  }
  renderSelect() {
    const select = $("lrDataset"),
      // "Other path" stays picked only once something was typed into it.
      previous = select.value === "__path__" && !$("lrPath").value.trim() ? "" : select.value;
    select.replaceChildren();
    const local = this.folders.length ? document.createElement("optgroup") : select;
    if (this.folders.length) local.label = "本机导出";
    for (const d of this.localList) local.append(new Option(`${d.name}（${d.episode_count} 段）`, d.name));
    if (local !== select && local.children.length) select.append(local);
    for (const f of this.folders) {
      if (!f.datasets.length) continue;
      const group = document.createElement("optgroup");
      group.label = f.path;
      for (const d of f.datasets)
        group.append(
          new Option(`${d.name}（${d.version}${d.episodes != null ? ` · ${d.episodes} 段` : ""}）`, d.path),
        );
      select.append(group);
    }
    select.add(new Option("其他路径…", "__path__"));
    select.value = [...select.options].some((o) => o.value === previous)
      ? previous
      : select.options[0].value;
    $("lrPath").hidden = select.value !== "__path__";
  }
  openSelected() {
    const value =
      $("lrDataset").value === "__path__" ? $("lrPath").value.trim() : $("lrDataset").value;
    return this.open(value);
  }
  async open(source) {
    if (!source) {
      this.notice("请先选择数据集或填写路径", true);
      return;
    }
    if ([...$("lrDataset").options].some((o) => o.value === source)) $("lrDataset").value = source;
    $("lrPath").hidden = $("lrDataset").value !== "__path__";
    const token = ++this.token;
    $("lrSummary").textContent = "读取中…";
    let dataset;
    try {
      dataset = await api("/api/lerobot?path=" + encodeURIComponent(source));
    } catch (e) {
      $("lrSummary").textContent = "读取失败：" + e.message;
      return;
    }
    if (token !== this.token) return;
    this.pause();
    this.dataset = dataset;
    this.source = source;
    this.episode = null;
    $("lrSummary").textContent =
      `${dataset.name} · LeRobot ${dataset.version} · ${dataset.total_episodes} 个 episode · ` +
      `${dataset.total_frames} 帧 · ${dataset.fps} fps · ${dataset.video_keys.length} 路视频`;
    $("lrBody").hidden = false;
    if (!this.scene) this.scene = new Trajectory($("lrScene"), $("lrSceneEmpty"));
    this.scene.setVisible(true);
    // Recording by recording when the dataset says where episodes came from.
    this.session = this.sessions()[0]?.name || "";
    this.renderPicker(true);
    const first = this.filtered()[0];
    if (first) await this.load(first.index);
    $("lerobotPanel").scrollIntoView({ behavior: "smooth", block: "start" });
  }
  episodeLabel(e) {
    return [e.subtask, ...(e.tasks || [])].filter(Boolean)[0] || "（无任务文本）";
  }
  // Source recordings in the order they first appear, with their episodes.
  sessions() {
    const seen = new Map();
    for (const e of this.dataset?.episodes || []) {
      if (!e.source_session) continue;
      if (!seen.has(e.source_session)) seen.set(e.source_session, { name: e.source_session, count: 0 });
      seen.get(e.source_session).count++;
    }
    return [...seen.values()];
  }
  filtered() {
    const list = this.dataset?.episodes || [];
    return this.session ? list.filter((e) => e.source_session === this.session) : list;
  }
  // 录制 / episode pickers above the player (they replace the long episode
  // sidebar).
  renderPicker(rebuild = false) {
    $("lrPick").hidden = !this.dataset;
    if (!this.dataset) return;
    const select = $("lrSession");
    if (rebuild) {
      select.replaceChildren(new Option(`全部 episode（${this.dataset.episodes.length}）`, ""));
      for (const s of this.sessions()) select.add(new Option(`${s.name}（${s.count} 个 episode）`, s.name));
      select.disabled = select.options.length < 2;
    }
    select.value = this.session;
    const list = this.filtered(),
      at = list.findIndex((e) => e.index === this.episode?.index);
    $("lrEpisodeNo").max = list.length;
    $("lrEpisodeNo").value = at >= 0 ? at + 1 : "";
    $("lrEpisodeTotal").textContent = `/ ${list.length}` + (this.episode ? ` · #${this.episode.index}` : "");
  }
  async playSession(session, play = true) {
    this.session = session || "";
    this.renderPicker();
    const first = this.filtered()[0];
    if (first) await this.load(first.index, play);
  }
  // The episodes of the playing episode's source recording, laid out at
  // their place in that recording (or one after another when the dataset
  // does not say where they were cut from).
  sessionEpisodes() {
    if (!this.dataset) return null;
    const session = this.meta?.source_session;
    const fps = this.dataset.fps || 30;
    if (!session) {
      // No source recording: the episodes around this one, one after another.
      const list = this.filtered(),
        at = Math.max(0, list.findIndex((e) => e.index === this.episode?.index)),
        from = Math.max(0, Math.min(at - 30, list.length - 61));
      const window = list.slice(from, from + 61);
      if (!window.length) return null;
      let clockAt = 0;
      const spans = window.map((e) => {
        const start = clockAt;
        clockAt += e.length / fps;
        return { e, start, end: clockAt };
      });
      return { session: "", window: [from + 1, from + window.length, list.length], spans, from: 0, to: clockAt };
    }
    const eps = this.dataset.episodes.filter((e) => e.source_session === session);
    const timed = eps.every((e) => e.source_start_s != null && e.source_end_s != null);
    let t = 0;
    const spans = eps
      .map((e) => {
        const start = timed ? e.source_start_s : t;
        const end = timed ? e.source_end_s : t + e.length / fps;
        t = end;
        return { e, start, end };
      })
      .sort((x, y) => x.start - y.start);
    return { session, spans, from: Math.min(...spans.map((s) => s.start)), to: Math.max(...spans.map((s) => s.end)) };
  }
  renderSessionBar() {
    const info = this.sessionEpisodes(),
      bar = $("lrSessionBar");
    bar.hidden = !info || info.spans.length < 1;
    this.sessionInfo = info;
    if (bar.hidden) return;
    const track = $("lrSessionTrack");
    track.replaceChildren();
    const width = Math.max(1e-6, info.to - info.from);
    const colours = new Map();
    for (const { e, start, end } of info.spans) {
      const label = this.episodeLabel(e);
      if (!colours.has(label)) colours.set(label, PALETTE[colours.size % PALETTE.length]);
      const b = el("button", label);
      b.type = "button";
      b.style.left = `${((start - info.from) / width) * 100}%`;
      b.style.width = `${((end - start) / width) * 100}%`;
      b.style.setProperty("--span", colours.get(label));
      b.title = `#${e.index} · ${label} · ${clock(start)} – ${clock(end)}`;
      b.classList.toggle("current", e.index === this.episode?.index);
      b.onclick = () => this.load(e.index, this.playing);
      track.append(b);
    }
    this.sessionCursor = el("div", undefined, "lr-session-cursor");
    track.append(this.sessionCursor);
    $("lrSessionName").textContent = info.session
      ? `录制 ${info.session} · ${info.spans.length} 个 episode`
      : `第 ${info.window[0]}–${info.window[1]} 个 episode（共 ${info.window[2]}）`;
    this.moveSessionCursor();
  }
  moveSessionCursor() {
    const info = this.sessionInfo;
    if (!info || !this.sessionCursor || !this.episode) return;
    const span = info.spans.find((s) => s.e.index === this.episode.index);
    if (!span) return;
    const t = span.start + this.frame / this.episode.fps;
    this.sessionCursor.style.left = `calc(${((t - info.from) / Math.max(1e-6, info.to - info.from)) * 100}% - 1px)`;
    $("lrSessionTime").textContent = `${clock(t - info.from)} / ${clock(info.to - info.from)}`;
  }
  neighbour(delta) {
    const list = this.filtered();
    const at = list.findIndex((e) => e.index === this.episode?.index);
    const next = list[at + delta];
    if (next) return this.load(next.index, delta > 0 && this.playing);
  }
  async load(index, play = false) {
    const token = ++this.token;
    this.pause();
    let episode;
    try {
      episode = await api(
        `/api/lerobot/episode?path=${encodeURIComponent(this.source)}&index=${index}`,
      );
    } catch (e) {
      this.notice(`读取 episode ${index} 失败：${e.message}`, true);
      return;
    }
    if (token !== this.token) return;
    this.episode = episode;
    this.meta = this.dataset.episodes.find((e) => e.index === index) || {};
    this.frame = 0;
    $("lrSeek").max = Math.max(0, episode.length - 1);
    this.buildVideos();
    this.buildTrajectory();
    this.renderPicker();
    this.renderInfo();
    this.renderSessionBar();
    this.seek(0);
    if (play) this.play();
    this.prepareNext();
  }
  // With 播完接着放下一个 on, have the server make the next episode's
  // previews while this one plays, so the switch does not wait for them.
  async prepareNext() {
    if (!$("lrAutoNext").checked || !this.episode) return;
    const list = this.filtered(),
      next = list[list.findIndex((e) => e.index === this.episode.index) + 1];
    if (!next) return;
    const source = this.source,
      token = this.token;
    try {
      const episode = await api(`/api/lerobot/episode?path=${encodeURIComponent(source)}&index=${next.index}`);
      for (const info of Object.values(episode.videos)) {
        if (!info.preview || token !== this.token) continue;
        await fetch(
          `/api/lerobot/preview?path=${encodeURIComponent(source)}&file=${encodeURIComponent(info.file)}` +
            `&from=${info.from}&to=${info.to}&fps=${episode.fps}&prepare=1`,
        );
      }
    } catch {
      /* Only a head start: the next episode still makes its own previews. */
    }
  }
  buildVideos() {
    const wrap = $("lrVideos");
    // Really let go of the old players: without load() each keeps its HTTP
    // connection, and after a few episode switches the browser's six
    // connections per server are all held, so new videos never start.
    for (const v of this.videos()) {
      v.pause();
      v.removeAttribute("src");
      v.load();
    }
    clearTimeout(this.videoWatch);
    wrap.replaceChildren();
    // Head-camera views (head_view, subtask_end_head_view…) lead, side by side
    // in one row; a single head view takes the whole row. Wrist views follow.
    // The head camera itself comes first, then head_view, subtask_end_head….
    const isHead = ([key]) => /head/i.test(key.replace(/^observation\.images\./, ""));
    const plainHead = ([key]) => /^head$/i.test(key.replace(/^observation\.images\./, ""));
    const all = Object.entries(this.episode.videos),
      headViews = all.filter(isHead).sort((a, b) => plainHead(b) - plainHead(a)),
      entries = [...headViews, ...all.filter((e) => !isHead(e))],
      heads = headViews.length;
    wrap.classList.toggle("single", entries.length === 1);
    wrap.classList.toggle("pair", entries.length === 2);
    wrap.classList.toggle("lead", heads === 1 && entries.length > 2);
    this.framed = [];
    const cards = [];
    const playable = new Set(this.dataset.browser_codecs || []);
    for (const [key, info] of entries) {
      const name = key.replace(/^observation\.images\./, "");
      const card = el("div", undefined, "video-card");
      const box = el("div", undefined, "image-wrap");
      const label = el("div", undefined, "video-label");
      const rate = el("span", name, "video-rate");
      label.append(el("strong", CAMERA_NAMES[name] || name), rate);
      const codec = String(this.dataset.codecs?.[key] || "").toLowerCase();
      // A codec <video> cannot play (MPEG-4 Part 2 in many v2.x datasets) is
      // decoded on the server and shown frame by frame instead.
      const toFrames = () => {
        box.replaceChildren();
        const img = el("img");
        img.alt = name;
        box.append(img);
        rate.textContent = `${name} · ${codec || "未知编码"} · 逐帧解码`;
        const item = { img, info, loading: false, want: -1, shown: -1 };
        this.framed.push(item);
        this.requestFrame(item, this.frame);
      };
      if (codec && !playable.has(codec)) toFrames();
      else {
        const video = el("video");
        video.muted = true;
        video.playsInline = true;
        video.disablePictureInPicture = true; // its overlay button sat on the picture
        // Metadata only: the files are hundreds of MB (many episodes each);
        // the frames shown are fetched by range when the player seeks there.
        video.preload = "metadata";
        const file = `path=${encodeURIComponent(this.source)}&file=${encodeURIComponent(info.file)}`;
        // The original file: the episode sits at [from, to] in it.
        const original = () => {
          video.dataset.from = info.from;
          video.dataset.to = info.to;
          video.src = `/api/lerobot/video?${file}`;
          rate.textContent = name;
        };
        if (info.preview) {
          // Large video (1080p heads, raw wrist views): the server cuts this
          // episode out and re-encodes it small, starting at 0. The original
          // is too much for Wi-Fi with several cameras playing at once.
          video.dataset.from = 0;
          video.dataset.to = info.to - info.from;
          video.dataset.preview = "1";
          video.src =
            `/api/lerobot/preview?${file}&from=${info.from}&to=${info.to}&fps=${this.episode.fps}`;
          rate.textContent = `${name} · 预览画质`;
        } else original();
        video.addEventListener("loadedmetadata", () => this.place(video, this.frame), { once: true });
        video.onerror = () => {
          video.removeAttribute("src");
          video.load();
          // No preview (no ffmpeg, odd file): the original, then server frames.
          if (video.dataset.preview) {
            delete video.dataset.preview;
            original();
            video.addEventListener("loadedmetadata", () => this.place(video, this.frame), { once: true });
            return;
          }
          toFrames();
        };
        box.append(video);
        cards.push({ video, toFrames });
      }
      card.append(box, label);
      wrap.append(card);
    }
    if (!entries.length) wrap.append(el("div", "这个 episode 没有视频文件", "empty-state"));
    // A player still without a picture after 5 s (stalled download, slow
    // network) switches to frames decoded on the server instead of staying
    // black; 20 s when a preview is being made first.
    const episode = this.episode;
    const wait = cards.some(({ video }) => video.dataset.preview) ? 20000 : 5000;
    this.videoWatch = setTimeout(() => {
      if (this.episode !== episode) return;
      for (const { video, toFrames } of cards)
        if (video.isConnected && video.readyState < 2) {
          video.pause();
          video.removeAttribute("src");
          video.load();
          toFrames();
        }
    }, wait);
  }
  // One request in flight per frame-by-frame camera; when it lands, ask for
  // the frame the clock has reached by then (frames in between are skipped).
  requestFrame(item, i) {
    item.want = i;
    if (item.loading || item.shown === i) return;
    item.loading = true;
    const target = i,
      t = item.info.from + target / this.episode.fps;
    const done = () => {
      item.loading = false;
      item.shown = target;
      if (item.want !== target && this.framed?.includes(item)) this.requestFrame(item, item.want);
    };
    item.img.onload = done;
    item.img.onerror = done;
    item.img.src =
      `/api/lerobot/frame?path=${encodeURIComponent(this.source)}` +
      `&file=${encodeURIComponent(item.info.file)}&t=${t.toFixed(4)}`;
  }
  // The 20-dim two-arm state of this system's exports (left 0–9, right 10–19).
  armState() {
    const names = this.dataset.names?.["observation.state"];
    return Array.isArray(names) && names.length === 20 && String(names[0]).startsWith("left");
  }
  buildTrajectory() {
    const rows = this.episode.rows;
    this.trajectory = this.armState()
      ? rows.map((r) => ({
          t: r.t,
          arms: {
            left: poseFromState(r["observation.state"], 0, r.valid),
            right: poseFromState(r["observation.state"], 10, r.valid),
          },
        }))
      : [];
    // No two-arm trajectory to draw: give the videos the whole width.
    document.querySelector(".lr-stage").classList.toggle("no-scene", !this.trajectory.length);
    this.scene.setVisible(this.trajectory.length > 0);
    this.scene.setCameraView(null);
    this.scene.setData(this.trajectory, true);
    this.scene.view("free");
    const names = (this.dataset.names?.["observation.state"] || []).map(String);
    // Other layouts: grippers and heights tell the most at a glance.
    let picked = names
      .map((label, index) => ({ label, index }))
      .filter(({ label }) => /gripper/i.test(label) || /(^|[._])z$/i.test(label))
      .slice(0, 4);
    if (!picked.length) picked = names.slice(0, 6).map((label, index) => ({ label, index }));
    this.curves = this.armState()
      ? ARM_CURVES
      : picked.map((c, k) => ({ ...c, color: PALETTE[k % PALETTE.length] }));
    if (!this.curves.length && rows[0]?.["observation.state"])
      this.curves = rows[0]["observation.state"]
        .slice(0, 6)
        .map((_, i) => ({ index: i, label: `state[${i}]`, color: PALETTE[i % PALETTE.length] }));
    $("lrLegend").replaceChildren(
      ...this.curves.map((c) => {
        const item = el("span", c.label);
        item.style.setProperty("--swatch", c.color);
        return item;
      }),
    );
    this.drawChart();
  }
  renderInfo() {
    const e = this.meta,
      fps = this.episode.fps;
    const lines = [
      ["episode", `#${this.episode.index} · ${this.episode.length} 帧 · ${(this.episode.length / fps).toFixed(2)} s`],
      ["任务", (e.tasks || []).join(" / ") || "—"],
    ];
    if (e.subtask) lines.push(["子任务", e.subtask + (e.subtask_id ? `（${e.subtask_id}）` : "")]);
    if (e.participating_hands) lines.push(["参与手臂", { left: "左手", right: "右手", both: "双手" }[e.participating_hands] || e.participating_hands]);
    if (e.source_session)
      lines.push([
        "来源录制",
        e.source_session +
          (e.source_start_s != null ? ` · ${clock(e.source_start_s)} – ${clock(e.source_end_s)}` : ""),
      ]);
    const box = $("lrEpisodeInfo");
    box.replaceChildren();
    for (const [k, v] of lines) box.append(el("span", k, "muted"), el("span", v));
  }
  // Frame `i` of the episode in each video's own file time.
  place(video, i) {
    const t = Number(video.dataset.from) + i / this.episode.fps;
    if (Math.abs(video.currentTime - t) > 1e-3) video.currentTime = t + 1e-4;
  }
  seek(i) {
    if (!this.episode) return;
    this.frame = Math.max(0, Math.min(this.episode.length - 1, Math.round(i)));
    for (const v of this.videos()) if (v.readyState >= 1) this.place(v, this.frame);
    this.renderFrame();
  }
  step(delta) {
    this.pause();
    this.seek(this.frame + delta);
  }
  renderFrame() {
    const ep = this.episode,
      row = ep.rows[this.frame];
    $("lrSeek").value = this.frame;
    for (const item of this.framed || []) this.requestFrame(item, this.frame);
    $("lrTime").textContent =
      `${clock(this.frame / ep.fps)} / ${clock((ep.length - 1) / ep.fps)} · 第 ${this.frame + 1} / ${ep.length} 帧` +
      (this.waiting ? " · 视频缓冲中…" : "");
    this.scene?.cursor(this.trajectory?.[this.frame] || null);
    this.renderState(row);
    this.renderArms(row);
    this.moveSessionCursor();
    this.drawChart();
  }
  // 左手 / 右手 TCP cards as on 实时采集, for the two-arm state layout.
  renderArms(row) {
    const box = $("lrArms");
    if (!this.armState() || !row?.["observation.state"]) {
      box.replaceChildren();
      $("lrStateBox").open = true; // other layouts: the value table is all there is
      return;
    }
    const state = row["observation.state"],
      action = row.action,
      fmt = (v) => (v == null ? "—" : Number(v).toFixed(3));
    const cards = [];
    for (const [side, o, name] of [
      ["left", 0, "左手"],
      ["right", 10, "右手"],
    ]) {
      const card = el("section", undefined, "arm-card " + side),
        heading = el("div", undefined, "arm-title"),
        status = el("div", undefined, "arm-status-group");
      status.append(el("span", row.valid ? "有效帧" : "此帧标为无效", "status" + (row.valid ? " valid" : "")));
      heading.append(el("strong", name + " TCP"), status);
      const values = el("div", undefined, "arm-values"),
        coords = el("div", undefined, "coordinates");
      ["X", "Y", "Z"].forEach((axis, i) => {
        const c = el("div");
        c.append(el("span", axis + " / m"), el("strong", fmt(state[o + i])));
        coords.append(c);
      });
      const width = state[o + 9];
      const grip = el("div", undefined, "gripper-value");
      grip.append(el("span", "开合度 / mm"), el("strong", width == null ? "—" : (width * 1000).toFixed(1)));
      const meter = el("div", undefined, "gripper-meter"),
        fill = el("i");
      fill.style.width = width == null ? "0" : `${Math.min(100, Math.max(0, width * 1000))}%`;
      meter.append(fill);
      grip.append(meter);
      values.append(coords, grip);
      const target = action ? `动作（下一帧目标）${action.slice(o, o + 3).map(fmt).join(", ")} · 夹爪 ${fmt(action[o + 9])}` : "";
      card.append(heading, values, el("p", target, "arm-detail"));
      cards.push(card);
    }
    box.replaceChildren(...cards);
  }
  renderState(row) {
    const table = $("lrState");
    table.replaceChildren();
    if (!row) return;
    const state = row["observation.state"],
      action = row.action;
    if (!state) return;
    const header = el("tr");
    header.append(el("th", ""), el("th", "状态"), el("th", "动作（下一帧目标）"));
    table.append(header);
    const fmt = (v) => (v == null ? "—" : Number(v).toFixed(3));
    if (this.armState()) {
      for (const [side, o, label] of [
        ["left", 0, "左"],
        ["right", 10, "右"],
      ]) {
        const add = (name, pick) => {
          const tr = el("tr");
          tr.className = side;
          tr.append(el("th", label + name), el("td", pick(state)), el("td", action ? pick(action) : "—"));
          table.append(tr);
        };
        add(" 位置 m", (v) => v.slice(o, o + 3).map(fmt).join(", "));
        add(" 夹爪 m", (v) => fmt(v[o + 9]));
      }
    } else {
      const names = this.dataset.names?.["observation.state"] || [];
      state.slice(0, 12).forEach((v, i) => {
        const tr = el("tr");
        tr.append(el("th", String(names[i] ?? `state[${i}]`)), el("td", fmt(v)), el("td", fmt(action?.[i])));
        table.append(tr);
      });
    }
    if (!row.valid) table.append(el("caption", "此帧标为无效"));
  }
  drawChart() {
    const canvas = $("lrChart");
    const width = canvas.clientWidth,
      height = canvas.clientHeight;
    if (!width || !height) return;
    const ratio = window.devicePixelRatio || 1;
    if (canvas.width !== Math.round(width * ratio)) canvas.width = Math.round(width * ratio);
    if (canvas.height !== Math.round(height * ratio)) canvas.height = Math.round(height * ratio);
    const g = canvas.getContext("2d");
    g.setTransform(ratio, 0, 0, ratio, 0, 0);
    g.clearRect(0, 0, width, height);
    const rows = this.episode?.rows || [];
    if (rows.length < 2 || !this.curves?.length) return;
    const pad = 8,
      x = (i) => pad + (i / (rows.length - 1)) * (width - 2 * pad);
    g.strokeStyle = "#30425b";
    g.lineWidth = 1;
    g.strokeRect(0.5, 0.5, width - 1, height - 1);
    // Each curve on its own scale: the shape over time is what matters here.
    for (const c of this.curves) {
      const values = rows.map((r) => r["observation.state"]?.[c.index]).filter((v) => v != null);
      if (!values.length) continue;
      let lo = Math.min(...values),
        hi = Math.max(...values);
      if (hi - lo < 1e-6) {
        lo -= 0.5;
        hi += 0.5;
      }
      const y = (v) => height - pad - ((v - lo) / (hi - lo)) * (height - 2 * pad);
      g.beginPath();
      g.setLineDash(c.dash || []);
      g.strokeStyle = c.color;
      g.lineWidth = 1.5;
      let started = false;
      rows.forEach((r, i) => {
        const v = r["observation.state"]?.[c.index];
        if (v == null || !r.valid) {
          started = false;
          return;
        }
        if (started) g.lineTo(x(i), y(v));
        else g.moveTo(x(i), y(v));
        started = true;
      });
      g.stroke();
    }
    g.setLineDash([]);
    g.strokeStyle = "#e3ebf5";
    g.lineWidth = 1;
    g.beginPath();
    g.moveTo(x(this.frame) + 0.5, 0);
    g.lineTo(x(this.frame) + 0.5, height);
    g.stroke();
  }
  toggle() {
    if (this.playing) this.pause();
    else this.play();
  }
  play() {
    if (!this.episode) return;
    if (this.frame >= this.episode.length - 1) this.seek(0);
    this.playing = true;
    this.waiting = false;
    $("lrPlay").textContent = "❚❚ 暂停";
    const fps = this.episode.fps,
      run = this.token;
    let seconds = this.frame / fps,
      last = performance.now();
    for (const v of this.videos()) {
      v.preload = "auto"; // keep buffering ahead while playing
      v.playbackRate = this.speed();
      v.play().catch(() => {});
    }
    const tick = () => {
      if (!this.playing || run !== this.token) return;
      const now = performance.now(),
        videos = this.videos();
      // A camera that ran out of data holds the clock, and the other cameras
      // wait with it, until it can go on. Pulling it to the clock instead
      // (as before) threw its buffer away each time: smooth trajectory,
      // videos jumping.
      // Only a real stall counts: readyState dips below 3 for a moment all the
      // time while a video plays fine, and holding the clock on every dip
      // paused and re-synced the other cameras over and over (the endless
      // 视频缓冲中 and the stutter). A camera is starved once it has had no
      // data and not moved for STALL_MS.
      const starved = videos.filter((v) => {
        const behind = !v.ended && v.currentTime < Number(v.dataset.to) - 0.05,
          short = v.seeking || v.readyState < 3,
          moved = Math.abs(v.currentTime - (v._lastTime ?? NaN)) > 1e-4;
        v._lastTime = v.currentTime;
        if (!behind || !short || (moved && !v.seeking)) {
          v._stallSince = 0;
          return false;
        }
        v._stallSince ||= now;
        return now - v._stallSince > STALL_MS;
      });
      if (starved.length) {
        if (!this.waiting) {
          this.waiting = true;
          for (const v of videos) if (!starved.includes(v)) v.pause();
        }
      } else {
        if (this.waiting) {
          this.waiting = false;
          for (const v of videos) {
            const want = Number(v.dataset.from) + seconds;
            if (Math.abs(v.currentTime - want) > DRIFT_S) v.currentTime = want;
            v.play().catch(() => {});
          }
        }
        seconds += ((now - last) / 1000) * this.speed();
      }
      last = now;
      const frame = seconds * fps;
      if (frame >= this.episode.length - 1) {
        this.seek(this.episode.length - 1);
        this.pause();
        if ($("lrAutoNext").checked) this.neighbour(1)?.then(() => this.play());
        return;
      }
      this.frame = Math.floor(frame);
      // The page clock leads; a playing video that drifts is moved to it.
      if (!this.waiting)
        for (const v of videos) {
          const want = Number(v.dataset.from) + seconds;
          if (!v.seeking && v.readyState >= 3 && Math.abs(v.currentTime - want) > DRIFT_S) v.currentTime = want;
        }
      this.renderFrame();
      this.raf = requestAnimationFrame(tick);
    };
    this.raf = requestAnimationFrame(tick);
  }
  pause() {
    this.playing = false;
    this.waiting = false;
    cancelAnimationFrame(this.raf);
    $("lrPlay").textContent = "▶ 播放";
    for (const v of this.videos()) v.pause();
    if (this.episode) this.seek(this.frame);
  }
  // 处理与导出 shown / hidden.
  setVisible(value) {
    if (!value) this.pause();
    this.scene?.setVisible(value && !!this.dataset);
  }
}

// Server-side folder picker for 其他路径: the browser's own file dialog only
// sees the viewer's computer, and the datasets live on the capture server.
class FolderPicker {
  constructor() {
    this.onOpen = null;
    this.onError = (message) => ($("lrBrowserPick").textContent = message);
    this.mode = "dataset"; // "dataset": open one; "folder": add any folder
    this.current = null;
    this.picked = "";
    $("lrBrowserClose").onclick = $("lrBrowserCancel").onclick = () => $("lrBrowser").close();
    $("lrBrowserUp").onclick = () => this.current && this.go(this.current.parent ?? "");
    $("lrBrowserRoots").onclick = () => this.go("");
    $("lrBrowserOpen").onclick = () => this.finish(this.picked);
    $("lrBrowserPath").addEventListener("keydown", (e) => {
      if (e.key !== "Enter") return;
      e.preventDefault();
      this.go($("lrBrowserPath").value.trim());
    });
  }
  async show(start, mode, onOpen) {
    this.mode = mode;
    this.onOpen = onOpen;
    $("lrBrowserTitle").textContent = mode === "folder" ? "添加数据集文件夹" : "选择 LeRobot 数据集文件夹";
    $("lrBrowserOpen").textContent = mode === "folder" ? "添加此文件夹" : "打开";
    $("lrBrowser").showModal();
    // A typed path that is not a folder (or is outside the roots) falls back to the roots.
    if (!(await this.go(start, true))) await this.go("");
  }
  async go(path, quiet = false) {
    let listing;
    try {
      listing = await api("/api/lerobot/browse?path=" + encodeURIComponent(path));
    } catch (e) {
      if (!quiet) $("lrBrowserPick").textContent = e.message;
      return false;
    }
    this.current = listing;
    $("lrBrowserPath").value = listing.path;
    $("lrBrowserUp").disabled = listing.parent === null;
    this.pick(listing.dataset || this.mode === "folder" ? listing.path : "", listing.dataset);
    const list = $("lrBrowserList");
    list.replaceChildren();
    list.scrollTop = 0;
    if (!listing.entries.length) list.append(el("div", "这个文件夹下没有子文件夹", "empty-state"));
    for (const entry of listing.entries) {
      const row = el("button", undefined, "folder-row" + (entry.dataset ? " dataset" : ""));
      row.type = "button";
      row.setAttribute("role", "option");
      row.append(el("span", entry.dataset ? "▣" : "▸", "folder-icon"), el("span", entry.name, "folder-name"));
      if (entry.dataset)
        row.append(
          el(
            "span",
            `LeRobot ${entry.dataset.version}` + (entry.dataset.episodes != null ? ` · ${entry.dataset.episodes} 个 episode` : ""),
            "folder-badge",
          ),
        );
      row.onclick = () => {
        for (const r of list.querySelectorAll(".folder-row.selected")) r.classList.remove("selected");
        row.classList.add("selected");
        this.pick(entry.dataset || this.mode === "folder" ? entry.path : "", entry.dataset, entry.path);
      };
      row.ondblclick = () => (entry.dataset && this.mode !== "folder" ? this.finish(entry.path) : this.go(entry.path));
      list.append(row);
    }
    if (listing.truncated) list.append(el("div", "文件夹太多，只列出前 1000 个；可在上方直接输入路径", "muted"));
    return true;
  }
  pick(path, dataset, folder = "") {
    this.picked = path;
    $("lrBrowserOpen").disabled = !path;
    if (this.mode === "folder") {
      $("lrBrowserPick").textContent = path
        ? `将添加：${path}${dataset ? `（本身就是 LeRobot ${dataset.version} 数据集）` : "，自动识别其中的 LeRobot 数据集"}`
        : "选择一个文件夹（根目录下先进入一层）";
      return;
    }
    $("lrBrowserPick").textContent = path
      ? `已选：${path}（LeRobot ${dataset.version}）`
      : folder
        ? "不是 LeRobot 数据集（缺少 meta/info.json），双击进入"
        : "选择一个数据集文件夹（带 ▣ 标记）";
  }
  finish(path) {
    if (!path) return;
    $("lrBrowser").close();
    Promise.resolve(this.onOpen?.(path)).catch((e) => {
      $("lrBrowser").showModal();
      this.onError(e.message);
    });
  }
}

// 数据管理: the recordings kept on this host (raw data), uploading them and
// LeRobot datasets to the company NAS with rsync, and managing the files on
// the NAS (browse, new folder, rename, move, delete). The NAS is reached over
// ssh with this host's own keys (nas.py); deleting there asks for the NAS
// account to be typed in. The dataset folders and LeRobot playback panels on
// this page stay in workbench.js / lerobot.js.
const $ = (id) => document.getElementById(id);

function bytes(n) {
  if (n == null) return "—";
  const units = ["B", "KB", "MB", "GB", "TB"];
  let value = n,
    unit = 0;
  while (value >= 1024 && unit < units.length - 1) {
    value /= 1024;
    unit++;
  }
  return `${value >= 100 || unit === 0 ? Math.round(value) : value.toFixed(1)} ${units[unit]}`;
}
function when(seconds) {
  return seconds ? new Date(seconds * 1000).toLocaleString("zh-CN", { hour12: false, timeZone: "Asia/Shanghai" }) : "";
}
function duration(s) {
  const n = Math.round(s || 0);
  return n >= 60 ? `${Math.floor(n / 60)} 分 ${n % 60} 秒` : `${n} 秒`;
}
function join(...parts) {
  return parts.filter(Boolean).join("/");
}

export class DataManager {
  constructor({ api, notice, el, onChange, ...hooks }) {
    this.api = api;
    this.notice = notice;
    this.el = el;
    this.onChange = onChange; // NAS presence changed: the dataset rows redraw
    // workbench.js: removeFromDataset, playDataset, deleteDatasets,
    // deleteRecordings, refreshDatasets, refreshRecords, confirmDelete
    this.hooks = hooks;
    this.datasets = [];
    this.datasetSelected = new Set();
    this.datasetExpanded = new Set(); // datasets unfolded to show their recordings
    this.datasetDetails = new Map(); // name -> /api/datasets/{name} (loaded on unfolding)
    this.folders = []; // 其他位置: added folders and the datasets found there
    this.otherSelected = new Set(); // dataset paths
    this.otherOpen = new Set(); // unfolded sub-folders ("<root>|<rel>") and datasets (path)
    this.otherClosedRoots = new Set(); // added folders folded away
    this.otherDetails = new Map(); // path -> /api/lerobot/external
    try {
      const saved = localStorage.getItem("dataLocal");
      this.local = ["raw", "lerobot", "other"].includes(saved) ? saved : "raw";
    } catch {
      this.local = "raw";
    }
    this.visible = false;
    this.settings = null;
    this.raw = [];
    this.rawSelected = new Set();
    this.rawOpen = "";
    this.nasPath = "";
    this.nasEntries = [];
    this.nasSelected = new Set();
    this.present = { raw: new Set(), datasets: new Set() };
    this.uploadTimer = 0;
    this.uploadShown = null;

    $("nasForm").addEventListener("submit", (e) => {
      e.preventDefault();
      this.saveSettings().catch((err) => this.notice(err.message, true));
    });
    $("nasTest").onclick = () => this.test().catch((err) => this.notice(err.message, true));
    // What is typed is kept even without 保存: saved quietly to the service
    // once complete, and in this browser meanwhile.
    this.autosaveTimer = 0;
    $("nasForm").addEventListener("input", () => this.formChanged());
    $("nasForm").addEventListener("change", () => this.formChanged());
    $("nasTrust").onclick = () => this.trust().catch((err) => this.notice(err.message, true));
    $("rawRefresh").onclick = () => this.loadRaw().catch((err) => this.notice(err.message, true));
    $("rawRefresh").onclick = () =>
      (this.local === "raw" ? this.loadRaw() : this.hooks.refreshDatasets()).catch((err) => this.notice(err.message, true));
    $("rawSelectAll").onclick = () => this.selectRaw(() => true);
    $("rawClear").onclick = () => this.selectRaw(() => false);
    $("rawSelectNotOnNas").onclick = () => this.selectRaw((r) => !this.onNas(this.local === "raw" ? "raw" : "dataset", r.name));
    $("transferUp").onclick = () =>
      this.upload(
        this.local === "raw" ? "raw" : "dataset",
        [...(this.local === "raw" ? this.rawSelected : this.local === "lerobot" ? this.datasetSelected : this.otherSelected)],
      );
    $("transferDown").onclick = () => this.download();
    $("localDelete").onclick = () => this.deleteSelected();
    $("localPlay").onclick = () => this.playSelected();
    $("localAddFolder").onclick = () => this.hooks.addFolder();
    for (const b of document.querySelectorAll("button[data-local]")) b.onclick = () => this.setLocal(b.dataset.local);
    this.syncTabs();
    $("uploadCancel").onclick = () => this.cancelUpload().catch((err) => this.notice(err.message, true));
    $("uploadClose").onclick = () => ($("uploadBar").hidden = true);
    $("nasUp").onclick = () => this.listNas(this.nasPath.split("/").slice(0, -1).join("/"));
    $("nasRefresh").onclick = () => this.listNas(this.nasPath);
    $("nasMkdir").onclick = () => this.mkdir();
    $("nasMoveSelected").onclick = () => this.move([...this.nasSelected]);
    $("nasDeleteSelected").onclick = () => this.remove([...this.nasSelected]);
    $("nasDeleteCancel").onclick = () => $("nasDeleteDialog").close();
    $("nasDeleteConfirm").oninput = () =>
      ($("nasDeleteGo").disabled = $("nasDeleteConfirm").value.trim() !== this.settings?.account);
    $("nasMoveCancel").onclick = () => $("nasMoveDialog").close();
  }

  // ---- page --------------------------------------------------------------
  async show() {
    this.visible = true;
    try {
      await this.loadSettings();
    } catch (e) {
      this.notice(e.message, true);
    }
    this.loadRaw().catch((e) => this.notice(e.message, true));
    if (this.settings?.configured) {
      this.listNas(this.nasPath || this.defaultFolder() || "");
      this.loadPresent();
    } else this.nasEmpty("先在上方填写 NAS 地址、账号和 rsync 目标目录并保存。");
    this.pollUpload();
  }
  hide() {
    this.visible = false;
  }
  canUpload() {
    return !!(this.settings?.configured && this.settings.tools?.rsync && this.settings.tools?.ssh);
  }
  onNas(kind, name) {
    return (kind === "raw" ? this.present.raw : this.present.datasets).has(name);
  }

  // ---- settings ----------------------------------------------------------
  async loadSettings() {
    this.settings = await this.api("/api/nas/settings");
    this.fillSettings();
    this.applyDraft();
  }
  fillSettings() {
    const s = this.settings;
    $("nasHost").value = s.host;
    $("nasPort").value = s.port;
    $("nasUser").value = s.user;
    $("nasRoot").value = s.root;
    $("nasRawDir").value = s.raw_dir;
    $("nasDatasetDir").value = s.dataset_dir;
    $("nasDatasetDirV21").value = s.dataset_dir_v21;
    const key = $("nasKey");
    key.replaceChildren(new Option("自动（全部密钥）", ""));
    for (const name of s.keys) key.add(new Option(name, name));
    key.value = s.keys.includes(s.key) ? s.key : "";
    $("nasState").textContent = s.configured ? `${s.account}:${s.root}` : "未配置";
    $("nasState").className = "muted";
    this.renderHint();
    this.rawSummary();
    for (const id of ["nasRefresh", "nasMkdir", "nasUp", "nasTest"]) $(id).disabled = !s.configured;
  }
  renderHint() {
    // The saved account, so the ssh-copy-id line follows every save.
    const s = this.settings;
    const hint = $("nasHint");
    if (!s.tools.ssh || !s.tools.rsync)
      hint.textContent =
        "采集服务的容器里还没有 ssh / rsync：需要重建一次镜像（docker compose -f deploy/aruco/compose.yml up --build -d）。";
    else if (!s.keys.length)
      hint.textContent = `本机 ssh 目录（${s.ssh_dir}）里没有密钥：先在这台电脑上执行 ssh-keygen -t ed25519 生成一把，再执行 ssh-copy-id。`;
    else
      hint.textContent =
        `用这台电脑的 ssh 密钥免密登录 NAS（不保存密码）。第一次使用先在这台电脑上执行一次 ` +
        `ssh-copy-id -p ${s.port || 22} ${s.user || "账号"}@${s.host || "NAS地址"}，输入一次 NAS 密码。` +
        `原始数据上传到「目标目录/${s.raw_dir}」，数据集按格式上传到「目标目录/${s.dataset_dir}」（v3.0）或「目标目录/${s.dataset_dir_v21}」（v2.1）。`;
  }
  formValues() {
    return {
      host: $("nasHost").value.trim(),
      port: Number($("nasPort").value) || 22,
      user: $("nasUser").value.trim(),
      root: $("nasRoot").value.trim(),
      raw_dir: $("nasRawDir").value.trim(),
      dataset_dir: $("nasDatasetDir").value.trim(),
      dataset_dir_v21: $("nasDatasetDirV21").value.trim(),
      key: $("nasKey").value,
    };
  }
  formChanged() {
    const values = this.formValues();
    try {
      localStorage.setItem("nasDraft", JSON.stringify(values));
    } catch {}
    $("nasState").textContent = "有未保存的修改";
    $("nasState").className = "warn-text";
    clearTimeout(this.autosaveTimer);
    this.autosaveTimer = setTimeout(() => this.autosave(), 1000);
  }
  async autosave() {
    const values = this.formValues();
    if (!values.host || !values.user || !values.root) return; // kept in the browser until complete
    try {
      const before = this.settings ? `${this.settings.account}:${this.settings.root}` : "";
      this.settings = await this.api("/api/nas/settings", "POST", values);
      this.renderHint();
      try {
        localStorage.removeItem("nasDraft");
      } catch {}
      $("nasState").textContent = `已自动保存 · ${this.settings.account}:${this.settings.root}`;
      $("nasState").className = "muted";
      this.transferButtons();
      if (`${this.settings.account}:${this.settings.root}` !== before) {
        this.nasPath = "";
        this.openDefaultFolder();
        this.loadPresent();
      }
    } catch (e) {
      $("nasState").textContent = "未保存：" + e.message;
      $("nasState").className = "warn-text";
    }
  }
  applyDraft() {
    let draft;
    try {
      draft = JSON.parse(localStorage.getItem("nasDraft") || "null");
    } catch {
      draft = null;
    }
    if (!draft) return;
    const ids = { host: "nasHost", port: "nasPort", user: "nasUser", root: "nasRoot", raw_dir: "nasRawDir", dataset_dir: "nasDatasetDir", dataset_dir_v21: "nasDatasetDirV21" };
    let differs = false;
    for (const [key, id] of Object.entries(ids))
      if (draft[key] !== undefined && String(draft[key]) !== String(this.settings[key])) {
        $(id).value = draft[key];
        differs = true;
      }
    if (!differs) {
      try {
        localStorage.removeItem("nasDraft");
      } catch {}
      return;
    }
    $("nasState").textContent = "带出了上次没保存的填写";
    $("nasState").className = "warn-text";
    this.autosave();
  }
  async saveSettings() {
    clearTimeout(this.autosaveTimer);
    try {
      localStorage.removeItem("nasDraft");
    } catch {}
    const before = this.settings ? `${this.settings.account}:${this.settings.root}` : "";
    this.settings = await this.api("/api/nas/settings", "POST", {
      host: $("nasHost").value,
      port: Number($("nasPort").value) || 22,
      user: $("nasUser").value,
      root: $("nasRoot").value,
      raw_dir: $("nasRawDir").value,
      dataset_dir: $("nasDatasetDir").value,
      dataset_dir_v21: $("nasDatasetDirV21").value,
      key: $("nasKey").value,
    });
    this.fillSettings();
    this.notice("NAS 设置已保存");
    if (`${this.settings.account}:${this.settings.root}` !== before) this.nasPath = "";
    if (this.settings.configured) await this.test().catch((e) => this.notice(e.message, true));
  }
  async test() {
    $("nasState").textContent = "连接中…";
    $("nasTrust").hidden = true;
    try {
      const r = await this.api("/api/nas/test", "POST", {});
      $("nasState").textContent =
        `已连接 ${r.account}` +
        (r.space ? ` · 剩余 ${bytes(r.space.free_bytes)} / 共 ${bytes(r.space.total_bytes)}` : "") +
        (r.rsync ? "" : " · NAS 上没有 rsync，无法上传");
      $("nasState").className = r.rsync ? "ok-text" : "warn-text";
      await this.listNas(this.nasPath);
      await this.loadPresent();
    } catch (e) {
      $("nasState").textContent = "连接失败";
      $("nasState").className = "error-text";
      $("nasTrust").hidden = !/主机密钥/.test(e.message);
      throw e;
    }
  }
  async trust() {
    if (!confirm(`忘记 ${this.settings.host} 记住的主机密钥，下次连接时重新信任？\n\n只在确认 NAS 重装过系统或换了机器时这样做。`))
      return;
    await this.api("/api/nas/trust", "POST", {});
    await this.test();
  }

  // ---- raw data on this host --------------------------------------------
  async loadRaw() {
    const r = await this.api("/api/rawdata");
    this.raw = r.entries;
    this.disk = r.disk;
    const names = new Set(this.raw.map((x) => x.name));
    for (const n of [...this.rawSelected]) if (!names.has(n)) this.rawSelected.delete(n);
    this.renderRaw();
    if (this.rawOpen && names.has(this.rawOpen)) this.openRaw(this.rawOpen, true);
  }
  selectRaw(test) {
    if (this.local === "other")
      this.otherSelected = new Set(this.otherDatasets().filter((d) => test({ ...d, name: d.path.split("/").pop() })).map((d) => d.path));
    else if (this.local === "raw") this.rawSelected = new Set(this.raw.filter(test).map((r) => r.name));
    else this.datasetSelected = new Set(this.datasets.filter(test).map((d) => d.name));
    this.renderRaw();
  }
  // ---- 本机原始数据 / LeRobot 数据集 tabs ----------------------------------
  setLocal(kind) {
    if (kind === this.local) return;
    this.local = kind;
    try {
      localStorage.setItem("dataLocal", kind);
    } catch {}
    // The other tab's detail panel goes away with it.
    if (kind === "lerobot") {
      this.rawOpen = "";
      $("rawDetail").hidden = true;
    }
    this.syncTabs();
    this.renderRaw();
    this.openDefaultFolder();
  }
  setFolders(folders) {
    this.folders = folders || [];
    this.otherDetails = new Map();
    const paths = new Set(this.folders.flatMap((f) => f.datasets.map((d) => d.path)));
    for (const p of [...this.otherSelected]) if (!paths.has(p)) this.otherSelected.delete(p);
    if (this.local === "other") this.renderRaw();
  }
  otherDatasets() {
    return this.folders.flatMap((f) => f.datasets);
  }
  // The datasets of one added folder as the folder tree they sit in.
  folderTree(folder) {
    const root = { dirs: new Map(), sets: [], count: 0 };
    for (const d of folder.datasets) {
      const rel = d.path === folder.path ? [d.path.split("/").pop()] : d.name.split("/");
      let node = root;
      root.count++;
      for (const part of rel.slice(0, -1)) {
        if (!node.dirs.has(part)) node.dirs.set(part, { dirs: new Map(), sets: [], count: 0 });
        node = node.dirs.get(part);
        node.count++;
      }
      node.sets.push({ ...d, leaf: rel.at(-1) });
    }
    return root;
  }
  renderOther() {
    const el = this.el,
      list = $("rawList"),
      top = list.scrollTop;
    list.replaceChildren();
    if (!this.folders.length)
      list.append(el("div", "还没有添加其他文件夹。点右上角“＋ 添加文件夹”，会按目录找出其中的 LeRobot 数据集。", "empty-state"));
    const indent = (row, depth) => (row.style.paddingLeft = `${17 + depth * 22}px`);
    const caret = (open, toggle) => {
      const c = el("button", open ? "▾" : "▸", "quiet tree-caret");
      c.type = "button";
      c.onclick = (e) => {
        e.stopPropagation();
        toggle();
      };
      return c;
    };
    const renderDataset = (d, depth) => {
      const open = this.otherOpen.has(d.path);
      const row = el("div", undefined, "data-row dataset-row" + (open ? " open" : ""));
      indent(row, depth);
      const box = document.createElement("input");
      box.type = "checkbox";
      box.checked = this.otherSelected.has(d.path);
      box.setAttribute("aria-label", "选择 " + d.leaf);
      box.onclick = (e) => {
        e.stopPropagation();
        if (box.checked) this.otherSelected.add(d.path);
        else this.otherSelected.delete(d.path);
        this.otherSummary();
      };
      const toggle = () => {
        if (open) this.otherOpen.delete(d.path);
        else this.otherOpen.add(d.path);
        this.renderRaw();
      };
      const info = el("div", undefined, "data-info");
      const title = el("div", undefined, "data-title");
      title.append(el("strong", d.leaf), el("span", `LeRobot ${d.version}`, "data-tag"));
      if (this.present.datasets.has(d.path.split("/").pop())) title.append(el("span", "NAS 上已有", "data-tag nas"));
      info.append(title, el("small", d.episodes != null ? `${d.episodes} 个 episode` : ""));
      info.title = d.path;
      row.append(
        box,
        caret(open, toggle),
        info,
        this.rowActions([
          ["回放", () => this.hooks.playDataset(d.path)],
          ["重命名", () => this.renameExternal(d)],
          ["删除", () => this.deleteExternal([d.path]), "quiet delete-action"],
        ]),
      );
      row.onclick = toggle;
      list.append(row);
      if (!open) return;
      const detail = this.otherDetails.get(d.path);
      if (detail === undefined) {
        this.otherDetails.set(d.path, null);
        this.api("/api/lerobot/external?path=" + encodeURIComponent(d.path))
          .then((r) => this.otherDetails.set(d.path, r))
          .catch((e) => this.otherDetails.set(d.path, { error: e.message }))
          .finally(() => this.local === "other" && this.renderRaw());
      }
      const child = (text, cls) => {
        const c = el("div", text, "data-child " + cls);
        indent(c, depth + 2);
        list.append(c);
      };
      if (!detail) return child("读取中…", "muted");
      if (detail.error) return child(detail.error, "error-text");
      if (!detail.sessions.length) return child("没有来源录制信息（不是本系统导出的数据集）", "muted");
      for (const sess of detail.sessions) {
        const r = el("div", undefined, "data-row data-child");
        indent(r, depth + 2);
        const i = el("div", undefined, "data-info");
        i.append(el("strong", sess.source_session), el("small", `${sess.episodes} 段 · ${sess.frames} 帧`));
        const actions = [["回放", () => this.hooks.playDataset(d.path, sess.source_session)]];
        if (detail.removable)
          actions.push(["从数据集移除", () => this.removeExternalSession(d.path, sess.source_session), "quiet delete-action"]);
        r.append(el("span", "↳", "tree-branch"), i, this.rowActions(actions));
        list.append(r);
      }
    };
    const renderDir = (node, key, depth) => {
      for (const [name, sub] of [...node.dirs].sort((x, y) => x[0].localeCompare(y[0]))) {
        const k = `${key}/${name}`,
          open = this.otherOpen.has(k);
        const row = el("div", undefined, "data-row tree-dir" + (open ? " open" : ""));
        indent(row, depth);
        const toggle = () => {
          if (open) this.otherOpen.delete(k);
          else this.otherOpen.add(k);
          this.renderRaw();
        };
        const info = el("div", undefined, "data-info");
        info.append(el("strong", "📁 " + name), el("small", `${sub.count} 个数据集`));
        row.append(caret(open, toggle), info);
        row.onclick = toggle;
        list.append(row);
        if (open) renderDir(sub, k, depth + 1);
      }
      for (const d of node.sets.sort((x, y) => x.leaf.localeCompare(y.leaf))) renderDataset(d, depth);
    };
    for (const f of this.folders) {
      const open = !this.otherClosedRoots.has(f.path);
      const head = el("div", undefined, "data-row dataset-row tree-root" + (open ? " open" : ""));
      const toggle = () => {
        if (open) this.otherClosedRoots.add(f.path);
        else this.otherClosedRoots.delete(f.path);
        this.renderRaw();
      };
      const info = el("div", undefined, "data-info");
      info.append(el("strong", f.path), el("small", f.error ? f.error : `${f.datasets.length} 个 LeRobot 数据集`));
      head.append(caret(open, toggle), info, this.rowActions([["移除文件夹", () => this.hooks.removeFolder(f.path), "quiet delete-action"]]));
      head.title = "“移除文件夹”只是不再列出，不删除任何文件";
      head.onclick = toggle;
      list.append(head);
      if (open) renderDir(this.folderTree(f), f.path, 1);
    }
    list.scrollTop = top;
    this.otherSummary();
  }
  otherSummary() {
    const count = this.otherDatasets().length,
      n = this.otherSelected.size;
    $("rawSummary").textContent = `${this.folders.length} 个文件夹 · ${count} 个数据集` + (n ? ` · 已选 ${n} 个` : "");
    $("localDelete").disabled = !n;
    $("localDelete").textContent = n ? `删除（${n}）` : "删除";
    $("localPlay").disabled = !n;
    $("localPlay").title = "在本页下方的播放器里回放勾选的第一个数据集";
    this.transferButtons();
  }
  async renameExternal(d) {
    const current = d.path.split("/").pop();
    const r = await this.ask({ title: "重命名数据集", body: `${d.path}。名称只能包含字母、数字、下划线和短横线。`, name: current, go: "重命名" });
    if (!r || !r.name || r.name === current) return;
    try {
      await this.api("/api/lerobot/external/rename", "POST", { path: d.path, name: r.name });
      const renamed = d.path.slice(0, -current.length) + r.name;
      if (this.otherSelected.delete(d.path)) this.otherSelected.add(renamed);
      if (this.otherOpen.delete(d.path)) this.otherOpen.add(renamed);
      this.notice(`已重命名为 ${r.name}`);
      await this.hooks.loadFolders();
    } catch (e) {
      this.notice(e.message, true);
    }
  }
  async deleteExternal(paths) {
    if (!paths.length) return;
    const ok = await this.hooks.confirmDelete(
      "删除数据集",
      (paths.length === 1 ? `将永久删除 ${paths[0]}` : `将永久删除选中的 ${paths.length} 个数据集`) + "（本机其他位置的文件夹），不可撤销。确定继续吗？",
    );
    if (!ok) return;
    const failed = [];
    for (const path of paths) {
      try {
        await this.api("/api/lerobot/external/delete", "POST", { path });
        this.otherSelected.delete(path);
      } catch (e) {
        failed.push(`${path.split("/").pop()}：${e.message}`);
      }
    }
    this.notice(failed.length ? `未删除：${failed.join("；")}` : `已删除 ${paths.length} 个数据集`, failed.length > 0);
    await this.hooks.loadFolders();
  }
  async removeExternalSession(path, session) {
    const ok = await this.hooks.confirmDelete(
      "从数据集移除这条录制",
      `将从 ${path} 中移除 ${session} 贡献的全部片段，不可撤销，确定继续吗？`,
    );
    if (!ok) return;
    try {
      await this.api("/api/lerobot/external/remove-session", "POST", { path, session });
      this.notice(`已移除 ${session}`);
      this.otherDetails.delete(path);
      await this.hooks.loadFolders();
    } catch (e) {
      this.notice(e.message, true);
    }
  }
  // The NAS folder that goes with the open tab: RawData / LerobotV3.
  defaultFolder() {
    return this.local === "raw" ? this.settings?.raw_dir : this.settings?.dataset_dir; // datasets (both tabs): LerobotV3
  }
  openDefaultFolder() {
    if (this.local === "other") this.hooks.loadFolders().catch(() => {});
    if (this.settings?.configured) this.listNas(this.defaultFolder() || "");
  }
  transferButtons() {
    const busy = this.uploading(),
      ready = this.canUpload(),
      local = this.local === "raw" ? this.rawSelected : this.local === "lerobot" ? this.datasetSelected : this.otherSelected,
      u = this.uploadState,
      percent = Math.round((u?.fraction || 0) * 100);
    $("transferUp").disabled = !ready || busy || !local.size;
    $("transferDown").disabled = !ready || busy || !this.nasSelected.size || this.local === "other";
    $("transferUpLabel").textContent = busy && u.direction !== "download" ? `${percent}%` : local.size ? `上传 ${local.size}` : "上传";
    $("transferDownLabel").textContent =
      busy && u.direction === "download" ? `${percent}%` : this.nasSelected.size ? `下载 ${this.nasSelected.size}` : "下载";
    $("transferUp").classList.toggle("running", busy && u.direction !== "download");
    $("transferDown").classList.toggle("running", busy && u.direction === "download");
    const where = this.settings?.configured ? `${this.settings.root}${this.nasPath ? "/" + this.nasPath : ""}` : "NAS";
    $("transferUp").title = ready
      ? `把左边勾选的${this.local === "raw" ? "录制" : "数据集"}上传到右边打开的 NAS 文件夹（${where}）`
      : "先在上方配置 NAS 连接";
    $("transferDown").title = ready
      ? `把右边勾选的 NAS 文件夹下载到本机${this.local === "raw" ? "录制目录" : "数据集目录"}（切换左边的标签决定下载成哪一种）`
      : "先在上方配置 NAS 连接";
  }
  // 其他位置 is read-only: no ticking, deleting or uploading there.
  syncLocalTools() {
    $("localAddFolder").hidden = this.local !== "other";
  }
  syncTabs() {
    for (const b of document.querySelectorAll("button[data-local]")) {
      const on = b.dataset.local === this.local;
      b.classList.toggle("active", on);
      b.setAttribute("aria-selected", String(on));
    }
    $("rawList").setAttribute("aria-label", this.local === "raw" ? "本机录制" : "本机 LeRobot 数据集");
  }
  setDatasets(list) {
    this.datasets = list;
    this.datasetDetails = new Map(); // contents may have changed: reload on show
    const names = new Set(list.map((d) => d.name));
    for (const set of [this.datasetSelected, this.datasetExpanded])
      for (const n of [...set]) if (!names.has(n)) set.delete(n);
    if (this.local === "lerobot") this.renderRaw();
  }
  // From 处理与导出's 导出成功 dialog: the dataset unfolded in the list.
  showDataset(name) {
    this.setLocal("lerobot");
    this.datasetExpanded.add(name);
    this.renderRaw();
    requestAnimationFrame(() =>
      [...$("rawList").querySelectorAll(".data-row")].find((r) => r.dataset.name === name)?.scrollIntoView({ block: "nearest" }),
    );
  }
  toggleDataset(name) {
    if (this.datasetExpanded.has(name)) this.datasetExpanded.delete(name);
    else this.datasetExpanded.add(name);
    this.renderRaw();
  }
  async loadDatasetDetail(name) {
    if (this.datasetDetails.has(name)) return;
    this.datasetDetails.set(name, null); // loading
    try {
      this.datasetDetails.set(name, await this.api("/api/datasets/" + encodeURIComponent(name)));
    } catch (e) {
      this.datasetDetails.set(name, { error: e.message });
    }
    if (this.local === "lerobot" && this.datasetExpanded.has(name)) this.renderRaw();
  }
  rowActions(actions) {
    const box = this.el("span", undefined, "nas-row-actions");
    for (const [label, fn, cls] of actions) {
      const b = this.el("button", label, cls || "quiet");
      b.type = "button";
      b.onclick = (e) => {
        e.stopPropagation();
        fn();
      };
      box.append(b);
    }
    return box;
  }
  async renameLocal(kind, current, exported = []) {
    const r = await this.ask({
      title: kind === "raw" ? "重命名录制" : "重命名数据集",
      body:
        current +
        (exported.length ? `（已导出到 ${exported.join("、")}，数据集里仍记旧名）` : "") +
        "。名称只能包含字母、数字、下划线和短横线。",
      name: current,
      go: "重命名",
    });
    if (!r || !r.name || r.name === current) return;
    try {
      const path = kind === "raw" ? "/api/sessions/" : "/api/datasets/";
      await this.api(path + encodeURIComponent(current) + "/rename", "POST", { name: r.name });
      this.notice(`已重命名为 ${r.name}`);
      if (kind === "raw") {
        if (this.rawSelected.delete(current)) this.rawSelected.add(r.name);
        if (this.rawOpen === current) this.rawOpen = r.name;
        await Promise.all([this.loadRaw(), this.hooks.refreshRecords()]);
      } else {
        if (this.datasetSelected.delete(current)) this.datasetSelected.add(r.name);
        if (this.datasetExpanded.delete(current)) this.datasetExpanded.add(r.name);
        await this.hooks.refreshDatasets();
      }
    } catch (e) {
      this.notice(e.message, true);
    }
  }
  // 回放选中: the first ticked item, in list order.
  playSelected() {
    if (this.local === "other") {
      const d = this.otherDatasets().find((x) => this.otherSelected.has(x.path));
      if (d) this.hooks.playDataset(d.path);
      return;
    }
    if (this.local === "raw") {
      const r = this.raw.find((x) => this.rawSelected.has(x.name));
      if (r) this.hooks.playRecording(r.name);
    } else {
      const d = this.datasets.find((x) => this.datasetSelected.has(x.name));
      if (d) this.hooks.playDataset(d.name);
    }
  }
  async deleteSelected() {
    if (this.local === "other") return this.deleteExternal([...this.otherSelected]);
    if (this.local === "raw") {
      const names = [...this.rawSelected];
      if (!names.length) return;
      await this.hooks.deleteRecordings(names);
      for (const n of names) this.rawSelected.delete(n);
      await this.loadRaw();
    } else {
      const names = [...this.datasetSelected];
      if (!names.length) return;
      await this.hooks.deleteDatasets(names);
    }
  }
  renderDatasets() {
    const el = this.el,
      list = $("rawList");
    const top = list.scrollTop;
    list.replaceChildren();
    if (!this.datasets.length) list.append(el("div", "还没有导出过的 LeRobot 数据集（在“处理与导出”页导出）。", "empty-state"));
    for (const d of this.datasets) {
      const open = this.datasetExpanded.has(d.name);
      const row = el("div", undefined, "data-row dataset-row" + (open ? " open" : ""));
      row.dataset.name = d.name;
      row.setAttribute("role", "option");
      row.setAttribute("aria-expanded", String(open));
      const box = document.createElement("input");
      box.type = "checkbox";
      box.checked = this.datasetSelected.has(d.name);
      box.setAttribute("aria-label", "选择 " + d.name);
      box.onclick = (e) => {
        e.stopPropagation();
        if (box.checked) this.datasetSelected.add(d.name);
        else this.datasetSelected.delete(d.name);
        this.rawSummary();
      };
      const caret = el("button", open ? "▾" : "▸", "quiet tree-caret");
      caret.type = "button";
      caret.setAttribute("aria-label", (open ? "折叠 " : "展开 ") + d.name);
      caret.onclick = (e) => {
        e.stopPropagation();
        this.toggleDataset(d.name);
      };
      const info = el("div", undefined, "data-info");
      const title = el("div", undefined, "data-title");
      title.append(el("strong", d.name), el("span", `LeRobot ${d.version}`, "data-tag"));
      if (this.present.datasets.has(d.name)) title.append(el("span", "NAS 上已有", "data-tag nas"));
      info.append(title, el("small", `${d.episode_count} 个 episode · ${d.total_frames} 帧 · 来自 ${d.session_count} 条录制`));
      row.append(
        box,
        caret,
        info,
        this.rowActions([
          ["回放", () => this.hooks.playDataset(d.name)],
          ["重命名", () => this.renameLocal("dataset", d.name)],
          ["删除", () => this.hooks.deleteDatasets([d.name]), "quiet delete-action"],
        ]),
        el("span", bytes(d.size_bytes), "data-size"),
      );
      row.onclick = () => this.toggleDataset(d.name);
      list.append(row);
      if (!open) continue;
      const detail = this.datasetDetails.get(d.name);
      if (detail === undefined) this.loadDatasetDetail(d.name);
      if (!detail) {
        list.append(el("div", "读取中…", "data-child muted"));
        continue;
      }
      if (detail.error) {
        list.append(el("div", detail.error, "data-child error-text"));
        continue;
      }
      if (!detail.sessions.length) list.append(el("div", "空数据集。", "data-child muted"));
      for (const s of detail.sessions) {
        const child = el("div", undefined, "data-row data-child");
        const info = el("div", undefined, "data-info");
        info.append(el("strong", s.source_session), el("small", `${s.episodes} 段 · ${s.frames} 帧`));
        child.append(
          el("span", "↳", "tree-branch"),
          info,
          this.rowActions([
            ["回放", () => this.hooks.playDataset(d.name, s.source_session)],
            [
              "从数据集移除",
              async () => {
                if (await this.hooks.removeFromDataset(d.name, s.source_session)) this.datasetDetails.delete(d.name);
              },
              "quiet delete-action",
            ],
          ]),
        );
        list.append(child);
      }
    }
    list.scrollTop = top;
    this.rawSummary();
  }
  renderRaw() {
    this.syncLocalTools();
    if (this.local === "other") return this.renderOther();
    if (this.local === "lerobot") return this.renderDatasets();
    const el = this.el,
      list = $("rawList");
    list.replaceChildren();
    if (!this.raw.length) list.append(el("div", "这台电脑上还没有录制。", "empty-state"));
    for (const r of this.raw) {
      const row = el("div", undefined, "data-row" + (this.rawOpen === r.name ? " active" : ""));
      row.setAttribute("role", "option");
      const box = document.createElement("input");
      box.type = "checkbox";
      box.checked = this.rawSelected.has(r.name);
      box.setAttribute("aria-label", "选择 " + r.name);
      box.onclick = (e) => {
        e.stopPropagation();
        if (box.checked) this.rawSelected.add(r.name);
        else this.rawSelected.delete(r.name);
        this.rawSummary();
      };
      const info = el("div", undefined, "data-info");
      const title = el("div", undefined, "data-title");
      title.append(el("strong", r.name));
      if (this.present.raw.has(r.name)) title.append(el("span", "NAS 上已有", "data-tag nas"));
      if (r.busy) title.append(el("span", "处理中", "data-tag"));
      if (r.status !== "stopped") title.append(el("span", "未结束", "data-tag warn"));
      const started = r.started_unix_ns ? new Date(r.started_unix_ns / 1e6).toLocaleString("zh-CN", { hour12: false, timeZone: "Asia/Shanghai" }) : "";
      info.append(
        title,
        el(
          "small",
          [
            started,
            duration(r.duration_s),
            r.fps ? `${r.fps} Hz` : "",
            `${r.cameras} 路相机`,
            r.capture_mode === "teleop" ? "遥操作" : "手持 UMI",
            r.segment_count ? `${r.segment_count} 个片段` : "未标注",
            r.exported_to.length ? `已导出到 ${r.exported_to.join("、")}` : "",
          ]
            .filter(Boolean)
            .join(" · "),
        ),
      );
      row.append(
        box,
        info,
        this.rowActions([
          ["回放", () => this.hooks.playRecording(r.name)],
          ["重命名", () => this.renameLocal("raw", r.name, r.exported_to)],
          ["删除", () => this.hooks.deleteRecordings([r.name]).then(() => this.loadRaw()), "quiet delete-action"],
        ]),
        el("span", bytes(r.size), "data-size"),
      );
      row.onclick = () => this.openRaw(r.name);
      list.append(row);
    }
    this.rawSummary();
  }
  rawSummary() {
    if (this.local === "other") return this.otherSummary();
    const raw = this.local === "raw",
      items = raw ? this.raw.map((r) => ({ name: r.name, size: r.size })) : this.datasets.map((d) => ({ name: d.name, size: d.size_bytes })),
      selected = raw ? this.rawSelected : this.datasetSelected,
      unit = raw ? "条" : "个",
      total = items.reduce((n, r) => n + r.size, 0),
      chosen = items.filter((r) => selected.has(r.name));
    $("rawSummary").textContent =
      `共 ${items.length} ${unit} · ${bytes(total)}` +
      (chosen.length ? ` · 已选 ${chosen.length} ${unit}（${bytes(chosen.reduce((n, r) => n + r.size, 0))}）` : "") +
      (this.disk ? ` · 本机剩余 ${bytes(this.disk.free_bytes)}` : "");
    this.transferButtons();
    $("localDelete").disabled = !selected.size;
    $("localPlay").disabled = !selected.size;
    $("localPlay").title = raw ? "在“回放与标注”页打开勾选的第一条录制" : "在本页下方的播放器里回放勾选的第一个数据集";
    $("localDelete").textContent = selected.size ? `删除（${selected.size}）` : "删除";
  }
  async openRaw(name, keep = false) {
    if (this.rawOpen === name && !keep) {
      this.rawOpen = "";
      $("rawDetail").hidden = true;
      this.renderRaw();
      return;
    }
    this.rawOpen = name;
    if (!keep) this.renderRaw();
    const d = await this.api("/api/rawdata/" + encodeURIComponent(name)).catch((e) => {
      this.notice(e.message, true);
      return null;
    });
    if (!d || this.rawOpen !== name) return;
    const el = this.el,
      box = $("rawDetail");
    box.replaceChildren();
    const head = el("div", undefined, "panel-heading");
    head.append(el("h3", `${d.name} · ${bytes(d.size)}`));
    const close = el("button", "收起", "quiet");
    close.type = "button";
    close.onclick = () => this.openRaw(name);
    head.append(close);
    const body = el("div", undefined, "data-detail-body");
    const column = (title) => {
      const c = el("div", undefined, "data-detail-col");
      c.append(el("h4", title));
      body.append(c);
      return c;
    };
    const params = el("dl", undefined, "data-params");
    for (const [k, v] of Object.entries(d.params)) {
      const value =
        k === "开始时间(ns)" ? new Date(v / 1e6).toLocaleString("zh-CN", { hour12: false, timeZone: "Asia/Shanghai" }) : typeof v === "boolean" ? (v ? "是" : "否") : String(v);
      params.append(el("dt", k.replace("(ns)", "")), el("dd", value));
    }
    column("录制参数").append(params);
    const ratios = Object.entries(d.valid_ratios);
    if (ratios.length) {
      const grid = el("dl", undefined, "data-params");
      for (const [k, v] of ratios) {
        const dd = el("dd", `${(v * 100).toFixed(1)}%`);
        if (v < 0.95) dd.className = "warn-text";
        grid.append(el("dt", k), dd);
      }
      column("有效帧比例").append(grid);
    }
    const files = el("table", undefined, "data-files");
    for (const f of d.files.slice(0, 15)) {
      const tr = document.createElement("tr");
      tr.append(el("td", f.name), el("td", bytes(f.size)));
      files.append(tr);
    }
    if (d.files.length > 15) {
      const tr = document.createElement("tr");
      const rest = d.files.slice(15);
      tr.append(el("td", `其余 ${rest.length} 个文件`), el("td", bytes(rest.reduce((n, f) => n + f.size, 0))));
      files.append(tr);
    }
    column(`文件（${d.files.length} 个）`).append(files);
    box.append(head, body);
    const wasHidden = box.hidden;
    box.hidden = false;
    if (wasHidden && !keep) box.scrollIntoView({ behavior: "smooth", block: "nearest" });
  }

  // ---- NAS presence (已上传 tags) -----------------------------------------
  async loadPresent() {
    try {
      const r = await this.api("/api/nas/present");
      this.present = { raw: new Set(r.raw), datasets: new Set(r.datasets) };
    } catch {
      this.present = { raw: new Set(), datasets: new Set() };
    }
    this.renderRaw();
    this.onChange?.();
  }

  // ---- upload ------------------------------------------------------------
  uploading() {
    return !!this.uploadState?.running;
  }
  // → : into the NAS folder open on the right (the tab's own folder unless
  // the user went elsewhere).
  async upload(kind, names) {
    if (!names.length) return;
    if (!this.canUpload()) {
      this.notice("先在“NAS 连接”里配置好 NAS（容器里还要有 ssh 和 rsync）", true);
      return;
    }
    const folder = this.nasPath,
      where = `${this.settings.account}:${this.settings.root}${folder ? "/" + folder : ""}`;
    const here = new Set(this.nasEntries.map((e) => e.name));
    const already = names.filter((n) => here.has(n.split("/").pop()));
    const question =
      `把 ${names.length} 个${kind === "raw" ? "录制" : "数据集"}上传到\n${where}？` +
      (already.length ? `\n\n其中 ${already.length} 个这里已有同名文件夹：只补传有变化的文件，不会删除 NAS 上多出来的文件。` : "");
    if (!confirm(question)) return;
    try {
      this.uploadState = await this.api("/api/nas/upload", "POST", { kind, names, folder });
      this.renderUpload();
      this.pollUpload();
    } catch (e) {
      this.notice(e.message, true);
    }
  }
  // ← : the ticked NAS folders into this host, as recordings or datasets
  // depending on the open tab.
  async download() {
    const paths = [...this.nasSelected];
    if (!paths.length || !this.canUpload()) return;
    const kind = this.local === "raw" ? "raw" : "dataset";
    const what = kind === "raw" ? "录制（原始数据）" : "LeRobot 数据集";
    if (!confirm(`把 NAS 上勾选的 ${paths.length} 个文件夹作为${what}下载到本机？\n\n${paths.map((p) => p.split("/").pop()).join("、")}`))
      return;
    try {
      this.uploadState = await this.api("/api/nas/download", "POST", { kind, paths });
      this.renderUpload();
      this.pollUpload();
    } catch (e) {
      this.notice(e.message, true);
    }
  }
  async cancelUpload() {
    this.uploadState = await this.api("/api/nas/upload", "DELETE");
    this.renderUpload();
  }
  async pollUpload() {
    clearTimeout(this.uploadTimer);
    try {
      this.uploadState = await this.api("/api/nas/upload");
    } catch {
      return;
    }
    this.renderUpload();
    if (this.uploadState.running) this.uploadTimer = setTimeout(() => this.pollUpload(), 700);
  }
  renderUpload() {
    const u = this.uploadState;
    if (!u || (!u.running && !u.id)) return;
    const bar = $("uploadBar");
    // A finished upload from before this page was opened stays out of the way.
    if (!u.running && this.uploadShown !== u.id && bar.hidden) return;
    bar.hidden = false;
    const percent = Math.round((u.fraction || 0) * 100);
    $("uploadFill").style.width = percent + "%";
    $("uploadFill").className = "progress-fill" + (u.error ? " error" : u.cancelled ? " warn" : "");
    $("uploadCancel").hidden = !u.running;
    $("uploadClose").hidden = u.running;
    const what = u.kind === "raw" ? "录制" : "数据集",
      down = u.direction === "download",
      verb = down ? "下载" : "上传",
      route = down ? `${u.account} → 本机` : `本机 → ${u.account}:${u.target}`;
    bar.classList.toggle("download", down);
    if (u.running) {
      $("uploadTitle").textContent = `正在${verb}${what} · ${percent}%`;
      $("uploadDetail").textContent =
        `${u.index + 1} / ${u.names.length} · ${u.current} · ${u.percent}%` + (u.speed ? ` · ${u.speed}` : "") + ` · ${route}`;
    } else {
      $("uploadTitle").textContent = u.error ? `${verb}失败` : u.cancelled ? `${verb}已取消` : `${verb}完成`;
      $("uploadDetail").textContent = u.error
        ? u.error + (u.done.length ? `（已完成 ${u.done.length} 个）` : "")
        : `${u.done.length} 个${what}已${verb} · ${route}`;
      if (this.uploadShown === u.id && !this.uploadFinished?.has(u.id)) {
        (this.uploadFinished ||= new Set()).add(u.id);
        if (!u.error && !u.cancelled) this.notice(`${u.done.length} 个${what}已${down ? "下载到本机" : "上传到 NAS"}`);
        if (down) {
          this.nasSelected.clear();
          if (u.kind === "raw") Promise.all([this.loadRaw(), this.hooks.refreshRecords()]).catch(() => {});
          else this.hooks.refreshDatasets().catch(() => {});
        } else this.loadPresent();
        if (this.settings?.configured) this.listNas(this.nasPath);
      }
    }
    if (u.running) this.uploadShown = u.id;
    this.rawSummary();
  }

  // ---- NAS files ---------------------------------------------------------
  nasEmpty(text) {
    $("nasList").replaceChildren(this.el("div", text, "empty-state"));
    $("nasCrumbs").replaceChildren();
    $("nasSpace").textContent = "";
    this.nasSelected.clear();
    this.nasButtons();
  }
  async listNas(path) {
    $("nasList").classList.add("loading");
    try {
      const r = await this.api("/api/nas/list?path=" + encodeURIComponent(path || ""));
      this.nasPath = r.path;
      this.nasEntries = r.entries;
      this.nasSelected.clear();
      $("nasSpace").textContent = r.space ? `剩余 ${bytes(r.space.free_bytes)} / 共 ${bytes(r.space.total_bytes)}` : "";
      this.renderNas();
    } catch (e) {
      if (path) return this.listNas("");
      this.nasEmpty(e.message);
    } finally {
      $("nasList").classList.remove("loading");
    }
  }
  renderNas() {
    const el = this.el,
      crumbs = $("nasCrumbs");
    crumbs.replaceChildren();
    const parts = this.nasPath ? this.nasPath.split("/") : [];
    const top = el("button", this.settings.root, "quiet crumb");
    top.type = "button";
    top.onclick = () => this.listNas("");
    crumbs.append(top);
    parts.forEach((part, i) => {
      crumbs.append(el("span", "/", "crumb-sep"));
      const b = el("button", part, "quiet crumb");
      b.type = "button";
      b.onclick = () => this.listNas(parts.slice(0, i + 1).join("/"));
      crumbs.append(b);
    });
    crumbs.scrollLeft = crumbs.scrollWidth; // the deepest folder in view
    $("nasUp").disabled = !this.nasPath;
    const list = $("nasList");
    list.replaceChildren();
    if (!this.nasEntries.length) list.append(el("div", "这个文件夹是空的。", "empty-state"));
    for (const entry of this.nasEntries) {
      const path = join(this.nasPath, entry.name);
      const row = el("div", undefined, "data-row nas-row");
      row.setAttribute("role", "option");
      const box = document.createElement("input");
      box.type = "checkbox";
      box.setAttribute("aria-label", "选择 " + entry.name);
      box.checked = this.nasSelected.has(path);
      box.onclick = (e) => {
        e.stopPropagation();
        if (box.checked) this.nasSelected.add(path);
        else this.nasSelected.delete(path);
        this.nasButtons();
      };
      const name = el("span", undefined, "nas-name");
      name.append(el("span", entry.type === "dir" ? "▸" : entry.type === "link" ? "↪" : "·", "nas-icon"), el("span", entry.name));
      if (entry.type === "dir") {
        name.classList.add("dir");
        row.ondblclick = () => this.listNas(path);
        name.onclick = (e) => {
          e.stopPropagation();
          this.listNas(path);
        };
        name.title = "进入文件夹";
      }
      let size;
      if (entry.type === "dir") {
        size = el("button", entry.size != null ? bytes(entry.size) : "计算大小", "quiet nas-size-button");
        size.type = "button";
        size.onclick = async (e) => {
          e.stopPropagation();
          size.disabled = true;
          size.textContent = "计算中…";
          try {
            const r = await this.api("/api/nas/size?path=" + encodeURIComponent(path));
            entry.size = r.size;
            size.textContent = bytes(r.size);
          } catch (err) {
            size.textContent = "计算大小";
            this.notice(err.message, true);
          } finally {
            size.disabled = false;
          }
        };
      } else size = el("span", bytes(entry.size), "data-size");
      const actions = el("span", undefined, "nas-row-actions");
      for (const [label, fn, cls] of [
        ["重命名", () => this.rename(path, entry.name), "quiet"],
        ["移动", () => this.move([path]), "quiet"],
        ["删除", () => this.remove([path]), "quiet delete-action"],
      ]) {
        const b = el("button", label, cls);
        b.type = "button";
        b.onclick = (e) => {
          e.stopPropagation();
          fn();
        };
        actions.append(b);
      }
      row.onclick = () => box.click();
      row.append(box, name, el("span", when(entry.mtime), "nas-time"), size, actions);
      list.append(row);
    }
    this.nasButtons();
  }
  nasButtons() {
    this.transferButtons();
    $("nasMoveSelected").disabled = !this.nasSelected.size;
    $("nasDeleteSelected").disabled = !this.nasSelected.size;
    $("nasMoveSelected").textContent = this.nasSelected.size ? `移动（${this.nasSelected.size}）` : "移动";
    $("nasDeleteSelected").textContent = this.nasSelected.size ? `删除（${this.nasSelected.size}）` : "删除";
  }
  // The small form dialog for new folder / rename / move.
  ask({ title, body, folder, name, go }) {
    return new Promise((resolve) => {
      $("nasMoveTitle").textContent = title;
      $("nasMoveBody").textContent = body || "";
      $("nasMoveBody").hidden = !body;
      $("nasMoveFolderField").hidden = folder === undefined;
      $("nasMoveNameField").hidden = name === undefined;
      $("nasMoveFolder").value = folder ?? "";
      $("nasMoveName").value = name ?? "";
      $("nasMoveGo").textContent = go;
      const dialog = $("nasMoveDialog");
      const finish = (value) => {
        dialog.onclose = null;
        $("nasMoveGo").onclick = null;
        if (dialog.open) dialog.close();
        resolve(value);
      };
      $("nasMoveGo").onclick = () =>
        finish({ folder: $("nasMoveFolder").value.trim().replace(/^\/+|\/+$/g, ""), name: $("nasMoveName").value.trim() });
      dialog.onclose = () => finish(null);
      for (const input of [$("nasMoveFolder"), $("nasMoveName")])
        input.onkeydown = (e) => {
          if (e.key === "Enter") {
            e.preventDefault();
            $("nasMoveGo").click();
          }
        };
      dialog.showModal();
      (name !== undefined ? $("nasMoveName") : $("nasMoveFolder")).select();
    });
  }
  async mkdir() {
    const r = await this.ask({ title: "新建文件夹", body: `在 ${join(this.settings.root, this.nasPath)} 下新建`, name: "", go: "新建" });
    if (!r || !r.name) return;
    try {
      await this.api("/api/nas/mkdir", "POST", { path: join(this.nasPath, r.name) });
      await this.listNas(this.nasPath);
    } catch (e) {
      this.notice(e.message, true);
    }
  }
  async rename(path, current) {
    const r = await this.ask({ title: "重命名", body: current, name: current, go: "重命名" });
    if (!r || !r.name || r.name === current) return;
    try {
      await this.api("/api/nas/move", "POST", { paths: [path], folder: this.nasPath, name: r.name });
      await this.listNas(this.nasPath);
      this.loadPresent();
    } catch (e) {
      this.notice(e.message, true);
    }
  }
  async move(paths) {
    if (!paths.length) return;
    const r = await this.ask({
      title: `移动 ${paths.length} 项`,
      body: paths.map((p) => p.split("/").pop()).join("、"),
      folder: this.nasPath,
      go: "移动",
    });
    if (!r) return;
    try {
      const done = await this.api("/api/nas/move", "POST", { paths, folder: r.folder });
      this.notice(`已移动 ${done.moved} 项到 ${join(this.settings.root, r.folder)}`);
      await this.listNas(this.nasPath);
      this.loadPresent();
    } catch (e) {
      this.notice(e.message, true);
    }
  }
  remove(paths) {
    if (!paths.length) return;
    const list = $("nasDeleteList");
    list.replaceChildren();
    for (const p of paths.slice(0, 20)) list.append(this.el("li", join(this.settings.root, p)));
    if (paths.length > 20) list.append(this.el("li", `……共 ${paths.length} 项`));
    $("nasDeleteAccount").textContent = this.settings.account;
    $("nasDeleteConfirm").value = "";
    $("nasDeleteGo").disabled = true;
    $("nasDeleteGo").onclick = async () => {
      $("nasDeleteGo").disabled = true;
      try {
        const r = await this.api("/api/nas/delete", "POST", { paths, confirm: $("nasDeleteConfirm").value.trim() });
        $("nasDeleteDialog").close();
        this.notice(`已从 NAS 删除 ${r.deleted} 项`);
        await this.listNas(this.nasPath);
        this.loadPresent();
      } catch (e) {
        this.notice(e.message, true);
        $("nasDeleteGo").disabled = false;
      }
    };
    $("nasDeleteDialog").showModal();
    $("nasDeleteConfirm").focus();
  }
}

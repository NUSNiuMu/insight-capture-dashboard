const $ = (id) => document.getElementById(id);
const make = (tag, text, cls) => {
  const e = document.createElement(tag);
  if (text !== undefined) e.textContent = text;
  if (cls) e.className = cls;
  return e;
};
function describeCalEntry(e) {
  if (e.error === "duplicate angle")
    return `错误：标定角度重复（${e.angle_degree?.toFixed(2)}°）`;
  if (e.error) return `错误：${e.error}`;
  if (e.info === "point added")
    return `第 ${e.index + 1} 点：角度 ${e.angle_degree?.toFixed(2)}° → 开合度 ${e.opening_mm?.toFixed(1)}mm`;
  if (e.info === "calibration saved") return `标定已保存，共 ${e.points} 点`;
  if (e.info === "calibration loaded from flash")
    return `已加载 flash 标定（${e.points} 点）`;
  if (e.info === "using default calibration")
    return `使用默认标定（${e.points} 点）`;
  return e.info || JSON.stringify(e);
}
// How a capture.status() source_states key is named in the alerts line.
function sourceLabel(key) {
  if (key === "edge") return "RDK 板子";
  if (key === "sync") return "板子录制拷贝";
  if (key.startsWith("serial/"))
    return "编码器串口 " + (Number(key.split("/")[1]) + 1);
  return key.replace("image/", "").replace("vio/head", "Insight9 VIO");
}
export class DevicePanel {
  constructor(api) {
    this.api = api;
    this.data = null;
    this.status = null;
    this.busy = false;
    this.dirty = false;
    this.calibrating = {};
    this.calAfter = {};
    this.calEntries = {};
    this.calAngle = {};
    $("scanDevices").onclick = () => this.scan();
    $("releaseDevices").onclick = () => this.setConnected(!!this.status?.peripherals_released);
    $("devicePanel").addEventListener("toggle", () => {
      if ($("devicePanel").open && !this.data) this.scan();
    });
    $("deviceForm").addEventListener("input", () => {
      this.dirty = true;
      $("deviceMessage").textContent = "选择尚未应用";
    });
    $("deviceForm").onsubmit = async (e) => {
      e.preventDefault();
      this.busy = true;
      this.update(this.status);
      $("deviceMessage").textContent = "正在切换设备…";
      try {
        this.data = await this.api("/api/devices", "POST", this.bindings());
        this.dirty = false;
        this.render();
        $("deviceMessage").textContent =
          "设备选择已保存，正在连接；插入设备后会自动恢复。";
      } catch (error) {
        $("deviceMessage").textContent = error.message;
      } finally {
        this.busy = false;
        this.update(this.status);
      }
    };
  }
  // 释放外设 / 连接外设: the cameras and encoders closed for other programs, or opened again.
  async setConnected(connected) {
    if (
      !connected &&
      !confirm("释放相机和编码器？释放后其他程序可以打开它们，这里不再有相机画面和夹爪开合，也不能录制，直到点“连接外设”。")
    )
      return;
    this.busy = true;
    this.update(this.status);
    $("deviceMessage").textContent = connected ? "正在连接外设…" : "正在释放外设…";
    try {
      const result = await this.api("/api/devices/connection", "POST", { connected });
      this.status = { ...this.status, peripherals_released: result.peripherals_released };
      $("deviceMessage").textContent = result.peripherals_released
        ? "相机和编码器已释放，其他程序可以使用。"
        : "已重新连接外设，插着的设备会自动恢复。";
    } catch (error) {
      $("deviceMessage").textContent = error.message;
    } finally {
      this.busy = false;
      this.update(this.status);
    }
  }
  async scan() {
    const draft = this.dirty && this.data ? this.bindings() : null;
    this.busy = true;
    this.update(this.status);
    $("deviceMessage").textContent = "正在扫描…";
    try {
      this.data = await this.api("/api/devices");
      if (draft) this.data.bindings = draft;
      this.render();
      const a = this.data.available;
      // Edge mode: the devices are the RDK X5 board's, scanned there.
      $("deviceMessage").textContent =
        `${this.status?.edge ? "板子上" : ""}找到 ${a.video.length} 个视频端口、${a.serial.length} 个串口${draft ? "；保留未应用选择" : ""}`;
    } catch (e) {
      $("deviceMessage").textContent = e.message;
    } finally {
      this.busy = false;
      this.update(this.status);
    }
  }
  select(kind, current) {
    const select = make("select");
    select.dataset.kind = kind;
    const rows = this.data.available[kind];
    if (kind === "serial") select.add(new Option("暂不连接编码器", ""));
    for (const row of rows)
      select.add(
        new Option(
          `${row.label} · ${row.node}${row.stable ? " · 固定标识" : ""}${row.error ? " · 权限/查询异常" : ""}`,
          row.device,
        ),
      );
    const match = rows.find((r) => r.device === current || r.node === current);
    if (current && !match)
      select.add(new Option(`${current} · 当前未发现，等待重连`, current));
    select.value = match?.device || current || "";
    return select;
  }
  row(label, select, key) {
    const d = make("div", undefined, "device-row"),
      l = make("label", label);
    const id = "binding-" + key.replace("/", "-");
    select.id = id;
    l.htmlFor = id;
    d.append(l, select);
    return d;
  }
  // Exposure of one camera (name) or of all of them ("all"): automatic, or
  // fixed at exposure_time_absolute, which UVC counts in 0.1 ms.
  exposureRow(item, name) {
    const row = make("div", undefined, "rgb-options exposure-options"),
      label = make("label", "曝光"),
      value = make("input"),
      ms = make("span"),
      auto = make("input"),
      autoLabel = make("label", "自动");
    value.type = "number";
    value.min = 1;
    value.max = 10000;
    value.step = 1;
    value.id = "exposure-" + name;
    value.dataset.exposure = name;
    value.value = item.exposure_time_absolute ?? 156;
    value.title = "单位 0.1 ms：156 = 15.6 ms，数值越小画面越暗";
    label.htmlFor = value.id;
    auto.type = "checkbox";
    auto.id = "auto-exposure-" + name;
    auto.dataset.autoExposure = name;
    // Without the field the driver keeps its own setting, normally automatic.
    auto.checked = item.auto_exposure !== false;
    autoLabel.htmlFor = auto.id;
    const show = () => {
      value.disabled = auto.checked || this.locked();
      ms.textContent = auto.checked ? "× 0.1 ms（自动时不用）" : `× 0.1 ms = ${(Number(value.value) / 10).toFixed(1)} ms`;
    };
    auto.addEventListener("change", show);
    value.addEventListener("input", show);
    show();
    row.append(label, value, ms, auto, autoLabel);
    return row;
  }
  locked() {
    return this.busy || !!this.status?.recording || !this.status;
  }
  render() {
    if (!this.data) return;
    $("deviceFields").replaceChildren();
    const cameras = this.data.bindings.rgb.filter((item) => item.device);
    if (cameras.length > 1) {
      // The same light reaches every camera: set them all at once.
      const all = make("div", undefined, "device-row exposure-all"),
        fill = make("button", `填到 ${cameras.length} 路相机`),
        row = this.exposureRow(cameras[0], "all");
      fill.type = "button";
      fill.dataset.fillExposure = "";
      fill.onclick = () => {
        for (const item of cameras) {
          const auto = $("auto-exposure-" + item.name),
            value = $("exposure-" + item.name);
          if (!auto || !value) continue;
          auto.checked = $("auto-exposure-all").checked;
          value.value = $("exposure-all").value;
          auto.dispatchEvent(new Event("change", { bubbles: true }));
          value.dispatchEvent(new Event("input", { bubbles: true }));
        }
      };
      row.append(fill);
      all.append(
        make("label", "RGB 相机曝光（一起设）"),
        row,
        make("small", "换了场地或灯光后在这里调：画面发白就把数值调小；填到每一路后点「应用设备选择」，相机会重新打开一下。"),
      );
      $("deviceFields").append(all);
    }
    for (const item of this.data.bindings.rgb) {
      const select = this.select("video", item.device);
      select.dataset.name = item.name;
      const original = this.data.default_rgb.find((x) => x.name === item.name);
      const topic = item.topic || original?.topic;
      if (topic) {
        const option = new Option(`ROS · ${topic}`, "ros");
        option.dataset.topic = topic;
        select.insertBefore(option, select.firstChild);
        if (!item.device) select.value = "ros";
      }
      const d = this.row(
        item.name === "rgb_left"
          ? "左侧 RGB"
          : item.name === "rgb_right"
            ? "右侧 RGB"
            : item.name,
        select,
        item.name,
      );
      d.append(
        make("small", "优先固定设备标识；无标识的端口变号后，请重新扫描选择。"),
      );
      const extra = make("div", undefined, "rgb-options"),
        fps = make("input"),
        fpsLabel = make("label", "帧率");
      fps.type = "number";
      fps.min = 1;
      fps.max = 120;
      fps.value = item.fps ?? 30;
      fps.dataset.fps = item.name;
      fps.id = "fps-" + item.name;
      fpsLabel.htmlFor = fps.id;
      extra.append(fpsLabel, fps, make("span", "Hz"));
      d.append(extra, this.exposureRow(item, item.name));
      $("deviceFields").append(d);
    }
    for (let i = 0; i < 2; i++) {
      const item = this.data.bindings.serial[i] || {},
        select = this.select("serial", item.device);
      select.dataset.index = i;
      const d = this.row(`编码器串口 ${i + 1}`, select, "serial" + i),
        extra = make("div", undefined, "serial-options");
      d.classList.add("serial-row"); // UMI encoders: hidden in teleop mode
      const baud = make("input");
      baud.type = "number";
      baud.min = 300;
      baud.max = 4000000;
      baud.value = item.baudrate || 115200;
      baud.dataset.baud = i;
      baud.id = "baud" + i;
      const label = make("label", "波特率");
      label.htmlFor = baud.id;
      const hands = make("select");
      hands.dataset.hands = i;
      hands.id = "serialHands" + i;
      for (const [value, text] of [
        ["both", "双手（同一串口）"],
        ["left", "左手"],
        ["right", "右手"],
      ])
        hands.add(new Option(text, value));
      hands.value = item.hands || (i ? "right" : "both");
      const hl = make("label", "数据通道");
      hl.htmlFor = hands.id;
      extra.append(label, baud, hl, hands);
      d.append(extra);
      d.append(this.calibrationPanel(i));
      $("deviceFields").append(d);
    }
  }
  calibrationPanel(i) {
    const panel = make("div", undefined, "cal-panel"),
      title = make("strong", "夹爪标定"),
      start = make("button", "开始标定"),
      openingLabel = make("label", "开合度 (mm)"),
      opening = make("input"),
      record = make("button", "记录点"),
      restart = make("button", "重新标定"),
      angle = make("span", "—", "cal-angle"),
      log = make("div", undefined, "cal-log");
    opening.type = "number";
    opening.step = "10";
    start.type = "button";
    record.type = "button";
    restart.type = "button";
    start.onclick = () =>
      this.calibrating[i] ? this.endCalibration(i) : this.startCalibration(i);
    record.onclick = () => this.recordPoint(i, Number(opening.value));
    restart.onclick = () => this.restartCalibration(i);
    const row = make("div", undefined, "cal-row");
    row.append(openingLabel, opening, record, restart, angle);
    panel.append(title, start, row, log);
    panel.dataset.cal = i;
    this.renderCalibrationState(i, panel);
    return panel;
  }
  renderCalibrationState(i, panel) {
    panel ??= document.querySelector(`.cal-panel[data-cal="${i}"]`);
    if (!panel) return;
    const active = !!this.calibrating[i];
    const [start, row, log] = [
      panel.children[1],
      panel.children[2],
      panel.children[3],
    ];
    const locked = this.busy || !!this.status?.recording;
    start.disabled = locked;
    start.textContent = active ? "退出标定并保存" : "开始标定";
    for (const el of row.querySelectorAll("input,button"))
      el.disabled = !active || locked;
    row.querySelector(".cal-angle").textContent = this.calAngle[i]
      ? `当前角度 ${this.calAngle[i].toFixed(2)}°`
      : active
        ? "等待角度读数"
        : "";
    const entries = this.calEntries[i] || [];
    log.replaceChildren(
      ...entries
        .slice(-8)
        .map((e) =>
          make("div", describeCalEntry(e), e.error ? "cal-log-error" : "cal-log-info"),
        ),
    );
    log.scrollTop = log.scrollHeight;
  }
  async startCalibration(i) {
    this.calibrating[i] = true;
    this.calAfter[i] = 0;
    this.calEntries[i] = [];
    this.calAngle[i] = null;
    this.renderCalibrationState(i);
    try {
      await this.api(`/api/serial/${i}/command`, "POST", {
        command: "start_cal",
      });
      this.pollCalibration(i);
    } catch (e) {
      this.calibrating[i] = false;
      $("deviceMessage").textContent = e.message;
    }
    this.renderCalibrationState(i);
  }
  async restartCalibration(i) {
    this.calEntries[i] = [];
    this.calAngle[i] = null;
    try {
      await this.api(`/api/serial/${i}/command`, "POST", {
        command: "start_cal",
      });
    } catch (e) {
      $("deviceMessage").textContent = e.message;
    }
    this.renderCalibrationState(i);
  }
  async recordPoint(i, value) {
    try {
      await this.api(`/api/serial/${i}/command`, "POST", {
        command: "opening_mm",
        value,
      });
    } catch (e) {
      $("deviceMessage").textContent = e.message;
    }
  }
  async endCalibration(i) {
    try {
      await this.api(`/api/serial/${i}/command`, "POST", {
        command: "end_cal",
      });
    } catch (e) {
      $("deviceMessage").textContent = e.message;
    }
    // Stays in calibrating state until the log confirms a save (or a
    // rejection, e.g. too few points) — the firmware keeps calMode on
    // failure and silently continues using the previous calibration.
    this.renderCalibrationState(i);
  }
  async pollCalibration(i) {
    if (!this.calibrating[i]) return;
    try {
      const r = await this.api(
        `/api/serial/${i}/log?after=${this.calAfter[i] || 0}`,
      );
      if (r.entries.length) {
        this.calEntries[i] = [...(this.calEntries[i] || []), ...r.entries];
        this.calAfter[i] = r.entries[r.entries.length - 1].seq;
        if (r.entries.some((e) => e.info === "calibration saved"))
          this.calibrating[i] = false;
      }
      if (r.angle) this.calAngle[i] = r.angle.angle_degree;
      this.renderCalibrationState(i);
    } catch {
      // Transient poll failures are retried on the next tick.
    }
    if (this.calibrating[i]) setTimeout(() => this.pollCalibration(i), 150);
  }
  bindings() {
    const result = { rgb: [], serial: [] };
    for (const item of this.data.bindings.rgb) {
      const select = [
          ...$("deviceFields").querySelectorAll("select[data-name]"),
        ].find((s) => s.dataset.name === item.name),
        next = { ...item };
      if (select.value === "ros") {
        next.topic = select.selectedOptions[0].dataset.topic;
        delete next.device;
      } else {
        next.device = select.value;
        delete next.topic;
        delete next.compressed;
        const fps = $("deviceFields").querySelector(
          `input[data-fps="${item.name}"]`,
        );
        if (fps) next.fps = Number(fps.value);
        const auto = $("auto-exposure-" + item.name),
          exposure = $("exposure-" + item.name);
        if (auto && exposure) {
          next.auto_exposure = auto.checked;
          next.exposure_time_absolute = Math.round(Number(exposure.value));
        }
      }
      result.rgb.push(next);
    }
    for (const select of $("deviceFields").querySelectorAll(
      "select[data-index]",
    )) {
      if (!select.value) continue;
      const i = Number(select.dataset.index);
      result.serial.push({
        ...this.data.bindings.serial[i],
        device: select.value,
        baudrate: Number($("baud" + i).value),
        hands: $("serialHands" + i).value,
      });
    }
    return result;
  }
  update(status) {
    this.status = status;
    $("scanDevices").disabled = this.busy || !status;
    const released = !!status?.peripherals_released;
    // Split mode: the devices are on the board, nothing here to release.
    $("releaseDevices").hidden = !status || !!status.edge;
    $("releaseDevices").textContent = released ? "连接外设" : "释放外设";
    $("releaseDevices").classList.toggle("primary", released);
    $("releaseDevices").disabled =
      this.busy || !status || !!status.recording || status.reconfiguring;
    $("applyDevices").disabled =
      this.busy ||
      !status ||
      !!status.recording ||
      status.reconfiguring ||
      !this.data;
    for (const e of $("deviceFields").querySelectorAll("input,select,button[data-fill-exposure]"))
      e.disabled = this.busy || !!status?.recording || !status;
    // A fixed exposure value only counts while automatic is off.
    for (const e of $("deviceFields").querySelectorAll("input[data-exposure]"))
      e.disabled ||= !!$("auto-exposure-" + e.dataset.exposure)?.checked;
    this.renderCalibrationState(0);
    this.renderCalibrationState(1);
    $("deviceHint").textContent = released
      ? "相机和编码器已释放给其他程序（重启后仍保持）；录制前请点“连接外设”。"
      : status?.recording
        ? "录制中仍会自动重连；更换绑定请先停止录制。"
        : "自动重连已启用。更换设备绑定请先停止录制。";
    // Teleop takes gripper width and poses from the arm state stream: the UMI
    // encoders and VIO are not used, so their faults are not shown.
    const teleop = status?.capture_mode === "teleop";
    $("deviceSummary").textContent = teleop
      ? "扫描相机，重新选择输入"
      : "扫描相机与编码器，重新选择输入";
    const faults = Object.entries(status?.source_states || {})
      .filter(([key, s]) => s.state !== "ready" && !(teleop && /^(serial|vio)\//.test(key)))
      .map(([key, s]) => `${sourceLabel(key)}：${s.message}`);
    const text = faults.join("；");
    if ($("sourceAlerts").textContent !== text)
      $("sourceAlerts").textContent = text;
    $("sourceAlerts").hidden =
      !text || document.body.dataset.mode !== "capture";
  }
}

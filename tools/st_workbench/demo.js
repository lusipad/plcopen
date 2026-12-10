import { GantryView } from "./demo_view.js";

const offlineRuntime = globalThis.plcopenOfflineRuntime;
const byId = id => document.getElementById(id);
const source = byId("source");
const highlight = byId("highlight");
const gutter = byId("gutter");
const view = new GantryView(byId("gantry"));
const seek = byId("seek");
const scope = byId("scope");
const tabs = [...document.querySelectorAll('[role="tab"]')];
const cycleLimit = 10000;
const defaultMachine = { x: 114, y: 78, z: 32, width: 82, depth: 54, left: 9, right: 105, fixtureY: 37 };
const machineFields = Object.keys(defaultMachine);
const machineDialog = byId("machine-dialog");
const machineForm = byId("machine-form");
const exampleDialog = byId("example-dialog");
const modelDialog = byId("model-dialog");
const modelForm = byId("model-form");
const modelCanvas = byId("model-canvas");
const modelView = new GantryView(modelCanvas);
modelView.setView("xy");
let machine = { ...defaultMachine };
let model = null;
const fixtureFields = ["left", "right", "fixtureY"];
const machineBounds = Object.fromEntries(machineFields.map(field => {
  const input = machineForm.elements.namedItem(field);
  return [field, [Number(input.min), Number(input.max)]];
}));
const modelCoordinates = [
  "partX", "partY", "partSensorX", "partSensorY", "closedSensorX", "closedSensorY", "openSensorX", "openSensorY",
];
const defaultBindings = { partBit: 2, closedBit: 3, openBit: 4, clampBit: 0 };
const modelFields = [...modelCoordinates, ...Object.keys(defaultBindings)];
const sensorBits = [2, 3, 4, 6, 7];
const clampBits = [0, 6, 7];
const symbolBindings = { partpresent: "partBit", clampclosed: "closedBit", clampopened: "openBit", clampcmd: "clampBit" };
for (const field of Object.keys(defaultBindings)) {
  const output = field === "clampBit";
  const bits = output ? clampBits : sensorBits;
  modelForm.elements.namedItem(field).replaceChildren(...bits.map(bit => new Option(`%${output ? "Q" : "I"}X0.${bit}`, bit)));
}
const projectFormat = "plcopen-gantry-project";
const projectVersion = 1;
const projectSizeLimit = 512 * 1024;
const stSizeLimit = 64 * 1024;
let savedProject = "";
let clampStart = null, clampResult = null, previousClampResult = null;
let sample = "", fileName = "龙门轮廓.st", compiledSource = null, token = null;
let revision = 0, breakpoint = 0, acceptedBreakpoint = 0, activeLine = 0, errorLine = 0;
let busy = false, running = false, halted = false, completed = false, initialized = false;
let rows = [[0, 0, 0, 0]], cursor = 0, snapshot = {};
let currentTab = "watch", lastSegment, runTimer;
const eventList = byId("events");
const motionKeys = ["X", "Y", "Z"];
const colors = ["#68d4ff", "#70e3b2", "#ffcb82"];
const isGantryProgram = () => /^\s*PROGRAM\s+GantryDemo\b/im.test(source.value);
const signals = [
  ["%IX0.0", "StartPulse", "启动按钮"], ["%IX0.1", "StopPulse", "停止按钮"],
  ["%IX0.2", "PartPresent", "工件到位"], ["%IX0.3", "ClampClosed", "夹紧到位"],
  ["%IX0.4", "ClampOpened", "松开到位"], ["%IX0.5", "ResetPulse", "报警复位"],
  ["%QX0.0", "ClampCmd", "夹紧指令"],
  ["%QX0.1", "ContourActive", "轮廓运行"], ["%QX0.2", "CycleDone", "循环完成"],
  ["%QX0.3", "CycleHeld", "循环保持"], ["%QX0.4", "AlarmClampTimeout", "夹紧超时"],
  ["%QX0.5", "AlarmClampFeedback", "反馈丢失"],
];
const contourActive = 2, cycleHeld = 8;
const bindingBit = (field, layout = model) => layout?.[field] ?? defaultBindings[field];
const bindingMask = field => 1 << bindingBit(field);
const bindingAddress = (field, layout = model) => `%${field === "clampBit" ? "Q" : "I"}X0.${bindingBit(field, layout)}`;
const signalAddress = (address, name) => {
  const field = symbolBindings[name.toLowerCase()];
  return field ? bindingAddress(field) : address;
};
const alarms = [
  { mask: 16, code: 101, label: "夹紧到位超时" },
  { mask: 32, code: 102, label: "轮廓中夹紧反馈丢失" },
];
const alarmFrom = outputs => alarms.find(alarm => outputs & alarm.mask);
let ioHistory = [], cellRequest = null, lastAlarm = null;
const cellControls = byId("cell-controls");
const signalCanvas = byId("signals");
const signalLeft = 127;
const signalRight = 24;
const phaseNames = { 10: "等待工件到位", 20: "夹具闭合中", 30: "走矩形轮廓", 40: "夹具松开中", 50: "工件循环完成" };
const activeSignal = (sample, address) => Boolean((sample?.[address[1] === "I" ? 1 : 2] ?? 0) & (1 << Number(address.at(-1))));
const signalCards = signals.map(([address, name, label]) => {
  const button = document.createElement("button"), heading = document.createElement("span");
  const location = document.createElement("code"), value = document.createElement("output");
  button.type = "button";
  button.className = "io-signal";
  button.dataset.address = address;
  button.title = name + " · 点击跳到 ST 声明";
  heading.textContent = label;
  location.textContent = address + " " + name;
  button.append(heading, location, value);
  button.onclick = () => {
    const boundAddress = signalAddress(address, name);
    const line = source.value.split("\n").findIndex(row => row.toUpperCase().includes(boundAddress) && row.toLowerCase().includes(name.toLowerCase()));
    if (line >= 0) jump(line + 1);
  };
  byId("io-signals").append(button);
  return [button, value, location];
});

const status = (title, detail, tone = "pause") => {
  byId("status").textContent = title;
  byId("detail").textContent = detail;
  byId("state-dot").dataset.tone = tone;
};

function record(message, tick = snapshot.tick ?? 0) {
  const item = document.createElement("li");
  const time = document.createElement("time");
  time.textContent = "周期 " + tick;
  item.append(time, document.createTextNode(message));
  eventList.prepend(item);
  if (eventList.childElementCount > 80) eventList.lastChild.remove();
}

function tab(name, focus = false) {
  currentTab = name;
  for (const button of tabs) {
    const selected = button.id === "tab-" + name;
    button.setAttribute("aria-selected", selected);
    button.tabIndex = selected ? 0 : -1;
    byId(button.getAttribute("aria-controls")).hidden = !selected;
    if (selected && focus) button.focus();
  }
  if (name === "io" || name === "signals") drawIo();
  else byId("inspect-info").textContent = { watch: "当前扫描", scope: "指令位置 · 长度单位", log: "本次会话", diagnostics: "源码行列" }[name];
  if (name === "scope") drawScope();
}

function rowColumn() {
  const previous = source.value.slice(0, source.selectionStart).split("\n");
  return [previous.length, [...previous.at(-1)].length + 1];
}

function syncEditor() {
  highlight.scrollTop = source.scrollTop;
  highlight.scrollLeft = source.scrollLeft;
  if (gutter.firstElementChild) gutter.firstElementChild.style.transform = `translateY(-${source.scrollTop}px)`;
  const [line, column] = rowColumn();
  byId("line-position").textContent = `行 ${line} · 列 ${column}`;
}

const stTokens = /\(\*[\s\S]*?(?:\*\)|$)|\/\/[^\n]*|'(?:\$[\s\S]|[^'])*'|\b(?:PROGRAM|END_PROGRAM|VAR(?:_INPUT|_OUTPUT|_IN_OUT|_TEMP|_CONSTANT)?|END_VAR|IF|THEN|ELSE|ELSIF|END_IF|CASE|OF|END_CASE|FOR|DO|TO|END_FOR|WHILE|END_WHILE|RETURN|AND|OR|NOT|TRUE|FALSE|BOOL|INT|DINT|REAL|LREAL|GROUP_REF|AXIS_REF|MC_\w*)\b|\b\d+(?:\.\d+)?\b/gi;
const escape = text => text.replaceAll("&", "&amp;").replaceAll("<", "&lt;").replaceAll(">", "&gt;");

function paintEditor() {
  const text = source.value;
  const html = [];
  let offset = 0;
  for (const match of text.matchAll(stTokens)) {
    const word = match[0];
    const type = word.startsWith("(*") || word.startsWith("//") ? "comment" : /^['0-9]/.test(word) ? "literal" : "kw";
    html.push(escape(text.slice(offset, match.index)));
    html.push(word.split("\n").map(part => `<span class="${type}">${escape(part)}</span>`).join("\n"));
    offset = match.index + word.length;
  }
  html.push(escape(text.slice(offset)));
  const lines = html.join("").split("\n");
  highlight.innerHTML = lines.map((line, index) => `<span class="${lineStyle(index + 1)}">${line || " "}</span>`).join("");
  const numbers = document.createElement("div");
  numbers.className = "gutter-inner";
  for (let n = 1; n <= lines.length; n++) {
    const button = document.createElement("button");
    button.type = "button";
    button.tabIndex = -1;
    button.dataset.line = n;
    button.textContent = n;
    button.title = "切换第 " + n + " 行断点";
    button.className = lineStyle(n) + (n === breakpoint ? " armed" : "");
    numbers.append(button);
  }
  gutter.replaceChildren(numbers);
  syncEditor();
}

function lineStyle(line) {
  return line === errorLine ? "statement-error" : line === activeLine ? "statement-active" : "";
}

function jump(line, column = 1) {
  const lines = source.value.split("\n");
  if (!line || line > lines.length) return;
  const before = lines.slice(0, line - 1).reduce((length, part) => length + part.length + 1, 0);
  const start = before + [...lines[line - 1]].slice(0, column - 1).join("").length;
  source.focus();
  source.setSelectionRange(start, start);
  const rowHeight = Number.parseFloat(getComputedStyle(source).lineHeight);
  if ((line - 1) * rowHeight < source.scrollTop || line * rowHeight > source.scrollTop + source.clientHeight - 20) {
    source.scrollTop = Math.max(0, (line - 4) * rowHeight);
  }
  syncEditor();
}

function diagnostics(items, show = false) {
  const issues = byId("issues");
  issues.replaceChildren();
  const lines = source.value.split("\n");
  for (const issue of items) {
    const { line, message } = issue;
    const remaining = (issue.column || 1) - 1;
    let bytes = 0, column = 1;
    for (const character of lines[line - 1] ?? "") {
      if (bytes >= remaining) break;
      bytes += new TextEncoder().encode(character).length;
      if (bytes <= remaining) column++;
    }
    const item = document.createElement("li");
    const button = document.createElement("button");
    button.type = "button";
    button.textContent = line ? `${line}:${column}  ${message}` : message;
    if (line) button.onclick = () => jump(line, column);
    else button.disabled = true;
    item.append(button);
    issues.append(item);
  }
  if (!items.length) {
    const item = document.createElement("li");
    item.textContent = "暂无诊断";
    issues.append(item);
  }
  errorLine = items[0]?.line ?? 0;
  paintEditor();
  if (show && items.length) {
    tab("diagnostics");
    jump(errorLine);
  }
}

async function api(route, data) {
  if (offlineRuntime) return offlineRuntime.request(route, data);
  const response = await fetch("/api/" + route, {
    method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(data),
  });
  return response.json();
}

async function command(text) {
  const reply = await api("command", { session: token, command: text });
  if (reply.tick !== undefined) updateSnapshot(reply);
  return reply;
}

function updateSnapshot(reply) {
  const follow = cursor === rows.length - 1;
  if (reply.tick === 0 && rows.length === 1 && reply.xyz) rows = [[0, ...reply.xyz]];
  if (reply.samples?.length) rows.push(...reply.samples);
  if (reply.io && !ioHistory.length) ioHistory = [[0, reply.io.inputs, reply.io.outputs, reply.io.clamp, reply.io.partPresent]];
  const clampCommand = bindingMask("clampBit"), clampClosed = bindingMask("closedBit");
  for (const sample of reply.ioSamples ?? []) {
    const previous = ioHistory.at(-1);
    if (!previous || previous[1] !== sample[1] || previous[2] !== sample[2]) {
      for (const [original, name] of signals) {
        const address = signalAddress(original, name);
        const on = activeSignal(sample, address);
        if (on !== activeSignal(previous, address)) record(`${address} ${name} → ${on ? "1" : "0"}`, sample[0]);
      }
    }
    const alarm = alarmFrom(sample[2]);
    if (alarm && !(previous?.[2] & alarm.mask)) {
      lastAlarm = { ...alarm, tick: sample[0] };
      record(`报警 ${alarm.code} · ${alarm.label}`, sample[0]);
    }
    if ((sample[2] & clampCommand) && !(previous?.[2] & clampCommand)) {
      clampStart = sample[0];
      clampResult = null;
    }
    if (clampStart !== null && !clampResult) {
      if (sample[1] & clampClosed) clampResult = { cycles: sample[0] - clampStart, timeout: false };
      else if (alarm?.code === 101) clampResult = { cycles: sample[0] - clampStart, timeout: true };
    }
    ioHistory.push(sample);
  }
  if (follow) cursor = rows.length - 1;
  snapshot = reply;
  const previousLine = activeLine;
  activeLine = reply.line ?? 0;
  if (previousLine !== activeLine) paintEditor();
  if (activeLine && (!reply.ok || reply.state === "paused")) jump(activeLine);
  const watch = document.createDocumentFragment();
  const values = Object.entries(reply.watch ?? {});
  for (const [name, value] of values) {
    const row = document.createElement("tr");
    row.insertCell().textContent = name;
    row.insertCell().textContent = typeof value === "boolean" ? String(value).toUpperCase() : value;
    watch.append(row);
  }
  byId("variables").replaceChildren(watch);
  const stage = reply.watch?.Stage ?? 0;
  byId("job").hidden = !isGantryProgram();
  for (const li of document.querySelectorAll("[data-phase]")) {
    const n = Number(li.dataset.phase);
    if (n === stage || (stage === 0 && n === 10)) li.setAttribute("aria-current", "step");
    else li.removeAttribute("aria-current");
    li.toggleAttribute("data-done", n < stage);
  }
  if (isGantryProgram() && stage !== lastSegment && phaseNames[stage]) {
    record(phaseNames[stage]);
    lastSegment = stage;
  }
  draw();
}

function buttons() {
  source.readOnly = busy || running;
  byId("run").innerHTML = running ? '<span aria-hidden="true">Ⅱ</span> 暂停' : '<span aria-hidden="true">▶</span> 运行';
  byId("run").disabled = !initialized || (busy && !running);
  for (const id of ["compile", "step", "cycle", "reset", "break"]) byId(id).disabled = !initialized || busy || running;
  for (const id of ["open", "restore", "open-project", "save-project", "open-examples", "open-model"])
    byId(id).disabled = !initialized || busy || running;
  byId("machine-config").disabled = !initialized || busy || running;
  byId("export").disabled = rows.length < 2 || compiledSource !== source.value;
  byId("latest").disabled = cursor === rows.length - 1;
  const image = snapshot.io;
  const stage = snapshot.watch?.Stage ?? 0;
  const alarm = alarmFrom(image?.outputs);
  const injection = image?.fault ?? "none";
  cellControls.hidden = !isGantryProgram() && !image;
  const accepting = Boolean(image) && !halted && compiledSource === source.value && !cellRequest;
  const clampClosed = bindingMask("closedBit");
  byId("cell-trial").disabled = !accepting || busy || running || !isGantryProgram() ||
    Boolean(alarm) || injection !== "none" || snapshot.state === "paused" ||
    snapshot.tick >= cycleLimit || ![0, 10, 50].includes(stage);
  byId("cell-start").disabled = !initialized || Boolean(cellRequest) || (busy && !image) || Boolean(alarm) ||
    (!accepting && compiledSource === source.value && !halted);
  byId("cell-stop").disabled = !accepting || ![10, 20, 30, 40].includes(stage) || Boolean(image.outputs & 8);
  byId("cell-part").disabled = !accepting || (image.partPresent && (image.clamp > 0 || Boolean(image.outputs & bindingMask("clampBit"))));
  byId("cell-part").textContent = image?.partPresent ? "取出工件" : "放入工件";
  byId("fault-controls").hidden = !isGantryProgram() && !image;
  byId("fault-jam").disabled = !accepting || injection !== "none" || image.clamp >= 1 ||
    Boolean(image.inputs & clampClosed) || ![0, 10, 20, 50].includes(stage);
  byId("fault-drop").disabled = !accepting || injection !== "none" || stage !== 30 || !(image.inputs & clampClosed) ||
    !(image.outputs & contourActive);
  byId("fault-clear").disabled = !accepting || injection === "none";
  byId("alarm-reset").disabled = !accepting || !alarm;
  const faultState = byId("fault-state");
  faultState.textContent = { none: "正常", jam: "已注入 · 夹紧受阻", drop: "已注入 · 反馈屏蔽" }[injection];
  faultState.toggleAttribute("data-fault", injection !== "none");
  byId("alarm-readout").hidden = !lastAlarm;
  if (lastAlarm)
    byId("alarm-caption").textContent = `${alarm ? "报警" : "最近报警"} ${lastAlarm.code} · 第 ${lastAlarm.tick} 拍`;
}

function draw() {
  const latest = rows.at(-1)[0];
  const [tick, ...xyz] = rows[cursor] ?? rows.at(-1);
  byId("tick").textContent = latest;
  byId("sim-time").textContent = (latest / 1000).toFixed(3) + " s";
  xyz.forEach((pos, i) => {
    byId("coord-" + motionKeys[i].toLowerCase()).textContent = Number.isFinite(pos) ? pos.toFixed(3) : "—";
  });
  seek.max = rows.length - 1;
  seek.value = cursor;
  seek.disabled = rows.length < 2;
  byId("cursor").textContent = tick + " / " + latest;
  const cell = ioHistory[cursor];
  byId("machine-travel").textContent = `行程 X${machine.x} · Y${machine.y} · Z${machine.z}`;
  const partDetected = Boolean(cell?.[1] & bindingMask("partBit"));
  const partPresent = cursor === rows.length - 1 ? snapshot.io?.partPresent : cell?.[4];
  view.render(rows, cursor, cell && {
    partPresent: partPresent ?? partDetected,
    partDetected,
    closedDetected: Boolean(cell[1] & bindingMask("closedBit")),
    openDetected: Boolean(cell[1] & bindingMask("openBit")),
    clamp: cell[3],
    contourActive: Boolean(cell[2] & 2),
  }, machine, model);
  if (currentTab === "scope") drawScope();
  if (currentTab === "io" || currentTab === "signals") drawIo();
  buttons();
}

function drawIo() {
  const point = ioHistory[cursor];
  const clampText = result => result.timeout ? `${result.cycles} 拍超时` : `${result.cycles} 拍到位`;
  byId("inspect-info").textContent = [
    "周期 " + (point?.[0] ?? 0),
    clampResult && "夹紧 " + clampText(clampResult),
    previousClampResult && "改前 " + clampText(previousClampResult),
  ].filter(Boolean).join(" · ");
  if (currentTab === "io") {
    for (const [index, [button, value, location]] of signalCards.entries()) {
      const [original, name] = signals[index];
      const address = signalAddress(original, name);
      const on = activeSignal(point, address);
      if (button.dataset.address !== address) {
        button.dataset.address = address;
        location.textContent = address + " " + name;
      }
      button.toggleAttribute("data-on", on);
      value.textContent = point ? (on ? "1" : "0") : "—";
    }
    return;
  }
  const width = signalCanvas.clientWidth, height = signalCanvas.clientHeight;
  if (!width || !height) return;
  const scale = Math.min(2, devicePixelRatio || 1);
  signalCanvas.width = Math.round(width * scale);
  signalCanvas.height = Math.round(height * scale);
  const ctx = signalCanvas.getContext("2d");
  ctx.scale(scale, scale);
  const left = signalLeft, right = width - signalRight;
  const gap = (height - 31) / signals.length;
  const x = index => left + (right - left) * index / Math.max(1, ioHistory.length - 1);
  ctx.font = "11px Consolas, monospace";
  for (const [row, [original, name, label]] of signals.entries()) {
    const address = signalAddress(original, name);
    const y = 7 + (row + 1) * gap;
    ctx.fillStyle = "#afc2d8";
    ctx.fillText(address, 9, y - 2);
    ctx.fillText(label, 54, y - 2);
    ctx.strokeStyle = "#283a50";
    ctx.beginPath(); ctx.moveTo(left, y); ctx.lineTo(right, y); ctx.stroke();
    ctx.strokeStyle = address[1] === "I" ? "#68d4ff" : "#70e3b2";
    ctx.beginPath();
    let last = activeSignal(ioHistory[0], address);
    const level = on => y - (on ? gap * .61 : 1);
    ctx.moveTo(left, level(last));
    for (let i = 1; i < ioHistory.length; i++) {
      const on = activeSignal(ioHistory[i], address);
      if (on === last) continue;
      ctx.lineTo(x(i), level(last));
      ctx.lineTo(x(i), level(on));
      last = on;
    }
    ctx.lineTo(x(ioHistory.length - 1), level(last));
    ctx.stroke();
  }
  ctx.strokeStyle = "#ffcb82";
  ctx.beginPath(); ctx.moveTo(x(cursor), 4); ctx.lineTo(x(cursor), height - 20); ctx.stroke();
  if (lastAlarm) {
    const alarmX = x(lastAlarm.tick);
    ctx.strokeStyle = "#ff8c92";
    ctx.setLineDash([3, 3]);
    ctx.beginPath(); ctx.moveTo(alarmX, 4); ctx.lineTo(alarmX, height - 21); ctx.stroke();
    ctx.setLineDash([]);
    ctx.fillStyle = "#ffabb0";
    ctx.textAlign = alarmX > right - 55 ? "right" : "left";
    ctx.fillText(String(lastAlarm.code), alarmX + (alarmX > right - 55 ? -4 : 4), 10);
    ctx.textAlign = "left";
  }
  ctx.fillStyle = "#afc2d8";
  ctx.fillText("0", left, height - 4);
  ctx.textAlign = "right";
  ctx.fillText("周期 " + (ioHistory.at(-1)?.[0] ?? 0), right, height - 4);
}

function drawScope() {
  const { width, height } = scope.getBoundingClientRect();
  if (!width || !height) return;
  const dpr = Math.min(2, devicePixelRatio || 1);
  scope.width = Math.round(width * dpr);
  scope.height = Math.round(height * dpr);
  const ctx = scope.getContext("2d");
  ctx.scale(dpr, dpr);
  const left = 58, right = width - 22, top = 37, bottom = height - 24;
  const positions = rows.flatMap(row => row.slice(1)).filter(Number.isFinite);
  const min = Math.min(0, ...positions), max = Math.max(1, ...positions);
  const x = i => left + (right - left) * i / Math.max(1, rows.length - 1);
  const y = value => bottom - (bottom - top) * (value - min) / (max - min);
  ctx.font = "12px Consolas, monospace";
  ctx.fillStyle = "#a1b2c7";
  for (let k = 0; k <= 3; k++) {
    const value = min + (max - min) * k / 3;
    ctx.strokeStyle = "#2b3b50";
    ctx.beginPath(); ctx.moveTo(left, y(value)); ctx.lineTo(right, y(value)); ctx.stroke();
    ctx.fillText(value.toFixed(1), 6, y(value) + 4);
  }
  ctx.fillText("0", left, height - 7);
  ctx.textAlign = "right";
  ctx.fillText("周期 " + rows.at(-1)[0], right, height - 7);
  ctx.textAlign = "left";
  for (const [axis, color] of colors.entries()) {
    ctx.strokeStyle = ctx.fillStyle = color;
    ctx.fillText(motionKeys[axis], left + 42 * axis, 20);
    ctx.beginPath();
    for (const [index, row] of rows.entries()) {
      if (!Number.isFinite(row[axis + 1])) continue;
      if (index === 0) ctx.moveTo(x(index), y(row[axis + 1]));
      else ctx.lineTo(x(index), y(row[axis + 1]));
    }
    ctx.stroke();
  }
  ctx.strokeStyle = "#fff3cf";
  ctx.beginPath(); ctx.moveTo(x(cursor), top); ctx.lineTo(x(cursor), bottom); ctx.stroke();
}

function invalidate(label = "待编译") {
  ++revision;
  clearTimeout(runTimer);
  running = false;
  halted = false;
  completed = false;
  activeLine = 0;
  errorLine = 0;
  acceptedBreakpoint = 0;
  breakpoint = 0;
  compiledSource = null;
  snapshot = {};
  lastSegment = undefined;
  ioHistory = [];
  lastAlarm = null;
  clampStart = clampResult = null;
  cellRequest = null;
  rows = [[0, 0, 0, 0]];
  cursor = 0;
  byId("filename").textContent = fileName;
  byId("variables").replaceChildren();
  byId("job").hidden = !isGantryProgram();
  for (const li of document.querySelectorAll("[data-phase]")) li.removeAttribute("aria-current");
  eventList.replaceChildren();
  byId("variables").replaceChildren();
  diagnostics([]);
  draw();
  status(label, "按 F7 编译，或按 F5 开始运行");
  draw();
}

async function compile() {
  const wanted = source.value;
  const atRevision = revision;
  status("正在编译", "PLCopen ST 编译器");
  rows = [[0, 0, 0, 0]];
  ioHistory = [];
  lastAlarm = null;
  clampStart = clampResult = null;
  snapshot = {};
  cursor = activeLine = acceptedBreakpoint = 0;
  halted = completed = false;
  compiledSource = null;
  lastSegment = undefined;
  eventList.replaceChildren();
  diagnostics([]);
  const reply = await api("compile", { source: wanted });
  if (revision !== atRevision) return false;
  if (!reply.ok) {
    running = false;
    status("编译失败", "点诊断跳到对应的源码行", "error");
    diagnostics(reply.diagnostics ?? [], true);
    record("编译失败");
    return false;
  }
  token = reply.session;
  const parameters = machineFields.map(field => machine[field]);
  if (model) parameters.push(...modelFields.map(field => model[field]));
  const setup = await api("command", {
    session: token, command: (model ? "layout " : "setup ") + parameters.join(" "),
  });
  if (!setup.ok) {
    running = false;
    status("机床配置失败", "请检查机床配置并重新编译", "error");
    diagnostics(setup.diagnostics ?? [], true);
    return false;
  }
  compiledSource = wanted;
  record("编译通过，虚拟三轴已复位");
  updateSnapshot(setup);
  if (breakpoint && !await sendBreak(breakpoint)) return false;
  const instructions = isGantryProgram() && reply.io ? "一键试跑会自动放入工件并启动循环" :
    reply.io ? "放入工件后可手动启动循环" : "按 F5 运行，点击行号可设断点";
  status("就绪", instructions, "ok");
  return true;
}

async function sendBreak(line) {
  const reply = await command("break " + line);
  if (reply.ok) {
    acceptedBreakpoint = line;
    record(line ? "设置第 " + line + " 行断点" : "清除断点");
  } else {
    breakpoint = acceptedBreakpoint;
    diagnostics(reply.diagnostics ?? [], true);
    status("断点未设置", "请选择有可执行语句的行", "error");
  }
  paintEditor();
  return reply.ok;
}

async function operation(action) {
  if (busy) return;
  busy = true;
  buttons();
  try { await action(); }
  catch (error) {
    running = false;
    compiledSource = null;
    status("运行器连接中断", String(error.message), "error");
    record("运行器连接中断");
  } finally {
    busy = false;
    buttons();
    if (cellRequest && !running) queueMicrotask(flushCellRequest);
  }
}

async function deliverCellRequest() {
  const action = cellRequest;
  cellRequest = null;
  if (!action) return true;
  const reply = await command("io " + action);
  if (!reply.ok) {
    record(reply.diagnostics?.[0]?.message ?? "I/O 操作未接受");
    status("操作未接受", reply.diagnostics?.[0]?.message ?? "请检查工件与夹具状态", "error");
    return false;
  }
  if (action === "start") completed = false;
  if (action === "load" || action === "unload") record(action === "load" ? "操作员放入工件" : "操作员取出工件");
  const faultAction = { jam: "注入夹紧不到位", drop: "注入夹紧反馈丢失", clear: "解除故障注入", reset: "操作员请求报警复位" }[action];
  if (faultAction) record(faultAction);
  return true;
}

async function queueTrial() {
  cursor = rows.length - 1;
  draw();
  if (!snapshot.io.partPresent) {
    cellRequest = "load";
    if (!await deliverCellRequest()) return;
  }
  cellRequest = "start";
}

function flushCellRequest() {
  if (!cellRequest || busy || running) return;
  if (["start", "stop", "reset"].includes(cellRequest) ||
      (cellRequest === "clear" && alarmFrom(snapshot.io?.outputs)) ||
      (cellRequest === "load" && snapshot.watch?.Stage === 10 && !(snapshot.io?.outputs & 8))) {
    startSimulation();
  } else {
    void operation(deliverCellRequest);
  }
}

function requestCell(action) {
  if (cellRequest) return;
  cellRequest = action;
  buttons();
  flushCellRequest();
}

async function advance(mode) {
  const atRevision = revision;
  if ((compiledSource !== source.value || halted || (snapshot.tick ?? 0) >= cycleLimit || (completed && !cellRequest)) && !await compile()) return;
  if (atRevision !== revision || (mode === "run" && !running)) return;
  if (cellRequest && !await deliverCellRequest()) return;
  const count = mode === "cycle" ? 1 : Math.min(Number(byId("rate").value), cycleLimit - (snapshot.tick ?? 0));
  if (mode !== "step" && count < 1) return;
  const reply = await command(mode === "step" ? "step" : "scan " + count);
  const alarm = isGantryProgram() && alarmFrom(reply.io?.outputs);
  const fixtureHolding = Boolean(reply.io?.outputs & cycleHeld);
  const clampReady = Boolean(reply.io?.inputs & bindingMask("closedBit"));
  if (!reply.ok || (isGantryProgram() && reply.watch?.MotionError)) {
    halted = true;
    running = false;
    status("运行故障", "查看诊断后可重新编译", "error");
    const errorId = reply.watch?.ErrorID;
    const explanation = errorId === 2 ? " · 目标超出允许范围，请核对 ST 坐标和三轴行程" : "";
    diagnostics(reply.diagnostics?.length ? reply.diagnostics : [{ message: "运动功能块 ErrorID " + errorId + explanation }], true);
    record("运行故障");
  } else if (reply.state === "paused") {
    running = false;
    status("源码暂停", `暂停在第 ${reply.line} 行，可继续或单步`);
    record("暂停在第 " + reply.line + " 行");
  } else if (alarm) {
    const restoring = reply.io.canClamp !== false && reply.io.fault === "none" &&
      (reply.io.outputs & bindingMask("clampBit")) && !clampReady;
    if ((fixtureHolding && !restoring) || (reply.tick ?? 0) >= cycleLimit) running = false;
    const detail = !fixtureHolding ? "轴组正在减速，保持夹紧指令" :
      reply.io.fault !== "none" ? "先解除注入，恢复夹紧反馈后复位" :
      !clampReady ? (reply.io.canClamp === false ?
        (model ? "检查夹爪是否接触工件，以及 S2 是否在左侧底座上" : "夹爪够不到工件，请检查机床配置") :
        "正在等待夹紧到位反馈") :
      "反馈已恢复，按报警复位";
    status(`报警 ${alarm.code} · ${alarm.label}`, detail, "error");
  } else if ((reply.tick ?? 0) >= cycleLimit || (isGantryProgram() && (reply.io?.outputs & 4))) {
    running = false;
    completed = true;
    const done = Boolean(reply.io?.outputs & 4);
    status(done ? "工件循环完成" : "达到周期上限", "可查看坐标、时序并导出 CSV", "ok");
    record(done ? "示例程序完成" : "达到周期上限");
  } else if (isGantryProgram() && fixtureHolding) {
    running = false;
    status("循环已保持", "夹具保留当前状态，按启动循环继续");
  } else if (isGantryProgram() && reply.watch?.Stage === 10 &&
      !(reply.io?.inputs & bindingMask("partBit")) && !cellRequest) {
    running = false;
    status("等待工件到位", reply.io?.partPresent ? "工件未进入 S1 感应区，请检查设备布局" : "放入工件后继续扫描");
  } else {
    const phase = isGantryProgram() && phaseNames[reply.watch?.Stage];
    if (running && phase) {
      status(phase, "PLC 正在扫描 I/O 和执行 ST", "ok");
      return;
    }
    status(running ? "运行中" : "已暂停", running ? "正在执行 PLC 扫描" : "可继续运行、单步或回放", running ? "ok" : "pause");
  }
}

function runOrPause() {
  if (!initialized) return;
  if (running) {
    running = false;
    clearTimeout(runTimer);
    status("已暂停", busy ? "等待当前扫描批次结束" : "可继续运行、单步或回放");
    record("手动暂停");
    buttons();
    return;
  }
  startSimulation();
}

function startSimulation() {
  if (busy || running) return;
  running = true;
  const next = async () => {
    await operation(() => advance("run"));
    if (running) runTimer = setTimeout(next, 25);
  };
  void next();
}

function toggleBreak(line) {
  if (!initialized || busy || running) return;
  breakpoint = breakpoint === line ? 0 : line;
  paintEditor();
  if (compiledSource === source.value) void operation(() => sendBreak(breakpoint));
  else status("待编译", breakpoint ? "下次编译时设置第 " + breakpoint + " 行断点" : "断点已清除");
}

function download(name, contents, mime) {
  const url = URL.createObjectURL(new Blob([contents], { type: mime }));
  const link = document.createElement("a");
  link.href = url;
  link.download = name;
  link.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}

function projectContents() {
  return JSON.stringify({
    format: projectFormat,
    version: projectVersion,
    fileName,
    source: source.value,
    machine,
    ...(model && { model }),
  }, null, 2) + "\n";
}

function defaultLayout(geometry) {
  return {
    partX: 57, partY: 37, partSensorX: 57, partSensorY: 37,
    closedSensorX: Math.max(0, geometry.left - 3), closedSensorY: geometry.fixtureY,
    openSensorX: Math.min(300, geometry.right + 3), openSensorY: geometry.fixtureY,
    ...defaultBindings,
  };
}

function validateModel(value) {
  if (!modelCoordinates.every(field => Number.isInteger(value?.[field]) && value[field] >= 0 && value[field] <= 300))
    throw new Error("工件和传感器坐标必须为 0 到 300 的整数");
  const inputs = [value.partBit, value.closedBit, value.openBit];
  if (!inputs.every(bit => sensorBits.includes(bit)) || new Set(inputs).size !== inputs.length)
    throw new Error("三个传感器需要绑定不同的输入地址");
  if (!clampBits.includes(value.clampBit)) throw new Error("请选择有效的夹具输出地址");
  return Object.fromEntries(modelFields.map(field => [field, value[field]]));
}

function rewriteBindings(text, layout) {
  return text.replace(/^([ \t]*(PartPresent|ClampClosed|ClampOpened|ClampCmd)[ \t]+AT[ \t]+)%[IQ]X0\.[0-7](?=[ \t]*:[ \t]*BOOL\b)/gim,
    (_, prefix, name) => prefix + bindingAddress(symbolBindings[name.toLowerCase()], layout));
}

async function readProject(file) {
  if (file.size > projectSizeLimit) throw new Error("工程文件最大支持 512 KiB");
  let value;
  try {
    const text = new TextDecoder("utf-8", { fatal: true }).decode(await file.arrayBuffer());
    value = JSON.parse(text);
  } catch {
    throw new Error("无法读取工程，请选择有效的 UTF-8 工程文件");
  }
  return validateProject(value);
}

function validateProject(value) {
  if (value?.format !== projectFormat) throw new Error("请选择 PLCopen 龙门工程文件");
  if (value.version !== projectVersion) throw new Error("此版本的工作台不支持该工程文件版本");
  if (typeof value.fileName !== "string" || !value.fileName.trim() || value.fileName.length > 255 ||
      value.fileName.includes("\0"))
    throw new Error("工程中的 ST 文件名无效");
  if (typeof value.source !== "string" || new TextEncoder().encode(value.source).length > stSizeLimit)
    throw new Error("工程中的 ST 源码必须为 64 KiB 以内的文本");

  const configuredModel = value.model == null ? null : validateModel(value.model);
  const configuredMachine = {};
  for (const field of machineFields) {
    const [min, max] = configuredModel && fixtureFields.includes(field) ? [0, 300] : machineBounds[field];
    const amount = value.machine?.[field];
    if (!Number.isInteger(amount) || amount < min || amount > max)
      throw new Error("工程中的机床配置缺少有效值，或超出允许范围");
    configuredMachine[field] = amount;
  }
  if (configuredMachine.left >= configuredMachine.right) throw new Error("左爪开位 X 必须小于右爪开位 X");
  return { fileName: value.fileName, source: value.source, machine: configuredMachine, model: configuredModel };
}

async function openProject(project, name) {
  if (projectContents() !== savedProject && !confirm("当前工程有未保存的修改，仍要打开所选工程吗？")) return;
  machine = project.machine;
  model = project.model;
  fileName = project.fileName;
  source.value = project.source;
  previousClampResult = null;
  invalidate("工程已载入");
  savedProject = projectContents();
  if (await compile()) record("打开工程 · " + name);
}

async function readExample(id) {
  if (offlineRuntime) return validateProject(offlineRuntime.projects[id]);
  const response = await fetch("/projects/" + id + ".plcopen.json");
  if (!response.ok) throw new Error("无法读取所选示例工程");
  return validateProject(await response.json());
}

byId("run").onclick = runOrPause;
byId("compile").onclick = () => operation(compile);
byId("reset").onclick = () => operation(compile);
for (const mode of ["step", "cycle"]) byId(mode).onclick = () => operation(() => advance(mode));
byId("break").onclick = () => toggleBreak(rowColumn()[0]);
byId("cell-trial").onclick = () => operation(queueTrial);
byId("cell-start").onclick = () => requestCell("start");
byId("cell-stop").onclick = () => requestCell("stop");
byId("cell-part").onclick = () => requestCell(snapshot.io?.partPresent ? "unload" : "load");
byId("fault-jam").onclick = () => requestCell("jam");
byId("fault-drop").onclick = () => requestCell("drop");
byId("fault-clear").onclick = () => requestCell("clear");
byId("alarm-reset").onclick = () => requestCell("reset");
byId("alarm-locate").onclick = () => {
  if (!lastAlarm) return;
  cursor = lastAlarm.tick;
  tab("signals");
  draw();
};
function showMachineValues(values) {
  for (const field of machineFields) {
    const input = machineForm.elements.namedItem(field);
    const [min, max] = model && fixtureFields.includes(field) ? [0, 300] : machineBounds[field];
    input.min = min;
    input.max = max;
    input.value = values[field];
    input.setCustomValidity("");
  }
}

async function applyConfiguration(message, run) {
  let runScans = false;
  await operation(async () => {
    if (!await compile()) return;
    record(message);
    if (!run) return;
    if (snapshot.io) await queueTrial();
    else runScans = true;
  });
  if (runScans) startSimulation();
}

byId("machine-config").onclick = () => {
  showMachineValues(machine);
  machineDialog.showModal();
};
byId("machine-cancel").onclick = () => machineDialog.close();
byId("machine-default").onclick = () => showMachineValues(defaultMachine);
machineForm.oninput = () => machineForm.elements.namedItem("right").setCustomValidity("");
machineForm.onsubmit = async event => {
  event.preventDefault();
  const next = Object.fromEntries(machineFields.map(field => [field, machineForm.elements.namedItem(field).valueAsNumber]));
  if (next.left >= next.right) {
    machineForm.elements.namedItem("right").setCustomValidity("右爪开位 X 必须大于左爪");
    machineForm.reportValidity();
    return;
  }
  const run = event.submitter?.value === "run";
  if (machineFields.some(field => machine[field] !== next[field]))
    previousClampResult = clampResult;
  machine = next;
  machineDialog.close();
  await applyConfiguration(`应用配置：行程 ${machine.x} × ${machine.y} × ${machine.z}，工件 ${machine.width} × ${machine.depth}`, run);
};

function modelDraft() {
  const values = Object.fromEntries([...fixtureFields, ...modelFields].map(field => {
    const control = modelForm.elements.namedItem(field);
    return [field, control instanceof HTMLSelectElement ? Number(control.value) : control.valueAsNumber];
  }));
  const { left, right, fixtureY } = values;
  return { geometry: { ...machine, left, right, fixtureY }, layout: values };
}

function drawModelPreview() {
  const { geometry, layout } = modelDraft();
  if (![...fixtureFields, ...modelCoordinates].every(field => Number.isInteger(layout[field]) && layout[field] >= 0 && layout[field] <= 300)
      || geometry.left >= geometry.right) return;
  modelView.render([[0, 0, 0, 0]], 0, { partPresent: true, clamp: 0 }, geometry, layout);
}

function showModelValues(geometry, layout) {
  for (const field of fixtureFields) modelForm.elements.namedItem(field).value = geometry[field];
  for (const field of modelFields) modelForm.elements.namedItem(field).value = layout[field];
  byId("model-error").hidden = true;
  drawModelPreview();
}

byId("open-model").onclick = () => {
  modelDialog.showModal();
  showModelValues(machine, model ?? defaultLayout(machine));
};
byId("close-model").onclick = () => modelDialog.close();
byId("model-default").onclick = () => {
  showModelValues(defaultMachine, defaultLayout(defaultMachine));
  modelView.resetCamera();
};
modelForm.oninput = () => {
  byId("model-error").hidden = true;
  drawModelPreview();
};
modelCanvas.onclick = event => {
  const point = modelView.planPoint(event.clientX, event.clientY);
  if (!point) return;
  const [x, y] = point.map(value => Math.min(300, Math.max(0, Math.round(value))));
  const item = byId("model-placement").value;
  if (item === "fixture") {
    const { left, right } = modelDraft().geometry;
    if (!Number.isInteger(left) || !Number.isInteger(right) || left >= right) return;
    const delta = Math.max(-left, Math.min(300 - right, Math.round(x - (left + right) / 2)));
    modelForm.elements.namedItem("left").value = left + delta;
    modelForm.elements.namedItem("right").value = right + delta;
    modelForm.elements.namedItem("fixtureY").value = y;
  } else {
    modelForm.elements.namedItem(item + "X").value = x;
    modelForm.elements.namedItem(item + "Y").value = y;
  }
  byId("model-error").hidden = true;
  drawModelPreview();
};
modelForm.onsubmit = async event => {
  event.preventDefault();
  const { geometry, layout } = modelDraft();
  let next;
  try {
    if (geometry.left >= geometry.right) throw new Error("左爪开位 X 必须小于右爪开位 X");
    next = validateModel(layout);
  } catch (error) {
    const message = byId("model-error");
    message.textContent = error.message;
    message.hidden = false;
    return;
  }
  const run = event.submitter?.value === "run";
  previousClampResult = clampResult;
  machine = geometry;
  model = next;
  const text = rewriteBindings(source.value, model);
  if (text !== source.value) {
    source.value = text;
    breakpoint = 0;
  }
  modelDialog.close();
  await applyConfiguration("应用设备布局与 I/O 绑定", run);
};
gutter.onclick = event => {
  const line = event.target.closest("[data-line]")?.dataset.line;
  if (line) toggleBreak(Number(line));
};
source.addEventListener("input", () => invalidate("源码已修改"));
for (const name of ["scroll", "select", "click", "keyup"]) source.addEventListener(name, syncEditor);
document.addEventListener("keydown", event => {
  if (machineDialog.open || exampleDialog.open || modelDialog.open) return;
  const control = { F5: "run", F7: "compile", F9: "break", F10: "step", F11: "cycle" }[event.key];
  if (!control) return;
  event.preventDefault();
  byId(control).click();
});
byId("save").onclick = () => download(fileName, source.value, "text/plain;charset=UTF-8");
byId("save-project").onclick = () => {
  if (new TextEncoder().encode(source.value).length > stSizeLimit) {
    status("工程保存失败", "请将 ST 源码缩减到 64 KiB 以内", "error");
    return;
  }
  const contents = projectContents();
  download(fileName.replace(/\.st$/i, "") + ".plcopen.json", contents, "application/json;charset=UTF-8");
  savedProject = contents;
};
byId("open-project").onclick = () => byId("project-file").click();
byId("open-examples").onclick = () => exampleDialog.showModal();
byId("close-examples").onclick = () => exampleDialog.close();
for (const example of exampleDialog.querySelectorAll("[data-example]")) {
  example.onclick = () => {
    exampleDialog.close();
    void operation(async () => {
      let project;
      try {
        project = await readExample(example.dataset.example);
      } catch (error) {
        status("工程打开失败", error.message, "error");
        return;
      }
      await openProject(project, project.fileName);
    });
  };
}
byId("project-file").onchange = event => {
  const file = event.target.files[0];
  event.target.value = "";
  if (!file) return;
  void operation(async () => {
    let project;
    try {
      project = await readProject(file);
    } catch (error) {
      status("工程打开失败", error.message, "error");
      return;
    }
    await openProject(project, file.name);
  });
};
byId("open").onclick = () => byId("file").click();
byId("file").onchange = async event => {
  const file = event.target.files[0];
  if (file) {
    if (file.size > 65536) status("文件过大", "请选择 64 KiB 以内的 ST 源码", "error");
    else if (source.value === sample || source.value === compiledSource || confirm("用所选文件替换当前编辑内容？")) {
      fileName = file.name;
      source.value = await file.text();
      invalidate();
    }
  }
  event.target.value = "";
};
byId("restore").onclick = () => {
  if (source.value !== sample && !confirm("用内置示例替换当前编辑内容？")) return;
  fileName = "龙门轮廓.st";
  source.value = model ? rewriteBindings(sample, model) : sample;
  invalidate();
  void operation(compile);
};
byId("export").onclick = () => download("plcopen-trace.csv", "tick,x,y,z\n" + rows.map(row => row.join(",")).join("\n") + "\n", "text/csv");
seek.oninput = () => { cursor = Number(seek.value); draw(); };
byId("latest").onclick = () => { cursor = rows.length - 1; draw(); };
byId("camera").onclick = () => view.resetCamera();
for (const button of document.querySelectorAll("[data-view]")) {
  button.onclick = () => {
    const name = button.dataset.view;
    for (const item of document.querySelectorAll("[data-view]")) item.setAttribute("aria-pressed", item === button);
    byId("view-help").textContent = name === "xyz" ? "拖动旋转 · 滚轮缩放" : "滚轮缩放";
    view.setView(name);
  };
}
for (const [index, button] of tabs.entries()) {
  button.onclick = () => tab(button.id.slice(4));
  button.onkeydown = event => {
    const move = { ArrowLeft: -1, ArrowRight: 1 }[event.key];
    if (!move) return;
    event.preventDefault();
    tab(tabs[(index + move + tabs.length) % tabs.length].id.slice(4), true);
  };
}
scope.onclick = event => {
  cursor = Math.max(0, Math.min(rows.length - 1, Math.round((event.offsetX - 58) / (scope.clientWidth - 80) * (rows.length - 1))));
  draw();
};
new ResizeObserver(() => { if (currentTab === "scope") drawScope(); }).observe(byId("scope-panel"));
signalCanvas.onclick = event => {
  const fraction = (event.offsetX - signalLeft) / (signalCanvas.clientWidth - signalLeft - signalRight);
  cursor = Math.max(0, Math.min(rows.length - 1, Math.round(fraction * (rows.length - 1))));
  draw();
};
new ResizeObserver(() => { if (currentTab === "signals") drawIo(); }).observe(byId("signals-panel"));

await operation(async () => {
  if (offlineRuntime) {
    sample = offlineRuntime.sample;
  } else {
    const response = await fetch("/sample.st");
    if (!response.ok) throw new Error("无法加载示例源码，请通过 demo_host.py 打开工作台");
    sample = await response.text();
  }
  fileName = "龙门轮廓.st";
  source.value = sample;
  initialized = true;
  savedProject = projectContents();
  invalidate();
  tab("io");
  await compile();
});

"use strict";

const byId = (id) => document.getElementById(id);
const neutral = {dx_px: 0, dy_px: 0, dz_px: 0};
const stopCommand = {...neutral, stop: true};
const statusColors = {OK: "ok", WARN: "warn", ERROR: "error", STALE: "", NORMAL: "ok", EXPIRED: "error", REAR_FACING: "warn"};
let toastTimer, jogTimer, gripperTimer, pointer, inFlight, gripperInFlight, pendingStop, graphKey, logKey, inventoryKey;
let gripperGen = 0;
let remoteEnabled = false;
let remoteToken = null;
let cachedAdminKey = "";
let remoteSyncInFlight = false;
let previousMode;
let adminUnlocked = false;
let manualAuthOpen = false;
let lastVestDetected = false;
let vestLatched = false;
let suppressCustomerAutoFollow = false;
let handCamStarting = false;
let adminSubMode = "store";
let vestHoldUntil = 0;
let vestHoldTimer;
let lastNodeHealth = {};
let lastVoiceStateKey = "";
let voiceBarTimer = null;
const pttDefaultLabels = {};
const requestedView = new URLSearchParams(location.search).get("view");
const viewNames = ["customer", "admin"];

function syncAdminGate(vestDetected = lastVestDetected) {
  lastVestDetected = Boolean(vestDetected);
  if (lastVestDetected) {
    vestHoldUntil = Date.now() + 3000;
    vestLatched = true;
    clearTimeout(vestHoldTimer);
    vestHoldTimer = setTimeout(() => {
      if (!lastVestDetected) syncAdminGate(false);
    }, 3050);
  } else {
    vestLatched = Date.now() < vestHoldUntil;
  }
  byId("admin-gate").hidden = adminUnlocked;
  byId("admin-workspace").hidden = !adminUnlocked;
  const vestAuthBox = byId("vest-auth-box");
  if (vestAuthBox) vestAuthBox.hidden = adminUnlocked;
  byId("gate-auth-box").hidden = adminUnlocked;
  byId("gate-auth-hint").textContent = "관리자 비밀번호를 입력하면 원격 손 제어 화면으로 바로 이동합니다.";
}

function element(tag, value, className) {
  const node = document.createElement(tag);
  if (value != null) node.textContent = typeof value === "object" ? JSON.stringify(value) : value;
  if (className) node.className = className;
  return node;
}

function setBadge(id, text, tone = "") {
  const badge = byId(id);
  badge.textContent = text;
  badge.className = `badge ${tone}`;
}

function toast(text, error = false) {
  const output = byId("toast");
  output.textContent = text;
  output.className = error ? "error" : "ok";
  output.hidden = false;
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => { output.hidden = true; }, 3500);
}

async function post(path, body, keepalive = false, extraHeaders = {}) {
  let response;
  try {
    response = await fetch(path, {
      method: "POST", headers: {"Content-Type": "application/json", ...extraHeaders},
      body: JSON.stringify(body), keepalive,
    });
  } catch {
    throw new Error("서버에 연결할 수 없습니다.");
  }
  const data = await response.json().catch(() => ({}));
  if (!response.ok) throw new Error(data.detail || "요청 처리에 실패했습니다.");
  return data;
}

function renderFeed(id, rows) {
  byId(id).replaceChildren(...(rows.length ? rows.map((row) => element("li", row)) : [element("li", "기록 없음", "empty")]));
}

function renderTable(id, rows, keys) {
  const table = byId(id);
  table.replaceChildren();
  for (const row of rows) {
    const tr = table.insertRow();
    for (const key of keys) {
      const value = row?.[key] ?? "—";
      const cell = tr.insertCell();
      if (key === "status") cell.append(element("span", value, `badge ${statusColors[value] || ""}`));
      else cell.append(element("span", value));
    }
  }
  if (!rows.length) {
    const cell = table.insertRow().insertCell();
    cell.colSpan = keys.length;
    cell.textContent = "기록 없음";
    cell.className = "empty";
  }
}

function renderHealth(nodes) {
  const host = byId("health");
  if (!host) return;
  const cards = Object.values(nodes).sort((a, b) => a.node_name.localeCompare(b.node_name)).map((node) => {
    const state = node.stale ? "STALE" : !node.alive ? "ERROR" : node.state;
    const card = element("article");
    const heading = element("div");
    heading.append(element("strong", node.node_name), element("span", state, `badge ${statusColors[state] || ""}`));
    card.append(heading, element("p", node.message || "—"), element("p", `수신 후 ${node.age_sec.toFixed(1)}초`));
    return card;
  });
  host.replaceChildren(...(cards.length ? cards : [element("p", "하트비트 수신 대기", "empty")]));
}

function svgElement(tag, attributes, label) {
  const el = document.createElementNS("http://www.w3.org/2000/svg", tag);
  for (const [key, value] of Object.entries(attributes)) el.setAttribute(key, value);
  if (label != null) el.textContent = label;
  return el;
}

function renderGraph(graph) {
  const stats = byId("kg-stats");
  if (!stats || !byId("graph")) return;
  stats.replaceChildren(...Object.entries({
    catalog_count: "카탈로그", instance_count: "상품 인스턴스",
    container_count: "컨테이너", owlrl_triples: "OWL RL 트리플",
  }).map(([key, label]) => element("span", `${label} ${graph.stats[key] ?? 0}`, "badge info")));

  const groups = ["catalog", "instance", "container"].map((kind) => graph.nodes.filter((node) => node?.kind === kind));
  const height = 62 + Math.max(...groups.map((group) => group.length), 1) * 72;
  const svg = svgElement("svg", {viewBox: `0 0 960 ${height}`, role: "img", "aria-label": "상품 관계 그래프"});
  const defs = svgElement("defs", {});
  const arrow = svgElement("marker", {id: "arrow", viewBox: "0 0 10 10", refX: 9, refY: 5, markerWidth: 7, markerHeight: 7, orient: "auto"});
  arrow.append(svgElement("path", {d: "M0 0L10 5L0 10Z", fill: "#7394b9"}));
  defs.append(arrow);
  svg.append(defs);
  const positions = new Map();
  const nodes = svgElement("g", {});
  for (const [column, group] of groups.entries()) {
    const x = 24 + column * 320;
    svg.append(svgElement("text", {x, y: 27}, ["카탈로그", "상품 인스턴스", "컨테이너"][column]));
    if (!group.length) svg.append(svgElement("text", {x, y: 70}, "데이터 없음"));
    for (const [index, node] of group.entries()) {
      const y = 46 + index * 72;
      positions.set(node.id, {x, y});
      const label = String(node.label ?? node.id ?? "");
      const status = node.status || "";
      const color = {EXPIRED: "#ff818c", REAR_FACING: "#ffc16e", NORMAL: "#6aebac"}[status] || "#7394b9";
      const g = svgElement("g", {tabindex: 0});
      g.append(svgElement("title", {}, [label, node.id, ...(Array.isArray(node.entailed_types) ? node.entailed_types : [])].filter(Boolean).join("\n")));
      g.append(svgElement("rect", {x, y, width: 220, height: 54, rx: 8, fill: "#152436", stroke: color}));
      g.append(svgElement("text", {x: x + 10, y: y + (status ? 20 : 32), class: "node-label"}, label.length > 21 ? label.slice(0, 20) + "…" : label));
      if (status) {
        g.append(svgElement("rect", {x: x + 10, y: y + 27, width: 110, height: 19, rx: 9, fill: "#0c1521", stroke: color}));
        g.append(svgElement("text", {x: x + 18, y: y + 41, style: `fill:${color}`}, status));
      }
      nodes.append(g);
    }
  }
  for (const link of graph.links) {
    const source = positions.get(link?.source), target = positions.get(link?.target);
    if (!source || !target) continue;
    const right = target.x > source.x;
    const fromX = source.x + (right ? 220 : 0), toX = target.x + (right ? 0 : 220);
    const mid = (fromX + toX) / 2, fromY = source.y + 27, toY = target.y + 27;
    svg.append(svgElement("path", {
      d: `M${fromX} ${fromY} C${mid} ${fromY} ${mid} ${toY} ${toX} ${toY}`,
      stroke: "#7394b9", fill: "none", "marker-end": "url(#arrow)",
    }));
    svg.append(svgElement("text", {x: mid, y: (fromY + toY) / 2 - 4, "text-anchor": "middle", class: "edge-label"}, link.relation));
  }
  svg.append(nodes);
  byId("graph").replaceChildren(svg);
}

async function lockAdminGate(stayOnAdmin = false) {
  if (typeof stopHandCam === "function") stopHandCam(true);
  if (typeof stopJog === "function") stopJog();
  if (stayOnAdmin) suppressCustomerAutoFollow = true;
  if (remoteToken) {
    const tokenToDeactivate = remoteToken;
    remoteToken = null;
    try {
      await post("/api/remote/deactivate", {}, false, {"X-Remote-Token": tokenToDeactivate});
    } catch {}
  }
  adminUnlocked = false;
  cachedAdminKey = "";
  manualAuthOpen = false;
  vestLatched = false;
  lastVestDetected = false;
  vestHoldUntil = 0;
  clearTimeout(vestHoldTimer);
  if (byId("gate-admin-key")) byId("gate-admin-key").value = "";
  if (byId("vest-gate-admin-key")) byId("vest-gate-admin-key").value = "";
  sessionStorage.removeItem("adminUnlocked");
  sessionStorage.removeItem("remoteToken");
  if (typeof selectAdminMode === "function") selectAdminMode("store");
  syncAdminGate(false);
  if (stayOnAdmin) selectView("admin");
}

function selectView(name) {
  if (name === "customer" && (!byId("view-admin").hidden || adminUnlocked)) {
    lockAdminGate(false);
  }
  for (const view of viewNames) {
    byId(`view-${view}`).hidden = view !== name;
    byId(`${view}-view-tab`).setAttribute("aria-pressed", String(view === name));
  }
}

function renderRemoteRequest(request) {
  byId("request-dot").hidden = !request.active;
  byId("customer-request").hidden = !request.active;
  byId("admin-request").hidden = !request.active;
  const button = byId("cigarette-request");
  button.disabled = request.active || button.dataset.pending === "true";
  byId("admin-request-details").textContent = [request.item, request.message].filter(Boolean).join(" · ");
}

function renderVest(vest, allowSimulation = true) {
  const source = vest.source === "web_ui_sim" ? "시뮬레이션" : "자동 비전";
  const status = vest.detected ? `감지됨 (${Math.round(vest.confidence * 100)}%)` : "미감지";
  setBadge("vest-status", vest.live ? `형광조끼: ${status} · ${source}` : "형광조끼: 미연결",
    !vest.live ? "" : vest.detected ? "ok" : "info");
  for (const id of ["simulate-employee", "simulate-customer"]) {
    const el = byId(id);
    if (el) el.hidden = !allowSimulation;
  }
}

function renderCustomerInventory(inventory) {
  const excluded = new Set(["EXPIRED", "MARKERCONTAMINATED", "MARKER_CONTAMINATED", "UNREADABLE", "UNJUDGEABLE"]);
  const cards = inventory.filter((item) => item?.name && !excluded.has(String(item.status).toUpperCase())).map((item) => {
    const status = String(item.status || "").toUpperCase();
    const label = {NORMAL: "구매 가능", REAR_FACING: "뒷면 감지"}[status] || item.status || "상태 확인 중";
    const card = element("li");
    card.append(element("strong", item.name), element("span", label, `badge ${statusColors[status] || ""}`));
    return card;
  });
  byId("customer-inventory").replaceChildren(...(cards.length ? cards : [element("li", "표시할 매대 상품이 없습니다.", "empty")]));
}

function render(state) {
  if (requestedView !== "kiosk" && previousMode !== undefined && previousMode !== state.mode) {
    if (state.mode === "CUSTOMER") {
      if (adminUnlocked && adminSubMode === "store" && previousMode === "EMPLOYEE") {
        // 직원 모드 만료(EMPLOYEE -> CUSTOMER) 시 고객 화면이 아닌 조끼 인증 대기 화면으로 복귀한다.
        lockAdminGate(true);
        toast("직원 인증 시간이 만료되어 조끼 인증 화면으로 돌아갑니다.", true);
      } else if (!adminUnlocked && byId("auto-follow").checked) {
        if (suppressCustomerAutoFollow) {
          suppressCustomerAutoFollow = false;
          selectView("admin");
        } else {
          selectView("customer");
        }
      }
    }
    if ((state.mode === "EMPLOYEE" || state.mode === "REMOTE") && byId("auto-follow").checked) {
      suppressCustomerAutoFollow = false;
      selectView("admin");
    }
  }
  previousMode = state.mode;
  renderRemoteRequest(state.remote_request);
  renderVest(state.vest_status, state.allow_vest_simulation !== false);
  syncAdminGate(Boolean(state.vest_status?.detected));
  remoteEnabled = state.remote_override;
  if (!remoteEnabled) {
    remoteToken = null;
    sessionStorage.removeItem("remoteToken");
  }
  setBadge("mode", state.mode, "info");
  setBadge("estop-state", state.emergency_stop ? "비상 정지 중" : "비상 정지 해제됨", state.emergency_stop ? "error" : "ok");
  setBadge(
    "remote-state",
    !remoteEnabled ? "비활성" : remoteToken ? "활성" : "활성 (웹 인증 필요)",
    !remoteEnabled ? "" : remoteToken ? "ok" : "warn",
  );
  if (!remoteEnabled || !remoteToken || state.emergency_stop) {
    stopJog(false, false);
    if (typeof stopHandCam === "function") stopHandCam(false);
  }
  byId("controls").disabled = !remoteEnabled || !remoteToken || state.emergency_stop;
  if (adminUnlocked && adminSubMode === "remote" && remoteEnabled && remoteToken && !state.emergency_stop && !handCamActive && !handCamStarting) {
    setTimeout(() => {
      if (adminUnlocked && adminSubMode === "remote" && remoteEnabled && remoteToken && !byId("controls").disabled && !handCamActive && !handCamStarting) {
        startHandCam();
      }
    }, 250);
  }
  for (const [name, camera] of Object.entries(state.cameras)) {
    const label = camera.live ? `${camera.fps.toFixed(1)} FPS` : "대기";
    const tone = camera.live ? "ok" : "";
    setBadge(name, label, tone);
    if (name === "realsense") {
      if (byId("customer-realsense")) setBadge("customer-realsense", label, tone);
      if (byId("store-realsense")) setBadge("store-realsense", label, tone);
    }
  }
  lastNodeHealth = state.node_health || {};
  renderHealth(state.node_health);
  renderVoiceHud(state.voice_state);
  const nextLog = JSON.stringify([state.agent_log, state.ui_events]);
  if (nextLog !== logKey) {
    logKey = nextLog;
    const latestProgress = state.agent_log.at(-1) || "주문을 기다리고 있습니다.";
    byId("customer-progress").textContent = latestProgress;
    const stepsEl = byId("kiosk-steps");
    if (stepsEl) {
      const done = /완료|수령|전달했습니다/.test(latestProgress);
      const active = state.agent_log.length > 0 && !/대기/.test(latestProgress);
      const current = done ? "done" : (active || state.remote_request?.active) ? "pickup" : "select";
      for (const item of stepsEl.querySelectorAll("li")) {
        item.classList.toggle("active", item.dataset.step === current);
      }
    }
    renderFeed("agent-log", [...state.agent_log].reverse());
    renderFeed("events", [...state.ui_events].reverse().map((entry) =>
      `${new Date(entry.time).toLocaleTimeString("ko-KR")} · ${entry.message}`));
  }
  const nextInventory = JSON.stringify([state.inventory, state.disposal_history]);
  if (nextInventory !== inventoryKey) {
    inventoryKey = nextInventory;
    renderCustomerInventory(state.inventory);
    renderTable("inventory-rows", state.inventory, ["track_id", "name", "status", "depth_layer"]);
    renderTable("disposal-rows", state.disposal_history, ["track_id", "reason"]);
  }
  const nextGraph = JSON.stringify(state.kg_graph);
  if (nextGraph !== graphKey) {
    graphKey = nextGraph;
    renderGraph(state.kg_graph);
  }
}

function connect() {
  const protocol = location.protocol === "https:" ? "wss:" : "ws:";
  const socket = new WebSocket(`${protocol}//${location.host}/ws/state`);
  socket.onopen = () => setBadge("socket", "실시간 연결", "ok");
  socket.onmessage = (event) => render(JSON.parse(event.data));
  socket.onerror = () => socket.close();
  socket.onclose = () => {
    stopJog(false, Boolean(remoteToken), true);
    if (typeof stopHandCam === "function") stopHandCam(false);
    byId("controls").disabled = true;
    setBadge("socket", "연결 끊김 · 재연결 중", "warn");
    setTimeout(connect, 1200);
  };
}

async function sendText(text, input) {
  try {
    await post("/api/text_cmd", {text});
    if (input?.value === text) input.value = "";
    toast("텍스트 명령을 보냈습니다.");
  } catch (error) { toast(error.message, true); }
}

for (const name of viewNames) {
  byId(`${name}-view-tab`).addEventListener("click", () => selectView(name));
}
for (const prefix of ["", "customer-"]) {
  byId(`${prefix}command-form`).addEventListener("submit", (event) => {
    event.preventDefault();
    const input = byId(`${prefix}command`);
    sendText(input.value, input);
  });
}
for (const button of document.querySelectorAll("[data-order]")) {
  button.addEventListener("click", () => sendText(button.dataset.order));
}

function bindAction(id, path, body, success) {
  const target = byId(id);
  if (!target) return;
  target.addEventListener("click", async (event) => {
    const button = event.currentTarget;
    button.disabled = true;
    button.dataset.pending = "true";
    try {
      const response = await post(path, body);
      if (response.remote_request) renderRemoteRequest(response.remote_request);
      toast(success);
    } catch (error) { toast(error.message, true); }
    finally {
      delete button.dataset.pending;
      button.disabled = id === "cigarette-request" && !byId("customer-request").hidden;
    }
  });
}

function renderVoiceHud(voice) {
  const hud = byId("voice-hud");
  if (!hud) return;
  const st = (voice && voice.state) ? String(voice.state) : "idle";
  const text = (voice && voice.text) ? String(voice.text) : "";
  const source = (voice && voice.source) ? String(voice.source) : "";
  const duration = Number(voice && voice.duration_sec) || 5.0;
  const msg = (voice && voice.message) ? String(voice.message) : "";
  const key = `${st}|${source}|${text}|${msg}`;

  for (const id of ["customer-ptt", "admin-ptt"]) {
    const btn = byId(id);
    if (!btn) continue;
    if (!(id in pttDefaultLabels)) pttDefaultLabels[id] = btn.textContent;
    btn.classList.toggle("voice-btn-listening", st === "listening");
    btn.classList.toggle("voice-btn-transcribing", st === "transcribing");
    btn.classList.toggle("voice-btn-processing", st === "processing");
    if (st === "listening") {
      btn.textContent = "🎙️ 듣는 중...";
    } else if (st === "transcribing") {
      btn.textContent = "⏳ 인식 중...";
    } else if (st === "processing") {
      btn.textContent = "⚙️ 처리 중...";
    } else {
      btn.textContent = pttDefaultLabels[id];
    }
  }

  // 음성(PTT·호출어)으로 인식된 텍스트를 고객·직원 명령 입력창에 즉시 표시한다.
  if (text && (st === "processing" || st === "done") && (source === "ptt" || source === "wakeword" || source === "voice")) {
    for (const inputId of ["customer-command", "command"]) {
      const inp = byId(inputId);
      if (inp && document.activeElement !== inp && key !== lastVoiceStateKey) {
        inp.value = text;
      }
    }
  }

  if (st === "idle") {
    clearInterval(voiceBarTimer);
    voiceBarTimer = null;
    hud.hidden = true;
    hud.dataset.state = "idle";
    lastVoiceStateKey = key;
    return;
  }

  hud.hidden = false;
  hud.dataset.state = st;
  const titleEl = byId("voice-hud-title");
  const subEl = byId("voice-hud-sub");
  const barEl = byId("voice-hud-bar");

  if (st === "listening") {
    titleEl.textContent = "듣고 있어요... 말씀해 주세요";
    subEl.textContent = source === "wakeword"
      ? `호출어 감지됨 · 약 ${Math.round(duration)}초간 음성을 듣고 있습니다`
      : `음성 입력 대기 중 · 약 ${Math.round(duration)}초간 말씀해 주세요`;
    if (key !== lastVoiceStateKey && barEl) {
      clearInterval(voiceBarTimer);
      const started = Date.now();
      const totalMs = Math.max(1500, duration * 1000);
      barEl.style.width = "4%";
      voiceBarTimer = setInterval(() => {
        const pct = Math.min(100, ((Date.now() - started) / totalMs) * 100);
        barEl.style.width = `${pct.toFixed(1)}%`;
        if (pct >= 100) {
          clearInterval(voiceBarTimer);
          voiceBarTimer = null;
        }
      }, 60);
    }
  } else if (st === "transcribing") {
    clearInterval(voiceBarTimer);
    voiceBarTimer = null;
    titleEl.textContent = "음성을 인식하고 있어요...";
    subEl.textContent = "말씀하신 내용을 텍스트로 변환 중입니다";
  } else if (st === "processing") {
    clearInterval(voiceBarTimer);
    voiceBarTimer = null;
    titleEl.textContent = "명령을 처리하고 있어요...";
    subEl.textContent = text ? `인식된 명령: 「${text}」` : "로봇이 요청을 수행 중입니다";
  } else if (st === "done") {
    clearInterval(voiceBarTimer);
    voiceBarTimer = null;
    titleEl.textContent = text ? `처리 완료 · 「${text}」` : "명령 처리를 완료했습니다";
    subEl.textContent = msg || "요청하신 작업이 완료되었습니다";
  } else if (st === "empty") {
    clearInterval(voiceBarTimer);
    voiceBarTimer = null;
    titleEl.textContent = "음성이 들리지 않았어요";
    subEl.textContent = "마이크 가까이에서 다시 말씀해 주세요";
  } else if (st === "error") {
    clearInterval(voiceBarTimer);
    voiceBarTimer = null;
    titleEl.textContent = "음성 인식 중 오류가 발생했습니다";
    subEl.textContent = msg || "마이크 연결 또는 네트워크를 확인해 주세요";
  }
  lastVoiceStateKey = key;
}

for (const id of ["customer-ptt", "admin-ptt"]) {
  const target = byId(id);
  if (!target) continue;
  target.addEventListener("click", async (event) => {
    const button = event.currentTarget;
    const vn = lastNodeHealth && lastNodeHealth.voice_node;
    if (!vn || !vn.alive || vn.stale) {
      toast("음성 인식 노드(voice_node)가 꺼져 있습니다. 런치에 enable_voice:=true를 켜 주세요.", true);
      return;
    }
    button.disabled = true;
    button.dataset.pending = "true";
    try {
      await post("/api/voice/ptt", {});
      renderVoiceHud({state: "listening", source: "ptt", duration_sec: 5});
    } catch (error) {
      toast(error.message, true);
    } finally {
      delete button.dataset.pending;
      button.disabled = false;
    }
  });
}
bindAction("cigarette-request", "/api/remote_request", {
  active: true, item: "담배", message: "고객이 담배 구매를 요청했습니다.", send_text_cmd: true,
}, "관리자를 호출했습니다.");
bindAction("complete-request", "/api/remote_request", {active: false}, "요청을 처리했습니다.");
bindAction("simulate-employee", "/api/vest_simulate", {detected: true}, "직원 모드 전환을 요청했습니다.");
bindAction("simulate-customer", "/api/vest_simulate", {detected: false}, "고객 모드 복귀를 요청했습니다.");

byId("presets").addEventListener("click", (event) => {
  if (event.target.tagName !== "BUTTON") return;
  byId("command").value = event.target.textContent;
  byId("command").focus();
});

for (const [id, stop] of [["estop", true], ["resume", false]]) {
  byId(id).addEventListener("click", async () => {
    if (stop) stopJog();
    try {
      await post("/api/emergency_stop", {stop});
      toast(stop ? "비상 정지를 요청했습니다." : "비상 정지 해제를 요청했습니다.");
    } catch (error) { toast(error.message, true); }
  });
}

async function submitRemoteVerify(form, inputId, enableRemote, unlockTarget = "") {
  const input = inputId ? byId(inputId) : null;
  const admin_key = input ? input.value : "";
  if (input) input.value = "";
  if (!enableRemote) {
    stopJog();
    if (typeof stopHandCam === "function") stopHandCam(true);
  }
  const buttons = [...form.querySelectorAll("button")];
  buttons.forEach((button) => { button.disabled = true; });
  try {
    const response = await post("/api/remote/verify", {admin_key, enable_remote: enableRemote});
    if (response.granted) {
      cachedAdminKey = admin_key;
      remoteEnabled = Boolean(enableRemote);
      remoteToken = enableRemote ? (response.remote_token || null) : null;
      if (remoteToken) sessionStorage.setItem("remoteToken", remoteToken);
      else sessionStorage.removeItem("remoteToken");
      if (unlockTarget) {
        adminUnlocked = true;
        sessionStorage.setItem("adminUnlocked", "1");
        manualAuthOpen = false;
        vestLatched = false;
        selectAdminMode(unlockTarget);
        syncAdminGate();
      }
    }
    byId("controls").disabled = !remoteEnabled || !remoteToken || byId("estop-state").classList.contains("error");
    setBadge(
      "remote-state",
      !remoteEnabled ? "비활성" : remoteToken ? "활성" : "활성 (웹 인증 필요)",
      !remoteEnabled ? "" : remoteToken ? "ok" : "warn",
    );
    const defaultMsg = unlockTarget === "store"
      ? "매장 관리 화면에 입장했습니다. (원격 모드 비활성)"
      : (enableRemote ? "원격 모드 요청이 승인되었습니다." : "원격 모드가 해제되었습니다.");
    toast(response.granted ? (unlockTarget === "store" ? defaultMsg : (response.reason || defaultMsg)) : (response.reason || "인증이 거절되었습니다."), !response.granted);
  } catch (error) { toast(error.message, true); }
  finally { buttons.forEach((button) => { button.disabled = false; }); }
}

async function setRemoteModeForTab(enableRemote) {
  if (remoteSyncInFlight) return;
  remoteSyncInFlight = true;
  try {
    if (!enableRemote) {
      const tokenToDeactivate = remoteToken;
      remoteToken = null;
      sessionStorage.removeItem("remoteToken");
      if (tokenToDeactivate) {
        await post("/api/remote/deactivate", {}, false, {"X-Remote-Token": tokenToDeactivate});
      } else if (remoteEnabled) {
        await post("/api/remote/verify", {admin_key: cachedAdminKey, enable_remote: false});
      }
      remoteEnabled = false;
    } else if (!remoteToken || !remoteEnabled) {
      const response = await post("/api/remote/verify", {admin_key: cachedAdminKey, enable_remote: true});
      if (response.granted) {
        remoteEnabled = true;
        remoteToken = response.remote_token || null;
        if (remoteToken) sessionStorage.setItem("remoteToken", remoteToken);
      } else {
        toast(response.reason || "원격 모드 활성화에 실패했습니다.", true);
      }
    }
    byId("controls").disabled = !remoteEnabled || !remoteToken || byId("estop-state").classList.contains("error");
    setBadge(
      "remote-state",
      !remoteEnabled ? "비활성" : remoteToken ? "활성" : "활성 (웹 인증 필요)",
      !remoteEnabled ? "" : remoteToken ? "ok" : "warn",
    );
    if (enableRemote && adminUnlocked && adminSubMode === "remote" && remoteEnabled && remoteToken && !byId("controls").disabled && !handCamActive && !handCamStarting) {
      startHandCam();
    }
  } catch (error) {
    toast(error.message, true);
  } finally {
    remoteSyncInFlight = false;
  }
}

const remoteForm = byId("remote-form");
if (remoteForm) {
  remoteForm.addEventListener("submit", (event) => {
    event.preventDefault();
    submitRemoteVerify(event.currentTarget, "admin-key", event.submitter?.value !== "off", false);
  });
}

const vestGateForm = byId("vest-gate-form");
if (vestGateForm) {
  vestGateForm.addEventListener("submit", (event) => {
    event.preventDefault();
    submitRemoteVerify(event.currentTarget, "vest-gate-admin-key", false, "store");
  });
}

byId("gate-form").addEventListener("submit", (event) => {
  event.preventDefault();
  submitRemoteVerify(event.currentTarget, "gate-admin-key", true, "remote");
});

byId("gate-manual-toggle").addEventListener("click", () => {
  manualAuthOpen = !manualAuthOpen;
  syncAdminGate();
  if (manualAuthOpen) byId("gate-admin-key").focus();
});

function selectAdminMode(mode) {
  adminSubMode = mode === "remote" ? "remote" : "store";
  for (const name of ["store", "remote"]) {
    const panel = byId(`admin-mode-${name}`);
    const tab = byId(`admin-mode-${name}-tab`);
    const active = name === adminSubMode;
    if (panel) panel.hidden = !active;
    if (tab) {
      tab.setAttribute("aria-selected", String(active));
      tab.tabIndex = active ? 0 : -1;
    }
  }
  if (adminSubMode === "store") {
    stopJog();
    if (typeof stopHandCam === "function") stopHandCam(true);
    if (adminUnlocked && (remoteEnabled || remoteToken)) {
      setRemoteModeForTab(false);
    }
  } else if (adminUnlocked) {
    if (remoteEnabled && remoteToken && !byId("controls").disabled && !handCamActive && !handCamStarting) {
      startHandCam();
    } else if (!remoteToken || !remoteEnabled) {
      setRemoteModeForTab(true);
    }
  }
}

for (const name of ["store", "remote"]) {
  const tab = byId(`admin-mode-${name}-tab`);
  if (tab) tab.addEventListener("click", () => selectAdminMode(name));
}

const openRemoteFromRequest = byId("open-remote-from-request");
if (openRemoteFromRequest) {
  openRemoteFromRequest.addEventListener("click", () => {
    selectView("admin");
    selectAdminMode("remote");
  });
}

byId("admin-lock").addEventListener("click", () => lockAdminGate(true));

const hand = (command) => post(
  "/api/remote/hand_cmd", command, true,
  remoteToken ? {"X-Remote-Token": remoteToken} : {},
);

function stopGripperBurst() {
  gripperGen += 1;
  clearInterval(gripperTimer);
  gripperTimer = null;
}

function stopJog(force = false, send = true, silent = false) {
  stopGripperBurst();
  if (pointer == null && !force) return;
  pointer = null;
  clearInterval(jogTimer);
  if (!send || pendingStop) return;
  const movement = inFlight;
  const sendStop = () => hand(stopCommand).catch((error) => { if (!silent) toast(error.message, true); });
  // 정지를 즉시 전송하고 전송 중이던 이동이 뒤늦게 도착한 경우에도 다시 정지합니다.
  const immediate = sendStop();
  pendingStop = (movement ? Promise.allSettled([immediate, movement]).then(sendStop) : immediate)
    .finally(() => { pendingStop = null; });
}

for (const button of document.querySelectorAll("[data-vector]")) {
  const vector = button.dataset.vector.split(",").map(Number);
  button.addEventListener("pointerdown", (event) => {
    if (event.button !== 0 || pointer != null || pendingStop || byId("controls").disabled) return;
    event.preventDefault();
    stopGripperBurst();
    pointer = event.pointerId;
    button.setPointerCapture(pointer);
    const tick = () => {
      if (inFlight) return;
      const [dx_px, dy_px, dz_px] = vector.map((component) => component * Number(byId("step").value));
      inFlight = hand({dx_px, dy_px, dz_px, stop: false})
        .catch((error) => { toast(error.message, true); stopJog(); })
        .finally(() => { inFlight = null; });
    };
    tick();
    jogTimer = setInterval(tick, 100);
  });
  for (const type of ["pointerup", "pointercancel", "lostpointercapture", "pointerleave", "mouseleave"]) {
    button.addEventListener(type, () => stopJog());
  }
  // 포인터를 캡처한 경우에도 버튼의 실제 경계 밖으로 나가면 정지합니다.
  button.addEventListener("pointermove", (event) => {
    const box = button.getBoundingClientRect();
    if (event.pointerId === pointer && (event.clientX < box.left || event.clientX > box.right ||
        event.clientY < box.top || event.clientY > box.bottom)) stopJog();
  });
}
window.addEventListener("pointerup", () => stopJog());
window.addEventListener("pointercancel", () => stopJog());
window.addEventListener("blur", () => stopJog());
window.addEventListener("pagehide", () => stopJog());
document.addEventListener("visibilitychange", () => {
  if (document.hidden) {
    stopJog();
    if (typeof stopHandCam === "function") stopHandCam(true);
  }
});
byId("step").addEventListener("input", (event) => { byId("step-value").value = `${event.target.value} px`; });
byId("stop").addEventListener("click", () => stopJog(true));
for (const [id, gripper_closed] of [["open", false], ["close", true]]) {
  byId(id).addEventListener("click", () => {
    if (pointer != null || pendingStop || byId("controls").disabled) return;
    stopGripperBurst();
    const gen = gripperGen;
    let remaining = 7;
    const pulse = () => {
      if (gen !== gripperGen || !remoteEnabled || !remoteToken || byId("controls").disabled || remaining <= 0) {
        if (gen === gripperGen) stopGripperBurst();
        return;
      }
      if (gripperInFlight) return;
      remaining -= 1;
      gripperInFlight = hand({...neutral, gripper_closed, stop: false})
        .catch((error) => {
          if (gen === gripperGen) {
            stopGripperBurst();
            toast(error.message, true);
          }
        })
        .finally(() => { gripperInFlight = null; });
    };
    // remote_node의 gripper_debounce_sec(0.5s)를 안정적으로 통과하도록 600ms 동안 연속 전송합니다.
    pulse();
    gripperTimer = setInterval(pulse, 100);
    toast(gripper_closed ? "그리퍼 닫기 명령을 보냈습니다." : "그리퍼 열기 명령을 보냈습니다.");
  });
}

const kioskToAdmin = byId("kiosk-to-admin");
if (kioskToAdmin) kioskToAdmin.addEventListener("click", () => selectView("admin"));

const tabs = ["inventory", "disposal", "commands"];
function selectTab(name) {
  for (const tab of tabs) {
    byId(tab).hidden = tab !== name;
    byId(`${tab}-tab`).setAttribute("aria-selected", String(tab === name));
    byId(`${tab}-tab`).tabIndex = tab === name ? 0 : -1;
  }
}
for (const [index, name] of tabs.entries()) {
  const tab = byId(`${name}-tab`);
  tab.addEventListener("click", () => selectTab(name));
  tab.addEventListener("keydown", (event) => {
    if (!["ArrowLeft", "ArrowRight", "Home", "End"].includes(event.key)) return;
    event.preventDefault();
    const delta = event.key === "ArrowRight" ? 1 : -1;
    const next = tabs[
      event.key === "Home" ? 0
      : event.key === "End" ? tabs.length - 1
      : (index + delta + tabs.length) % tabs.length
    ];
    selectTab(next);
    byId(`${next}-tab`).focus();
  });
}
const HAND_CONNECTIONS = [
  [0, 1], [1, 2], [2, 3], [3, 4],
  [0, 5], [5, 6], [6, 7], [7, 8],
  [5, 9], [9, 10], [10, 11], [11, 12],
  [9, 13], [13, 14], [14, 15], [15, 16],
  [13, 17], [17, 18], [18, 19], [19, 20],
  [0, 17],
];
const TASKS_VISION_ESM = "https://cdn.jsdelivr.net/npm/@mediapipe/tasks-vision@0.10.18/vision_bundle.mjs";
const TASKS_VISION_WASM = "https://cdn.jsdelivr.net/npm/@mediapipe/tasks-vision@0.10.18/wasm";
const HAND_MODEL_URL = "https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task";

let handLandmarkerPromise = null;
let handCamStream = null;
let handCamActive = false;
let handRafId = 0;
let handWs = null;
let handLastSendAt = 0;
let handLastVideoTime = -1;
let handPrevGripperClosed = false;
let handStopSent = false;
let handFpsFrames = 0;
let handFpsWindowStart = 0;
let handCurrentFps = 0;

async function ensureHandLandmarker() {
  if (!handLandmarkerPromise) {
    handLandmarkerPromise = (async () => {
      const vision = await import(TASKS_VISION_ESM);
      const fileset = await vision.FilesetResolver.forVisionTasks(TASKS_VISION_WASM);
      try {
        return await vision.HandLandmarker.createFromOptions(fileset, {
          baseOptions: {modelAssetPath: HAND_MODEL_URL, delegate: "GPU"},
          runningMode: "VIDEO",
          numHands: 1,
          minHandDetectionConfidence: 0.6,
          minHandPresenceConfidence: 0.5,
          minTrackingConfidence: 0.5,
        });
      } catch {
        return await vision.HandLandmarker.createFromOptions(fileset, {
          baseOptions: {modelAssetPath: HAND_MODEL_URL, delegate: "CPU"},
          runningMode: "VIDEO",
          numHands: 1,
          minHandDetectionConfidence: 0.6,
          minHandPresenceConfidence: 0.5,
          minTrackingConfidence: 0.5,
        });
      }
    })().catch((err) => {
      handLandmarkerPromise = null;
      throw err;
    });
  }
  return handLandmarkerPromise;
}

function countExtendedFingers(landmarks, width, height) {
  const wx = landmarks[0].x * width;
  const wy = landmarks[0].y * height;
  let extended = 0;
  for (const tip of [8, 12, 16, 20]) {
    const pip = tip - 2;
    const tipDist = Math.hypot(landmarks[tip].x * width - wx, landmarks[tip].y * height - wy);
    const pipDist = Math.hypot(landmarks[pip].x * width - wx, landmarks[pip].y * height - wy);
    if (tipDist > pipDist * 1.15) extended += 1;
  }
  return extended;
}

function edgePanAxis(normVal, margin, maxCmdPx) {
  if (normVal < margin) return -maxCmdPx * Math.min(1, (margin - normVal) / margin);
  if (normVal > 1 - margin) return maxCmdPx * Math.min(1, (normVal - (1 - margin)) / margin);
  return 0;
}

function computeHandCommand(mirroredLandmarks, width, height, prevGripperClosed) {
  const edgeMargin = 0.25;
  const zMargin = 0.30;
  const maxCmdPx = Number(byId("step")?.value || 60);
  const palmIndices = [0, 5, 9, 13, 17];
  let cx = 0;
  let cy = 0;
  for (const idx of palmIndices) {
    cx += mirroredLandmarks[idx].x;
    cy += mirroredLandmarks[idx].y;
  }
  cx /= palmIndices.length;
  cy /= palmIndices.length;

  const extended = countExtendedFingers(mirroredLandmarks, width, height);
  let dx = 0;
  let dy = 0;
  let dz = 0;
  let gripperClosed = prevGripperClosed;
  let mode = "XY";

  if (extended === 2) {
    dz = -edgePanAxis(cy, zMargin, maxCmdPx);
    mode = "Z";
  } else {
    gripperClosed = extended === 0 ? true : extended >= 3 ? false : prevGripperClosed;
    dx = edgePanAxis(cx, edgeMargin, maxCmdPx);
    dy = -edgePanAxis(cy, edgeMargin, maxCmdPx);
  }
  return {
    command: {dx_px: dx, dy_px: dy, dz_px: dz, gripper_closed: gripperClosed, stop: false},
    hud: {mode, extended, cx, cy, edgeMargin, zMargin},
  };
}

function drawHandOverlay(ctx, width, height, mirroredLandmarks, hud, command) {
  const marginX = Math.round(width * 0.25);
  const marginY = Math.round(height * 0.25);
  const zTop = Math.round(height * 0.30);
  const zBot = Math.round(height * 0.70);
  const cx = Math.round(width / 2);
  const cy = Math.round(height / 2);

  if (hud && hud.mode === "Z") {
    ctx.strokeStyle = "#ffc16e";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(0, zTop);
    ctx.lineTo(width, zTop);
    ctx.moveTo(0, zBot);
    ctx.lineTo(width, zBot);
    ctx.stroke();
    ctx.fillStyle = "#ffc16e";
    ctx.font = "bold 16px system-ui";
    ctx.fillText("UP (+Z)", cx - 32, Math.max(22, zTop - 8));
    ctx.fillText("DOWN (-Z)", cx - 42, Math.min(height - 10, zBot + 22));
  } else {
    ctx.strokeStyle = "rgba(231, 239, 251, 0.55)";
    ctx.lineWidth = 2;
    ctx.strokeRect(marginX, marginY, width - marginX * 2, height - marginY * 2);
  }

  ctx.strokeStyle = "rgba(231, 239, 251, 0.7)";
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(cx - 8, cy);
  ctx.lineTo(cx + 8, cy);
  ctx.moveTo(cx, cy - 8);
  ctx.lineTo(cx, cy + 8);
  ctx.stroke();

  if (!mirroredLandmarks) return;

  ctx.strokeStyle = "#62d8f0";
  ctx.lineWidth = 2.5;
  for (const [start, end] of HAND_CONNECTIONS) {
    ctx.beginPath();
    ctx.moveTo(mirroredLandmarks[start].x * width, mirroredLandmarks[start].y * height);
    ctx.lineTo(mirroredLandmarks[end].x * width, mirroredLandmarks[end].y * height);
    ctx.stroke();
  }

  for (let i = 0; i < mirroredLandmarks.length; i += 1) {
    const px = mirroredLandmarks[i].x * width;
    const py = mirroredLandmarks[i].y * height;
    ctx.fillStyle = i === 8 || i === 12 ? "#6aebac" : "#e7effb";
    ctx.beginPath();
    ctx.arc(px, py, i === 8 || i === 12 ? 5 : 3.5, 0, Math.PI * 2);
    ctx.fill();
  }

  const palmX = Math.round(hud.cx * width);
  const palmY = Math.round(hud.cy * height);
  const moving = Math.abs(command.dx_px) > 0.5 || Math.abs(command.dy_px) > 0.5 || Math.abs(command.dz_px) > 0.5;
  ctx.strokeStyle = moving ? "#6aebac" : "#ffc16e";
  ctx.lineWidth = 2.5;
  ctx.beginPath();
  ctx.moveTo(cx, cy);
  ctx.lineTo(palmX, palmY);
  ctx.stroke();
  ctx.fillStyle = moving ? "#6aebac" : "#ffc16e";
  ctx.beginPath();
  ctx.arc(palmX, palmY, 6, 0, Math.PI * 2);
  ctx.fill();
}

function openHandWebSocket() {
  if (handWs && (handWs.readyState === WebSocket.OPEN || handWs.readyState === WebSocket.CONNECTING)) return;
  if (!remoteToken) return;
  const protocol = location.protocol === "https:" ? "wss:" : "ws:";
  handWs = new WebSocket(`${protocol}//${location.host}/ws/remote/hand_cmd?token=${encodeURIComponent(remoteToken)}`);
  handWs.onclose = () => { handWs = null; };
  handWs.onerror = () => { handWs?.close(); };
}

function sendHandRealtime(command) {
  if (!remoteEnabled || !remoteToken) return;
  if (handWs && handWs.readyState === WebSocket.OPEN) {
    handWs.send(JSON.stringify({...command, token: remoteToken}));
    return "WS";
  }
  hand(command).catch(() => {});
  return "HTTP";
}

function stopHandCam(sendStop = true) {
  const wasActive = handCamActive;
  handCamActive = false;
  if (handRafId) {
    cancelAnimationFrame(handRafId);
    handRafId = 0;
  }
  if (sendStop && wasActive && remoteEnabled && remoteToken) {
    sendHandRealtime(stopCommand);
  }
  if (handWs) {
    try { handWs.close(); } catch {}
    handWs = null;
  }
  if (handCamStream) {
    for (const track of handCamStream.getTracks()) track.stop();
    handCamStream = null;
  }
  const video = byId("hand-video");
  if (video) video.srcObject = null;
  const stage = byId("hand-stage");
  if (stage) stage.hidden = true;
  const toggle = byId("hand-cam-toggle");
  if (toggle) toggle.textContent = "📷 웹캠 손 스켈레톤 제어 시작";
  setBadge("hand-cam-status", "대기", "");
  if (byId("hand-telemetry")) byId("hand-telemetry").textContent = "대기 중";
}

async function openWebcamWithRetry() {
  const constraints = {video: {width: 640, height: 480, facingMode: "user"}, audio: false};
  try {
    return await navigator.mediaDevices.getUserMedia(constraints);
  } catch (error) {
    if (error?.name === "NotReadableError" || error?.name === "AbortError") {
      await new Promise((resolve) => setTimeout(resolve, 450));
      return await navigator.mediaDevices.getUserMedia(constraints);
    }
    throw error;
  }
}

async function startHandCam() {
  if (handCamActive || handCamStarting) return;
  if (byId("controls").disabled || !remoteToken) {
    return;
  }
  if (!navigator.mediaDevices?.getUserMedia) {
    toast("브라우저에서 웹캠을 사용할 수 없습니다 (localhost 또는 HTTPS 필요).", true);
    return;
  }
  handCamStarting = true;
  setBadge("hand-cam-status", "모델 로딩 중", "warn");
  const toggle = byId("hand-cam-toggle");
  if (toggle) toggle.disabled = true;
  try {
    const [landmarker, stream] = await Promise.all([
      ensureHandLandmarker(),
      openWebcamWithRetry(),
    ]);
    if (byId("controls").disabled || !remoteToken) {
      for (const track of stream.getTracks()) track.stop();
      setBadge("hand-cam-status", "대기", "");
      return;
    }
    handCamStream = stream;
    const video = byId("hand-video");
    video.srcObject = stream;
    await video.play();
    handCamActive = true;
    handLastVideoTime = -1;
    handLastSendAt = 0;
    handStopSent = false;
    handFpsFrames = 0;
    handFpsWindowStart = performance.now();
    openHandWebSocket();

    byId("hand-stage").hidden = false;
    const toggleBtn = byId("hand-cam-toggle");
    if (toggleBtn) toggleBtn.textContent = "⏹️ 웹캠 손 제어 중지";
    setBadge("hand-cam-status", "실행 중", "ok");

    const canvas = byId("hand-canvas");
    const ctx = canvas.getContext("2d");

    const loop = (now) => {
      if (!handCamActive || byId("controls").disabled || !remoteToken) {
        stopHandCam(false);
        return;
      }
      if (video.readyState >= 2 && video.currentTime !== handLastVideoTime) {
        handLastVideoTime = video.currentTime;
        const width = video.videoWidth || 640;
        const height = video.videoHeight || 480;
        if (canvas.width !== width || canvas.height !== height) {
          canvas.width = width;
          canvas.height = height;
        }
        ctx.save();
        ctx.translate(width, 0);
        ctx.scale(-1, 1);
        ctx.drawImage(video, 0, 0, width, height);
        ctx.restore();

        const result = landmarker.detectForVideo(video, now);
        const rawLandmarks = result?.landmarks?.[0];

        handFpsFrames += 1;
        if (now - handFpsWindowStart >= 1000) {
          handCurrentFps = Math.round((handFpsFrames * 1000) / (now - handFpsWindowStart));
          handFpsFrames = 0;
          handFpsWindowStart = now;
        }

        if (rawLandmarks) {
          const mirrored = rawLandmarks.map((pt) => ({x: 1 - pt.x, y: pt.y, z: pt.z}));
          const {command, hud} = computeHandCommand(mirrored, width, height, handPrevGripperClosed);
          handPrevGripperClosed = command.gripper_closed;
          handStopSent = false;
          drawHandOverlay(ctx, width, height, mirrored, hud, command);
          if (now - handLastSendAt >= 66) {
            handLastSendAt = now;
            const transport = sendHandRealtime(command);
            byId("hand-telemetry").textContent =
              `${hud.mode} 모드 · dx:${command.dx_px.toFixed(0)} dy:${command.dy_px.toFixed(0)} dz:${command.dz_px.toFixed(0)} · ` +
              `그리퍼:${command.gripper_closed ? "닫힘" : "열림"} · ${handCurrentFps} FPS (${transport})`;
          }
        } else {
          drawHandOverlay(ctx, width, height, null, null, null);
          if (!handStopSent) {
            handStopSent = true;
            sendHandRealtime(stopCommand);
          }
          byId("hand-telemetry").textContent = `손 미감지 · 정지 유지 · ${handCurrentFps} FPS`;
        }
      }
      handRafId = requestAnimationFrame(loop);
    };
    handRafId = requestAnimationFrame(loop);
  } catch (error) {
    stopHandCam(false);
    toast(error.message || "웹캠 손 제어를 시작하지 못했습니다.", true);
  } finally {
    handCamStarting = false;
    const toggleBtn = byId("hand-cam-toggle");
    if (toggleBtn) toggleBtn.disabled = false;
  }
}

const handCamToggleBtn = byId("hand-cam-toggle");
if (handCamToggleBtn) {
  handCamToggleBtn.addEventListener("click", () => {
    if (handCamActive) stopHandCam(true);
    else startHandCam();
  });
}

if (requestedView === "kiosk") {
  selectView("customer");
  const switcher = document.querySelector(".view-switcher");
  if (switcher) switcher.hidden = true;
} else if (requestedView === "admin") {
  selectView("admin");
} else {
  selectView("customer");
}
syncAdminGate(false);

window.addEventListener("pagehide", () => {
  if (remoteToken && navigator.sendBeacon) {
    const payload = new Blob([JSON.stringify({token: remoteToken})], {type: "application/json"});
    navigator.sendBeacon("/api/remote/deactivate", payload);
    remoteToken = null;
  }
});

connect();

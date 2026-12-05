"use strict";

const byId = (id) => document.getElementById(id);
const neutral = {dx_px: 0, dy_px: 0, dz_px: 0};
const stopCommand = {...neutral, stop: true};
const statusColors = {OK: "ok", WARN: "warn", ERROR: "error", STALE: "", NORMAL: "ok", EXPIRED: "error", REAR_FACING: "warn"};
let toastTimer, jogTimer, gripperTimer, pointer, inFlight, gripperInFlight, pendingStop, graphKey, logKey, inventoryKey;
let gripperGen = 0;
let remoteEnabled = false;
let remoteToken = null;
let remoteGraceUntil = 0;
let remoteRequestActive = false;
let remoteRequestStage = "idle";
let lastRemoteRequestStage = "idle";
let pcShowRestrictedManual = false;
let cachedAdminKey = "";
let remoteSyncInFlight = false;
let previousMode;
let adminUnlocked = false;
let manualGateLocked = false;
let manualAuthOpen = false;
let lastVestDetected = false;
let vestLatched = false;
let suppressCustomerAutoFollow = false;
let reloadScheduled = false;
let handCamStarting = false;
let adminSubMode = "store";
let vestHoldUntil = 0;
let vestHoldTimer;
let lastNodeHealth = {};
let lastVoiceStateKey = "";
let voiceBarTimer = null;
let expiryAudioCtx = null;
let expiryAlarmEntered = false;
let lastExpiryBeepSec = -1;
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
  manualGateLocked = Boolean(stayOnAdmin);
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

function renderRemoteRequest(request, stageOverride = "") {
  const active = Boolean(request?.active);
  const stage = String(stageOverride || request?.stage || (active ? "requested" : "idle"));
  const prevStage = lastRemoteRequestStage;
  remoteRequestActive = active;
  remoteRequestStage = stage;
  lastRemoteRequestStage = stage;

  byId("request-dot").hidden = !active;
  const gatePending = byId("gate-pending-request");
  if (gatePending) gatePending.hidden = !active;
  const custNotice = byId("customer-request");
  if (custNotice) {
    custNotice.hidden = !(active || stage === "completed");
    custNotice.dataset.stage = stage;
    if (stage === "approved") {
      custNotice.textContent = "✅ 성인 인증이 승인되었습니다! 직원이 원격으로 담배를 구매 쇼핑백에 담아드리고 있습니다.";
    } else if (stage === "completed") {
      custNotice.textContent = "🎉 담배 전달이 완료되었습니다! 구매 쇼핑백에서 상품을 수령해 주세요.";
    } else if (active) {
      custNotice.textContent = "📷 성인 인증을 위해 카메라 앞을 봐주세요. 직원 확인 후 승인되면 바로 전달해 드립니다.";
    }
  }

  const adminBanner = byId("admin-request");
  if (adminBanner) {
    adminBanner.hidden = !active;
    adminBanner.dataset.stage = stage;
    const titleEl = byId("admin-request-title");
    const subEl = byId("admin-request-subtitle");
    const camBox = byId("verify-cam-box");
    const approveBtn = byId("approve-remote-request");
    const cancelBtn = byId("cancel-remote-request");
    const completeBtn = byId("complete-request");
    if (stage === "approved") {
      if (titleEl) titleEl.textContent = "🖐️ 원격 제어 활성화됨 · 담배 판매 진행 중";
      if (subEl) subEl.textContent = "성인 인증이 승인되어 원격 모드가 켜졌습니다. RealSense 화면의 손 스켈레톤으로 담배를 구매 쇼핑백에 넣은 뒤 [담배 판매 완료]를 눌러주세요.";
      if (camBox) camBox.hidden = true;
      if (approveBtn) approveBtn.hidden = true;
      if (cancelBtn) cancelBtn.hidden = true;
      if (completeBtn) completeBtn.hidden = false;
    } else {
      if (titleEl) titleEl.textContent = "🚬 고객 담배 성인 인증 및 구매 요청";
      if (subEl) subEl.textContent = "아래 고객 웹캠으로 성인 확인 후 [성인 인증 승인]을 누르면 원격 모드가 자동으로 켜집니다.";
      if (camBox) camBox.hidden = false;
      if (approveBtn) approveBtn.hidden = false;
      if (cancelBtn) cancelBtn.hidden = false;
      if (completeBtn) completeBtn.hidden = true;
    }
  }

  const button = byId("cigarette-request");
  if (button) button.disabled = active || button.dataset.pending === "true";
  if (byId("admin-request-details")) {
    byId("admin-request-details").textContent = [request?.item, request?.message].filter(Boolean).join(" · ");
  }

  if (prevStage !== stage) {
    if (stage === "requested") {
      playExpiryBeep(false);
      if (!byId("view-admin").hidden) {
        toast("🚬 고객이 담배 성인 인증을 요청했습니다. 웹캠을 확인 후 승인해 주세요.");
      }
    } else if (stage === "approved") {
      playExpiryBeep(false);
      if (!byId("view-customer").hidden) {
        toast("✅ 성인 인증이 승인되었습니다! 직원이 담배를 구매 쇼핑백에 담아드리고 있습니다.");
      } else {
        toast("✅ 성인 인증 승인 · 원격 제어 모드가 켜졌습니다!");
      }
    } else if (stage === "completed" && prevStage === "approved") {
      playExpiryBeep(false);
      if (!byId("view-customer").hidden) {
        toast("🎉 담배 전달이 완료되었습니다! 구매 쇼핑백에서 수령해 주세요.");
      } else {
        toast("✅ 담배 판매 완료 · 원격 모드를 끄고 홈 자세로 복귀합니다.");
      }
    }
  }
}

function renderVest(vest, allowSimulation = true) {
  const source = vest.source === "web_ui_sim" ? "시뮬레이션" : "자동 비전";
  const status = vest.detected ? `감지됨 (${Math.round(vest.confidence * 100)}%)` : "미감지";
  setBadge("vest-status", vest.live ? `형광조끼: ${status} · ${source}` : "형광조끼: 미연결",
    !vest.live ? "" : vest.detected ? "ok" : "info");
  if (byId("vest-pip-badge")) {
    if (handCamActive) {
      setBadge("vest-pip-badge", "손 추적 중", "ok");
    } else {
      setBadge(
        "vest-pip-badge",
        !vest.live ? "미연결" : vest.detected ? `조끼 ${Math.round(vest.confidence * 100)}%` : "조끼 대기",
        !vest.live ? "" : vest.detected ? "ok" : "info",
      );
    }
  }
  for (const id of ["simulate-employee", "simulate-customer"]) {
    const el = byId(id);
    if (el) el.hidden = !allowSimulation;
  }
}

function renderCustomerInventory(inventory) {
  const excluded = new Set(["EXPIRED", "MARKERCONTAMINATED", "MARKER_CONTAMINATED", "UNREADABLE", "UNJUDGEABLE"]);
  const counts = new Map();
  for (const item of inventory) {
    if (!item?.name) continue;
    const status = String(item.status || "").toUpperCase();
    if (excluded.has(status)) continue;
    counts.set(item.name, (counts.get(item.name) || 0) + 1);
  }
  const cards = [...counts.entries()].map(([name, count]) => {
    const card = element("li");
    card.append(element("strong", name), element("span", `구매 가능 · ${count}개`, "badge ok"));
    return card;
  });
  byId("customer-inventory").replaceChildren(...(cards.length ? cards : [element("li", "현재 진열된 상품을 확인하고 있어요.", "empty")]));
}

function stripInternalCodes(raw) {
  return String(raw || "")
    .replace(/^\[[A-Z0-9_:]+\]\s*/g, "")
    .replace(/\s*\([^)]*(?:tier_|inbound|checkout|flip_zone|disposal|det_|->)[^)]*\)/gi, "")
    .replace(/\[['"][^\]]*['"]\]/g, (m) => m.slice(1, -1).replace(/['"]/g, ""))
    .trim();
}

function formatCustomerProgress(state) {
  if (state.emergency_stop) {
    return {text: "안전을 위해 로봇이 잠시 멈췄습니다. 직원이 확인 중이니 잠시만 기다려 주세요.", step: "select"};
  }
  const reqStage = state.remote_request_stage || state.remote_request?.stage || "";
  if (reqStage === "approved") {
    return {text: "✅ 성인 인증이 완료되었습니다! 직원이 원격으로 담배를 구매 쇼핑백에 담아드리고 있어요.", step: "pickup"};
  }
  if (reqStage === "completed") {
    return {text: "🎉 담배 전달이 완료되었습니다! 구매 쇼핑백에서 상품을 수령해 주세요.", step: "done"};
  }
  if (state.remote_request?.active) {
    return {text: "📷 성인 인증을 위해 카메라 앞을 봐주세요. 직원이 확인 후 승인하면 바로 전달해 드립니다.", step: "pickup"};
  }
  const vSt = state.voice_state?.state || "idle";
  if (vSt === "listening") {
    return {text: "고객님의 주문을 귀 기울여 듣고 있어요. 원하시는 상품을 말씀해 주세요.", step: "select"};
  }
  if (vSt === "transcribing") {
    return {text: "말씀하신 내용을 확인하고 있어요. 잠시만 기다려 주세요.", step: "pickup"};
  }
  const logs = Array.isArray(state.agent_log) ? state.agent_log : [];
  const latest = logs.at(-1) || "";
  if (!latest) {
    return {text: "원하시는 상품을 선택하거나 음성으로 편하게 주문해 주세요.", step: "select"};
  }
  if (/입고\s*3단|매대\s*검수|폐기\s*처리를\s*완료|\[INCOMPLETE_FLIP_DROP\]/.test(latest) && state.mode === "CUSTOMER") {
    return {text: "원하시는 상품을 선택하거나 음성으로 편하게 주문해 주세요.", step: "select"};
  }
  if (/^\[CLARIFY/.test(latest)) {
    const parts = latest.split("->");
    const q = stripInternalCodes(parts.length > 1 ? parts.slice(1).join("->") : latest);
    return {text: q || "찾으시는 상품명을 한 번 더 말씀해 주세요.", step: "select"};
  }
  if (/^\[BLOCKED\]/.test(latest)) {
    if (/CUSTOMER\s*모드|직원\s*조끼/.test(latest)) {
      return {text: "매장 진열 및 검수 기능은 직원 전용입니다. 구매하실 상품을 선택하거나 말씀해 주세요.", step: "select"};
    }
    return {text: "현재 다른 작업을 마무리하고 있어요. 잠시 후 다시 주문해 주세요.", step: "select"};
  }
  if (/^\[REMOTE_AUTH_REQUIRED\]/.test(latest)) {
    return {text: "담배는 성인 확인 후 직원이 원격으로 전달해 드립니다. 잠시만 기다려 주세요.", step: "pickup"};
  }
  if (/^\[BUSY\]/.test(latest)) {
    return {text: "이전 주문을 먼저 준비하고 있어요. 완료 후 바로 도와드리겠습니다.", step: "pickup"};
  }
  if (/^\[PARTIAL_CANCELLED\]/.test(latest)) {
    return {text: "주문을 취소했습니다. 다른 필요하신 상품을 선택해 주세요.", step: "select"};
  }
  if (/^\[STOCK\]/.test(latest)) {
    return {text: stripInternalCodes(latest), step: "select"};
  }
  if (/^\[(?:PARSE|KG_STATIC)\]/.test(latest)) {
    return {text: "주문하신 상품을 확인하고 있어요. 잠시만 기다려 주세요.", step: "pickup"};
  }
  if (/^\[GRASP_FAIL_RETRY\]/.test(latest)) {
    return {text: "상품을 더 안전하게 집기 위해 위치를 다시 맞추고 있어요.", step: "pickup"};
  }
  if (/^\[ACTION_FAIL\]/.test(latest)) {
    return {text: "죄송합니다. 상품을 꺼내는 중 문제가 생겨 직원의 확인이 필요합니다.", step: "select"};
  }
  if (/^\[ACTION\]\s*(?:scan_|closeup_)/.test(latest)) {
    return {text: "로봇이 진열대에서 주문하신 상품의 위치를 찾고 있어요.", step: "pickup"};
  }
  if (/^\[ACTION\]\s*pick_place/.test(latest)) {
    return {text: "로봇이 주문하신 상품을 조심스럽게 구매 쇼핑백에 담고 있어요.", step: "pickup"};
  }
  if (/^\[ACTION\]\s*(?:reorient|nudge|align)/.test(latest)) {
    return {text: "상품을 안전하게 잡기 좋은 방향으로 정돈하고 있어요.", step: "pickup"};
  }
  if (/^\[ACTION\]\s*home/.test(latest)) {
    return {text: "상품 준비를 마무리하고 있어요. 곧 수령하실 수 있습니다.", step: "pickup"};
  }
  const cleaned = stripInternalCodes(latest);
  if (/준비가\s*완료|전달을\s*완료|전달했습니다|담아\s*드렸습니다|수령해/.test(cleaned)) {
    return {text: cleaned, step: "done"};
  }
  if (/품절|재고\s*부족|찾지\s*못했습니다/.test(cleaned)) {
    return {text: cleaned, step: "select"};
  }
  if (vSt === "done" && state.voice_state?.message) {
    const vClean = stripInternalCodes(state.voice_state.message);
    if (vClean && !/CUSTOMER\s*모드|intent|verify_remote_key/i.test(vClean)) {
      const isDone = /완료|담아\s*드렸습니다|수령해/.test(vClean);
      return {text: vClean, step: isDone ? "done" : "select"};
    }
  }
  return {text: "원하시는 상품을 선택하거나 음성으로 편하게 주문해 주세요.", step: "select"};
}

let browserTtsEnabled = true;
let lastSpokenKey = "";
function speakBrowserFallback(text, force = false) {
  if ((!browserTtsEnabled && !force) || !("speechSynthesis" in window)) return;
  const orch = lastNodeHealth && lastNodeHealth.orchestrator;
  const orchOnline = Boolean(orch && orch.alive && !orch.stale);
  // orchestrator가 실행 중이면 서버 스피커(SpeechTTS)로 음성이 나가므로 중복 재생하지 않는다(테스트 버튼 클릭 시에만 강제 재생).
  if (orchOnline && !force) return;
  const clean = stripInternalCodes(text)
    .replace(/\s*\([^()]*\)|\s*（[^（）]*）|\s*\[[^\[\]]*\]|\s*\{[^{}]*\}|\s*【[^【】]*】|\s*〔[^〔〕]*〕/g, " ")
    .replace(/\s+/g, " ")
    .trim();
  if (!clean) return;
  try {
    window.speechSynthesis.cancel();
    const utter = new SpeechSynthesisUtterance(clean);
    utter.lang = "ko-KR";
    utter.rate = 1.05;
    window.speechSynthesis.speak(utter);
  } catch {}
}

function playExpiryBeep(urgent = false) {
  try {
    const AudioCtx = window.AudioContext || window.webkitAudioContext;
    if (!AudioCtx) return;
    if (!expiryAudioCtx) expiryAudioCtx = new AudioCtx();
    if (expiryAudioCtx.state === "suspended") expiryAudioCtx.resume().catch(() => {});
    const now = expiryAudioCtx.currentTime;
    const osc = expiryAudioCtx.createOscillator();
    const gain = expiryAudioCtx.createGain();
    osc.type = "sine";
    osc.frequency.setValueAtTime(urgent ? 880 : 660, now);
    gain.gain.setValueAtTime(0.08, now);
    gain.gain.exponentialRampToValueAtTime(0.001, now + (urgent ? 0.16 : 0.24));
    osc.connect(gain);
    gain.connect(expiryAudioCtx.destination);
    osc.start(now);
    osc.stop(now + (urgent ? 0.17 : 0.25));
  } catch {}
}

function renderEmployeeExpiryAlarm(state) {
  const banner = byId("employee-expiry-banner");
  if (!banner) return;
  const timer = state.employee_timer;
  const rem = timer && typeof timer.remaining_sec === "number" ? timer.remaining_sec : null;
  const taskActive = Boolean(timer && timer.task_active);
  if (state.mode !== "EMPLOYEE" || taskActive || rem === null || rem <= 0 || rem > 30) {
    banner.hidden = true;
    delete banner.dataset.urgent;
    expiryAlarmEntered = false;
    lastExpiryBeepSec = -1;
    return;
  }
  const sec = Math.max(1, Math.ceil(rem));
  const urgent = sec <= 10;
  banner.hidden = false;
  if (urgent) banner.dataset.urgent = "true";
  else delete banner.dataset.urgent;
  const titleEl = byId("employee-expiry-title");
  if (titleEl) titleEl.textContent = `⏰ 직원 모드 만료 ${sec}초 전입니다!`;
  if (!expiryAlarmEntered) {
    expiryAlarmEntered = true;
    lastExpiryBeepSec = sec;
    playExpiryBeep(false);
    toast(`⏰ 직원 모드 만료 ${sec}초 전입니다. 연장하려면 카메라에 조끼를 비춰 주세요.`, true);
  } else if (sec <= 5 && sec !== lastExpiryBeepSec) {
    lastExpiryBeepSec = sec;
    playExpiryBeep(true);
  }
}

function triggerVestGateReload() {
  if (reloadScheduled) return;
  reloadScheduled = true;
  if (typeof stopHandCam === "function") stopHandCam(true);
  if (typeof stopJog === "function") stopJog(false, false, true);
  if (remoteToken && navigator.sendBeacon) {
    const payload = new Blob([JSON.stringify({token: remoteToken})], {type: "application/json"});
    navigator.sendBeacon("/api/remote/deactivate", payload);
    remoteToken = null;
  }
  sessionStorage.removeItem("adminUnlocked");
  sessionStorage.removeItem("remoteToken");
  sessionStorage.setItem("reloadToVestGate", "1");
  location.reload();
}

function render(state) {
  if (requestedView !== "kiosk" && previousMode !== undefined && previousMode !== state.mode) {
    if (state.mode === "CUSTOMER") {
      manualGateLocked = false;
      if (previousMode === "EMPLOYEE") {
        // 직원 모드 만료(EMPLOYEE -> CUSTOMER) 시 UI 창을 자동으로 새로고침해 직원 인증(조끼) 창으로 이동한다.
        triggerVestGateReload();
        return;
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
    if (state.mode === "EMPLOYEE" && !adminUnlocked) {
      // 형광조끼 5프레임 연속 인식으로 orchestrator가 EMPLOYEE 모드로 전환되면 비밀번호 재입력 없이 매장 관리 화면을 즉시 연다.
      adminUnlocked = true;
      manualGateLocked = false;
      sessionStorage.setItem("adminUnlocked", "1");
      selectAdminMode("store");
      syncAdminGate(true);
      toast("🦺 직원 형광조끼가 인증되어 매장 관리 화면이 열렸습니다.");
    }
  } else if (state.mode === "EMPLOYEE" && !adminUnlocked && !manualGateLocked && Boolean(state.vest_status?.detected)) {
    adminUnlocked = true;
    sessionStorage.setItem("adminUnlocked", "1");
    selectAdminMode("store");
    if (byId("auto-follow").checked) selectView("admin");
    syncAdminGate(true);
    toast("🦺 직원 형광조끼가 인증되어 매장 관리 화면이 열렸습니다.");
  }
  previousMode = state.mode;
  renderRemoteRequest(state.remote_request, state.remote_request_stage);
  renderVest(state.vest_status, state.allow_vest_simulation !== false);
  renderEmployeeExpiryAlarm(state);
  syncAdminGate(Boolean(state.vest_status?.detected));
  const inRemoteGrace = Boolean(remoteToken && Date.now() < remoteGraceUntil);
  if (state.remote_override) {
    remoteGraceUntil = 0;
    remoteEnabled = true;
  } else if (!inRemoteGrace) {
    remoteEnabled = false;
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
  const remoteToggleBtn = byId("remote-toggle-btn");
  if (remoteToggleBtn) {
    const activeRemote = Boolean(remoteEnabled && remoteToken);
    if (activeRemote || remoteRequestStage === "approved") {
      remoteToggleBtn.disabled = false;
      remoteToggleBtn.textContent = "✅ 담배 판매 완료 (원격 종료 · 홈 복귀)";
      remoteToggleBtn.className = "danger";
    } else if (remoteRequestActive && remoteRequestStage === "requested") {
      remoteToggleBtn.disabled = false;
      remoteToggleBtn.textContent = "✅ 성인 인증 승인 (원격 시작)";
      remoteToggleBtn.className = "primary";
    } else {
      remoteToggleBtn.disabled = true;
      remoteToggleBtn.textContent = "🚬 고객 담배 승인 대기 중";
      remoteToggleBtn.className = "";
    }
  }
  const handCamBtn = byId("hand-cam-toggle");
  if (handCamBtn) {
    handCamBtn.disabled = Boolean(state.emergency_stop);
  }
  if (!remoteEnabled || !remoteToken || state.emergency_stop) {
    stopJog(false, false);
    if (state.emergency_stop && typeof stopHandCam === "function") stopHandCam(false);
  }
  byId("controls").disabled = !remoteEnabled || !remoteToken || state.emergency_stop;
  if (adminUnlocked && remoteEnabled && remoteToken && !state.emergency_stop && !handCamActive && !handCamStarting) {
    setTimeout(() => {
      if (adminUnlocked && remoteEnabled && remoteToken && !byId("controls").disabled && !handCamActive && !handCamStarting) {
        startHandCam();
      }
    }, 150);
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
  const custInfo = formatCustomerProgress(state);
  byId("customer-progress").textContent = custInfo.text;
  if (custInfo.step === "done" && custInfo.text !== lastSpokenKey) {
    lastSpokenKey = custInfo.text;
    speakBrowserFallback(custInfo.text);
  }
  const stepsEl = byId("kiosk-steps");
  if (stepsEl) {
    for (const item of stepsEl.querySelectorAll("li")) {
      item.classList.toggle("active", item.dataset.step === custInfo.step);
    }
  }
  const nextLog = JSON.stringify([state.agent_log, state.ui_events]);
  if (nextLog !== logKey) {
    logKey = nextLog;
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
    titleEl.textContent = text ? `안내 완료 · 「${text}」` : "안내를 완료했습니다";
    const cleanSub = /CUSTOMER\s*모드|직원\s*조끼/.test(msg)
      ? "매장 관리 기능은 직원 전용입니다. 원하시는 상품을 주문해 주세요."
      : stripInternalCodes(msg);
    subEl.textContent = cleanSub || "요청하신 안내가 완료되었습니다";
  } else if (st === "empty") {
    clearInterval(voiceBarTimer);
    voiceBarTimer = null;
    titleEl.textContent = "음성이 들리지 않았어요";
    subEl.textContent = "마이크 가까이에서 다시 말씀해 주세요";
  } else if (st === "error") {
    clearInterval(voiceBarTimer);
    voiceBarTimer = null;
    titleEl.textContent = "잠시 후 다시 말씀해 주세요";
    subEl.textContent = "음성 연결 상태를 확인하고 있습니다";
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
  active: true, stage: "requested", item: "담배", message: "고객이 담배 성인 인증 및 구매를 요청했습니다.", send_text_cmd: true,
}, "직원에게 성인 인증 및 담배 구매를 요청했습니다.");
bindAction("simulate-employee", "/api/vest_simulate", {detected: true}, "직원 모드 전환을 요청했습니다.");
bindAction("simulate-customer", "/api/vest_simulate", {detected: false}, "고객 모드 복귀를 요청했습니다.");

async function approveCigaretteRequest() {
  if (!adminUnlocked) {
    toast("먼저 형광조끼 인증 또는 관리자 비밀번호로 직원 인증을 완료해 주세요.", true);
    return;
  }
  if (!remoteRequestActive) {
    toast("접수된 고객 담배 요청이 없습니다.", true);
    return;
  }
  selectView("admin");
  try {
    const remoteOk = await setRemoteModeForTab(true);
    if (!remoteOk) {
      toast("원격 제어 활성화에 실패하여 담배 승인을 보류했습니다.", true);
      return;
    }
    const res = await post("/api/remote_request", {
      active: true,
      stage: "approved",
      item: "담배",
      message: "성인 인증이 승인되었습니다. 직원이 원격으로 담배를 구매 쇼핑백에 담아드리고 있습니다.",
      send_text_cmd: false,
    });
    if (res.remote_request) renderRemoteRequest(res.remote_request, res.remote_request_stage || "approved");
  } catch (error) {
    toast(error.message || "승인 처리에 실패했습니다.", true);
  }
}

async function cancelCigaretteRequest() {
  try {
    const res = await post("/api/remote_request", {
      active: false, stage: "idle", item: "", message: "요청이 취소되었습니다.", send_text_cmd: false,
    });
    if (res.remote_request) renderRemoteRequest(res.remote_request, res.remote_request_stage);
    toast("담배 구매 요청을 취소했습니다.");
  } catch (error) {
    toast(error.message, true);
  }
}

async function completeCigaretteSale() {
  stopJog(false, false, true);
  if (typeof stopHandCam === "function") stopHandCam(true);
  const tokenToComplete = remoteToken;
  remoteToken = null;
  remoteGraceUntil = 0;
  sessionStorage.removeItem("remoteToken");
  try {
    const res = await post(
      "/api/remote/complete_sale",
      {},
      false,
      tokenToComplete ? {"X-Remote-Token": tokenToComplete} : {},
    );
    remoteEnabled = false;
    if (res.remote_request) renderRemoteRequest(res.remote_request, res.remote_request_stage);
    toast("✅ 담배 판매 완료! 원격 모드를 끄고 로봇이 홈 자세로 복귀합니다.");
  } catch (error) {
    toast(error.message || "판매 완료 처리에 실패했습니다.", true);
  }
}

byId("approve-remote-request")?.addEventListener("click", approveCigaretteRequest);
byId("cancel-remote-request")?.addEventListener("click", cancelCigaretteRequest);
byId("complete-request")?.addEventListener("click", completeCigaretteSale);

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
      remoteGraceUntil = enableRemote ? Date.now() + 4000 : 0;
      if (remoteToken) sessionStorage.setItem("remoteToken", remoteToken);
      else sessionStorage.removeItem("remoteToken");
      byId("controls").disabled = !remoteEnabled || !remoteToken || byId("estop-state").classList.contains("error");
      const handCamBtn = byId("hand-cam-toggle");
      if (handCamBtn) handCamBtn.disabled = byId("controls").disabled;
      if (unlockTarget) {
        adminUnlocked = true;
        manualGateLocked = false;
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
  if (remoteSyncInFlight) return Boolean(enableRemote ? (remoteEnabled && remoteToken) : !remoteEnabled);
  remoteSyncInFlight = true;
  let ok = false;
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
      ok = true;
    } else if (!remoteToken || !remoteEnabled) {
      const response = await post("/api/remote/verify", {admin_key: cachedAdminKey, enable_remote: true});
      if (response.granted) {
        remoteEnabled = true;
        remoteToken = response.remote_token || null;
        remoteGraceUntil = Date.now() + 3000;
        if (remoteToken) sessionStorage.setItem("remoteToken", remoteToken);
        ok = Boolean(remoteEnabled && remoteToken);
      } else {
        toast(response.reason || "원격 모드 활성화에 실패했습니다.", true);
      }
    } else {
      ok = true;
    }
    byId("controls").disabled = !remoteEnabled || !remoteToken || byId("estop-state").classList.contains("error");
    setBadge(
      "remote-state",
      !remoteEnabled ? "비활성" : remoteToken ? "활성" : "활성 (웹 인증 필요)",
      !remoteEnabled ? "" : remoteToken ? "ok" : "warn",
    );
    if (enableRemote && adminUnlocked && remoteEnabled && remoteToken && !byId("controls").disabled && !handCamActive && !handCamStarting) {
      startHandCam();
    }
    return ok;
  } catch (error) {
    toast(error.message, true);
    return false;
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
  // 고객의 담배 구매 요청이 승인된 경우에만 원격 모드가 켜지도록, 입장 시에는 원격 비활성 상태로 통합 화면에 입장한다.
  submitRemoteVerify(event.currentTarget, "gate-admin-key", false, "store");
});

byId("gate-manual-toggle").addEventListener("click", () => {
  manualAuthOpen = !manualAuthOpen;
  syncAdminGate();
  if (manualAuthOpen) byId("gate-admin-key").focus();
});

function selectAdminMode(mode) {
  // 매장 관리와 원격 제어가 단일 화면(#admin-mode-store)으로 통합됨에 따라 원격 손 제어 상태만 전환한다.
  adminSubMode = mode === "remote" ? "remote" : "store";
  const storePane = byId("admin-mode-store");
  if (storePane) storePane.hidden = false;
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

const remoteToggleBtn = byId("remote-toggle-btn");
if (remoteToggleBtn) {
  remoteToggleBtn.addEventListener("click", () => {
    const activeRemote = Boolean(remoteEnabled && remoteToken);
    if (activeRemote || remoteRequestStage === "approved") {
      completeCigaretteSale();
    } else if (remoteRequestActive && remoteRequestStage === "requested") {
      approveCigaretteRequest();
    } else {
      toast("고객의 담배 구매 요청 승인 시에만 원격 모드가 활성화됩니다.", true);
    }
  });
}

const ttsTestBtn = byId("tts-test-btn");
if (ttsTestBtn) {
  ttsTestBtn.addEventListener("click", () => {
    playExpiryBeep(false);
    speakBrowserFallback("음성 안내가 활성화되었습니다.", true);
    const orch = lastNodeHealth && lastNodeHealth.orchestrator;
    const orchOnline = Boolean(orch && orch.alive && !orch.stale);
    toast(orchOnline
      ? "🔊 오디오 잠금이 해제되었습니다. 시스템 스피커(TTS)와 브라우저 알림음이 모두 활성 상태입니다."
      : "🔊 브라우저 음성 안내가 활성화되었습니다.");
  });
}

function toggleRealsenseFullscreen() {
  const stage = byId("hand-stage");
  if (!stage) return;
  if (document.fullscreenElement) {
    document.exitFullscreen?.().catch(() => {});
  } else {
    stage.requestFullscreen?.().catch(() => {
      toast("전체화면을 지원하지 않는 브라우저 환경입니다.", true);
    });
  }
}
byId("realsense-fullscreen-btn")?.addEventListener("click", toggleRealsenseFullscreen);
byId("stage-fullscreen-exit")?.addEventListener("click", toggleRealsenseFullscreen);
document.addEventListener("fullscreenchange", () => {
  const isFs = document.fullscreenElement === byId("hand-stage");
  const exitBtn = byId("stage-fullscreen-exit");
  const fsBtn = byId("realsense-fullscreen-btn");
  if (exitBtn) exitBtn.hidden = !isFs;
  if (fsBtn) fsBtn.textContent = isFs ? "✕ 전체화면 종료" : "⛶ 전체화면";
});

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
    hand({...neutral, gripper_closed, gripper_immediate: true, stop: false})
      .then(() => {
        toast(gripper_closed ? "그리퍼를 담배 파지 폭(46mm · 3N)으로 닫았습니다." : "그리퍼를 열었습니다 (80mm).");
      })
      .catch((error) => {
        toast(error.message, true);
      });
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

function withTimeout(promise, ms, label) {
  return Promise.race([
    promise,
    new Promise((_, reject) => setTimeout(() => reject(new Error(`${label} 시간 초과`)), ms)),
  ]);
}

async function ensureHandLandmarker() {
  if (!handLandmarkerPromise) {
    handLandmarkerPromise = (async () => {
      const vision = await withTimeout(import(TASKS_VISION_ESM), 12000, "MediaPipe 모듈 로드");
      const fileset = await withTimeout(vision.FilesetResolver.forVisionTasks(TASKS_VISION_WASM), 12000, "WASM 로드");
      try {
        return await withTimeout(
          vision.HandLandmarker.createFromOptions(fileset, {
            baseOptions: {modelAssetPath: HAND_MODEL_URL, delegate: "GPU"},
            runningMode: "VIDEO",
            numHands: 1,
            minHandDetectionConfidence: 0.55,
            minHandPresenceConfidence: 0.5,
            minTrackingConfidence: 0.5,
          }),
          6000,
          "GPU 손 모델 초기화",
        );
      } catch {
        return await withTimeout(
          vision.HandLandmarker.createFromOptions(fileset, {
            baseOptions: {modelAssetPath: HAND_MODEL_URL, delegate: "CPU"},
            runningMode: "VIDEO",
            numHands: 1,
            minHandDetectionConfidence: 0.55,
            minHandPresenceConfidence: 0.5,
            minTrackingConfidence: 0.5,
          }),
          15000,
          "CPU 손 모델 초기화",
        );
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
    const mag = Math.hypot(dx, dy);
    if (mag > maxCmdPx && mag > 1e-6) {
      const scale = maxCmdPx / mag;
      dx *= scale;
      dy *= scale;
    }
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
    ctx.strokeStyle = "rgba(9, 14, 22, 0.8)";
    ctx.lineWidth = 4.5;
    ctx.beginPath();
    ctx.moveTo(0, zTop); ctx.lineTo(width, zTop);
    ctx.moveTo(0, zBot); ctx.lineTo(width, zBot);
    ctx.stroke();
    ctx.strokeStyle = "#ffc16e";
    ctx.lineWidth = 2;
    ctx.stroke();
    ctx.font = "bold 16px system-ui";
    ctx.strokeStyle = "rgba(9, 14, 22, 0.9)";
    ctx.lineWidth = 4;
    ctx.strokeText("UP (+Z)", cx - 32, Math.max(22, zTop - 8));
    ctx.strokeText("DOWN (-Z)", cx - 42, Math.min(height - 10, zBot + 22));
    ctx.fillStyle = "#ffc16e";
    ctx.fillText("UP (+Z)", cx - 32, Math.max(22, zTop - 8));
    ctx.fillText("DOWN (-Z)", cx - 42, Math.min(height - 10, zBot + 22));
  } else {
    ctx.strokeStyle = "rgba(9, 14, 22, 0.65)";
    ctx.lineWidth = 4;
    ctx.strokeRect(marginX, marginY, width - marginX * 2, height - marginY * 2);
    ctx.strokeStyle = "rgba(231, 239, 251, 0.65)";
    ctx.lineWidth = 2;
    ctx.strokeRect(marginX, marginY, width - marginX * 2, height - marginY * 2);
  }

  ctx.strokeStyle = "rgba(9, 14, 22, 0.8)";
  ctx.lineWidth = 3;
  ctx.beginPath();
  ctx.moveTo(cx - 9, cy); ctx.lineTo(cx + 9, cy);
  ctx.moveTo(cx, cy - 9); ctx.lineTo(cx, cy + 9);
  ctx.stroke();
  ctx.strokeStyle = "rgba(231, 239, 251, 0.85)";
  ctx.lineWidth = 1.5;
  ctx.stroke();

  if (!mirroredLandmarks) return;

  // RealSense 밝은 배경 위에서도 손 스켈레톤이 선명히 보이도록 어두운 외곽선 후 밝은 시안 골격을 그린다.
  for (const [color, lw] of [["rgba(9, 14, 22, 0.85)", 6.0], ["#62d8f0", 2.8]]) {
    ctx.strokeStyle = color;
    ctx.lineWidth = lw;
    ctx.lineCap = "round";
    for (const [start, end] of HAND_CONNECTIONS) {
      ctx.beginPath();
      ctx.moveTo(mirroredLandmarks[start].x * width, mirroredLandmarks[start].y * height);
      ctx.lineTo(mirroredLandmarks[end].x * width, mirroredLandmarks[end].y * height);
      ctx.stroke();
    }
  }

  for (let i = 0; i < mirroredLandmarks.length; i += 1) {
    const px = mirroredLandmarks[i].x * width;
    const py = mirroredLandmarks[i].y * height;
    const r = i === 8 || i === 12 ? 5.5 : 4.0;
    ctx.fillStyle = "rgba(9, 14, 22, 0.9)";
    ctx.beginPath();
    ctx.arc(px, py, r + 1.8, 0, Math.PI * 2);
    ctx.fill();
    ctx.fillStyle = i === 8 || i === 12 ? "#6aebac" : "#e7effb";
    ctx.beginPath();
    ctx.arc(px, py, r, 0, Math.PI * 2);
    ctx.fill();
  }

  const palmX = Math.round(hud.cx * width);
  const palmY = Math.round(hud.cy * height);
  const moving = Math.abs(command.dx_px) > 0.5 || Math.abs(command.dy_px) > 0.5 || Math.abs(command.dz_px) > 0.5;
  const vecColor = moving ? "#6aebac" : "#ffc16e";
  ctx.strokeStyle = "rgba(9, 14, 22, 0.85)";
  ctx.lineWidth = 5.5;
  ctx.beginPath();
  ctx.moveTo(cx, cy);
  ctx.lineTo(palmX, palmY);
  ctx.stroke();
  ctx.strokeStyle = vecColor;
  ctx.lineWidth = 2.8;
  ctx.stroke();
  ctx.fillStyle = vecColor;
  ctx.beginPath();
  ctx.arc(palmX, palmY, 6.5, 0, Math.PI * 2);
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
  const pipVideo = byId("vest-pip-video");
  if (pipVideo) {
    pipVideo.srcObject = null;
    pipVideo.hidden = true;
  }
  const pipImg = byId("vest-pip-img");
  if (pipImg) pipImg.hidden = false;
  const canvas = byId("hand-canvas");
  if (canvas) {
    const ctx = canvas.getContext("2d");
    ctx?.clearRect(0, 0, canvas.width, canvas.height);
  }
  const toggle = byId("hand-cam-toggle");
  if (toggle) toggle.textContent = "📷 손 스켈레톤 시작";
  setBadge("hand-cam-status", "손 인식 대기", "");
  if (byId("hand-telemetry")) {
    byId("hand-telemetry").textContent = "대기 중 · 원격 손 제어를 켜면 이 RealSense 화면 위에 손 스켈레톤이 바로 표시됩니다";
  }
}

async function openWebcamWithRetry() {
  // RealSense 및 Intel IPU6 원시 서브디바이스를 제외하고 실제 웹캠(Camera Relay / Logitech C270 등)을 우선 선택한다.
  const constraintCandidates = [];
  try {
    const devices = await navigator.mediaDevices.enumerateDevices();
    const videos = devices.filter((d) => d.kind === "videoinput" && d.deviceId);
    const badRe = /realsense|depth|ipu6\s*isys|metadata|\bir\b/i;
    const prefRe = /camera\s*relay|c270|logitech|integrated|webcam|hd\s*camera/i;
    const good = videos.filter((d) => !badRe.test(d.label || ""));
    good.sort((a, b) => (prefRe.test(b.label || "") ? 1 : 0) - (prefRe.test(a.label || "") ? 1 : 0));
    for (const dev of good) {
      constraintCandidates.push({
        video: {deviceId: {exact: dev.deviceId}, width: {ideal: 640}, height: {ideal: 480}},
        audio: false,
      });
    }
  } catch {}
  constraintCandidates.push(
    {video: {width: {ideal: 640}, height: {ideal: 480}, facingMode: "user"}, audio: false},
    {video: {width: {ideal: 640}, height: {ideal: 480}}, audio: false},
    {video: true, audio: false},
  );
  let lastError = null;
  for (let attempt = 0; attempt < 8; attempt += 1) {
    for (const constraints of constraintCandidates) {
      try {
        return await withTimeout(navigator.mediaDevices.getUserMedia(constraints), 4000, "웹캠 연결");
      } catch (error) {
        lastError = error;
        if (["OverconstrainedError", "NotFoundError", "NotReadableError", "AbortError"].includes(error?.name)
            || /시간 초과/.test(String(error?.message || ""))) {
          continue;
        }
        throw error;
      }
    }
    await new Promise((resolve) => setTimeout(resolve, 350));
  }
  throw lastError || new Error("웹캠 장치를 열 수 없습니다.");
}

async function startHandCam() {
  if (handCamActive || handCamStarting) return;
  handCamStarting = true;
  const toggle = byId("hand-cam-toggle");
  if (toggle) toggle.disabled = true;
  try {
    // 1순위: webcam_node가 이미 송출 중인 /stream/webcam(#vest-pip-img)을 그대로 사용해
    // Intel IPU6 Camera Relay에서 Chrome getUserMedia가 멈추는 문제와 카메라 꺼짐을 원천 차단한다.
    const pipImg = byId("vest-pip-img");
    const pipVideo = byId("vest-pip-video");
    const useServerStream = Boolean(pipImg && pipImg.complete && pipImg.naturalWidth > 0);
    let usingBrowserStream = false;
    const video = byId("hand-video");
    if (!useServerStream) {
      if (!navigator.mediaDevices?.getUserMedia) {
        throw new Error("웹캠 스트림(/stream/webcam)과 브라우저 웹캠을 모두 사용할 수 없습니다.");
      }
      setBadge("hand-cam-status", "1/2 웹캠 연결 중", "warn");
      const stream = await openWebcamWithRetry();
      handCamStream = stream;
      video.srcObject = stream;
      await video.play();
      if (pipVideo) {
        pipVideo.srcObject = stream;
        pipVideo.hidden = false;
        pipVideo.play().catch(() => {});
      }
      if (pipImg) pipImg.hidden = true;
      usingBrowserStream = true;
    } else {
      if (pipVideo) pipVideo.hidden = true;
      if (pipImg) pipImg.hidden = false;
    }

    setBadge("hand-cam-status", "2/2 손 모델 로딩 중", "warn");
    const landmarker = await ensureHandLandmarker();
    handCamActive = true;
    handLastVideoTime = -1;
    handLastSendAt = 0;
    handStopSent = false;
    handFpsFrames = 0;
    handFpsWindowStart = performance.now();
    openHandWebSocket();

    byId("hand-stage").hidden = false;
    const toggleBtn = byId("hand-cam-toggle");
    if (toggleBtn) toggleBtn.textContent = "⏹️ 손 스켈레톤 중지";
    setBadge("hand-cam-status", "실행 중", "ok");

    const canvas = byId("hand-canvas");
    const ctx = canvas.getContext("2d");
    const scratch = document.createElement("canvas");
    const scratchCtx = scratch.getContext("2d");
    let lastDetectAt = 0;

    const loop = (now) => {
      if (!handCamActive || byId("estop-state").classList.contains("error")) {
        stopHandCam(false);
        return;
      }
      let ready = false;
      let width = 640;
      let height = 480;
      let detectSource = null;
      if (usingBrowserStream) {
        if (video.readyState >= 2 && video.currentTime !== handLastVideoTime) {
          handLastVideoTime = video.currentTime;
          width = video.videoWidth || 640;
          height = video.videoHeight || 480;
          detectSource = video;
          ready = true;
        }
      } else if (pipImg && pipImg.complete && pipImg.naturalWidth > 0 && now - lastDetectAt >= 36) {
        lastDetectAt = now;
        width = pipImg.naturalWidth || 640;
        height = pipImg.naturalHeight || 480;
        if (scratch.width !== width || scratch.height !== height) {
          scratch.width = width;
          scratch.height = height;
        }
        scratchCtx.drawImage(pipImg, 0, 0, width, height);
        detectSource = scratch;
        ready = true;
      }

      if (ready && detectSource) {
        if (canvas.width !== width || canvas.height !== height) {
          canvas.width = width;
          canvas.height = height;
        }
        // 웹캠 배경 대신 투명 캔버스를 비워 아래의 실시간 RealSense 영상 위에 손 스켈레톤만 덮어씌운다.
        ctx.clearRect(0, 0, width, height);

        const result = landmarker.detectForVideo(detectSource, now);
        const rawLandmarks = result?.landmarks?.[0];

        handFpsFrames += 1;
        if (now - handFpsWindowStart >= 1000) {
          handCurrentFps = Math.round((handFpsFrames * 1000) / (now - handFpsWindowStart));
          handFpsFrames = 0;
          handFpsWindowStart = now;
        }

        if (rawLandmarks) {
          // /stream/webcam은 webcam_node에서 이미 좌우반전(거울 모드)되어 있으므로 그대로 사용하고,
          // 브라우저 직접 getUserMedia 스트림일 때만 1 - x로 반전한다.
          const mirrored = usingBrowserStream
            ? rawLandmarks.map((pt) => ({x: 1 - pt.x, y: pt.y, z: pt.z}))
            : rawLandmarks.map((pt) => ({x: pt.x, y: pt.y, z: pt.z}));
          const {command, hud} = computeHandCommand(mirrored, width, height, handPrevGripperClosed);
          handPrevGripperClosed = command.gripper_closed;
          handStopSent = false;
          drawHandOverlay(ctx, width, height, mirrored, hud, command);
          if (now - handLastSendAt >= 40) {
            handLastSendAt = now;
            const transport = sendHandRealtime(command) || "로컬 미리보기";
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
  handCamToggleBtn.addEventListener("click", async () => {
    if (handCamActive) {
      stopHandCam(true);
    } else {
      startHandCam();
    }
  });
}

const reloadToVestGate = sessionStorage.getItem("reloadToVestGate") === "1";
if (reloadToVestGate) {
  sessionStorage.removeItem("reloadToVestGate");
  sessionStorage.removeItem("adminUnlocked");
  sessionStorage.removeItem("remoteToken");
  adminUnlocked = false;
  suppressCustomerAutoFollow = true;
}

if (requestedView === "kiosk") {
  selectView("customer");
  const switcher = document.querySelector(".view-switcher");
  if (switcher) switcher.hidden = true;
} else if (reloadToVestGate || requestedView === "admin") {
  selectView("admin");
} else {
  selectView("customer");
}
syncAdminGate(false);
if (reloadToVestGate) {
  toast("직원 모드가 만료되어 직원 인증(조끼) 화면으로 새로고침되었습니다.", true);
}

window.addEventListener("pagehide", () => {
  if (remoteToken && navigator.sendBeacon) {
    const payload = new Blob([JSON.stringify({token: remoteToken})], {type: "application/json"});
    navigator.sendBeacon("/api/remote/deactivate", payload);
    remoteToken = null;
  }
});

/* --- RViz-style Interactive 3D Point Cloud + Robot + Grasp Marker Viewer (Customer & Employee Modes) --- */
(() => {
  // 상단 시점: yaw=270°(1.5π)로 격자 가로·세로 축이 정면에서 0° 오차 없이 수평·수직 정렬되도록 설정
  const PRESETS = {
    default: {yaw: 3.82, pitch: 0.48, dist: 1680, target: [310, -170, 45]},
    inbound: {yaw: 4.35, pitch: 0.82, dist: 1020, target: [235, -485, -75]},
    top:     {yaw: Math.PI * 1.5, pitch: 1.45, dist: 1760, target: [330, -145, 0]},
  };

  let robotMeshes = null;
  const activeViewers = [];

  fetch("/static/robot_meshes.json", {cache: "force-cache"})
    .then((r) => (r.ok ? r.json() : null))
    .then((data) => {
      if (data && data.link_0) {
        robotMeshes = data;
        for (const v of activeViewers) v.scheduleRender();
      }
    })
    .catch(() => {});

  function createPointCloudViewer(config) {
    const canvas = byId(config.canvasId);
    if (!canvas) return null;
    const ctx = canvas.getContext("2d");

    const cam = {
      yaw: PRESETS.default.yaw,
      pitch: PRESETS.default.pitch,
      dist: PRESETS.default.dist,
      target: [...PRESETS.default.target],
    };

    let pcPoints = null;
    let pcCount = 0;
    let pcColors = [];
    let pcLinks = [];
    let pcLinkFrames = null;
    let pcFingerRad = 0.25;
    let pcTcpAxes = null;
    let pcMarkers = [];
    let pcZones = null;
    let pcLiveDepth = false;
    let pcPointSource = "none";
    let pcHasScan = false;
    let pcScanViews = 0;
    let pcScanZone = "";
    let sourceMode = config.defaultSource || "live";
    let pcDrag = null;
    let pcDirty = true;
    let pcFetchBusy = false;

    function applyPreset(name) {
      const p = PRESETS[name] || PRESETS.default;
      cam.yaw = p.yaw;
      cam.pitch = p.pitch;
      cam.dist = p.dist;
      cam.target = [...p.target];
      scheduleRender();
    }

    byId(config.presetDefaultId)?.addEventListener("click", () => applyPreset("default"));
    byId(config.presetInboundId)?.addEventListener("click", () => applyPreset("inbound"));
    byId(config.presetTopId)?.addEventListener("click", () => applyPreset("top"));

    const srcBtn = config.sourceToggleId ? byId(config.sourceToggleId) : null;
    const syncSourceBtn = () => {
      if (!srcBtn) return;
      const scanPreferred = sourceMode === "scan" || sourceMode === "auto";
      srcBtn.classList.toggle("primary", scanPreferred);
      srcBtn.setAttribute("aria-pressed", String(scanPreferred));
      srcBtn.textContent = sourceMode === "live" ? "실시간 Depth" : "스캔 3D 우선";
    };
    syncSourceBtn();
    srcBtn?.addEventListener("click", () => {
      sourceMode = sourceMode === "live" ? "auto" : "live";
      syncSourceBtn();
      pollPointCloud();
    });

    if (config.restrictedToggleId) {
      byId(config.restrictedToggleId)?.addEventListener("click", (ev) => {
        pcShowRestrictedManual = !pcShowRestrictedManual;
        ev.currentTarget.setAttribute("aria-pressed", String(pcShowRestrictedManual));
        scheduleRender();
      });
    }

    function decodePointCloud(b64, count) {
    if (!b64 || !count) {
      pcPoints = null;
      pcColors = [];
      pcCount = 0;
      return;
    }
    const bin = atob(b64);
    const len = bin.length;
    const n = Math.min(count, Math.floor(len / 8));
    const bytes = new Uint8Array(n * 8);
    for (let i = 0; i < n * 8; i++) bytes[i] = bin.charCodeAt(i);
    const dv = new DataView(bytes.buffer);
    const xyz = new Float32Array(n * 3);
    const colors = new Array(n);
    for (let i = 0; i < n; i++) {
      const off = i * 8;
      xyz[i * 3] = dv.getInt16(off, true);
      xyz[i * 3 + 1] = dv.getInt16(off + 2, true);
      xyz[i * 3 + 2] = dv.getInt16(off + 4, true);
      const c = dv.getUint16(off + 6, true);
      const r = ((c >> 11) & 0x1f) << 3;
      const g = ((c >> 5) & 0x3f) << 2;
      const b = (c & 0x1f) << 3;
      colors[i] = `rgb(${r},${g},${b})`;
    }
    pcPoints = xyz;
    pcColors = colors;
    pcCount = n;
  }

  function buildCameraBasis() {
    const cp = Math.cos(cam.pitch), sp = Math.sin(cam.pitch);
    const cy = Math.cos(cam.yaw), sy = Math.sin(cam.yaw);
    const ex = cam.target[0] + cam.dist * cp * cy;
    const ey = cam.target[1] + cam.dist * cp * sy;
    const ez = cam.target[2] + cam.dist * sp;
    // forward = normalize(target - eye)
    const fx = -cp * cy, fy = -cp * sy, fz = -sp;
    // right = normalize(forward x worldUp(0,0,1))
    let rx = fy, ry = -fx, rz = 0;
    const rl = Math.hypot(rx, ry) || 1;
    rx /= rl; ry /= rl;
    // up = right x forward
    const ux = ry * fz - rz * fy;
    const uy = rz * fx - rx * fz;
    const uz = rx * fy - ry * fx;
    return {ex, ey, ez, fx, fy, fz, rx, ry, rz, ux, uy, uz};
  }

  function projectPoint(x, y, z, basis, w, h, focal) {
    const dx = x - basis.ex, dy = y - basis.ey, dz = z - basis.ez;
    const cz = dx * basis.fx + dy * basis.fy + dz * basis.fz;
    if (cz <= 40) return null;
    const cx = dx * basis.rx + dy * basis.ry + dz * basis.rz;
    const cy = dx * basis.ux + dy * basis.uy + dz * basis.uz;
    return {
      u: w * 0.5 + (cx * focal) / cz,
      v: h * 0.5 - (cy * focal) / cz,
      cz,
    };
  }

  function drawLine3D(p1, p2, basis, w, h, focal, stroke, lineWidth = 1) {
    const a = projectPoint(p1[0], p1[1], p1[2], basis, w, h, focal);
    const b = projectPoint(p2[0], p2[1], p2[2], basis, w, h, focal);
    if (!a || !b) return;
    ctx.strokeStyle = stroke;
    ctx.lineWidth = lineWidth;
    ctx.beginPath();
    ctx.moveTo(a.u, a.v);
    ctx.lineTo(b.u, b.v);
    ctx.stroke();
  }

  function drawBoxWireframe(corners, basis, w, h, focal, stroke, fill, lineWidth = 1.5) {
    const proj = corners.map((p) => projectPoint(p[0], p[1], p[2], basis, w, h, focal));
    if (proj.some((p) => !p)) return null;
    if (fill) {
      const faces = [[0, 1, 2, 3], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]];
      ctx.fillStyle = fill;
      for (const f of faces) {
        ctx.beginPath();
        ctx.moveTo(proj[f[0]].u, proj[f[0]].v);
        for (let k = 1; k < 4; k++) ctx.lineTo(proj[f[k]].u, proj[f[k]].v);
        ctx.closePath();
        ctx.fill();
      }
    }
    const edges = [
      [0, 1], [1, 2], [2, 3], [3, 0],
      [4, 5], [5, 6], [6, 7], [7, 4],
      [0, 4], [1, 5], [2, 6], [3, 7],
    ];
    ctx.strokeStyle = stroke;
    ctx.lineWidth = lineWidth;
    ctx.beginPath();
    for (const [i, j] of edges) {
      ctx.moveTo(proj[i].u, proj[i].v);
      ctx.lineTo(proj[j].u, proj[j].v);
    }
    ctx.stroke();
    return proj;
  }

  function axisBoxCorners(x0, x1, y0, y1, z0, z1) {
    return [
      [x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
      [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1],
    ];
  }

  function renderPointCloudScene() {
    pcDirty = false;
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const rect = canvas.getBoundingClientRect();
    const cw = Math.max(320, Math.round((rect.width || 640) * dpr));
    const ch = Math.max(180, Math.round((rect.height || 360) * dpr));
    if (canvas.width !== cw || canvas.height !== ch) {
      canvas.width = cw;
      canvas.height = ch;
    }

    ctx.fillStyle = "#282830";
    ctx.fillRect(0, 0, cw, ch);

    const basis = buildCameraBasis();
    const focal = ch * 0.92;

    // 1) RViz 스타일 Base 평면 격자 (100mm 간격)
    for (let gx = -200; gx <= 900; gx += 100) {
      drawLine3D([gx, -700, 0], [gx, 400, 0], basis, cw, ch, focal, gx === 0 ? "#4b5563" : "#363842", dpr);
    }
    for (let gy = -700; gy <= 400; gy += 100) {
      drawLine3D([-200, gy, 0], [900, gy, 0], basis, cw, ch, focal, gy === 0 ? "#4b5563" : "#363842", dpr);
    }
    // Base 좌표축 (X:빨강, Y:초록, Z:파랑)
    drawLine3D([0, 0, 0], [95, 0, 0], basis, cw, ch, focal, "#ef4444", 2 * dpr);
    drawLine3D([0, 0, 0], [0, 95, 0], basis, cw, ch, focal, "#22c55e", 2 * dpr);
    drawLine3D([0, 0, 0], [0, 0, 95], basis, cw, ch, focal, "#3b82f6", 2 * dpr);

    // 1.5) 원격 모드 로봇팔 진입금지(맵 밖 · 2/3단 진열대 · 입고/폐기 · 본체 반경) 반투명 빨간색 음영 표시
    const showRestricted = Boolean(config.showRestricted && (remoteEnabled || pcShowRestrictedManual));
    const rsBtn = config.restrictedToggleId ? byId(config.restrictedToggleId) : null;
    if (rsBtn) rsBtn.classList.toggle("primary", showRestricted);
    if (showRestricted) {
      const rs = pcZones?.remote_safety || {
        x_min_mm: -160, x_max_mm: 525, y_min_mm: -580, y_max_mm: 95,
        min_radial_mm: 250, workbench_y_min_mm: -335, bag_corridor_x_max_mm: 60,
      };
      const drawFloorQuad = (x0, x1, y0, y1, fill, stroke) => {
        const pts = [[x0, y0, 1], [x1, y0, 1], [x1, y1, 1], [x0, y1, 1]]
          .map((p) => projectPoint(p[0], p[1], p[2], basis, cw, ch, focal));
        if (pts.some((p) => !p)) return;
        ctx.fillStyle = fill;
        ctx.beginPath();
        ctx.moveTo(pts[0].u, pts[0].v);
        for (let k = 1; k < 4; k++) ctx.lineTo(pts[k].u, pts[k].v);
        ctx.closePath();
        ctx.fill();
        if (stroke) {
          ctx.strokeStyle = stroke;
          ctx.lineWidth = 1.2 * dpr;
          ctx.stroke();
        }
      };
      const redFill = "rgba(239, 68, 68, 0.24)";
      const redStroke = "rgba(248, 113, 113, 0.55)";
      // 3단 진열대 및 상단 맵 밖 (Y > y_max)
      drawFloorQuad(-200, 900, rs.y_max_mm, 400, redFill, redStroke);
      // 2단 진열대 및 우측 맵 밖 (X > x_max, Y <= y_max)
      drawFloorQuad(rs.x_max_mm, 900, rs.workbench_y_min_mm, rs.y_max_mm, redFill, redStroke);
      // 입고상자·폐기상자 진입금지 구역 (X > bag_corridor_x_max, Y < workbench_y_min)
      drawFloorQuad(rs.bag_corridor_x_max_mm, 900, -700, rs.workbench_y_min_mm, redFill, redStroke);
      // 좌측 맵 밖 (X < x_min) 및 하단 맵 밖 (Y < y_min)
      drawFloorQuad(-200, rs.x_min_mm, -700, rs.y_max_mm, redFill, redStroke);
      drawFloorQuad(rs.x_min_mm, rs.bag_corridor_x_max_mm, -700, rs.y_min_mm, redFill, redStroke);
      // 로봇 본체 반경(r < min_radial_mm) 원형 진입금지 음영
      const bodyPts = [];
      const minR = Number(rs.min_radial_mm || 250);
      for (let i = 0; i < 28; i++) {
        const th = (i / 28) * Math.PI * 2;
        const p = projectPoint(Math.cos(th) * minR, Math.sin(th) * minR, 2, basis, cw, ch, focal);
        if (p) bodyPts.push(p);
      }
      if (bodyPts.length >= 20) {
        ctx.fillStyle = "rgba(239, 68, 68, 0.30)";
        ctx.strokeStyle = "rgba(248, 113, 113, 0.80)";
        ctx.lineWidth = 1.6 * dpr;
        ctx.beginPath();
        ctx.moveTo(bodyPts[0].u, bodyPts[0].v);
        for (let i = 1; i < bodyPts.length; i++) ctx.lineTo(bodyPts[i].u, bodyPts[i].v);
        ctx.closePath();
        ctx.fill();
        ctx.stroke();
      }
      // 원격 허용 활동 반경(L자형 작업대 + 구매쇼핑백) 녹색 외곽선
      const allowLoop = [
        [rs.x_min_mm, rs.y_max_mm, 3], [rs.x_max_mm, rs.y_max_mm, 3],
        [rs.x_max_mm, rs.workbench_y_min_mm, 3], [rs.bag_corridor_x_max_mm, rs.workbench_y_min_mm, 3],
        [rs.bag_corridor_x_max_mm, rs.y_min_mm, 3], [rs.x_min_mm, rs.y_min_mm, 3],
      ];
      for (let i = 0; i < allowLoop.length; i++) {
        drawLine3D(allowLoop[i], allowLoop[(i + 1) % allowLoop.length], basis, cw, ch, focal, "rgba(74, 222, 128, 0.85)", 2 * dpr);
      }
      drawZoneLabel(340, 260, 12, "원격 진입금지 (맵 밖)", "#fca5a5");
      drawZoneLabel(0, 0, 18, "진입금지(본체)", "#fca5a5");
      drawZoneLabel(460, -520, 12, "원격 진입금지", "#fca5a5");
    }

    // 2) 매장 전 구역 설비 3D 구현 (입고상자 · 폐기상자 · 구매쇼핑백 · 1·2·3단 진열대 · Flip Zone)
    function drawZoneLabel(x, y, z, text, color) {
      const p = projectPoint(x, y, z, basis, cw, ch, focal);
      if (!p) return;
      ctx.font = `600 ${Math.round(10.5 * dpr)}px system-ui, sans-serif`;
      const tw = ctx.measureText(text).width + 8 * dpr;
      ctx.fillStyle = "rgba(15, 23, 42, 0.72)";
      ctx.fillRect(p.u - tw * 0.5, p.v - 11 * dpr, tw, 15 * dpr);
      ctx.fillStyle = color;
      ctx.fillText(text, p.u - tw * 0.5 + 4 * dpr, p.v + 0.5 * dpr);
    }

    const ib = pcZones?.inbound_box || {x_range: [36.1, 425.7], y_range: [-631.4, -341.3], floor_z_mm: -115};
    if (ib?.x_range?.length >= 2 && ib?.y_range?.length >= 2) {
      drawBoxWireframe(
        axisBoxCorners(ib.x_range[0], ib.x_range[1], ib.y_range[0], ib.y_range[1], ib.floor_z_mm ?? -115, 0),
        basis, cw, ch, focal, "rgba(250, 204, 21, 0.50)", "rgba(217, 119, 6, 0.08)", 1.3 * dpr,
      );
      drawZoneLabel((ib.x_range[0] + ib.x_range[1]) * 0.5, ib.y_range[0], 14, "입고상자", "#fde047");
    }

    const disp = pcZones?.disposal_box || {x_range: [445.7, 835.3], y_range: [-631.4, -341.3], floor_z_mm: -115, top_z_mm: 0};
    drawBoxWireframe(
      axisBoxCorners(disp.x_range[0], disp.x_range[1], disp.y_range[0], disp.y_range[1], disp.floor_z_mm, disp.top_z_mm),
      basis, cw, ch, focal, "rgba(248, 113, 113, 0.55)", "rgba(239, 68, 68, 0.10)", 1.3 * dpr,
    );
    drawZoneLabel((disp.x_range[0] + disp.x_range[1]) * 0.5, disp.y_range[0], 12, "폐기상자", "#fca5a5");

    const bag = pcZones?.checkout_bag || {x_range: [-150, 10], y_range: [-565, -390], floor_z_mm: -115, top_z_mm: -10};
    drawBoxWireframe(
      axisBoxCorners(bag.x_range[0], bag.x_range[1], bag.y_range[0], bag.y_range[1], bag.floor_z_mm, bag.top_z_mm),
      basis, cw, ch, focal, "rgba(56, 189, 248, 0.60)", "rgba(226, 232, 240, 0.10)", 1.3 * dpr,
    );
    // 쇼핑백 손잡이 가이드 라인
    const bagCx = (bag.x_range[0] + bag.x_range[1]) * 0.5;
    drawLine3D([bagCx - 28, bag.y_range[0] + 35, bag.top_z_mm], [bagCx - 16, bag.y_range[0] + 35, bag.top_z_mm + 34], basis, cw, ch, focal, "#7dd3fc", 1.5 * dpr);
    drawLine3D([bagCx - 16, bag.y_range[0] + 35, bag.top_z_mm + 34], [bagCx + 16, bag.y_range[0] + 35, bag.top_z_mm + 34], basis, cw, ch, focal, "#7dd3fc", 1.5 * dpr);
    drawLine3D([bagCx + 16, bag.y_range[0] + 35, bag.top_z_mm + 34], [bagCx + 28, bag.y_range[0] + 35, bag.top_z_mm], basis, cw, ch, focal, "#7dd3fc", 1.5 * dpr);
    drawZoneLabel(bagCx, bag.y_range[0], 30, "구매쇼핑백", "#7dd3fc");

    const shelves = pcZones?.shelves || [
      {name: "1단 진열대", x_range: [350, 505], y_range: [-250, 90], z_range: [-8, 0]},
      {name: "2단 진열대", x_range: [505, 705], y_range: [-215, 90], z_range: [97, 105]},
      {name: "3단 진열대", x_range: [450, 705], y_range: [115, 255], z_range: [166, 175]},
    ];
    for (const sh of shelves) {
      drawBoxWireframe(
        axisBoxCorners(sh.x_range[0], sh.x_range[1], sh.y_range[0], sh.y_range[1], sh.z_range[0], sh.z_range[1]),
        basis, cw, ch, focal, "rgba(148, 163, 184, 0.55)", "rgba(180, 142, 98, 0.14)", 1.2 * dpr,
      );
      if (sh.z_range[0] > 20) {
        // 2·3단 선반 지지 기둥
        for (const px of [sh.x_range[0] + 10, sh.x_range[1] - 10]) {
          for (const py of [sh.y_range[0] + 10, sh.y_range[1] - 10]) {
            drawLine3D([px, py, 0], [px, py, sh.z_range[0]], basis, cw, ch, focal, "rgba(100, 116, 139, 0.55)", 2 * dpr);
          }
        }
      }
      drawZoneLabel(sh.x_range[1] - 20, (sh.y_range[0] + sh.y_range[1]) * 0.5, sh.z_range[1] + 22, sh.name, "#cbd5e1");
    }

    const fz = pcZones?.flip_zone || [275.1, 0.1, 15.0];
    drawBoxWireframe(
      axisBoxCorners(fz[0] - 55, fz[0] + 55, fz[1] - 80, fz[1] + 80, -2, 0),
      basis, cw, ch, focal, "rgba(56, 189, 248, 0.40)", "rgba(56, 189, 248, 0.05)", dpr,
    );

    // 3) 실시간 RGB 3D 포인트 클라우드 (거리 버킷 정렬로 원근 가림 유지)
    if (pcPoints && pcCount > 0) {
      const NB = 28;
      const buckets = Array.from({length: NB}, () => []);
      const ptSize = Math.max(2, Math.round(2.1 * dpr));
      for (let i = 0; i < pcCount; i++) {
        const x = pcPoints[i * 3], y = pcPoints[i * 3 + 1], z = pcPoints[i * 3 + 2];
        const p = projectPoint(x, y, z, basis, cw, ch, focal);
        if (!p || p.u < 0 || p.u >= cw || p.v < 0 || p.v >= ch) continue;
        const bi = Math.max(0, Math.min(NB - 1, Math.floor(((p.cz - 200) / 2600) * NB)));
        buckets[bi].push(p.u, p.v, pcColors[i]);
      }
      for (let bi = NB - 1; bi >= 0; bi--) {
        const arr = buckets[bi];
        for (let k = 0; k < arr.length; k += 3) {
          ctx.fillStyle = arr[k + 2];
          ctx.fillRect(arr[k], arr[k + 1], ptSize, ptSize);
        }
      }
    }

    // 4) 3D 검출 상품 그리퍼 파지 마커 & 라벨 (탐지 물품 직육면체는 포인트클라우드 가독성을 위해 비표시)
    ctx.font = `600 ${Math.round(11 * dpr)}px system-ui, sans-serif`;
    for (const m of pcMarkers) {
      const [mx, my, mz, mrz] = m.pose_mm;
      const mw = (m.dims_mm && m.dims_mm[0]) || 80.0;

      // 3D 파지축 및 그리퍼 핑거 마커 (주황/빨강)
      const gx = m.grasp_point_mm ? m.grasp_point_mm[0] : mx;
      const gy = m.grasp_point_mm ? m.grasp_point_mm[1] : my;
      const gz = m.grasp_point_mm ? m.grasp_point_mm[2] : mz;
      const rad = (mrz * Math.PI) / 180.0;
      const halfJaw = Math.min(54, Math.max(32, mw * 0.55));
      const j1 = [gx - halfJaw * Math.cos(rad), gy - halfJaw * Math.sin(rad), gz];
      const j2 = [gx + halfJaw * Math.cos(rad), gy + halfJaw * Math.sin(rad), gz];
      drawLine3D([gx, gy, gz + 48], [gx, gy, gz + 16], basis, cw, ch, focal, "#f97316", 2.2 * dpr);
      drawLine3D([j1[0], j1[1], gz + 16], [j2[0], j2[1], gz + 16], basis, cw, ch, focal, "#ef4444", 2.2 * dpr);
      drawLine3D([j1[0], j1[1], gz + 16], [j1[0], j1[1], gz - 14], basis, cw, ch, focal, "#ef4444", 2.2 * dpr);
      drawLine3D([j2[0], j2[1], gz + 16], [j2[0], j2[1], gz - 14], basis, cw, ch, focal, "#ef4444", 2.2 * dpr);

      const lblPt = projectPoint(mx, my, mz + 28, basis, cw, ch, focal);
      if (lblPt) {
        const layerTxt = m.depth_layer >= 2 ? ` L${m.depth_layer}` : "";
        const txt = `${m.label}${layerTxt} (z=${Math.round(mz)})`;
        ctx.fillStyle = "rgba(15, 23, 42, 0.78)";
        const tw = ctx.measureText(txt).width + 8 * dpr;
        ctx.fillRect(lblPt.u - tw * 0.5, lblPt.v - 13 * dpr, tw, 16 * dpr);
        ctx.fillStyle = m.is_backside ? "#fde68a" : "#6ee7b7";
        ctx.fillText(txt, lblPt.u - tw * 0.5 + 4 * dpr, lblPt.v - 1 * dpr);
      }
    }

    // 5) 실제 Doosan M0609 + OnRobot RG2 + RealSense 브라켓 3D CAD 메쉬 렌더링
    function matMul4(A, B) {
      const R = [[0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 1]];
      for (let r = 0; r < 3; r++) {
        for (let c = 0; c < 4; c++) {
          R[r][c] = A[r][0] * B[0][c] + A[r][1] * B[1][c] + A[r][2] * B[2][c] + (c === 3 ? A[r][3] : 0);
        }
      }
      return R;
    }
    function matRxTrans(rad, tx, ty, tz, rzPi = false) {
      const c = Math.cos(rad), s = Math.sin(rad);
      const sz = rzPi ? -1 : 1;
      // Rz(pi if rzPi else 0) * Rx(rad)
      return [
        [sz, 0, 0, tx],
        [0, sz * c, -sz * s, ty],
        [0, s, c, tz],
        [0, 0, 0, 1],
      ];
    }

    if (robotMeshes && pcLinkFrames && pcLinkFrames.length >= 7) {
      const trisToDraw = [];
      const lightX = 0.42, lightY = -0.38, lightZ = 0.82;

      function pushMesh(mesh, T, baseRgb) {
        if (!mesh) return;
        const v = mesh.v, f = mesh.f;
        const nv = v.length / 3;
        const wx = new Float32Array(nv), wy = new Float32Array(nv), wz = new Float32Array(nv);
        const pu = new Float32Array(nv), pv = new Float32Array(nv), pcz = new Float32Array(nv);
        const r00 = T[0][0], r01 = T[0][1], r02 = T[0][2], tx = T[0][3];
        const r10 = T[1][0], r11 = T[1][1], r12 = T[1][2], ty = T[1][3];
        const r20 = T[2][0], r21 = T[2][1], r22 = T[2][2], tz = T[2][3];
        for (let i = 0; i < nv; i++) {
          const lx = v[i * 3], ly = v[i * 3 + 1], lz = v[i * 3 + 2];
          const x = r00 * lx + r01 * ly + r02 * lz + tx;
          const y = r10 * lx + r11 * ly + r12 * lz + ty;
          const z = r20 * lx + r21 * ly + r22 * lz + tz;
          wx[i] = x; wy[i] = y; wz[i] = z;
          const dx = x - basis.ex, dy = y - basis.ey, dz = z - basis.ez;
          const cz = dx * basis.fx + dy * basis.fy + dz * basis.fz;
          pcz[i] = cz;
          if (cz > 40) {
            const cx = dx * basis.rx + dy * basis.ry + dz * basis.rz;
            const cy = dx * basis.ux + dy * basis.uy + dz * basis.uz;
            pu[i] = cw * 0.5 + (cx * focal) / cz;
            pv[i] = ch * 0.5 - (cy * focal) / cz;
          }
        }
        for (let t = 0; t < f.length; t += 3) {
          const i0 = f[t], i1 = f[t + 1], i2 = f[t + 2];
          if (pcz[i0] <= 40 || pcz[i1] <= 40 || pcz[i2] <= 40) continue;
          const ax = wx[i1] - wx[i0], ay = wy[i1] - wy[i0], az = wz[i1] - wz[i0];
          const bx = wx[i2] - wx[i0], by = wy[i2] - wy[i0], bz = wz[i2] - wz[i0];
          let nx = ay * bz - az * by, ny = az * bx - ax * bz, nz = ax * by - ay * bx;
          const nl = Math.hypot(nx, ny, nz);
          if (nl < 1e-3) continue;
          nx /= nl; ny /= nl; nz /= nl;
          // 양면 조명(내측/외측 와인딩 혼재 메쉬 대응)
          const vx = basis.ex - wx[i0], vy = basis.ey - wy[i0], vz = basis.ez - wz[i0];
          if (nx * vx + ny * vy + nz * vz < 0) {
            nx = -nx; ny = -ny; nz = -nz;
          }
          const diff = Math.max(0, nx * lightX + ny * lightY + nz * lightZ);
          const shade = 0.42 + 0.58 * diff;
          const cr = Math.min(255, Math.round(baseRgb[0] * shade));
          const cg = Math.min(255, Math.round(baseRgb[1] * shade));
          const cb = Math.min(255, Math.round(baseRgb[2] * shade));
          trisToDraw.push({
            cz: (pcz[i0] + pcz[i1] + pcz[i2]) * 0.3333,
            u0: pu[i0], v0: pv[i0], u1: pu[i1], v1: pv[i1], u2: pu[i2], v2: pv[i2],
            col: `rgb(${cr},${cg},${cb})`,
          });
        }
      }

      for (let li = 0; li < 7; li++) {
        const rgb = li === 0 ? [205, 213, 224] : [236, 241, 248];
        pushMesh(robotMeshes[`link_${li}`], pcLinkFrames[li], rgb);
      }
      const T6 = pcLinkFrames[6];
      pushMesh(robotMeshes.bracket, T6, [110, 122, 138]);
      pushMesh(robotMeshes.rg2_base, T6, [212, 218, 226]);

      if (robotMeshes.T_l6_rg2) {
        const Trg2 = matMul4(T6, robotMeshes.T_l6_rg2);
        const q = pcFingerRad;
        // Left 4-bar linkage
        const TlOut = matMul4(Trg2, matRxTrans(-q, 0, -17.18, 125.80, false));
        const TlIn  = matMul4(Trg2, matRxTrans(-q, 0, -7.68, 142.30, false));
        const TlTip = matMul4(TlOut, matRxTrans(q, 0, -39.59, 38.18, false));
        // Right 4-bar linkage (180 deg Z mirrored)
        const TrOut = matMul4(Trg2, matRxTrans(-q, 0, 17.18, 125.80, true));
        const TrIn  = matMul4(Trg2, matRxTrans(-q, 0, 7.68, 142.30, true));
        const TrTip = matMul4(TrOut, matRxTrans(q, 0, -39.59, 38.18, false));

        pushMesh(robotMeshes.rg2_outer_knuckle, TlOut, [196, 204, 214]);
        pushMesh(robotMeshes.rg2_inner_knuckle, TlIn, [180, 190, 202]);
        pushMesh(robotMeshes.rg2_inner_finger, TlTip, [48, 56, 68]);
        pushMesh(robotMeshes.rg2_outer_knuckle, TrOut, [196, 204, 214]);
        pushMesh(robotMeshes.rg2_inner_knuckle, TrIn, [180, 190, 202]);
        pushMesh(robotMeshes.rg2_inner_finger, TrTip, [48, 56, 68]);
      }

      trisToDraw.sort((a, b) => b.cz - a.cz);
      for (let i = 0; i < trisToDraw.length; i++) {
        const t = trisToDraw[i];
        ctx.fillStyle = t.col;
        ctx.beginPath();
        ctx.moveTo(t.u0, t.v0);
        ctx.lineTo(t.u1, t.v1);
        ctx.lineTo(t.u2, t.v2);
        ctx.closePath();
        ctx.fill();
      }
    } else if (pcLinks && pcLinks.length >= 2) {
      const radii = [22, 20, 17, 15, 13, 11, 8];
      for (let i = 0; i < pcLinks.length - 1; i++) {
        const a = projectPoint(pcLinks[i][0], pcLinks[i][1], pcLinks[i][2], basis, cw, ch, focal);
        const b = projectPoint(pcLinks[i + 1][0], pcLinks[i + 1][1], pcLinks[i + 1][2], basis, cw, ch, focal);
        if (!a || !b) continue;
        const wPx = Math.max(3 * dpr, ((radii[i] || 10) * focal) / ((a.cz + b.cz) * 0.5));
        ctx.lineCap = "round";
        ctx.strokeStyle = "#cbd5e1";
        ctx.lineWidth = wPx;
        ctx.beginPath(); ctx.moveTo(a.u, a.v); ctx.lineTo(b.u, b.v); ctx.stroke();
      }
    }

    if (!pcLiveDepth) {
      ctx.fillStyle = "rgba(15, 23, 42, 0.65)";
      ctx.fillRect(12 * dpr, 12 * dpr, 285 * dpr, 26 * dpr);
      ctx.fillStyle = "#cbd5e1";
      ctx.font = `500 ${Math.round(12 * dpr)}px system-ui, sans-serif`;
      const waitMsg = sourceMode === "live"
        ? "RealSense Depth 프레임 대기 중 (3D 로봇/구역 표시)"
        : "3D 스캔 포인트 클라우드 대기 중 (3D 로봇/구역 표시)";
      ctx.fillText(waitMsg, 20 * dpr, 29 * dpr);
    } else if (pcPointSource === "scan") {
      ctx.fillStyle = "rgba(15, 23, 42, 0.68)";
      ctx.fillRect(12 * dpr, 12 * dpr, 240 * dpr, 24 * dpr);
      ctx.fillStyle = "#6ee7b7";
      ctx.font = `600 ${Math.round(11.5 * dpr)}px system-ui, sans-serif`;
      const zoneTxt = pcScanZone || "workspace";
      const viewTxt = pcScanViews > 0 ? ` · ${pcScanViews}뷰` : "";
      ctx.fillText(`스캔 3D (${zoneTxt}${viewTxt})`, 20 * dpr, 28 * dpr);
    }
  }

  function scheduleRender() {
    if (pcDirty) return;
    pcDirty = true;
    requestAnimationFrame(renderPointCloudScene);
  }

  canvas.addEventListener("contextmenu", (e) => e.preventDefault());
  canvas.addEventListener("pointerdown", (e) => {
    canvas.setPointerCapture(e.pointerId);
    pcDrag = {
      id: e.pointerId,
      pan: e.button === 2 || e.button === 1 || e.shiftKey,
      x: e.clientX,
      y: e.clientY,
    };
  });
  canvas.addEventListener("pointermove", (e) => {
    if (!pcDrag || pcDrag.id !== e.pointerId) return;
    const dx = e.clientX - pcDrag.x;
    const dy = e.clientY - pcDrag.y;
    pcDrag.x = e.clientX;
    pcDrag.y = e.clientY;
    if (pcDrag.pan) {
      const basis = buildCameraBasis();
      const scale = cam.dist * 0.0014;
      cam.target[0] -= (basis.rx * dx - basis.ux * dy) * scale;
      cam.target[1] -= (basis.ry * dx - basis.uy * dy) * scale;
      cam.target[2] -= (basis.rz * dx - basis.uz * dy) * scale;
    } else {
      cam.yaw -= dx * 0.0075;
      cam.pitch = Math.max(-0.25, Math.min(1.52, cam.pitch + dy * 0.0075));
    }
    scheduleRender();
  });
  const endDrag = (e) => {
    if (pcDrag && pcDrag.id === e.pointerId) pcDrag = null;
  };
  canvas.addEventListener("pointerup", endDrag);
  canvas.addEventListener("pointercancel", endDrag);
  canvas.addEventListener("wheel", (e) => {
    e.preventDefault();
    cam.dist = Math.max(420, Math.min(3400, cam.dist * (e.deltaY > 0 ? 1.1 : 0.9)));
    scheduleRender();
  }, {passive: false});
  window.addEventListener("resize", scheduleRender);

  async function pollPointCloud() {
    if (!config.isVisible() || pcFetchBusy) return;
    pcFetchBusy = true;
    try {
      const res = await fetch(`/api/pointcloud?source=${encodeURIComponent(sourceMode)}`, {cache: "no-store"});
      if (res.ok) {
        const data = await res.json();
        pcLiveDepth = Boolean(data.live_depth);
        pcPointSource = data.point_source || (pcLiveDepth ? "live" : "none");
        pcHasScan = Boolean(data.has_scan);
        pcScanViews = Number(data.scan_views || 0);
        pcScanZone = String(data.scan_zone || "");
        pcLinks = Array.isArray(data.links_mm) ? data.links_mm : [];
        pcLinkFrames = Array.isArray(data.link_frames) ? data.link_frames : null;
        if (typeof data.finger_rad === "number") pcFingerRad = data.finger_rad;
        pcTcpAxes = Array.isArray(data.tcp_axes) ? data.tcp_axes : null;
        pcMarkers = Array.isArray(data.markers) ? data.markers : [];
        pcZones = data.zones || pcZones;
        decodePointCloud(data.pts_b64, data.count || 0);
        if (pcLiveDepth) {
          const prefix = pcPointSource === "scan" ? "스캔 " : "";
          setBadge(config.statusId, `${prefix}${(data.count || 0).toLocaleString()} pts`, "ok");
        } else {
          setBadge(config.statusId, sourceMode === "live" ? "Depth 대기" : "스캔 대기", "warn");
        }
        scheduleRender();
      }
    } catch {
      setBadge(config.statusId, "연결 대기", "");
    } finally {
      pcFetchBusy = false;
    }
  }

  setInterval(pollPointCloud, 260);
  requestAnimationFrame(renderPointCloudScene);
  return {scheduleRender, pollPointCloud};
  }

  const employeeViewer = createPointCloudViewer({
    canvasId: "pointcloud-canvas",
    statusId: "pointcloud-status",
    presetDefaultId: "pc-view-default",
    presetInboundId: "pc-view-inbound",
    presetTopId: "pc-view-top",
    sourceToggleId: "pc-toggle-source",
    restrictedToggleId: "pc-toggle-restricted",
    defaultSource: "live",
    showRestricted: true,
    isVisible: () => {
      const adminView = byId("view-admin");
      const workspace = byId("admin-workspace");
      const storePane = byId("admin-mode-store");
      return Boolean(adminView && !adminView.hidden && workspace && !workspace.hidden && storePane && !storePane.hidden);
    },
  });
  if (employeeViewer) activeViewers.push(employeeViewer);

  const customerViewer = createPointCloudViewer({
    canvasId: "customer-pointcloud-canvas",
    statusId: "customer-pointcloud-status",
    presetDefaultId: "cust-pc-view-default",
    presetInboundId: "cust-pc-view-inbound",
    presetTopId: "cust-pc-view-top",
    sourceToggleId: "cust-pc-toggle-source",
    defaultSource: "auto",
    showRestricted: false,
    isVisible: () => {
      const custView = byId("view-customer");
      return Boolean(custView && !custView.hidden);
    },
  });
  if (customerViewer) activeViewers.push(customerViewer);
})();

connect();

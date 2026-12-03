// Web Serial 版 UI。ローカル版 (web/app.js) と同じ操作性で、
// バックエンドを介さずブラウザから直接 USB-CAN を叩く。

import {
  COMM_NAMES, decodeFaultFrame, decodeFeedback, getProfile, hex, identifyModel, isVersionFrame,
  looksLikeFrame, schemaFor, PARAMS_BY_NAME,
} from './protocol.js';
import {
  OtaAborted, checkFirmware, compareVersions, firmwareFamily, latestFor, sha256Hex,
} from './firmware.js';
import {
  BAUD_CODES, DEFAULT_BAUDRATE, MotorClient, PROTOCOL_CODES, SUPPORTED_BAUDRATES,
  WebSerialTransport, isSupported,
} from './robstride.js';
import { FIRMWARE_CATALOG, GROUP_LABELS, PROFILES, RUN_MODE_CHOICES } from './tables.js';

const $ = (id) => document.getElementById(id);
const el = (tag, cls, text) => {
  const n = document.createElement(tag);
  if (cls) n.className = cls;
  if (text !== undefined) n.textContent = text;
  return n;
};
const modelOf = (id) => S.models[id] ?? S.defaultModel;
const isMacOS = () => /Mac/i.test(navigator.userAgentData?.platform ?? navigator.platform ?? '');
const fmt = (v, d = 3) => (v === null || v === undefined || Number.isNaN(v) ? '–' : Number(v).toFixed(d));
const parseHex = (s) => {
  const v = parseInt(String(s).trim().replace(/^0x/i, ''), 16);
  if (Number.isNaN(v)) throw new Error(`16進数として解釈できません: ${s}`);
  return v;
};

function toast(msg, kind = '') {
  const n = el('div', `toast ${kind}`, msg);
  $('toasts').appendChild(n);
  setTimeout(() => {
    n.style.transition = 'opacity .3s';
    n.style.opacity = '0';
    setTimeout(() => n.remove(), 300);
  }, kind === 'err' ? 7000 : 3500);
}

// =========================================================================
// 状態
// =========================================================================
const transport = new WebSerialTransport();
const client = new MotorClient(transport);

const S = {
  connected: false,
  armed: false,
  motorId: null,
  // 機種・読み出し値・状態はモータごとに保持する。
  // 1 つのバスに RS00 と RS06 が混在すると、機種を取り違えたまま切り替えたときに
  // 角度・速度・トルクの換算が壊れるため。
  models: {},          // motorId -> 機種キー
  valuesByMotor: {},   // motorId -> {name: value}
  telemetry: {},       // motorId -> 最新フィードバック
  defaultModel: 'RS00',
  schema: null,
  values: {},
  dirty: {},
  motors: [],
  motorMode: null,
  streamTimer: null,
  busy: false,
  versions: {},        // motorId -> ファームウェア版数
  fw: null,            // 選択中のファームウェア {name, data, check}
  ota: null,           // 書き込み中の状態 {motorId, signal, ...}
};

// =========================================================================
// 有効/無効の制御
// =========================================================================
function updateEnabled() {
  const c = S.connected;
  const m = c && S.motorId !== null;
  const arm = m && S.armed;
  const set = (id, v) => { const n = $(id); if (n) n.disabled = !v; };

  set('connectBtn', !c); set('disconnectBtn', c);
  set('scanBtn', c); set('armToggle', c); set('estopBtn', c);
  set('atModeBtn', c); set('rawSendBtn', c);
  ['readAllBtn', 'infoBtn', 'zeroBtn', 'canIdBtn', 'idxScanBtn', 'reportToggle',
   'stopBtn', 'clearFaultBtn', 'applyModeBtn', 'canBaudBtn', 'protocolBtn',
   'saveBtn', 'exportBtn', 'importBtn', 'writeDirtyBtn'].forEach((id) => set(id, m));
  ['enableBtn', 'motionSendBtn', 'motionStreamBtn'].forEach((id) => set(id, arm));
  document.querySelectorAll('.cmd-input').forEach((n) => { n.disabled = !arm; });

  // ファームウェア
  set('fwReadBtn', m && !S.armed);
  set('fwFile', m);
  set('fwStartBtn', m && !S.armed && Boolean(S.fw?.check?.ok));

  // 書き込み中は中止と非常停止以外を一切触らせない (割り込むとバスに別のフレームが混ざる)
  if (S.ota) {
    document.querySelectorAll('button, input, select').forEach((n) => {
      if (n.id !== 'fwAbortBtn' && n.id !== 'estopBtn') n.disabled = true;
    });
  }
  document.body.classList.toggle('ota-active', Boolean(S.ota));
  $('fwAbortBtn').hidden = !S.ota;
  $('fwAbortBtn').disabled = !S.ota;
}

function setStatus() {
  $('connPill').classList.toggle('on', S.connected);
  $('connText').textContent = S.connected
    ? `${transport.baudRate} bps  TX ${transport.txCount} / RX ${transport.rxCount}`
    : '未接続';
}

function progress(id, done, total) {
  const box = $(id);
  if (!box) return;
  box.hidden = done >= total;
  box.firstElementChild.style.width = `${Math.round((done / total) * 100)}%`;
}

// =========================================================================
// 受信の配線
// =========================================================================
const MAX_LOG_ROWS = 500;

transport.subscribe((kind, payload) => {
  const now = new Date();
  if (kind === 'tx' || kind === 'rx') {
    appendLog(now, kind, payload.idHex, COMM_NAMES[payload.commType] ?? `0x${payload.commType.toString(16)}`,
      payload.dataHex);
    if (kind === 'rx') handleRx(payload);
  } else if (kind === 'junk') {
    const label = looksLikeFrame(payload) ? 'ヘッダ化け (要ボーレート確認)' : `未解析 ${payload.length}B`;
    appendLog(now, 'junk', '-', label, hex(payload));
  } else if (kind === 'tx_raw') {
    appendLog(now, 'tx', '-', 'RAW', hex(payload));
  } else if (kind === 'error') {
    appendLog(now, 'error', '-', 'ERROR', String(payload));
    toast(String(payload), 'err');
  }
  setStatus();
});

function handleRx(frame) {
  try {
    if (isVersionFrame(frame)) return;    // 版数応答もタイプ 2 で来る。角度などとして読まない
    if ((frame.commType === 0x02 || frame.commType === 0x18) && frame.data.length >= 8) {
      renderTelemetry(decodeFeedback(frame, client.profile(frame.motorId)));
    } else if (frame.commType === 0x15) {
      const d = decodeFaultFrame(frame);
      if (d.faults.length) toast(`故障通知 (ID ${d.motorId}): ${d.faults.join(' / ')}`, 'err');
    }
  } catch (e) {
    console.error('受信フレームの解釈に失敗', e);
  }
}

function appendLog(t, dir, id, typeName, data) {
  const body = $('logBody');
  const ts = `${String(t.getHours()).padStart(2, '0')}:${String(t.getMinutes()).padStart(2, '0')}:`
    + `${String(t.getSeconds()).padStart(2, '0')}.${String(t.getMilliseconds()).padStart(3, '0')}`;
  const tr = el('tr');
  [ts, dir.toUpperCase(), id, typeName, data].forEach((v, i) => {
    tr.appendChild(el('td', i === 1 ? `dir-${dir}` : '', v));
  });
  body.appendChild(tr);
  while (body.children.length > MAX_LOG_ROWS) body.removeChild(body.firstChild);
  if ($('autoScroll').checked) body.parentElement.parentElement.scrollTop = 1e9;
}

function renderTelemetry(d) {
  // 複数台を同時に監視できるよう、選択中でない機体の状態も保持して一覧に出す
  S.telemetry[d.motorId] = d;
  if (S.motors.some((m) => m.motorId === d.motorId)) renderMotorList();
  if (S.motorId !== null && d.motorId !== S.motorId) return;
  S.motorMode = d.mode;
  renderModeWarning();
  $('teleAngle').textContent = fmt(d.angle);
  $('teleVel').textContent = fmt(d.velocity);
  $('teleTorque').textContent = fmt(d.torque);
  $('teleTemp').textContent = fmt(d.temperature, 1);
  const mode = $('teleMode');
  mode.textContent = `モード ${d.modeName}`;
  mode.className = `badge${d.mode === 2 ? ' run' : ''}`;
  const f = $('teleFaults');
  f.innerHTML = '';
  d.faults.forEach((n) => f.appendChild(el('span', 'badge fault', n)));
}

// =========================================================================
// モータ探索
// =========================================================================
function renderMotorList() {
  const ul = $('motorList');
  ul.innerHTML = '';
  if (!S.motors.length) { ul.appendChild(el('li', 'empty', '未検出')); return; }
  S.motors.forEach((m) => {
    const li = el('li', m.motorId === S.motorId ? 'sel' : '');
    const left = el('div', 'mleft');
    left.appendChild(el('b', null, `CAN_ID ${m.motorId}`));
    const model = el('span', 'mmodel', modelOf(m.motorId) + (m.guessed ? ' (推定)' : ''));
    if (m.guessReason) model.title = m.guessReason;
    left.appendChild(model);
    if (S.versions[m.motorId]) {
      const cur = S.versions[m.motorId];
      const latest = latestFor(firmwareFamily(cur));
      const outdated = latest && compareVersions(cur, latest.version) === -1;
      const ver = el('span', `mver${outdated ? ' outdated' : ''}`,
        `FW ${cur}${outdated ? ` → ${latest.version} あり` : ''}`);
      if (outdated) ver.title = `${FIRMWARE_CATALOG.checked_at} 時点の最新は ${latest.filename}`;
      left.appendChild(ver);
    }
    li.appendChild(left);

    const t = S.telemetry[m.motorId];
    const right = el('div', 'mright');
    if (t) {
      const badge = el('span', `badge${t.mode === 2 ? ' run' : ''}`, t.modeName);
      right.appendChild(badge);
      right.appendChild(el('span', 'mangle', `${t.angle.toFixed(2)} rad`));
      if (t.faults.length) right.appendChild(el('span', 'badge fault', '故障'));
    } else {
      right.appendChild(el('span', 'uid', m.uid ? m.uid.slice(0, 10) : m.detectedBy));
    }
    li.appendChild(right);
    li.onclick = () => selectMotor(m.motorId);
    ul.appendChild(li);
  });
}

function selectMotor(id) {
  // 切り替え前のモータの値を退避してから移る (戻ったときに読み直さなくて済む)
  if (S.motorId !== null) S.valuesByMotor[S.motorId] = S.values;
  S.motorId = id;
  S.values = S.valuesByMotor[id] ?? {};
  S.dirty = {};
  S.motorMode = S.telemetry[id]?.mode ?? null;
  const model = modelOf(id);
  client.setModel(id, model);
  $('modelSelect').value = model;
  const pr = getProfile(model);
  S.schema = { profile: pr, params: schemaFor(pr) };
  renderMotorList();
  renderRunModes();
  renderMotionGrid();
  renderParams();
  renderFirmware();
  updateEnabled();
}

/**
 * 検出した各モータの制限値を読んで機種を推定する。
 * 1 つのバスに機種が混在していても、それぞれ正しいスケーリングで扱えるようにする。
 * 利用者が制限値を下げていると推定できないので、その場合は既定機種のままにする。
 */
async function identifyAll() {
  for (const m of S.motors) {
    try {
      const measured = {
        limit_torque: await client.readParam(m.motorId, 0x700b),
        limit_spd: await client.readParam(m.motorId, 0x7017),
        limit_cur: await client.readParam(m.motorId, 0x7018),
      };
      const r = identifyModel(measured, S.versions[m.motorId] ?? null);
      if (r.best) {
        S.models[m.motorId] = r.best.key;
        // 選択していないモータの機種もクライアントへ登録する。
        // 受信フィードバックの復号は motorModels を見るため、欠けているとずれる。
        client.setModel(m.motorId, r.best.key);
        m.guessed = !r.confident;
        m.guessReason = `${r.best.reason}${r.confident ? '' : ' (候補: '
          + r.candidates.map((c) => c.key).join(', ') + ')'}`;
      }
    } catch {
      // 読めない個体はスキップ。既定機種のまま利用者が選ぶ。
      m.guessed = true;
      m.guessReason = '制限値を読めなかったため推定できません';
    }
  }
  renderMotorList();
}

/**
 * 検出した全機体の版数を読む。版数読出は停止フレームを流用するので、
 * 動作許可が ON のとき (モータを動かしている可能性があるとき) は読まない。
 */
async function readVersions() {
  if (S.armed) return;
  for (const m of S.motors) {
    try {
      const v = await client.readVersion(m.motorId, 300);
      if (v) S.versions[m.motorId] = v.version;
    } catch { /* 版数に応答しない個体は表示しないだけ */ }
  }
  renderMotorList();
}

// =========================================================================
// ファームウェア
// =========================================================================
const OTA_STATE_LABELS = {
  preparing: '準備中', starting: 'OTA 開始', info: 'ファイル情報', transferring: '書き込み中',
  finishing: '完了通知', verifying: '起動確認', done: '完了', failed: '失敗', aborted: '中止',
};

const mmss = (sec) => `${Math.floor(sec / 60)}:${String(Math.floor(sec % 60)).padStart(2, '0')}`;

/** 入手先 (公式リリース) のリンクをカタログから設定する */
function renderFirmwareSource() {
  const c = FIRMWARE_CATALOG;
  const link = $('fwReleaseLink');
  link.href = c.release_url;
  link.textContent = c.release;
  $('fwReleaseNote').textContent = `(${c.checked_at} 時点の最新)`;
  $('fwLatestDate').textContent = c.checked_at;
  if (c.changelog_url) {
    $('fwChangelogLink').href = c.changelog_url;
    $('fwChangelogLink').hidden = false;
  }
}

function renderLatest() {
  const id = S.motorId;
  const dd = $('fwLatest');
  const status = $('fwLatestStatus');
  dd.innerHTML = '';
  status.hidden = true;
  if (id === null) { dd.textContent = '–'; return; }
  const model = modelOf(id);
  const latest = latestFor(model);
  if (!latest) { dd.textContent = `${model} は一覧にありません`; return; }
  const a = el('a', null, `${latest.version}`);
  a.href = latest.url;
  a.target = '_blank';
  a.rel = 'noopener';
  a.title = `${latest.filename} (SHA-256 ${latest.sha256})`;
  dd.appendChild(a);
  dd.appendChild(el('span', 'mver', ` ${latest.filename}`));

  const cur = S.versions[id];
  if (!cur) return;
  const fam = firmwareFamily(cur);
  status.hidden = false;
  if (fam && fam !== model) {
    status.className = 'fw-latest-status mismatch';
    status.textContent = `モータは ${fam} 系のファームウェア (${cur}) で動いています。機種設定 (${model}) を確認してください`;
  } else if (compareVersions(cur, latest.version) === -1) {
    status.className = 'fw-latest-status update';
    status.textContent = `更新があります: ${cur} → ${latest.version}`;
  } else {
    status.className = 'fw-latest-status current';
    status.textContent = `${FIRMWARE_CATALOG.checked_at} 時点の最新です`;
  }
}

function renderFirmware() {
  const id = S.motorId;
  $('fwCurrent').textContent = id !== null ? (S.versions[id] ?? '未取得') : '–';
  const sel = S.motors.find((m) => m.motorId === id);
  $('fwModel').textContent = id !== null ? modelOf(id) + (sel?.guessed ? ' (推定)' : '') : '–';
  $('fwModel').title = sel?.guessed && sel.guessReason ? sel.guessReason : '';
  renderLatest();
  // 機種や版数が変わったら選択済みファイルを検査し直す
  if (S.fw && id !== null) {
    S.fw.check = checkFirmware(S.fw.name, S.fw.data, modelOf(id), S.versions[id] ?? null, S.fw.sha256);
  }
  renderFirmwareCheck();
}

function renderFirmwareCheck() {
  const box = $('fwCheck');
  const c = S.fw?.check;
  if (!c) { box.hidden = true; return; }
  box.hidden = false;
  box.className = `fw-check ${c.ok ? 'ok' : 'ng'}`;
  box.innerHTML = '';
  const dl = el('dl');
  [['ファイル', c.filename],
   ['サイズ', `${c.size.toLocaleString()} バイト / ${c.packets.toLocaleString()} パケット`],
   ['ファイルの機種', c.fileModel ?? '判別できません'],
   ['版数', `${c.currentVersion ?? '不明'} → ${c.fileVersion ?? '不明'}`]].forEach(([k, v]) => {
    dl.appendChild(el('dt', null, k));
    dl.appendChild(el('dd', null, v));
  });
  box.appendChild(dl);
  // 書き込みは機種設定に依存するので、推定のままなら機体の表示で確かめてもらう
  const sel = S.motors.find((m) => m.motorId === S.motorId);
  const guessWarn = sel?.guessed
    ? `機種 (${modelOf(S.motorId)}) は推定です。機体の表示で機種を確かめ、違えば機種設定を直してから書き込んでください`
    : null;
  if (c.ok && !c.warnings.length && !guessWarn) box.appendChild(el('div', null, '書き込めます'));
  const ul = el('ul');
  c.errors.forEach((e) => ul.appendChild(el('li', null, e)));
  c.warnings.forEach((w) => ul.appendChild(el('li', 'warn-item', w)));
  if (guessWarn) ul.appendChild(el('li', 'warn-item', guessWarn));
  c.notes.forEach((n) => ul.appendChild(el('li', 'note-item', n)));
  if (ul.children.length) box.appendChild(ul);
}

function renderOta(p) {
  $('fwProgress').hidden = false;
  const pct = p.total ? (100 * p.done) / p.total : 0;
  $('fwBar').style.width = `${pct.toFixed(1)}%`;
  const eta = p.state === 'transferring' && p.done > 0
    ? ` · 残り約 ${mmss((p.elapsed / p.done) * (p.total - p.done))}` : '';
  $('fwStats').textContent = `${OTA_STATE_LABELS[p.state] ?? p.state}  `
    + `${p.done.toLocaleString()} / ${p.total.toLocaleString()} パケット (${pct.toFixed(1)}%)`
    + ` · 経過 ${mmss(p.elapsed)}${eta} · 再送要求 ${p.resends} · ACK 欠落 ${p.timeouts}`;
  const msg = $('fwMsg');
  msg.textContent = p.message ?? '';
  msg.className = `fw-msg ${p.state === 'done' ? (p.verified === false ? 'warn' : 'ok')
    : (p.state === 'failed' || p.state === 'aborted') ? 'ng' : ''}`;
}

const warnUnload = (e) => { e.preventDefault(); e.returnValue = ''; };

async function startFirmwareUpdate() {
  const id = S.motorId;
  const fw = S.fw;
  if (id === null || !fw?.check?.ok) return;
  const c = fw.check;
  const answer = prompt(
    `ファームウェアを書き込みます。\n\n`
    + `  対象: CAN_ID ${id} (${modelOf(id)})\n`
    + `  ファイル: ${c.filename}\n`
    + `  版数: ${c.currentVersion ?? '不明'} → ${c.fileVersion ?? '不明'}\n`
    + `${c.warnings.length ? `\n注意:\n  ${c.warnings.join('\n  ')}\n` : ''}`
    + `\n書き込み中は USB とモータの電源を抜かないでください。\n`
    + `続けるには対象の CAN_ID (${id}) を入力してください。`);
  if (answer === null) return;
  if (answer.trim() !== String(id)) { toast('CAN_ID が一致しないため中止しました', 'warn'); return; }

  stopStream();
  S.armed = false;
  $('armToggle').checked = false;
  const signal = { aborted: false };
  S.ota = { motorId: id, signal };
  window.addEventListener('beforeunload', warnUnload);
  updateEnabled();
  renderOta({ state: 'preparing', done: 0, total: c.packets, elapsed: 0, resends: 0, timeouts: 0,
              message: 'モータを停止し、MCU 固有 ID を取得しています' });

  let last = null;
  try {
    last = await client.updateFirmware(id, fw.data, {
      signal, onProgress: (p) => { last = p; renderOta(p); },
    });
    // 書き込み後はモータが再起動する。少し待ってから版数を読み直して確かめる。
    renderOta({ ...last, state: 'verifying', message: '再起動後の版数を確認しています' });
    await new Promise((r) => setTimeout(r, 3000));
    let newVersion = null;
    for (let i = 0; i < 20 && !newVersion; i += 1) {
      const v = await client.readVersion(id, 300).catch(() => null);
      if (v) newVersion = v.version;
      else await new Promise((r) => setTimeout(r, 1000));
    }
    let message;
    let verified;
    if (!newVersion) {
      message = '書き込みは完了しましたが、再起動後の応答を確認できませんでした。モータの電源を入れ直してください';
      verified = false;
    } else if (c.fileVersion && compareVersions(newVersion, c.fileVersion) !== 0) {
      message = `書き込みは完了しましたが、版数が ${newVersion} でファイル名 (${c.fileVersion}) と一致しません`;
      verified = false;
    } else {
      message = `書き込みが完了し、版数 ${newVersion} で起動したことを確認しました`;
      verified = true;
    }
    if (newVersion) S.versions[id] = newVersion;
    renderOta({ ...last, state: 'done', verified, message });
    toast(message, verified ? 'ok' : 'warn');
  } catch (e) {
    const p = last ?? { done: 0, total: c.packets, elapsed: 0, resends: 0, timeouts: 0 };
    renderOta({ ...p, state: e instanceof OtaAborted ? 'aborted' : 'failed',
                message: last?.message && (last.state === 'failed' || last.state === 'aborted')
                  ? last.message : e.message });
    toast(`ファームウェア書き込み: ${e.message}`, 'err');
  } finally {
    S.ota = null;
    window.removeEventListener('beforeunload', warnUnload);
    renderMotorList();
    renderFirmware();
    updateEnabled();
    setStatus();
  }
}

// =========================================================================
// パラメータ表
// =========================================================================
const paramDefs = () => (S.schema ? S.schema.params : []);

function renderParams() {
  const host = $('paramGroups');
  host.innerHTML = '';
  if (!S.schema) {
    host.appendChild(el('p', 'empty-state', '接続してモータを選択してください。'));
    return;
  }
  const groups = {};
  paramDefs().forEach((p) => { (groups[p.group] ||= []).push(p); });
  Object.entries(GROUP_LABELS).forEach(([key, label]) => {
    if (!groups[key]) return;
    const box = el('div', 'pgroup');
    box.appendChild(el('h3', null, label));
    groups[key].forEach((p) => box.appendChild(paramRow(p)));
    host.appendChild(box);
  });
}

function paramRow(p) {
  const row = el('div', `prow${p.writable ? '' : ' readonly'}`);
  const name = el('div', 'pname');
  name.appendChild(el('b', null, p.label));
  name.appendChild(el('small', null, `${p.name}  ${p.indexHex}`));
  if (p.note) name.title = p.note;
  row.appendChild(name);

  const cur = S.values[p.name];
  row.appendChild(el('div', 'pcur',
    cur === undefined || cur === null ? '–' : (p.type === 'float' ? fmt(cur, 4) : String(cur))));

  if (p.writable) {
    let input;
    if (p.choices) {
      input = el('select');
      p.choices.forEach((c) => {
        const o = el('option', null, c.label);
        o.value = c.value;
        input.appendChild(o);
      });
      if (cur !== undefined && cur !== null) input.value = String(cur);
    } else {
      input = el('input');
      input.type = 'number';
      if (p.step) input.step = p.step;
      if (p.min !== null && p.min !== undefined) input.min = p.min;
      if (p.max !== null && p.max !== undefined) input.max = p.max;
      if (cur !== undefined && cur !== null) input.value = p.type === 'float' ? Number(cur).toFixed(4) : cur;
    }
    input.oninput = () => { S.dirty[p.name] = Number(input.value); input.classList.add('dirty'); };
    row.appendChild(input);

    const range = (p.min !== null && p.min !== undefined && p.max !== null && p.max !== undefined)
      ? `${p.min} 〜 ${p.max}` : (p.choices ? '' : 'レンジ不明');
    row.appendChild(el('div', 'punit', [p.unit, range].filter(Boolean).join('  ')));

    const btn = el('button', 'ghost', '書込');
    btn.onclick = () => writeParam(p, Number(input.value));
    row.appendChild(btn);
  } else {
    row.appendChild(el('div'));
    row.appendChild(el('div', 'punit', p.unit));
    const btn = el('button', 'ghost', '読出');
    btn.onclick = () => readOne(p);
    row.appendChild(btn);
  }
  return row;
}

async function guarded(fn, label) {
  if (S.busy) { toast('前の処理が実行中です', 'warn'); return; }
  S.busy = true;
  try { await fn(); } catch (e) { toast(`${label}: ${e.message}`, 'err'); } finally { S.busy = false; }
}

async function readAll() {
  await guarded(async () => {
    const res = await client.readAll(S.motorId, null, (d, t) => progress('readProgress', d, t));
    let errors = 0;
    Object.entries(res).forEach(([name, v]) => {
      if (v.error) { errors += 1; return; }
      S.values[name] = v.value;
    });
    S.dirty = {};
    renderParams();
    syncRunMode();
    toast(errors ? `読出完了 (${errors} 個は応答なし)` : 'パラメータを読み出しました', errors ? 'warn' : 'ok');
  }, '読出失敗');
}

async function readOne(p) {
  await guarded(async () => {
    S.values[p.name] = await client.readParam(S.motorId, p.index);
    renderParams();
  }, `${p.name} の読出失敗`);
}

async function writeParam(p, value) {
  // 指令値の書き込みは動作を伴うため動作許可を必須にする
  if (p.group === 'command' && !S.armed) {
    toast('動作許可 (ARM) が無効です。ヘッダのトグルを ON にしてください', 'err');
    return;
  }
  await guarded(async () => {
    await client.writeParam(S.motorId, p.index, value);
    const back = await client.readParam(S.motorId, p.index);
    S.values[p.name] = back;
    delete S.dirty[p.name];
    renderParams();
    if (p.name === 'run_mode') syncRunMode();
    toast(`${p.label} = ${p.type === 'float' ? fmt(back, 4) : back}`, 'ok');
  }, `${p.name} の書込失敗`);
}

async function writeDirty() {
  const entries = Object.entries(S.dirty);
  if (!entries.length) { toast('変更されたパラメータはありません', 'warn'); return; }
  await guarded(async () => {
    let ok = 0;
    for (const [name, value] of entries) {
      const p = PARAMS_BY_NAME[name];
      if (!p) continue;
      try {
        await client.writeParam(S.motorId, p.index, value);
        S.values[name] = await client.readParam(S.motorId, p.index);
        delete S.dirty[name];
        ok += 1;
      } catch (e) { toast(`${name}: ${e.message}`, 'err'); }
    }
    renderParams();
    toast(`${ok} / ${entries.length} 件を書き込みました`, ok === entries.length ? 'ok' : 'warn');
  }, '書込失敗');
}

// =========================================================================
// 運転タブ
// =========================================================================
const MODE_COMMANDS = {
  0: [],
  1: ['loc_ref', 'vel_max', 'acc_set', 'limit_cur'],
  2: ['spd_ref', 'acc_rad', 'limit_cur'],
  3: ['iq_ref'],
  5: ['loc_ref', 'limit_spd', 'limit_cur'],
};

function renderRunModes() {
  const sel = $('runModeSelect');
  sel.innerHTML = '';
  RUN_MODE_CHOICES.forEach((c) => {
    const o = el('option', null, c.label);
    o.value = c.value;
    sel.appendChild(o);
  });
  sel.onchange = renderCommandFields;
  renderCommandFields();
}

function syncRunMode() {
  const v = S.values.run_mode;
  if (v === undefined || v === null) return;
  const sel = $('runModeSelect');
  if (!sel || sel.value === String(v)) return;
  if ([...sel.options].some((o) => o.value === String(v))) {
    sel.value = String(v);
    renderCommandFields();
  }
}

/** 指令値を書いても動かない状態 (Reset/Cali) を画面で知らせる。 */
function renderModeWarning() {
  const box = $('modeWarning');
  if (!box) return;
  const mode = Number($('runModeSelect').value);
  if (!MODE_COMMANDS[mode] || !MODE_COMMANDS[mode].length) { box.hidden = true; return; }
  box.hidden = false;
  if (S.motorMode === 2) {
    box.className = 'mode-warning ok';
    box.textContent = 'モータは Run モードです。指令値を書くと動作します。';
  } else if (S.motorMode === null || S.motorMode === undefined) {
    box.className = 'mode-warning';
    box.textContent = '「運転許可」を押すまでモータは動きません。'
      + '位置モードでは無効の間 loc_ref が現在位置に追従するため、値を書いても動かないように見えます。';
  } else {
    box.className = 'mode-warning';
    box.textContent = `モータは ${S.motorMode === 1 ? 'Cali' : 'Reset'} モードです。`
      + '「運転許可」を押すまで指令値を書いても動きません。';
  }
}

function renderCommandFields() {
  const host = $('commandFields');
  host.innerHTML = '';
  const mode = Number($('runModeSelect').value);
  const names = MODE_COMMANDS[mode] || [];
  if (!names.length) {
    host.appendChild(el('p', 'empty-state', '運動制御モードでは下の「運動制御モード」パネルを使用します。'));
    renderModeWarning();
    return;
  }
  names.forEach((name) => {
    const p = paramDefs().find((x) => x.name === name);
    if (!p) return;
    const wrap = el('label', 'field');
    wrap.appendChild(el('span', null, `${p.label} (${p.name})${p.unit ? ` [${p.unit}]` : ''}`));
    const row = el('div', 'slider-row');
    const hasRange = p.min !== null && p.min !== undefined && p.max !== null && p.max !== undefined;
    const num = el('input');
    num.type = 'number';
    num.className = 'cmd-input';
    num.step = p.step || 0.01;
    num.value = S.values[p.name] !== undefined ? Number(S.values[p.name]).toFixed(3) : 0;
    if (hasRange) {
      const rng = el('input');
      rng.type = 'range';
      rng.className = 'cmd-input';
      rng.min = p.min; rng.max = p.max; rng.step = p.step || 0.01;
      rng.value = num.value;
      rng.oninput = () => { num.value = rng.value; };
      num.oninput = () => { rng.value = num.value; };
      row.appendChild(rng);
    }
    row.appendChild(num);
    const btn = el('button', 'primary cmd-input', '送信');
    btn.onclick = () => writeParam(p, Number(num.value));
    row.appendChild(btn);
    wrap.appendChild(row);
    host.appendChild(wrap);
  });
  renderModeWarning();
  updateEnabled();
}

const MOTION_FIELDS = [
  { key: 'position', label: '目標位置 p_set', unit: 'rad', bounds: (pr) => [pr.p_min, pr.p_max], step: 0.01 },
  { key: 'velocity', label: '目標速度 v_set', unit: 'rad/s', bounds: (pr) => [pr.v_min, pr.v_max], step: 0.1 },
  { key: 'torque', label: 'トルク t_ff', unit: 'Nm', bounds: (pr) => [pr.t_min, pr.t_max], step: 0.05 },
  { key: 'kp', label: 'Kp', unit: '', bounds: (pr) => [0, pr.kp_max], step: 0.1 },
  { key: 'kd', label: 'Kd', unit: '', bounds: (pr) => [0, pr.kd_max], step: 0.01 },
];

function renderMotionGrid() {
  const host = $('motionGrid');
  host.innerHTML = '';
  const pr = S.schema.profile;
  MOTION_FIELDS.forEach((f) => {
    const [lo, hi] = f.bounds(pr);
    const wrap = el('label', 'field');
    wrap.appendChild(el('span', null, `${f.label}${f.unit ? ` [${f.unit}]` : ''}  ${lo} 〜 ${hi}`));
    const input = el('input');
    input.type = 'number';
    input.className = 'cmd-input';
    input.id = `motion_${f.key}`;
    input.min = lo; input.max = hi; input.step = f.step;
    input.value = 0;
    wrap.appendChild(input);
    host.appendChild(wrap);
  });
}

function motionPayload() {
  const out = {};
  MOTION_FIELDS.forEach((f) => { out[f.key] = Number($(`motion_${f.key}`).value) || 0; });
  return out;
}

async function motionSend() {
  try {
    await client.motionControl(S.motorId, motionPayload());
  } catch (e) {
    stopStream();
    toast(`運動制御失敗: ${e.message}`, 'err');
  }
}

function stopStream() {
  if (S.streamTimer) clearInterval(S.streamTimer);
  S.streamTimer = null;
  $('motionStreamBtn').textContent = '連続送信 開始';
  $('motionRate').textContent = '';
}

function toggleStream() {
  if (S.streamTimer) { stopStream(); return; }
  S.streamTimer = setInterval(motionSend, 50);
  $('motionStreamBtn').textContent = '連続送信 停止';
  $('motionRate').textContent = '20 Hz で送信中';
}

// =========================================================================
// イベント配線
// =========================================================================
function wire() {
  $('connectBtn').onclick = async () => {
    try {
      const port = await WebSerialTransport.requestPort();
      await transport.open(port, Number($('baudSelect').value));
      client.hostId = Number($('hostId').value);
      S.connected = true;
      setStatus();
      updateEnabled();
      toast('接続しました', 'ok');
    } catch (e) {
      if (e?.name === 'NotFoundError') return;   // ユーザーがダイアログをキャンセル
      toast(`接続失敗: ${e.message}`, 'err');
    }
  };

  $('disconnectBtn').onclick = async () => {
    stopStream();
    await transport.close();
    S.connected = false;
    S.armed = false;
    $('armToggle').checked = false;
    setStatus();
    updateEnabled();
    toast('切断しました');
  };

  $('armToggle').onchange = async (ev) => {
    S.armed = ev.target.checked;
    if (!S.armed) {
      for (const m of S.motors) {
        try { await client.stopNoWait(m.motorId); } catch { /* 無視 */ }
      }
    }
    updateEnabled();
    toast(S.armed ? '動作許可 ON — 可動範囲に注意してください' : '動作許可 OFF', S.armed ? 'warn' : '');
  };

  $('estopBtn').onclick = async () => {
    stopStream();
    S.armed = false;
    $('armToggle').checked = false;
    // 書き込み中なら書き込みも中止する (書き込み中の機体には停止を送らない)
    const flashing = S.ota ? S.ota.motorId : null;
    if (S.ota) S.ota.signal.aborted = true;
    updateEnabled();
    const ids = (S.motors.length ? S.motors.map((m) => m.motorId) : [S.motorId ?? 0])
      .filter((id) => id !== flashing);
    for (const id of ids) {
      try { await client.stopNoWait(id); } catch { /* 無視 */ }
    }
    toast(`非常停止を送信しました (ID: ${ids.join(', ') || 'なし'})`
      + (flashing !== null ? ' / ファームウェア書き込みを中止しました' : ''), 'warn');
  };

  $('scanBtn').onclick = async () => {
    const btn = $('scanBtn');
    btn.disabled = true; btn.textContent = 'スキャン中…';
    try {
      S.motors = await client.scan(Number($('scanStart').value), Number($('scanEnd').value),
        { onProgress: (d, t) => progress('scanProgress', d, t) });
      renderMotorList();
      if (S.motors.length) {
        await readVersions();     // 版数 (= 動いているファームウェアの機種系統) を先に読む
        await identifyAll();
        selectMotor(S.motors[0].motorId);
        const models = S.motors.map((m) => `${m.motorId}:${modelOf(m.motorId)}`).join(', ');
        toast(`${S.motors.length} 台を検出しました (${models})`, 'ok');
      } else {
        toast('モータが見つかりません。モータの電源・CAN H/L の結線・終端抵抗を確認してください。'
          + (isMacOS() ? ' macOS では WCH 公式ドライバが必要です (左の案内を参照)。' : ''), 'warn');
      }
    } catch (e) { toast(`スキャン失敗: ${e.message}`, 'err'); }
    progress('scanProgress', 1, 1);
    btn.textContent = 'スキャン';
    updateEnabled();
  };

  $('modelSelect').onchange = () => {
    const model = $('modelSelect').value;
    if (S.motorId === null) { S.defaultModel = model; return; }
    // 選択中のモータだけに適用する (他機体の設定を巻き込まない)
    S.models[S.motorId] = model;
    S.motors = S.motors.map((m) => (m.motorId === S.motorId ? { ...m, guessed: false } : m));
    selectMotor(S.motorId);
    toast(`CAN_ID ${S.motorId} の機種を ${model} に設定しました`);
  };

  $('readAllBtn').onclick = readAll;
  $('writeDirtyBtn').onclick = writeDirty;

  $('saveBtn').onclick = () => guarded(async () => {
    if (!confirm('現在のパラメータをモータの不揮発メモリへ保存します。よろしいですか?')) return;
    await client.save(S.motorId);
    toast('保存コマンドを送信しました', 'ok');
  }, '保存失敗');

  $('exportBtn').onclick = () => {
    const blob = new Blob([JSON.stringify({
      motor_id: S.motorId, model: modelOf(S.motorId), values: S.values,
      exported_at: new Date().toISOString(),
    }, null, 2)], { type: 'application/json' });
    const a = el('a');
    a.href = URL.createObjectURL(blob);
    a.download = `robstride_${modelOf(S.motorId)}_id${S.motorId}.json`;
    a.click();
    URL.revokeObjectURL(a.href);
  };

  $('importBtn').onclick = () => $('importFile').click();
  $('importFile').onchange = async (ev) => {
    const file = ev.target.files[0];
    if (!file) return;
    try {
      const data = JSON.parse(await file.text());
      let n = 0;
      Object.entries(data.values || {}).forEach(([name, value]) => {
        const p = paramDefs().find((x) => x.name === name);
        if (p && p.writable && typeof value === 'number') { S.dirty[name] = value; n += 1; }
      });
      renderParams();
      toast(`${n} 件を読み込みました。「変更分を書込」で反映します。`, 'ok');
    } catch (e) { toast(`インポート失敗: ${e.message}`, 'err'); }
    ev.target.value = '';
  };

  $('applyModeBtn').onclick = async () => {
    const p = paramDefs().find((x) => x.name === 'run_mode');
    await writeParam(p, Number($('runModeSelect').value));
    renderCommandFields();
  };

  $('enableBtn').onclick = () => motorAction(() => client.enable(S.motorId), '運転許可しました');
  $('stopBtn').onclick = () => { stopStream(); motorAction(() => client.stop(S.motorId, false), '停止しました'); };
  $('clearFaultBtn').onclick = () => motorAction(() => client.stop(S.motorId, true), '故障をクリアしました');

  $('zeroBtn').onclick = () => {
    if (!confirm('現在位置を機械原点 (0 rad) として設定します。よろしいですか?')) return;
    motorAction(() => client.setZero(S.motorId), '機械原点を設定しました');
  };

  $('motionSendBtn').onclick = motionSend;
  $('motionStreamBtn').onclick = toggleStream;

  $('reportToggle').onchange = async (ev) => {
    try {
      await client.setActiveReport(S.motorId, ev.target.checked);
      toast(ev.target.checked ? '能動送信を有効にしました' : '能動送信を無効にしました');
    } catch (e) { toast(e.message, 'err'); ev.target.checked = !ev.target.checked; }
  };

  $('fwReadBtn').onclick = () => guarded(async () => {
    const v = await client.readVersion(S.motorId);
    if (!v) throw new Error(`CAN_ID ${S.motorId} から版数の応答がありません`);
    S.versions[S.motorId] = v.version;
    renderMotorList();
    renderFirmware();
    updateEnabled();
    toast(`CAN_ID ${S.motorId} のファームウェアは ${v.version} です`, 'ok');
  }, '版数の読み出し失敗');

  $('fwFile').onchange = async (ev) => {
    const file = ev.target.files[0];
    if (!file) { S.fw = null; renderFirmwareCheck(); updateEnabled(); return; }
    const data = new Uint8Array(await file.arrayBuffer());
    // 公式配布物との照合に使う。Web Crypto は https / localhost でのみ使える
    const sha256 = globalThis.crypto?.subtle ? await sha256Hex(data) : null;
    S.fw = { name: file.name, data, sha256, check: null };
    renderFirmware();
    updateEnabled();
  };

  $('fwStartBtn').onclick = startFirmwareUpdate;
  $('fwAbortBtn').onclick = () => {
    if (!S.ota) return;
    S.ota.signal.aborted = true;
    toast('書き込みを中止しています…', 'warn');
  };

  $('infoBtn').onclick = () => guarded(async () => {
    const info = await client.getDeviceId(S.motorId);
    // 版数読出は停止フレームを流用するため、動作許可中は行わない
    const ver = S.armed ? null : await client.readVersion(S.motorId);
    if (ver) { S.versions[S.motorId] = ver.version; renderMotorList(); renderFirmware(); }
    const dl = $('deviceInfo');
    dl.innerHTML = '';
    [['CAN_ID', S.motorId],
     ['機種 (UI 設定)', modelOf(S.motorId)],
     ['MCU 固有 ID', info ? info.uid : '取得できません'],
     ['応答 ID', info ? info.rawId : '—'],
     ['ファームウェア', ver ? ver.version : (S.armed ? '動作許可中は読み出しません' : '取得できません')]].forEach(([k, v]) => {
      dl.appendChild(el('dt', null, k));
      dl.appendChild(el('dd', null, String(v)));
    });
  }, '情報取得失敗');

  $('canIdBtn').onclick = () => guarded(async () => {
    const newId = Number($('newCanId').value);
    if (!confirm(`CAN_ID を ${S.motorId} → ${newId} に変更します。即時反映されます。よろしいですか?`)) return;
    await client.setCanId(S.motorId, newId);
    toast(`CAN_ID を ${newId} に変更しました。再スキャンしてください。`, 'ok');
    S.motorId = null; S.motors = [];
    renderMotorList(); updateEnabled();
  }, 'CAN_ID 変更失敗');

  $('canBaudBtn').onclick = () => guarded(async () => {
    const v = Number($('canBaudSelect').value);
    if (!confirm(`モータ側の CAN ボーレートを ${v} bps に変更します。\n`
      + 'アダプタ側の設定も合わせないと通信できなくなります。よろしいですか?')) return;
    await client.setCanBaudrate(S.motorId, v);
    toast('ボーレート変更を送信しました。モータを再起動してください。', 'warn');
  }, 'ボーレート変更失敗');

  $('protocolBtn').onclick = () => guarded(async () => {
    const v = $('protocolSelect').value;
    if (!confirm(`通信プロトコルを ${v} に変更します。\n`
      + 'private 以外にすると本ツールからは操作できなくなります。よろしいですか?')) return;
    await client.setProtocol(S.motorId, v);
    toast('プロトコル変更を送信しました。モータを再起動してください。', 'warn');
  }, 'プロトコル変更失敗');

  $('idxScanBtn').onclick = () => guarded(async () => {
    const btn = $('idxScanBtn');
    btn.textContent = '調査中…';
    const found = await client.scanIndices(S.motorId, parseHex($('idxStart').value), parseHex($('idxEnd').value));
    const host = $('idxResult');
    host.innerHTML = '';
    if (!found.length) {
      host.appendChild(el('p', 'empty-state', '応答するインデックスはありませんでした。'));
    } else {
      const table = el('table');
      const thead = el('thead'); const htr = el('tr');
      ['index', '既知名', 'raw (LE)', 'float 解釈', 'uint32 解釈'].forEach((h) => htr.appendChild(el('th', null, h)));
      thead.appendChild(htr); table.appendChild(thead);
      const tb = el('tbody');
      found.forEach((r) => {
        const tr = el('tr');
        [r.indexHex, r.known || '—', r.raw, fmt(r.asFloat, 5), r.asUint32]
          .forEach((v) => tr.appendChild(el('td', null, String(v))));
        tb.appendChild(tr);
      });
      table.appendChild(tb); host.appendChild(table);
    }
    btn.textContent = '調査開始';
    toast(`${found.length} 個のインデックスが応答しました`, 'ok');
  }, '調査失敗');

  $('rawSendBtn').onclick = async () => {
    try {
      const bytes = $('rawData').value.replace(/,/g, ' ').replace(/0x/gi, '').trim().split(/\s+/)
        .filter(Boolean).map((h) => parseInt(h, 16));
      if (bytes.some(Number.isNaN)) throw new Error('データは 16 進数で指定してください');
      if (bytes.length > 8) throw new Error('データは最大 8 バイトです');
      await transport.sendFrame(parseHex($('rawId').value), Uint8Array.from(bytes));
    } catch (e) { toast(`送信失敗: ${e.message}`, 'err'); }
  };

  $('atModeBtn').onclick = async () => {
    try {
      await transport.sendRaw(new TextEncoder().encode('AT+AT\r\n'));
      toast('AT+AT を送信しました');
    } catch (e) { toast(e.message, 'err'); }
  };

  $('clearLogBtn').onclick = () => { $('logBody').innerHTML = ''; };

  document.querySelectorAll('.tab').forEach((t) => {
    t.onclick = () => {
      document.querySelectorAll('.tab').forEach((x) => x.classList.remove('active'));
      document.querySelectorAll('.panel').forEach((x) => x.classList.remove('active'));
      t.classList.add('active');
      $(`tab-${t.dataset.tab}`).classList.add('active');
    };
  });

  document.addEventListener('keydown', (ev) => {
    if (ev.code === 'Space' && ev.target === document.body) {
      ev.preventDefault();
      $('estopBtn').click();
    }
  });

  // ケーブルを抜かれたときの後始末
  navigator.serial?.addEventListener?.('disconnect', () => {
    if (!S.connected) return;
    stopStream();
    S.connected = false; S.armed = false;
    $('armToggle').checked = false;
    setStatus(); updateEnabled();
    toast('アダプタが切断されました', 'err');
  });
}

async function motorAction(fn, okMsg) {
  await guarded(async () => {
    const fb = await fn();
    if (fb) renderTelemetry(fb);
    toast(okMsg, 'ok');
  }, okMsg.replace(/しました$/, '失敗'));
}

// =========================================================================
// 起動
// =========================================================================
(function init() {
  if (!isSupported()) {
    $('app').hidden = true;
    $('unsupported').hidden = false;
    return;
  }
  wire();

  const b = $('baudSelect');
  SUPPORTED_BAUDRATES.forEach((v) => {
    const o = el('option', null, `${v} bps`);
    o.value = v;
    if (v === DEFAULT_BAUDRATE) o.selected = true;
    b.appendChild(o);
  });

  const sel = $('modelSelect');
  Object.values(PROFILES).forEach((m) => {
    const o = el('option', null, `${m.label} — ±${m.t_max}Nm / ±${m.v_max}rad/s`);
    o.value = m.key;
    sel.appendChild(o);
  });
  sel.value = S.defaultModel;

  const cb = $('canBaudSelect');
  Object.keys(BAUD_CODES).map(Number).sort((a, x) => x - a).forEach((v) => {
    const o = el('option', null, `${v / 1000} kbps`);
    o.value = v;
    cb.appendChild(o);
  });
  const ps = $('protocolSelect');
  [['private', 'private (RobStride 私有プロトコル)'], ['canopen', 'CANopen'], ['mit', 'MIT']]
    .forEach(([v, label]) => {
      const o = el('option', null, label);
      o.value = v;
      ps.appendChild(o);
    });
  void PROTOCOL_CODES;

  renderFirmwareSource();

  // macOS は標準の CH340 ドライバでは通信できないため案内を出す
  const isMac = /Mac/i.test(navigator.userAgentData?.platform ?? navigator.platform ?? '');
  if (isMac) $('macNote').hidden = false;

  setStatus();
  updateEnabled();
}());

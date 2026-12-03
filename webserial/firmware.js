// RobStride モータのファームウェア更新 (OTA)。backend/firmware.py の移植。
//
// 公式資料 (RobStride/Product_Information/OTA, 2026-07-14 更新) に準拠する。
//   1. 通信タイプ 0   デバイス ID 取得     → 応答データ = 64bit MCU 固有 ID
//   2. 通信タイプ 11  OTA 開始            データ = MCU 固有 ID (取り違え防止の鍵)
//   3. 通信タイプ 12  ファイル情報        データ = サイズ(LE32) + パケット数(LE32)
//   4. 通信タイプ 13  転送 (8 バイトずつ)  データ領域2 = パケット番号、末尾は 0xFF 詰め
//   5. 通信タイプ 14  完了                データ = パケット数(LE32)
// 各フレームは ACK を待ってから次を送る。ACK は送ったのと同じ通信タイプで返り、
// データ領域2 = (結果 << 8) | モータ CAN_ID、宛先 = ホスト ID。
//
// 公式資料どうしの食い違いは backend/firmware.py の冒頭に記した方針で吸収する
// (失敗コード 0x0F / 0xF0 はどちらも失敗、ACK は送ったタイプで照合、など)。

import { CommType, packExtId } from './protocol.js';

export const MAX_FIRMWARE_SIZE = 0x80000;
export const PACKET_SIZE = 8;
/** 公式実装はホスト ID 0xFD 固定で書き込む */
export const OTA_HOST_ID = 0xfd;
export const ACK_OK = 0x00;

// --------------------------------------------------------------------------
// ファイルの検査
// --------------------------------------------------------------------------

const MODEL_RE = /(?:^|[^a-z0-9])(rs|el)[-_ ]?(\d{2})(?!\d)/i;
const VERSION_RE = /(\d{1,3})\.(\d{1,3})\.(\d{1,3})\.(\d{1,3})/;

/** ファイル名から機種と版数を読み取る (公式の例: rs00_0.0.3.22.bin) */
export function parseFirmwareFilename(name) {
  const base = String(name ?? '').split(/[\\/]/).pop();
  const m = MODEL_RE.exec(base);
  const v = VERSION_RE.exec(base);
  return {
    filename: base,
    model: m ? `${m[1].toUpperCase()}${m[2]}` : null,
    version: v ? v.slice(1, 5).map((x) => String(Number(x))).join('.') : null,
    canfd: /can[-_ ]?fd/i.test(base),
  };
}

export function parseVersion(text) {
  const m = VERSION_RE.exec(String(text ?? ''));
  return m ? m.slice(1, 5).map(Number) : null;
}

/** a < b なら -1、等しければ 0、a > b なら 1。比較できなければ null */
export function compareVersions(a, b) {
  const pa = parseVersion(a);
  const pb = parseVersion(b);
  if (!pa || !pb) return null;
  for (let i = 0; i < 4; i += 1) {
    if (pa[i] !== pb[i]) return pa[i] < pb[i] ? -1 : 1;
  }
  return 0;
}

export function looksLikeIntelHex(data) {
  if (!data.length || data[0] !== 0x3a) return false;   // ':'
  const ok = new Set(Array.from('0123456789ABCDEFabcdef:\r\n', (c) => c.charCodeAt(0)));
  return Array.from(data.slice(0, 64)).every((b) => ok.has(b));
}

export const packetCount = (size) => Math.ceil(size / PACKET_SIZE);

/**
 * 書き込んでよいファイルかを検査する。
 * 機種の取り違えはモータを壊しうるので、ファイル名の機種とモータの機種設定が
 * 食い違う場合は書き込ませない (「承知の上で上書き」の抜け道は作らない)。
 */
export function checkFirmware(filename, data, motorModel, currentVersion = null) {
  const info = parseFirmwareFilename(filename);
  const size = data.length;
  const chk = {
    filename: info.filename,
    size,
    packets: packetCount(size),
    fileModel: info.model,
    fileVersion: info.version,
    motorModel: motorModel || null,
    currentVersion,
    errors: [],
    warnings: [],
  };

  if (size === 0) chk.errors.push('ファイルが空です');
  else if (size > MAX_FIRMWARE_SIZE) {
    chk.errors.push(`ファイルが大きすぎます (${size.toLocaleString()} バイト)。`
      + `上限は ${MAX_FIRMWARE_SIZE.toLocaleString()} バイトで、対象のファームウェアではありません`);
  }
  if (!info.filename.toLowerCase().endsWith('.bin')) {
    chk.errors.push('拡張子が .bin ではありません。RobStride 配布の .bin を使ってください');
  }
  if (looksLikeIntelHex(data)) {
    chk.errors.push('Intel HEX 形式のテキストです。そのまま送るとモータに文字列が書き込まれます。.bin を使ってください');
  }
  if (info.canfd) {
    chk.errors.push('CAN FD 版のファームウェアです。このツールと CAN 2.0 版のモータには使えません');
  }

  if (!info.model) {
    chk.warnings.push('ファイル名から機種を判別できません (公式の命名は rs05_0.0.3.22.bin の形式)。'
      + '対象機種であることを必ず確認してください');
  } else if (!chk.motorModel) {
    chk.errors.push('モータの機種が未設定です。スキャン後の自動判別か、手動で機種を設定してください');
  } else if (info.model !== chk.motorModel) {
    chk.errors.push(`ファイルは ${info.model} 用ですが、モータの機種設定は ${chk.motorModel} です。`
      + '機種の自動判別が誤っている場合は、機種設定を正しく直してから再度選んでください');
  }

  const cmp = compareVersions(info.version, currentVersion);
  if (cmp !== null) {
    if (cmp < 0) chk.warnings.push(`ダウングレードです (${currentVersion} → ${info.version})`);
    else if (cmp === 0) chk.warnings.push(`現在と同じ版数です (${currentVersion})`);
  }
  chk.ok = chk.errors.length === 0;
  return chk;
}

// --------------------------------------------------------------------------
// フレームの組立と ACK の解釈
// --------------------------------------------------------------------------

/** index 番目の 8 バイト。末尾は 0xFF で詰める (公式実装と同じ) */
export function chunk(data, index) {
  const out = new Uint8Array(PACKET_SIZE).fill(0xff);
  out.set(data.subarray(index * PACKET_SIZE, (index + 1) * PACKET_SIZE));
  return out;
}

const le32 = (n) => Uint8Array.of(n & 0xff, (n >>> 8) & 0xff, (n >>> 16) & 0xff, (n >>> 24) & 0xff);

export function infoPayload(size) {
  const out = new Uint8Array(8);
  out.set(le32(size), 0);
  out.set(le32(packetCount(size)), 4);
  return out;
}

export function endPayload(packets) {
  const out = new Uint8Array(8);
  out.set(le32(packets), 0);
  return out;
}

/** OTA の ACK なら解釈して返す。該当しなければ null */
export function parseAck(frame, mode, motorId, hostId = OTA_HOST_ID) {
  if (frame.commType !== mode || frame.targetId !== hostId) return null;
  if ((frame.data2 & 0xff) !== motorId) return null;
  const result = (frame.data2 >>> 8) & 0xff;
  const d = frame.data;
  return {
    ok: result === ACK_OK,
    result,
    resume: d.length >= 2 ? d[0] | (d[1] << 8) : null,
    location: d.length >= 4 ? (d[0] | (d[1] << 8) | (d[2] << 16) | (d[3] << 24)) >>> 0 : null,
  };
}

// --------------------------------------------------------------------------
// 書き込み本体
// --------------------------------------------------------------------------

export class OtaError extends Error {}
export class OtaAborted extends OtaError {}

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const hex2 = (n) => `0x${n.toString(16).padStart(2, '0').toUpperCase()}`;

export class FirmwareUpdater {
  /**
   * @param transport WebSerialTransport 互換 (request / muteTypes)
   * @param {object} opts { uid, onProgress, signal: {aborted}, ... }
   */
  constructor(transport, motorId, data, opts = {}) {
    if (!(data.length > 0 && data.length <= MAX_FIRMWARE_SIZE)) {
      throw new OtaError(`ファームウェアのサイズが不正です (${data.length} バイト)`);
    }
    if (!opts.uid || opts.uid.length !== 8) {
      throw new OtaError('MCU 固有 ID は 8 バイトである必要があります');
    }
    this.t = transport;
    this.motorId = motorId;
    this.data = Uint8Array.from(data);
    this.uid = Uint8Array.from(opts.uid);
    this.hostId = opts.hostId ?? OTA_HOST_ID;
    this.total = packetCount(this.data.length);
    this.onProgress = opts.onProgress ?? null;
    this.signal = opts.signal ?? { aborted: false };
    this.cfg = {
      start: [opts.startTimeout ?? 3000, opts.startAttempts ?? 3],
      info: [opts.infoTimeout ?? 3000, opts.infoAttempts ?? 3],
      packet: [opts.packetTimeout ?? 1000, opts.packetAttempts ?? 5],
      end: [opts.endTimeout ?? 3000, opts.endAttempts ?? 3],
    };
    this.maxEndResumes = opts.maxEndResumes ?? 3;
    this.maxStalledResends = opts.maxStalledResends ?? 50;
    this.retryPause = opts.retryPause ?? 50;
    this.progressInterval = opts.progressInterval ?? 100;
    this.p = {
      state: 'idle', motorId, done: 0, total: this.total,
      resends: 0, timeouts: 0, message: '', startedAt: 0, elapsed: 0,
    };
    this.lastEmit = 0;
  }

  emit(state = null, message = null, force = false) {
    if (state) this.p.state = state;
    if (message !== null) this.p.message = message;
    const now = Date.now();
    this.p.elapsed = this.p.startedAt ? (now - this.p.startedAt) / 1000 : 0;
    if (this.onProgress && (force || state || now - this.lastEmit >= this.progressInterval)) {
      this.lastEmit = now;
      try { this.onProgress({ ...this.p }); } catch (e) { console.error('進捗表示で例外', e); }
    }
  }

  checkAbort() {
    if (this.signal.aborted) throw new OtaAborted('利用者が中止しました');
  }

  async exchange(mode, data2, payload, step) {
    const [timeout, attempts] = this.cfg[step];
    const extId = packExtId(mode, data2, this.motorId);
    const pred = (f) => parseAck(f, mode, this.motorId, this.hostId) !== null;
    for (let i = 0; i < attempts; i += 1) {
      this.checkAbort();
      const frame = await this.t.request(extId, payload, pred, timeout);
      if (frame) return parseAck(frame, mode, this.motorId, this.hostId);
      this.p.timeouts += 1;
      if (this.retryPause) await sleep(this.retryPause);
    }
    return null;
  }

  async transfer(start) {
    let index = start;
    let stalled = 0;
    const before = new Set(this.t.muteTypes ?? []);
    // 数万パケットをログ・画面へ流すと UI が固まるので転送フレームだけ黙らせる
    this.t.muteTypes = new Set([...before, CommType.OTA_ING]);
    try {
      while (index < this.total) {
        const ack = await this.exchange(CommType.OTA_ING, index, chunk(this.data, index), 'packet');
        if (!ack) {
          throw new OtaError(`パケット ${index}/${this.total} の応答がありません。`
            + 'モータの電源を入れ直してから再度書き込んでください');
        }
        if (ack.ok) {
          index += 1;
          stalled = 0;
        } else {
          const { resume } = ack;
          if (resume === null || resume < 0 || resume > this.total) {
            throw new OtaError(`モータが不正な再開位置を返しました (結果 ${hex2(ack.result)}, 位置 ${resume})`);
          }
          this.p.resends += 1;
          stalled += 1;
          if (stalled > this.maxStalledResends) {
            throw new OtaError(`再送要求が ${stalled} 回続きました。通信状態を確認してください`);
          }
          index = resume;
        }
        this.p.done = index;
        this.emit();
      }
    } finally {
      this.t.muteTypes = before;
    }
  }

  async run() {
    this.p.startedAt = Date.now();
    try {
      this.emit('starting', 'OTA モードへの切り替えを要求しています');
      let ack = await this.exchange(CommType.OTA_START, this.hostId, this.uid, 'start');
      if (!ack) {
        throw new OtaError('OTA 開始の応答がありません (モータが OTA に対応していない、'
          + 'または CAN が 1Mbps でない可能性があります)');
      }
      if (!ack.ok) {
        throw new OtaError(`モータが OTA 開始を拒否しました (結果 ${hex2(ack.result)})。`
          + 'MCU 固有 ID が一致していない可能性があります');
      }

      this.emit('info', `ファイル情報を送信しています (${this.data.length.toLocaleString()} バイト / `
        + `${this.total.toLocaleString()} パケット)`);
      ack = await this.exchange(CommType.OTA_INFO, this.hostId, infoPayload(this.data.length), 'info');
      if (!ack || !ack.ok) {
        throw new OtaError(`ファイル情報が受け付けられませんでした (${ack ? `結果 ${hex2(ack.result)}` : '応答なし'})`);
      }

      this.emit('transferring', '書き込み中');
      await this.transfer(0);

      for (let resumes = 0; resumes <= this.maxEndResumes; resumes += 1) {
        this.emit('finishing', '書き込み完了を通知しています');
        ack = await this.exchange(CommType.OTA_END, 0, endPayload(this.total), 'end');
        if (!ack) throw new OtaError('完了通知の応答がありません');
        if (ack.ok) {
          this.p.done = this.total;
          this.emit('done', '書き込みが完了しました', true);
          return { ...this.p };
        }
        // 欠落があるとモータは現在の書き込み位置を返す → そこから送り直す
        const loc = ack.location;
        if (loc === null || loc < 0 || loc >= this.total || resumes === this.maxEndResumes) {
          throw new OtaError(`モータが完了を受け付けませんでした (結果 ${hex2(ack.result)}, 位置 ${loc})`);
        }
        this.p.resends += 1;
        this.emit('transferring', `欠落を検出したため ${loc} パケット目から送り直します`);
        await this.transfer(loc);
      }
      throw new OtaError('完了処理に失敗しました');
    } catch (e) {
      if (e instanceof OtaAborted) {
        this.emit('aborted', `${e.message}。モータの電源を入れ直してから再度書き込んでください `
          + '(マニュアル: 失敗しても内部のプログラムは失われない)', true);
      } else if (e instanceof OtaError) {
        this.emit('failed', e.message, true);
      }
      throw e;
    }
  }
}

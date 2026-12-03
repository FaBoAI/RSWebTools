// ファームウェア更新 (OTA) の検証。Python 側 tests/test_firmware.py と対になる。
//   node --test webserial/*.test.js

import test from 'node:test';
import assert from 'node:assert/strict';
import { CanFrame, CommType, VERSION_REQUEST, decodeVersion, isVersionFrame, packExtId, unpackExtId } from './protocol.js';
import {
  FirmwareUpdater, MAX_FIRMWARE_SIZE, OtaAborted, OtaError, checkFirmware, chunk,
  compareVersions, endPayload, firmwareFamily, infoPayload, packetCount, parseAck,
  parseFirmwareFilename, sha256Hex,
} from './firmware.js';
import { FIRMWARE_CATALOG } from './tables.js';
import { createHash } from 'node:crypto';
import { MotorClient } from './robstride.js';

const HOST = 0xfd;
const UID = Uint8Array.from([0x2e, 0x3b, 0x30, 0x21, 0x18, 0x31, 0xb6, 0x07]);   // 実機 CAN_ID 1 (RS00 系)

const eq = (a, b) => a.length === b.length && a.every((v, i) => v === b[i]);
const le = (n, bytes) => Uint8Array.from({ length: bytes }, (_, i) => (n >>> (8 * i)) & 0xff);
const withPad = (img) => {
  const out = new Uint8Array(Math.ceil(img.length / 8) * 8).fill(0xff);
  out.set(img);
  return out;
};
const makeImage = (size, seed = 7) => Uint8Array.from({ length: size }, (_, i) => (i * 31 + seed) & 0xff);

/** 公式資料どおりに ACK を返すモータ側の模型 (Python 側 FakeBootloader と同じ) */
class FakeBootloader {
  constructor({ motorId = 1, uid = UID, dropAck = [], nack = [], lose = [], failCode = 0x0f,
                respond = true } = {}) {
    Object.assign(this, { motorId, uid, failCode, respond });
    this.dropAck = new Set(dropAck);
    this.nack = new Set(nack);
    this.lose = new Set(lose);
    this.started = false;
    this.packets = null;
    this.expected = 0;
    this.store = new Map();
    this.finished = false;
  }

  ack(mode, ok = true, data = new Uint8Array(8)) {
    const result = ok ? 0 : this.failCode;
    return new CanFrame(packExtId(mode, (result << 8) | this.motorId, HOST), data);
  }

  resend(mode) {
    const d = new Uint8Array(8);
    d.set(le(this.expected, 2));
    return this.ack(mode, false, d);
  }

  handle(req) {
    if (!this.respond) return null;
    const { commType: mode, data2, targetId } = unpackExtId(req.extId);
    if (targetId !== this.motorId) return null;
    if (mode === CommType.OTA_START) {
      this.started = eq(req.data, this.uid);
      return this.ack(mode, this.started);
    }
    if (mode === CommType.OTA_INFO && this.started) {
      this.packets = req.data[4] | (req.data[5] << 8) | (req.data[6] << 16);
      return this.ack(mode);
    }
    if (mode === CommType.OTA_ING && this.packets !== null) {
      const index = data2;
      if (this.nack.has(index)) { this.nack.delete(index); return this.resend(mode); }
      if (index !== this.expected) return this.resend(mode);
      if (this.lose.has(index)) this.lose.delete(index);
      else this.store.set(index, Uint8Array.from(req.data));
      this.expected += 1;
      if (this.dropAck.has(index)) { this.dropAck.delete(index); return null; }
      return this.ack(mode);
    }
    if (mode === CommType.OTA_END && this.packets !== null) {
      const missing = [];
      for (let i = 0; i < this.packets; i += 1) if (!this.store.has(i)) missing.push(i);
      if (missing.length) {
        this.expected = missing[0];
        const d = new Uint8Array(8);
        d.set(le(missing[0], 4));
        return this.ack(mode, false, d);
      }
      this.finished = true;
      return this.ack(mode);
    }
    return null;
  }

  image() {
    const out = new Uint8Array(this.packets * 8);
    for (let i = 0; i < this.packets; i += 1) out.set(this.store.get(i), i * 8);
    return out;
  }
}

class FakeTransport {
  constructor(device) {
    this.device = device;
    this.sent = [];
    this.muteTypes = new Set();
    this.muteSeen = [];
  }

  async sendFrame(extId, data) {
    this.sent.push(new CanFrame(extId, Uint8Array.from(data)));
    this.muteSeen.push(new Set(this.muteTypes));
  }

  async request(extId, data, predicate) {
    await this.sendFrame(extId, data);
    const reply = this.device.handle(new CanFrame(extId, Uint8Array.from(data)));
    return reply && predicate(reply) ? reply : null;
  }

  frames(mode) { return this.sent.filter((f) => f.commType === mode); }
}

function run(device, image, opts = {}) {
  const t = new FakeTransport(device);
  const up = new FirmwareUpdater(t, device.motorId, image, { uid: UID, retryPause: 0, ...opts });
  return { up, t };
}

// --- ファイル名・検査 ------------------------------------------------------

test('ファイル名から機種と版数を読む (実際の配布物と表記ゆれ)', () => {
  const cases = [
    // V26.05.19 (2026-12-03 時点の最新)
    ['rs00_0.0.3.36.bin', 'RS00', '0.0.3.36'],
    ['rs03_0.3.1.50.bin', 'RS03', '0.3.1.50'],
    ['rs05_0.5.0.17.bin', 'RS05', '0.5.0.17'],
    ['rs06_0.6.0.18.bin', 'RS06', '0.6.0.18'],
    ['rs10_0.10.0.6.bin', 'RS10', '0.10.0.6'],
    ['el05_1.0.5.0.6.bin', 'EL05', '1.0.5.0.6'],
    // 過去の表記ゆれ
    ['rs00-0.0.3.27.bin', 'RS00', '0.0.3.27'],
    ['EL05_1.0.5.0.4.bin', 'EL05', '1.0.5.0.4'],
    ['rs03_3.1.30.bin', 'RS03', '0.3.1.30'],
    ['C:\\fw\\rs06_0.6.0.4.bin', 'RS06', '0.6.0.4'],
    ['firmware.bin', null, null],
  ];
  for (const [name, model, version] of cases) {
    const info = parseFirmwareFilename(name);
    assert.equal(info.model, model, name);
    assert.equal(info.version, version, name);
  }
  assert.equal(parseFirmwareFilename('rs05_3.1.30.bin').version, '3.1.30');   // 機種番号と違えば読み替えない
  assert.equal(parseFirmwareFilename('rs05_canfd_0.5.0.1.bin').canfd, true);
});

test('版数の機種系統 (0.NN.x.y の NN が機種番号)', () => {
  assert.equal(firmwareFamily('0.0.3.19'), 'RS00');
  assert.equal(firmwareFamily('0.5.0.17'), 'RS05');
  assert.equal(firmwareFamily('0.10.0.6'), 'RS10');
  assert.equal(firmwareFamily('1.0.5.0.6'), null);
  assert.equal(firmwareFamily(null), null);
});

test('版数の比較', () => {
  assert.equal(compareVersions('0.5.0.13', '0.5.0.17'), -1);
  assert.equal(compareVersions('0.5.0.17', '0.5.0.17'), 0);
  assert.equal(compareVersions('0.0.3.36', '0.0.3.19'), 1);
  assert.equal(compareVersions(null, '0.5.0.17'), null);
  assert.equal(compareVersions('1.0.5.0.6', '0.5.0.17'), null);
});

test('書き込めるファイルの検査', () => {
  const ok = checkFirmware('rs05_0.5.0.20.bin', makeImage(1000), 'RS05', '0.5.0.13', 'x');
  assert.equal(ok.ok, true);
  assert.equal(ok.packets, 125);
  assert.equal(ok.official, null);
  assert.ok(ok.notes.some((n) => n.includes('より新しい版')));

  const bad = [
    ['rs05_0.5.0.20.bin', new Uint8Array(0), 'RS05', '空'],
    ['rs05_0.5.0.20.bin', new Uint8Array(MAX_FIRMWARE_SIZE + 1), 'RS05', '大きすぎ'],
    ['rs05_0.5.0.20.hex', makeImage(64), 'RS05', '.bin'],
    ['rs05_0.5.0.20.bin', new TextEncoder().encode(':1000000000100020D50100080D0100080F01000800\r\n'), 'RS05', 'Intel HEX'],
    ['rs05_canfd_0.5.0.20.bin', makeImage(64), 'RS05', 'CAN FD'],
    ['rs00_0.0.3.30.bin', makeImage(64), 'RS05', 'RS00 用'],
    ['el05_1.0.5.0.9.bin', makeImage(64), 'RS05', 'EL05 用'],
    ['rs10_0.10.0.9.bin', makeImage(64), 'RS05', 'RS10 用'],
    ['rs05_0.5.0.20.bin', makeImage(64), null, '未設定'],
    ['rs05_0.0.3.36.bin', makeImage(64), 'RS05', '改名'],
  ];
  for (const [name, data, model, needle] of bad) {
    const chk = checkFirmware(name, data, model, null, 'x');
    assert.equal(chk.ok, false, name);
    assert.ok(chk.errors.some((e) => e.includes(needle)), `${name}: ${chk.errors}`);
  }
  assert.ok(checkFirmware('firmware.bin', makeImage(64), 'RS05').warnings.some((w) => w.includes('判別できません')));
  assert.ok(checkFirmware('rs05_0.5.0.12.bin', makeImage(64), 'RS05', '0.5.0.13').warnings.some((w) => w.includes('ダウングレード')));
});

test('モータが別系統のファームウェアで動いていれば書かせない', () => {
  // 2026-12-03 の実機 CAN_ID 1 は RS00 系 0.0.3.19。機種設定を RS05 にしていても止める
  const chk = checkFirmware('rs05_0.5.0.20.bin', makeImage(64), 'RS05', '0.0.3.19', 'x');
  assert.equal(chk.ok, false);
  assert.equal(chk.currentFamily, 'RS00');
  assert.ok(chk.errors.some((e) => e.includes('RS00 系のファームウェア (0.0.3.19)')));
});

test('カタログより古い版なら最新版を案内する', () => {
  const chk = checkFirmware('rs05_0.5.0.13.bin', makeImage(64), 'RS05', '0.5.0.6', 'x');
  assert.ok(chk.warnings.some((w) => w.includes('最新は 0.5.0.17') && w.includes('rs05_0.5.0.17.bin')));
  assert.equal(chk.latest.checkedAt, '2026-12-03');
  assert.equal(chk.latest.release, 'V26.05.19');
});

test('公式配布物と一致・不一致', async () => {
  const image = makeImage(3000);
  const digest = await sha256Hex(image);
  assert.equal(digest, createHash('sha256').update(image).digest('hex'));   // Web Crypto と一致
  const fake = { ...FIRMWARE_CATALOG, files: [{ model: 'RS05', filename: 'rs05_0.5.0.17.bin', version: '0.5.0.17', size: image.length, sha256: digest, url: 'u' }] };
  const good = checkFirmware('rs05_0.5.0.17.bin', image, 'RS05', '0.5.0.13', digest, fake);
  assert.equal(good.ok, true);
  assert.equal(good.official, true);
  const broken = checkFirmware('rs05_0.5.0.17.bin', image, 'RS05', '0.5.0.13', '0'.repeat(64), fake);
  assert.equal(broken.ok, false);
  assert.equal(broken.official, false);
  // 実カタログでも、公式名を名乗る偽データは弾かれる
  const real = checkFirmware('rs05_0.5.0.17.bin', makeImage(98996), 'RS05', '0.5.0.13', await sha256Hex(makeImage(98996)));
  assert.equal(real.official, false);
  assert.equal(real.ok, false);
});

test('カタログ (2026-12-03 時点の最新 V26.05.19) の整合性', () => {
  assert.equal(FIRMWARE_CATALOG.release, 'V26.05.19');
  assert.equal(FIRMWARE_CATALOG.checked_at, '2026-12-03');
  assert.equal(FIRMWARE_CATALOG.release_url, 'https://github.com/RobStride/Product_Information/releases/tag/V26.05.19');
  for (const f of FIRMWARE_CATALOG.files) {
    const info = parseFirmwareFilename(f.filename);
    assert.equal(info.model, f.model, f.filename);
    assert.equal(info.version, f.version, f.filename);
    if (f.model.startsWith('RS')) assert.equal(firmwareFamily(f.version), f.model, f.filename);
    assert.match(f.sha256, /^[0-9a-f]{64}$/);
    assert.ok(f.url.endsWith(`/releases/download/V26.05.19/${f.filename}`));
  }
});

// --- フレーム ---------------------------------------------------------------

test('フレームの組立', () => {
  assert.equal(packetCount(1), 1);
  assert.equal(packetCount(9), 2);
  assert.equal(packetCount(MAX_FIRMWARE_SIZE), 0x10000);
  assert.deepEqual(Array.from(chunk(Uint8Array.of(1, 2, 3), 0)), [1, 2, 3, 0xff, 0xff, 0xff, 0xff, 0xff]);
  assert.deepEqual(Array.from(infoPayload(1000)), [...le(1000, 4), ...le(125, 4)]);
  assert.deepEqual(Array.from(endPayload(125)), [...le(125, 4), 0, 0, 0, 0]);
});

test('ACK の解釈 (失敗コード 0x0F / 0xF0 はどちらも失敗)', () => {
  const ok = new CanFrame(packExtId(CommType.OTA_ING, 0x0001, HOST), new Uint8Array(8));
  assert.equal(parseAck(ok, CommType.OTA_ING, 1).ok, true);
  for (const code of [0x0f, 0xf0]) {
    const d = new Uint8Array(8); d.set(le(37, 2));
    const a = parseAck(new CanFrame(packExtId(CommType.OTA_ING, (code << 8) | 1, HOST), d), CommType.OTA_ING, 1);
    assert.equal(a.ok, false);
    assert.equal(a.resume, 37);
  }
  assert.equal(parseAck(ok, CommType.OTA_END, 1), null);
  assert.equal(parseAck(ok, CommType.OTA_ING, 2), null);
  assert.equal(parseAck(new CanFrame(packExtId(CommType.OTA_ING, 1, 0x10), new Uint8Array(8)), CommType.OTA_ING, 1), null);
});

// --- 書き込み手順 -----------------------------------------------------------

test('正常系: 公式手順どおりのフレームで書き込める', async () => {
  const image = makeImage(1003);
  const dev = new FakeBootloader();
  const { up, t } = run(dev, image);
  const p = await up.run();
  assert.equal(p.state, 'done');
  assert.equal(p.done, 126);
  assert.ok(dev.finished);
  assert.ok(eq(dev.image(), withPad(image)));

  const start = t.frames(CommType.OTA_START)[0];
  assert.deepEqual(Object.values(unpackExtId(start.extId)), [CommType.OTA_START, HOST, 1]);
  assert.ok(eq(start.data, UID));
  assert.ok(eq(t.frames(CommType.OTA_INFO)[0].data, infoPayload(image.length)));
  assert.deepEqual(t.frames(CommType.OTA_ING).map((f) => f.data2), [...Array(126).keys()]);
  const end = t.frames(CommType.OTA_END)[0];
  assert.deepEqual(Object.values(unpackExtId(end.extId)), [CommType.OTA_END, 0, 1]);
  assert.ok(eq(end.data, endPayload(126)));
});

test('転送フレームは記録を黙らせ、終了後に元に戻す', async () => {
  const { up, t } = run(new FakeBootloader(), makeImage(64));
  await up.run();
  t.sent.forEach((f, i) => {
    assert.equal(t.muteSeen[i].has(CommType.OTA_ING), f.commType === CommType.OTA_ING);
  });
  assert.equal(t.muteTypes.size, 0);
});

test('再送要求で巻き戻す', async () => {
  for (const failCode of [0x0f, 0xf0]) {
    const image = makeImage(400);
    const dev = new FakeBootloader({ nack: [10, 30], failCode });
    const { up } = run(dev, image);
    const p = await up.run();
    assert.equal(p.state, 'done');
    assert.ok(eq(dev.image(), withPad(image)));
    assert.equal(p.resends, 2);
  }
});

test('ACK 欠落はタイムアウト再送と再開位置で回復する', async () => {
  const image = makeImage(400);
  const dev = new FakeBootloader({ dropAck: [5, 6, 20] });
  const { up } = run(dev, image);
  const p = await up.run();
  assert.equal(p.state, 'done');
  assert.ok(eq(dev.image(), withPad(image)));
  assert.equal(p.timeouts, 3);
  assert.equal(p.resends, 3);
});

test('完了時に欠落を報告されたらその位置から送り直す', async () => {
  const image = makeImage(400);
  const dev = new FakeBootloader({ lose: [17] });
  const { up, t } = run(dev, image);
  const p = await up.run();
  assert.equal(p.state, 'done');
  assert.ok(eq(dev.image(), withPad(image)));
  assert.equal(t.frames(CommType.OTA_END).length, 2);
  assert.equal(t.frames(CommType.OTA_ING).map((f) => f.data2)[50], 17);
});

test('開始に応答がなければデータを一切送らない', async () => {
  const { up, t } = run(new FakeBootloader({ respond: false }), makeImage(64), { startAttempts: 2 });
  await assert.rejects(() => up.run(), /OTA 開始の応答がありません/);
  assert.equal(t.frames(CommType.OTA_ING).length, 0);
  assert.equal(t.frames(CommType.OTA_START).length, 2);
});

test('固有 ID が違えば開始を拒否される', async () => {
  const { up, t } = run(new FakeBootloader({ uid: new Uint8Array(8) }), makeImage(64));
  await assert.rejects(() => up.run(), /MCU 固有 ID/);
  assert.equal(t.frames(CommType.OTA_INFO).length, 0);
});

test('中止すると完了フレームを送らずに止まる', async () => {
  const signal = { aborted: false };
  const { up, t } = run(new FakeBootloader(), makeImage(800), {
    signal, progressInterval: 0, onProgress: (p) => { if (p.done >= 20) signal.aborted = true; },
  });
  await assert.rejects(() => up.run(), OtaAborted);
  assert.equal(up.p.state, 'aborted');
  assert.equal(t.frames(CommType.OTA_END).length, 0);
  assert.ok(up.p.message.includes('電源を入れ直して'));
});

test('再送要求が続けば諦める / 不正な再開位置なら止める', async () => {
  class Stubborn extends FakeBootloader {
    handle(req) {
      if (unpackExtId(req.extId).commType === CommType.OTA_ING) return this.ack(CommType.OTA_ING, false);
      return super.handle(req);
    }
  }
  await assert.rejects(() => run(new Stubborn(), makeImage(64), { maxStalledResends: 5 }).up.run(), /再送要求/);

  class Broken extends FakeBootloader {
    handle(req) {
      if (unpackExtId(req.extId).commType === CommType.OTA_ING) {
        const d = new Uint8Array(8); d.set(le(60000, 2));
        return this.ack(CommType.OTA_ING, false, d);
      }
      return super.handle(req);
    }
  }
  await assert.rejects(() => run(new Broken(), makeImage(64)).up.run(), /不正な再開位置/);
});

test('不正な入力は拒否する', () => {
  const t = new FakeTransport(new FakeBootloader());
  assert.throws(() => new FirmwareUpdater(t, 1, new Uint8Array(0), { uid: UID }), OtaError);
  assert.throws(() => new FirmwareUpdater(t, 1, new Uint8Array(MAX_FIRMWARE_SIZE + 1), { uid: UID }), OtaError);
  assert.throws(() => new FirmwareUpdater(t, 1, new Uint8Array(8), { uid: new Uint8Array(4) }), OtaError);
});

// --- 版数読出とクライアント経由の書き込み -----------------------------------

// 実機 (2026-12-03, CAN_ID 1) の応答。0.0.3.19 は公式 V25.10.27 の rs00-0.0.3.19.bin と同じ = RS00 系
const REAL_VERSION_FRAME = new CanFrame(0x020001fd, Uint8Array.from([0x00, 0xc4, 0x56, 0, 0, 3, 0x13, 0x07]));

test('実機の版数応答を復号できる', () => {
  assert.ok(isVersionFrame(REAL_VERSION_FRAME));
  const v = decodeVersion(REAL_VERSION_FRAME);
  assert.equal(v.version, '0.0.3.19');
  assert.equal(v.byte7, 7);
  assert.deepEqual(Array.from(VERSION_REQUEST), [0x00, 0xc4, 0, 0, 0, 0, 0, 0]);
  assert.equal(packExtId(CommType.STOP, 0x00fd, 0x7f), 0x0400fd7f);    // マニュアル例
});

/** 複数台の応答を返せるトランスポート */
class BusTransport {
  constructor(responders) {
    this.responders = responders;
    this.sent = [];
    this.muteTypes = new Set();
    this.subscribers = [];
  }

  subscribe(cb) { this.subscribers.push(cb); }
  unsubscribe() {}
  async sendFrame(extId, data) { this.sent.push(new CanFrame(extId, Uint8Array.from(data))); }

  async request(extId, data, predicate) {
    await this.sendFrame(extId, data);
    const req = new CanFrame(extId, Uint8Array.from(data));
    for (const r of this.responders) {
      for (const reply of r(req) ?? []) if (predicate(reply)) return reply;
    }
    return null;
  }
}

const feedback = (motorId) => new CanFrame(packExtId(CommType.FEEDBACK, motorId, HOST),
  Uint8Array.from([0x7f, 0xff, 0x7f, 0xff, 0x7f, 0xff, 0x00, 0xfa]));

test('版数読出は停止フレームを使い、通常のフィードバックは拾わない', async () => {
  const c = new MotorClient(new BusTransport([() => [feedback(1), REAL_VERSION_FRAME]]), { retries: 0 });
  const v = await c.readVersion(1);
  assert.equal(v.version, '0.0.3.19');
  const sent = c.transport.sent.at(-1);
  assert.deepEqual(Object.values(unpackExtId(sent.extId)), [CommType.STOP, HOST, 1]);
  assert.ok(eq(sent.data, VERSION_REQUEST));
});

test('停止は版数応答をフィードバックとして誤読しない', async () => {
  const c = new MotorClient(new BusTransport([() => [REAL_VERSION_FRAME, feedback(1)]]), { retries: 0 });
  c.setModel(1, 'RS05');
  const fb = await c.stop(1);
  assert.equal(fb.temperature, 25);
});

test('デバイス ID は宛先のモータの応答だけを採る', async () => {
  const other = new CanFrame(packExtId(CommType.GET_DEVICE_ID, 0x0002, 0xfe), new Uint8Array(8).fill(0x11));
  const mine = new CanFrame(packExtId(CommType.GET_DEVICE_ID, 0x0001, 0xfe), UID);
  const c = new MotorClient(new BusTransport([() => [other, mine]]), { retries: 0 });
  assert.equal((await c.getDeviceId(1)).uid, '2E3B30211831B607');
});

test('クライアント経由の書き込み (停止 → 固有 ID → OTA)', async () => {
  const image = makeImage(500);
  const boot = new FakeBootloader();
  const stray = new CanFrame(packExtId(CommType.GET_DEVICE_ID, 0x0002, 0xfe), new Uint8Array(8));
  const bus = (req) => {
    const { commType, targetId } = unpackExtId(req.extId);
    if (commType === CommType.STOP && targetId === 1) return [feedback(1)];
    if (commType === CommType.GET_DEVICE_ID && targetId === 1) {
      return [stray, new CanFrame(packExtId(CommType.GET_DEVICE_ID, 0x0001, 0xfe), UID)];
    }
    const r = boot.handle(req);
    return r ? [r] : [];
  };
  const t = new BusTransport([bus]);
  const c = new MotorClient(t, { retries: 0 });
  const result = await c.updateFirmware(1, image, { retryPause: 0 });
  assert.equal(result.state, 'done');
  assert.equal(result.uid, '2E3B30211831B607');
  assert.ok(eq(boot.image(), withPad(image)));
  assert.equal(t.sent[0].commType, CommType.STOP);
});

test('ブートローダに留まったモータもやり直せる (停止に応答しなくても続行)', async () => {
  const image = makeImage(300);
  const boot = new FakeBootloader();
  const bus = (req) => {
    const { commType, targetId } = unpackExtId(req.extId);
    if (commType === CommType.STOP) return [];
    if (commType === CommType.GET_DEVICE_ID && targetId === 1) {
      return [new CanFrame(packExtId(CommType.GET_DEVICE_ID, 0x0001, 0xfe), UID)];
    }
    const r = boot.handle(req);
    return r ? [r] : [];
  };
  const c = new MotorClient(new BusTransport([bus]), { retries: 0, timeout: 10 });
  const result = await c.updateFirmware(1, image, { retryPause: 0 });
  assert.equal(result.state, 'done');
  assert.ok(eq(boot.image(), withPad(image)));
});

test('何も応答しなければ書き込まない', async () => {
  const c = new MotorClient(new BusTransport([() => []]), { retries: 0, timeout: 10 });
  await assert.rejects(() => c.updateFirmware(1, makeImage(64), { retryPause: 0 }), /応答しません/);
});

test('系統の違う版数どうしは比べない', () => {
  const cross = checkFirmware('rs00_0.0.3.30.bin', makeImage(64), 'RS05', '0.5.0.6', 'x');
  assert.ok(!cross.warnings.some((w) => w.includes('ダウングレード') || w.includes('同じ版数')));
  const renamed = checkFirmware('rs05_0.0.3.36.bin', makeImage(64), 'RS05', '0.5.0.6', 'x');
  assert.ok(!renamed.warnings.some((w) => w.includes('最新は')));
  assert.ok(renamed.errors.some((e) => e.includes('改名')));
});

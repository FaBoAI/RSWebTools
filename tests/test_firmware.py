"""ファームウェア更新 (OTA) の検証。

モータ側ブートローダを模した FakeBootloader に対して FirmwareUpdater を走らせ、
正常系に加えて ACK 欠落・再送要求・完了時の欠落検出・中止などの異常系を確かめる。
フレーム形式の期待値は公式資料 (RobStride/Product_Information/OTA) に従う。
"""

import threading

import pytest

from backend import firmware as F
from backend.motor import MotorClient
from backend.protocol import (
    VERSION_REQUEST,
    CanFrame,
    CommType,
    decode_version,
    is_version_frame,
    pack_ext_id,
    unpack_ext_id,
)

HOST = 0xFD
UID = bytes.fromhex("2E3B30211831B607")      # 実機 RS05 の MCU 固有 ID


# ---------------------------------------------------------------------------
# モータ側ブートローダの模型
# ---------------------------------------------------------------------------

class FakeBootloader:
    """公式資料どおりに ACK を返すモータ側の模型。

    drop_ack: その番号の ACK を 1 度だけ返さない (ACK 欠落)
    nack:     その番号で 1 度だけ再送を要求する (受信エラー)
    lose:     その番号を ACK はするが保存しない (完了時の欠落検出用)
    fail_code: 失敗時の結果コード (PDF は 0x0F、OTA.py は 0xF0)
    """

    def __init__(self, motor_id=1, uid=UID, *, drop_ack=(), nack=(), lose=(),
                 fail_code=0x0F, accept_start=True, respond=True):
        self.motor_id = motor_id
        self.uid = uid
        self.drop_ack = set(drop_ack)
        self.nack = set(nack)
        self.lose = set(lose)
        self.fail_code = fail_code
        self.accept_start = accept_start
        self.respond = respond
        self.started = False
        self.size = None
        self.packets = None
        self.expected = 0
        self.store = {}
        self.finished = False

    def _ack(self, mode, ok=True, data=b"\x00" * 8):
        result = 0x00 if ok else self.fail_code
        return CanFrame(pack_ext_id(mode, (result << 8) | self.motor_id, HOST), data)

    def handle(self, req: CanFrame):
        if not self.respond:
            return None
        mode, d2, target = unpack_ext_id(req.ext_id)
        if target != self.motor_id:
            return None
        if mode == CommType.OTA_START:
            ok = self.accept_start and req.data == self.uid
            self.started = ok
            return self._ack(mode, ok)
        if mode == CommType.OTA_INFO and self.started:
            self.size = int.from_bytes(req.data[0:4], "little")
            self.packets = int.from_bytes(req.data[4:8], "little")
            return self._ack(mode)
        if mode == CommType.OTA_ING and self.packets is not None:
            index = d2
            if index in self.nack:
                self.nack.discard(index)
                return self._ack(mode, ok=False, data=self.expected.to_bytes(2, "little") + bytes(6))
            if index != self.expected:
                # 期待していない番号 (重複など) は、期待位置からの再送を要求する
                return self._ack(mode, ok=False, data=self.expected.to_bytes(2, "little") + bytes(6))
            if index not in self.lose:
                self.store[index] = bytes(req.data)
            else:
                self.lose.discard(index)
            self.expected += 1
            if index in self.drop_ack:
                self.drop_ack.discard(index)
                return None
            return self._ack(mode)
        if mode == CommType.OTA_END and self.packets is not None:
            missing = [i for i in range(self.packets) if i not in self.store]
            if missing or int.from_bytes(req.data[0:4], "little") != self.packets:
                loc = missing[0] if missing else self.expected
                self.expected = loc
                return self._ack(mode, ok=False, data=loc.to_bytes(4, "little") + bytes(4))
            self.finished = True
            return self._ack(mode)
        return None

    def image(self):
        return b"".join(self.store[i] for i in range(self.packets))


class FakeTransport:
    def __init__(self, device):
        self.device = device
        self.sent = []
        self.mute_types = set()
        self.mute_seen = []          # 送信時点の mute_types を記録

    def send_frame(self, ext_id, data, extended=True):
        self.sent.append(CanFrame(ext_id, bytes(data)))
        self.mute_seen.append(set(self.mute_types))

    def request(self, ext_id, data, predicate, timeout):
        self.send_frame(ext_id, data)
        reply = self.device.handle(CanFrame(ext_id, bytes(data)))
        return reply if reply is not None and predicate(reply) else None

    def frames(self, mode):
        return [f for f in self.sent if f.comm_type == mode]


def make_image(size, seed=7):
    return bytes((i * 31 + seed) & 0xFF for i in range(size))


def run(device, image, **kw):
    t = FakeTransport(device)
    kw.setdefault("retry_pause", 0)
    up = F.FirmwareUpdater(t, device.motor_id, image, uid=UID, **kw)
    return up, t


def padded(image):
    pad = (-len(image)) % 8
    return image + b"\xFF" * pad


# ---------------------------------------------------------------------------
# ファイル名・検査
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("name,model,version", [
    ("rs00_0.0.3.22.bin", "RS00", "0.0.3.22"),          # 公式 OTA.py の例
    ("RS05-0.0.3.19.bin", "RS05", "0.0.3.19"),
    ("/home/u/Downloads/rs06_1.2.3.4.bin", "RS06", "1.2.3.4"),
    ("rs-05_0.0.3.20.bin", "RS05", "0.0.3.20"),
    ("el05_0.0.1.2.bin", "EL05", "0.0.1.2"),
    ("firmware.bin", None, None),
])
def test_parse_firmware_filename(name, model, version):
    info = F.parse_firmware_filename(name)
    assert info["model"] == model
    assert info["version"] == version


def test_parse_firmware_filename_detects_canfd():
    assert F.parse_firmware_filename("rs05_canfd_0.0.1.1.bin")["canfd"] is True
    assert F.parse_firmware_filename("rs05_0.0.1.1.bin")["canfd"] is False


def test_compare_versions():
    assert F.compare_versions("0.0.3.19", "0.0.3.22") == -1
    assert F.compare_versions("0.0.3.22", "0.0.3.22") == 0
    assert F.compare_versions("0.5.0.13", "0.0.3.22") == 1
    assert F.compare_versions(None, "0.0.3.22") is None


def test_check_firmware_ok():
    chk = F.check_firmware("rs05_0.0.3.22.bin", make_image(1000), "RS05", "0.0.3.19")
    assert chk.ok
    assert chk.packets == 125
    assert chk.warnings == []


@pytest.mark.parametrize("name,data,model,needle", [
    ("rs05_0.0.3.22.bin", b"", "RS05", "空"),
    ("rs05_0.0.3.22.bin", b"\x00" * (F.MAX_FIRMWARE_SIZE + 1), "RS05", "大きすぎ"),
    ("rs05_0.0.3.22.hex", make_image(64), "RS05", ".bin"),
    ("rs05_0.0.3.22.bin", b":1000000000100020D50100080D0100080F01000800\r\n", "RS05", "Intel HEX"),
    ("rs05_canfd_0.0.3.22.bin", make_image(64), "RS05", "CAN FD"),
    ("rs00_0.0.3.22.bin", make_image(64), "RS05", "RS00 用"),         # 機種の取り違え
    ("el05_0.0.3.22.bin", make_image(64), "RS05", "EL05 用"),
    ("rs05_0.0.3.22.bin", make_image(64), None, "未設定"),
])
def test_check_firmware_errors(name, data, model, needle):
    chk = F.check_firmware(name, data, model)
    assert not chk.ok
    assert any(needle in e for e in chk.errors), chk.errors


def test_check_firmware_warnings():
    assert any("判別できません" in w
               for w in F.check_firmware("firmware.bin", make_image(64), "RS05").warnings)
    assert any("ダウングレード" in w
               for w in F.check_firmware("rs05_0.0.3.18.bin", make_image(64), "RS05", "0.0.3.19").warnings)
    assert any("同じ" in w
               for w in F.check_firmware("rs05_0.0.3.19.bin", make_image(64), "RS05", "0.0.3.19").warnings)


# ---------------------------------------------------------------------------
# フレームの組立・ACK
# ---------------------------------------------------------------------------

def test_payload_builders():
    assert F.packet_count(1) == 1
    assert F.packet_count(8) == 1
    assert F.packet_count(9) == 2
    assert F.packet_count(F.MAX_FIRMWARE_SIZE) == 0x10000   # 最終番号 0xFFFF はデータ領域2 に収まる
    assert F.chunk(b"\x01\x02\x03", 0) == b"\x01\x02\x03" + b"\xFF" * 5
    assert F.chunk(bytes(range(16)), 1) == bytes(range(8, 16))
    assert F.info_payload(1000) == (1000).to_bytes(4, "little") + (125).to_bytes(4, "little")
    assert F.end_payload(125) == (125).to_bytes(4, "little") + bytes(4)


def test_parse_ack():
    ok = CanFrame(pack_ext_id(CommType.OTA_ING, 0x0001, HOST), bytes(8))
    a = F.parse_ack(ok, CommType.OTA_ING, 1)
    assert a.ok and a.result == 0

    for code in (0x0F, 0xF0):     # PDF と OTA.py で食い違う失敗コードはどちらも失敗扱い
        nack = CanFrame(pack_ext_id(CommType.OTA_ING, (code << 8) | 1, HOST),
                        (37).to_bytes(2, "little") + bytes(6))
        a = F.parse_ack(nack, CommType.OTA_ING, 1)
        assert not a.ok and a.resume == 37

    assert F.parse_ack(ok, CommType.OTA_END, 1) is None             # 通信タイプ違い
    assert F.parse_ack(ok, CommType.OTA_ING, 2) is None             # 別のモータ
    other_host = CanFrame(pack_ext_id(CommType.OTA_ING, 0x0001, 0x10), bytes(8))
    assert F.parse_ack(other_host, CommType.OTA_ING, 1) is None     # 別のホスト宛


# ---------------------------------------------------------------------------
# 書き込み手順
# ---------------------------------------------------------------------------

def test_update_happy_path_matches_official_sequence():
    image = make_image(1003)                  # 8 の倍数でない -> 最終パケットは 0xFF 詰め
    dev = FakeBootloader()
    up, t = run(dev, image)
    p = up.run()

    assert p.state == "done" and p.done == p.total == 126
    assert dev.finished
    assert dev.image() == padded(image)

    # START: データ領域2 = ホスト ID、データ = MCU 固有 ID
    start = t.frames(CommType.OTA_START)[0]
    assert unpack_ext_id(start.ext_id) == (CommType.OTA_START, HOST, 1)
    assert start.data == UID
    # INFO: サイズ + パケット数 (LE)
    info = t.frames(CommType.OTA_INFO)[0]
    assert info.data == F.info_payload(len(image))
    # ING: データ領域2 = パケット番号が 0 から順に
    assert [f.data2 for f in t.frames(CommType.OTA_ING)] == list(range(126))
    # END: データ領域2 = 0、データ = パケット数
    end = t.frames(CommType.OTA_END)[0]
    assert unpack_ext_id(end.ext_id) == (CommType.OTA_END, 0, 1)
    assert end.data == F.end_payload(126)


def test_transfer_frames_are_muted_and_restored():
    dev = FakeBootloader()
    up, t = run(dev, make_image(64))
    up.run()
    for f, muted in zip(t.sent, t.mute_seen):
        if f.comm_type == CommType.OTA_ING:
            assert CommType.OTA_ING in muted       # 転送中は黙らせる
        else:
            assert CommType.OTA_ING not in muted
    assert t.mute_types == set()                   # 終わったら元に戻す


@pytest.mark.parametrize("fail_code", [0x0F, 0xF0])
def test_resend_request_rewinds(fail_code):
    image = make_image(400)
    dev = FakeBootloader(nack={10, 30}, fail_code=fail_code)
    up, t = run(dev, image)
    p = up.run()
    assert p.state == "done"
    assert dev.image() == padded(image)
    assert p.resends == 2


def test_lost_ack_is_recovered_by_timeout_and_resume():
    image = make_image(400)
    dev = FakeBootloader(drop_ack={5, 6, 20})
    up, t = run(dev, image)
    p = up.run()
    assert p.state == "done"
    assert dev.image() == padded(image)
    assert p.timeouts == 3      # ACK が来ずに送り直した回数
    assert p.resends == 3       # 重複を受けたモータが期待位置からの再送を要求した回数


def test_end_failure_resumes_from_reported_location():
    image = make_image(400)
    dev = FakeBootloader(lose={17})          # ACK は返すが保存しない -> 完了時に欠落
    up, t = run(dev, image)
    p = up.run()
    assert p.state == "done"
    assert dev.image() == padded(image)
    assert len(t.frames(CommType.OTA_END)) == 2
    resent = [f.data2 for f in t.frames(CommType.OTA_ING)][50:]
    assert resent[0] == 17                    # 報告された位置から送り直した


def test_start_timeout_never_sends_data():
    dev = FakeBootloader(respond=False)
    up, t = run(dev, make_image(64), start_attempts=2)
    with pytest.raises(F.OtaError, match="OTA 開始の応答がありません"):
        up.run()
    assert t.frames(CommType.OTA_ING) == []
    assert len(t.frames(CommType.OTA_START)) == 2
    assert up.p.state == "failed"


def test_start_rejected_with_wrong_uid():
    dev = FakeBootloader(uid=bytes(8))       # 固有 ID が一致しない
    up, t = run(dev, make_image(64))
    with pytest.raises(F.OtaError, match="MCU 固有 ID"):
        up.run()
    assert t.frames(CommType.OTA_INFO) == []


def test_abort_stops_before_end():
    abort = threading.Event()
    dev = FakeBootloader()
    seen = []

    def on_progress(p):
        seen.append(p.done)
        if p.done >= 20:
            abort.set()

    up, t = run(dev, make_image(800), abort=abort, on_progress=on_progress, progress_interval=0)
    with pytest.raises(F.OtaAborted):
        up.run()
    assert up.p.state == "aborted"
    assert t.frames(CommType.OTA_END) == []
    assert "電源を入れ直して" in up.p.message


def test_endless_resend_requests_give_up():
    class Stubborn(FakeBootloader):
        def handle(self, req):
            mode, d2, _ = unpack_ext_id(req.ext_id)
            if mode == CommType.OTA_ING:
                return self._ack(mode, ok=False, data=(0).to_bytes(2, "little") + bytes(6))
            return super().handle(req)

    up, _ = run(Stubborn(), make_image(64), max_stalled_resends=5)
    with pytest.raises(F.OtaError, match="再送要求"):
        up.run()


def test_invalid_resume_position_aborts():
    class Broken(FakeBootloader):
        def handle(self, req):
            mode, _, _ = unpack_ext_id(req.ext_id)
            if mode == CommType.OTA_ING:
                return self._ack(mode, ok=False, data=(60000).to_bytes(2, "little") + bytes(6))
            return super().handle(req)

    up, _ = run(Broken(), make_image(64))
    with pytest.raises(F.OtaError, match="不正な再開位置"):
        up.run()


def test_updater_rejects_bad_inputs():
    t = FakeTransport(FakeBootloader())
    with pytest.raises(F.OtaError):
        F.FirmwareUpdater(t, 1, b"", uid=UID)
    with pytest.raises(F.OtaError):
        F.FirmwareUpdater(t, 1, b"\x00" * (F.MAX_FIRMWARE_SIZE + 1), uid=UID)
    with pytest.raises(F.OtaError):
        F.FirmwareUpdater(t, 1, b"\x00" * 8, uid=b"\x00" * 4)


# ---------------------------------------------------------------------------
# 版数読出とモータクライアント経由の書き込み
# ---------------------------------------------------------------------------

REAL_VERSION_FRAME = CanFrame(0x020001FD, bytes.fromhex("00C4560000031307"))   # 実機 RS05


def test_decode_real_version_frame():
    assert is_version_frame(REAL_VERSION_FRAME)
    v = decode_version(REAL_VERSION_FRAME)
    assert v["version"] == "0.0.3.19"
    assert v["motor_id"] == 1
    assert v["byte7"] == 0x07


def test_version_request_matches_manual_example():
    """マニュアル例: 04 | 00 FD | 7F | 00 C4 00 00 00 00 00 00"""
    assert pack_ext_id(CommType.STOP, 0x00FD, 0x7F) == 0x0400FD7F
    assert VERSION_REQUEST == bytes.fromhex("00C4000000000000")


class BusTransport:
    """複数台の応答を返せるトランスポート (request は最初に条件に合う応答を返す)。"""

    def __init__(self, responders):
        self.responders = responders
        self.sent = []
        self.mute_types = set()

    def send_frame(self, ext_id, data, extended=True):
        self.sent.append(CanFrame(ext_id, bytes(data)))

    def request(self, ext_id, data, predicate, timeout):
        self.send_frame(ext_id, data)
        req = CanFrame(ext_id, bytes(data))
        for r in self.responders:
            for reply in r(req) or []:
                if predicate(reply):
                    return reply
        return None


def feedback(motor_id, host=HOST):
    return CanFrame(pack_ext_id(CommType.FEEDBACK, motor_id, host), bytes.fromhex("7FFF7FFF7FFF00FA"))


def test_read_version_uses_stop_frame_and_ignores_feedback():
    def motor(req):
        mode, _, target = unpack_ext_id(req.ext_id)
        if mode == CommType.STOP and target == 1:
            # 通常のフィードバックが先に来ても、版数応答だけを拾うこと
            return [feedback(1), REAL_VERSION_FRAME]
        return []

    c = MotorClient(BusTransport([motor]), retries=0)
    v = c.read_version(1)
    assert v["version"] == "0.0.3.19"
    sent = c.transport.sent[-1]
    assert unpack_ext_id(sent.ext_id) == (CommType.STOP, HOST, 1)
    assert sent.data == VERSION_REQUEST


def test_stop_does_not_swallow_version_frame():
    def motor(req):
        return [REAL_VERSION_FRAME, feedback(1)]

    c = MotorClient(BusTransport([motor]), retries=0)
    c.set_model(1, "RS05")
    fb = c.stop(1)
    assert fb.temperature == pytest.approx(25.0)     # 版数応答を角度などとして誤読していない


def test_get_device_id_ignores_other_motors():
    """複数台の応答が混ざっても、宛先のモータの固有 ID だけを採る (OTA の鍵になるため)。"""
    other = CanFrame(pack_ext_id(CommType.GET_DEVICE_ID, 0x0002, 0xFE), bytes.fromhex("1111111111111111"))
    mine = CanFrame(pack_ext_id(CommType.GET_DEVICE_ID, 0x0001, 0xFE), UID)

    c = MotorClient(BusTransport([lambda req: [other, mine]]), retries=0)
    assert c.get_device_id(1).uid == UID.hex().upper()


def test_client_update_firmware_end_to_end():
    image = make_image(500)
    boot = FakeBootloader(motor_id=1)
    stray = CanFrame(pack_ext_id(CommType.GET_DEVICE_ID, 0x0002, 0xFE), bytes(8))   # 別機体の応答

    def bus(req):
        mode, _, target = unpack_ext_id(req.ext_id)
        if mode == CommType.STOP and target == 1:
            return [feedback(1)]
        if mode == CommType.GET_DEVICE_ID and target == 1:
            return [stray, CanFrame(pack_ext_id(CommType.GET_DEVICE_ID, 0x0001, 0xFE), UID)]
        reply = boot.handle(req)
        return [reply] if reply else []

    t = BusTransport([bus])
    c = MotorClient(t, retries=0)
    result = c.update_firmware(1, image, retry_pause=0)
    assert result["state"] == "done"
    assert result["uid"] == UID.hex().upper()
    assert boot.image() == padded(image)
    # 書き込み前に停止していること
    assert t.sent[0].comm_type == CommType.STOP


def test_client_update_firmware_refuses_unresponsive_motor():
    c = MotorClient(BusTransport([lambda req: []]), retries=0)
    with pytest.raises(F.OtaError, match="応答しません"):
        c.update_firmware(1, make_image(64), retry_pause=0)


def test_client_update_firmware_recovers_motor_stuck_in_bootloader():
    """中断した書き込みのやり直し: ブートローダ中のモータは停止に応答しないが、
    デバイス ID には応答する。停止の応答を必須にすると復旧できない。"""
    image = make_image(300)
    boot = FakeBootloader(motor_id=1)

    def bus(req):
        mode, _, target = unpack_ext_id(req.ext_id)
        if mode == CommType.STOP:
            return []                                   # ブートローダは停止に応答しない
        if mode == CommType.GET_DEVICE_ID and target == 1:
            return [CanFrame(pack_ext_id(CommType.GET_DEVICE_ID, 0x0001, 0xFE), UID)]
        reply = boot.handle(req)
        return [reply] if reply else []

    c = MotorClient(BusTransport([bus]), retries=0)
    result = c.update_firmware(1, image, retry_pause=0)
    assert result["state"] == "done"
    assert boot.image() == padded(image)

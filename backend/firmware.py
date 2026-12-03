"""RobStride モータのファームウェア更新 (OTA)。

公式資料 (RobStride/Product_Information/OTA, 2026-07-14 更新) に準拠する。
  * OTA Agreement Description - EN.pdf  … フレーム定義と Qt ホストの手順
  * OTA.py                              … 公式の参照実装 (python-can / SocketCAN)

手順 (すべて 29bit 拡張フレーム、DLC 8):

  1. 通信タイプ 0   デバイス ID 取得       → 応答データ = 64bit MCU 固有 ID
  2. 通信タイプ 11  OTA 開始              データ = MCU 固有 ID (取り違え防止の鍵)
  3. 通信タイプ 12  ファイル情報          データ = サイズ(LE32) + パケット数(LE32)
  4. 通信タイプ 13  転送 (8 バイトずつ)    データ領域2 = パケット番号、末尾は 0xFF 詰め
  5. 通信タイプ 14  完了                  データ = パケット数(LE32)

各フレームは ACK を待ってから次を送る (stop-and-wait)。ACK は送ったのと
同じ通信タイプで返り、データ領域2 = (結果 << 8) | モータ CAN_ID、宛先 = ホスト ID。

公式資料どうしの食い違いと、ここでの扱い:
  * 失敗コード: PDF と Qt 実装は 0x0F、OTA.py は 0xF0。
    → 0x00 だけを成功とし、それ以外はすべて失敗として扱う。
  * 転送フレームの ACK の通信タイプ: PDF の表は 11 だが、Qt 実装・OTA.py・
    第三者実装はいずれも送ったタイプ (13) で照合している。→ 送ったタイプで照合する。
  * 開始後の待ち時間: OTA.py は 2 秒 × 3 回、第三者実装は最大 8 秒。
    → 3 秒 × 3 回 (計 9 秒) とする。
"""

from __future__ import annotations

import hashlib
import logging
import re
import threading
import time
from dataclasses import asdict, dataclass, field
from typing import Callable, List, Optional, Tuple

from .firmware_catalog import FIRMWARE_CATALOG
from .protocol import CanFrame, CommType, pack_ext_id

log = logging.getLogger(__name__)

#: 公式実装が受け付ける最大サイズ (これを超えるものは対象ファイルではない)
MAX_FIRMWARE_SIZE = 0x80000

#: 1 パケットあたりのバイト数
PACKET_SIZE = 8

#: 公式実装はホスト ID 0xFD 固定で書き込む。ACK の宛先照合もこれに依存するため、
#: 通常の操作で別のホスト ID を使っていても OTA 中は 0xFD に固定する。
OTA_HOST_ID = 0xFD

ACK_OK = 0x00
#: 文書化されている失敗コード (表示用)。判定は「0x00 以外は失敗」で行う。
DOCUMENTED_FAILURE_CODES = (0x0F, 0xF0)


# --------------------------------------------------------------------------
# ファイルの検査
# --------------------------------------------------------------------------

_MODEL_RE = re.compile(r"(?i)(?:^|[^a-z0-9])(rs|el)[-_ ]?(\d{2})(?!\d)")
#: 3 つ以上の数字を . でつないだもの。公式の配布物には 4 つ (rs05_0.5.0.17)、
#: 3 つ (rs03_3.1.30、先頭の "0." が欠けた古い表記)、5 つ (EL05_1.0.5.0.6) がある。
_VERSION_RE = re.compile(r"(?<![\d.])(\d{1,3}(?:\.\d{1,3}){2,})(?![\d])")


def parse_firmware_filename(name: str) -> dict:
    """ファイル名から機種と版数を読み取る。

    マニュアル: 「ファームウェア名の rs-0x が対象の機種」。公式配布物の名前は
    ``rs05_0.5.0.17.bin`` / ``rs00-0.0.3.27.bin`` / ``EL05_1.0.5.0.4.bin`` など。
    読み取れない項目は None。

    RobStride の版数は ``0.NN.x.y`` の NN が機種番号になっている (後述 firmware_family)。
    古い RS03 の配布物 ``rs03_3.1.30.bin`` のように先頭の ``0.`` が欠けた 3 桁表記は、
    先頭の数字が機種番号と一致する場合に限り ``0.3.1.30`` と読み替える。
    """
    base = re.split(r"[\\/]", name or "")[-1]
    m = _MODEL_RE.search(base)
    model = f"{m.group(1).upper()}{m.group(2)}" if m else None
    v = _VERSION_RE.search(base[m.end():] if m else base)
    version = ".".join(str(int(x)) for x in v.group(1).split(".")) if v else None
    normalized = False
    if version and model and model.startswith("RS"):
        parts = version.split(".")
        if len(parts) == 3 and int(parts[0]) == int(model[2:]):
            version, normalized = "0." + version, True
    return {
        "filename": base,
        "model": model,
        "version": version,
        "version_normalized": normalized,
        "canfd": bool(re.search(r"(?i)can[-_ ]?fd", base)),
    }


def parse_version(text: Optional[str]) -> Optional[Tuple[int, ...]]:
    if not text:
        return None
    m = _VERSION_RE.search(text)
    return tuple(int(x) for x in m.group(1).split(".")) if m else None


def compare_versions(a: Optional[str], b: Optional[str]) -> Optional[int]:
    """a < b なら -1、等しければ 0、a > b なら 1。比較できなければ None。

    桁数の違う版数 (4 桁と 5 桁など) は体系が違うので比較しない。
    """
    pa, pb = parse_version(a), parse_version(b)
    if pa is None or pb is None or len(pa) != len(pb):
        return None
    return (pa > pb) - (pa < pb)


def firmware_family(version: Optional[str]) -> Optional[str]:
    """版数から、どの機種向けのファームウェアかを読み取る。

    RobStride の版数は ``0.NN.x.y`` の NN が機種番号になっている。公式リリース
    (V25.05.14〜V26.05.19) の .bin 33 件すべてでファイル名の機種と一致し、
    RS05 のマニュアルも「固件更新至 0.5.0.13」と書いている。例:
    ``0.0.3.36`` → RS00、``0.5.0.17`` → RS05、``0.10.0.6`` → RS10。

    モータから読んだ版数に当てれば、**そのモータが今どの機種のファームウェアで
    動いているか**が分かる。4 桁で先頭が 0 のもの以外は判定しない (EL05 など)。
    """
    parts = parse_version(version)
    if parts and len(parts) == 4 and parts[0] == 0:
        return f"RS{parts[1]:02d}"
    return None


def looks_like_intel_hex(data: bytes) -> bool:
    head = data[:64]
    return head[:1] == b":" and all(c in b"0123456789ABCDEFabcdef:\r\n" for c in head)


@dataclass
class FirmwareCheck:
    filename: str
    size: int
    packets: int
    file_model: Optional[str]
    file_version: Optional[str]
    file_family: Optional[str]          # 版数から読んだ機種系統 (0.5.x.y → RS05)
    motor_model: Optional[str]
    current_version: Optional[str]
    current_family: Optional[str]       # モータが今動かしているファームウェアの系統
    sha256: str
    official: Optional[bool]            # 公式配布物と一致 True / 不一致 False / カタログ外 None
    latest: Optional[dict]              # その機種の最新 (カタログの確認日時点)
    errors: List[str] = field(default_factory=list)
    warnings: List[str] = field(default_factory=list)
    notes: List[str] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return not self.errors

    def as_dict(self) -> dict:
        d = asdict(self)
        d["ok"] = self.ok
        return d


def packet_count(size: int) -> int:
    return (size + PACKET_SIZE - 1) // PACKET_SIZE


def catalog_entry(filename: str) -> Optional[dict]:
    """公式配布物のカタログから同名のファイルを探す。"""
    name = (filename or "").lower()
    return next((f for f in FIRMWARE_CATALOG["files"] if f["filename"].lower() == name), None)


def latest_for(model: Optional[str]) -> Optional[dict]:
    """その機種の最新ファームウェア (カタログの確認日時点)。"""
    return next((f for f in FIRMWARE_CATALOG["files"] if model and f["model"] == model), None)


def check_firmware(filename: str, data: bytes, motor_model: Optional[str],
                   current_version: Optional[str] = None) -> FirmwareCheck:
    """書き込んでよいファイルかを検査する。

    機種の取り違えはモータを壊しうる (電流制限・減速比などが機種ごとに違う) ので、
    次のどれかが食い違えば書き込ませない。「承知の上で上書き」の抜け道は作らない。
      * ファイル名の機種 と モータの機種設定
      * ファイル名の機種 と ファイルの版数が示す機種系統 (改名されたファイル)
      * ファイルの機種   と モータが今動かしているファームウェアの系統
    公式配布物と同名なのに中身が違う (破損・改変) 場合も書き込ませない。
    """
    info = parse_firmware_filename(filename)
    size = len(data)
    digest = hashlib.sha256(data).hexdigest()
    file_family = firmware_family(info["version"])
    current_family = firmware_family(current_version)
    file_model = info["model"] or file_family
    entry = catalog_entry(info["filename"])
    latest = latest_for(file_model)
    chk = FirmwareCheck(
        filename=info["filename"], size=size, packets=packet_count(size),
        file_model=info["model"], file_version=info["version"], file_family=file_family,
        motor_model=(motor_model or None), current_version=current_version,
        current_family=current_family, sha256=digest, official=None,
        latest=dict(latest, checked_at=FIRMWARE_CATALOG["checked_at"],
                    release=FIRMWARE_CATALOG["release"]) if latest else None,
    )

    # --- ファイルそのもの ---
    if size == 0:
        chk.errors.append("ファイルが空です")
    elif size > MAX_FIRMWARE_SIZE:
        chk.errors.append(f"ファイルが大きすぎます ({size:,} バイト)。"
                          f"上限は {MAX_FIRMWARE_SIZE:,} バイトで、対象のファームウェアではありません")
    if not info["filename"].lower().endswith(".bin"):
        chk.errors.append("拡張子が .bin ではありません。RobStride 配布の .bin を使ってください")
    if looks_like_intel_hex(data):
        chk.errors.append("Intel HEX 形式のテキストです。そのまま送るとモータに文字列が書き込まれます。"
                          ".bin を使ってください")
    if info["canfd"]:
        chk.errors.append("CAN FD 版のファームウェアです。このツールと CAN 2.0 版のモータには使えません")

    # --- 公式配布物との照合 ---
    if entry is not None:
        if entry["sha256"] == digest and entry["size"] == size:
            chk.official = True
            chk.notes.append(f"公式配布物 ({FIRMWARE_CATALOG['release']}) と一致しました (SHA-256)")
        else:
            chk.official = False
            chk.errors.append("公式配布物と同じ名前ですが中身が一致しません (SHA-256)。"
                              "ダウンロードの破損や改変の可能性があります。公式リリースから取り直してください")

    # --- 機種 ---
    if info["model"] and file_family and info["model"] != file_family:
        chk.errors.append(f"ファイル名は {info['model']} 用ですが、版数 {info['version']} は "
                          f"{file_family} 系のものです。改名されたファイルの可能性があります")
    if file_model is None:
        chk.warnings.append("ファイル名から機種を判別できません (公式の命名は rs05_0.5.0.17.bin の形式)。"
                            "対象機種であることを必ず確認してください")
    elif not chk.motor_model:
        chk.errors.append("モータの機種が未設定です。スキャン後の自動判別か、手動で機種を設定してください")
    elif file_model != chk.motor_model:
        chk.errors.append(f"ファイルは {file_model} 用ですが、モータの機種設定は {chk.motor_model} です。"
                          "機種の自動判別が誤っている場合は、機種設定を正しく直してから再度選んでください")
    if file_model and current_family and file_model != current_family:
        chk.errors.append(f"モータは {current_family} 系のファームウェア ({current_version}) で動いています。"
                          f"{file_model} 用のファイルは書き込めません。別の機種のモータを選んでいないか"
                          "確認してください")

    # --- 版数 ---
    # 系統の違う版数どうし (0.5.0.6 と 0.0.3.36 など) を比べても意味がないので比べない
    same_family = not (file_family and current_family and file_family != current_family)
    cmp = compare_versions(info["version"], current_version) if same_family else None
    if cmp is not None:
        if cmp < 0:
            chk.warnings.append(f"ダウングレードです ({current_version} → {info['version']})")
        elif cmp == 0:
            chk.warnings.append(f"現在と同じ版数です ({current_version})")
    renamed = bool(info["model"] and file_family and info["model"] != file_family)
    if latest and entry is None and not renamed:
        newer = compare_versions(latest["version"], info["version"])
        if newer == 1:
            chk.warnings.append(f"{FIRMWARE_CATALOG['checked_at']} 時点の最新は {latest['version']} です "
                                f"({latest['filename']})")
        elif newer == -1:
            chk.notes.append(f"{FIRMWARE_CATALOG['checked_at']} 時点の一覧 ({latest['version']}) より新しい版です。"
                             "公式配布物との照合はできません")
    return chk


# --------------------------------------------------------------------------
# フレームの組立と ACK の解釈
# --------------------------------------------------------------------------

def chunk(data: bytes, index: int) -> bytes:
    """index 番目の 8 バイト。末尾は 0xFF で詰める (公式実装と同じ)。"""
    part = data[index * PACKET_SIZE:(index + 1) * PACKET_SIZE]
    return part + b"\xFF" * (PACKET_SIZE - len(part))


def info_payload(size: int) -> bytes:
    return size.to_bytes(4, "little") + packet_count(size).to_bytes(4, "little")


def end_payload(packets: int) -> bytes:
    return packets.to_bytes(4, "little") + b"\x00" * 4


@dataclass(frozen=True)
class OtaAck:
    ok: bool
    result: int
    resume: Optional[int]      # 転送失敗時: Byte0-1 = 再開すべきパケット番号
    location: Optional[int]    # 完了失敗時: Byte0-3 = 現在の書き込み位置


def parse_ack(frame: CanFrame, mode: int, motor_id: int,
              host_id: int = OTA_HOST_ID) -> Optional[OtaAck]:
    """OTA の ACK なら解釈して返す。該当しなければ None。"""
    if frame.comm_type != mode or frame.target_id != host_id:
        return None
    if (frame.data2 & 0xFF) != motor_id:
        return None
    result = (frame.data2 >> 8) & 0xFF
    d = frame.data
    return OtaAck(
        ok=(result == ACK_OK),
        result=result,
        resume=int.from_bytes(d[0:2], "little") if len(d) >= 2 else None,
        location=int.from_bytes(d[0:4], "little") if len(d) >= 4 else None,
    )


# --------------------------------------------------------------------------
# 書き込み本体
# --------------------------------------------------------------------------

class OtaError(RuntimeError):
    pass


class OtaAborted(OtaError):
    pass


@dataclass
class OtaProgress:
    state: str = "idle"     # preparing / starting / info / transferring / finishing / done / failed / aborted
    motor_id: Optional[int] = None
    done: int = 0           # ACK 済みパケット数
    total: int = 0
    resends: int = 0        # モータから再送を要求された回数
    timeouts: int = 0       # ACK が来ずに送り直した回数
    message: str = ""
    started_at: float = 0.0
    elapsed: float = 0.0

    def as_dict(self) -> dict:
        return asdict(self)


class FirmwareUpdater:
    """1 台のモータへファームウェアを書き込む。

    transport は SerialTransport 互換 (send_frame / request / mute_types)。
    """

    def __init__(self, transport, motor_id: int, data: bytes, *,
                 uid: bytes,
                 on_progress: Optional[Callable[[OtaProgress], None]] = None,
                 abort: Optional[threading.Event] = None,
                 host_id: int = OTA_HOST_ID,
                 start_timeout: float = 3.0, start_attempts: int = 3,
                 info_timeout: float = 3.0, info_attempts: int = 3,
                 packet_timeout: float = 1.0, packet_attempts: int = 5,
                 end_timeout: float = 3.0, end_attempts: int = 3,
                 max_end_resumes: int = 3, max_stalled_resends: int = 50,
                 retry_pause: float = 0.05, progress_interval: float = 0.1) -> None:
        if not 0 < len(data) <= MAX_FIRMWARE_SIZE:
            raise OtaError(f"ファームウェアのサイズが不正です ({len(data)} バイト)")
        if len(uid) != 8:
            raise OtaError("MCU 固有 ID は 8 バイトである必要があります")
        self.t = transport
        self.motor_id = motor_id
        self.data = bytes(data)
        self.uid = bytes(uid)
        self.host_id = host_id
        self.total = packet_count(len(self.data))
        self.on_progress = on_progress
        self.abort = abort or threading.Event()
        self.cfg = dict(start=(start_timeout, start_attempts), info=(info_timeout, info_attempts),
                        packet=(packet_timeout, packet_attempts), end=(end_timeout, end_attempts))
        self.max_end_resumes = max_end_resumes
        self.max_stalled_resends = max_stalled_resends
        self.retry_pause = retry_pause
        self.progress_interval = progress_interval
        self.p = OtaProgress(motor_id=motor_id, total=self.total)
        self._last_emit = 0.0

    # -- 進捗 -------------------------------------------------------------
    def _emit(self, state: Optional[str] = None, message: Optional[str] = None,
              force: bool = False) -> None:
        if state:
            self.p.state = state
        if message is not None:
            self.p.message = message
        now = time.time()
        self.p.elapsed = now - self.p.started_at if self.p.started_at else 0.0
        if self.on_progress and (force or state or now - self._last_emit >= self.progress_interval):
            self._last_emit = now
            try:
                self.on_progress(self.p)
            except Exception:  # 進捗表示の失敗で書き込みを止めない
                log.exception("進捗コールバックで例外")

    def _check_abort(self) -> None:
        if self.abort.is_set():
            raise OtaAborted("利用者が中止しました")

    # -- 1 往復 -----------------------------------------------------------
    def _exchange(self, mode: int, data2: int, payload: bytes, step: str) -> Optional[OtaAck]:
        timeout, attempts = self.cfg[step]
        ext_id = pack_ext_id(mode, data2, self.motor_id)

        def pred(f: CanFrame) -> bool:
            return parse_ack(f, mode, self.motor_id, self.host_id) is not None

        for attempt in range(attempts):
            self._check_abort()
            frame = self.t.request(ext_id, payload, pred, timeout)
            if frame is not None:
                return parse_ack(frame, mode, self.motor_id, self.host_id)
            self.p.timeouts += 1
            log.debug("OTA %s: ACK なし (%d/%d)", step, attempt + 1, attempts)
            time.sleep(self.retry_pause)
        return None

    # -- 転送 -------------------------------------------------------------
    def _transfer(self, start: int) -> None:
        index = start
        stalled = 0
        muted_before = set(getattr(self.t, "mute_types", set()))
        # 数万パケットをログ・画面へ流すと UI が固まるので転送フレームだけ黙らせる
        self.t.mute_types = muted_before | {CommType.OTA_ING}
        try:
            while index < self.total:
                ack = self._exchange(CommType.OTA_ING, index, chunk(self.data, index), "packet")
                if ack is None:
                    raise OtaError(f"パケット {index}/{self.total} の応答がありません。"
                                   "モータの電源を入れ直してから再度書き込んでください")
                if ack.ok:
                    index += 1
                    stalled = 0
                else:
                    resume = ack.resume
                    if resume is None or not 0 <= resume <= self.total:
                        raise OtaError(f"モータが不正な再開位置を返しました (結果 0x{ack.result:02X}, "
                                       f"位置 {resume})")
                    self.p.resends += 1
                    stalled += 1
                    if stalled > self.max_stalled_resends:
                        raise OtaError(f"再送要求が {stalled} 回続きました。通信状態を確認してください")
                    index = resume
                self.p.done = index
                self._emit()
        finally:
            self.t.mute_types = muted_before

    # -- 全体 -------------------------------------------------------------
    def run(self) -> OtaProgress:
        self.p.started_at = time.time()
        try:
            self._emit("starting", "OTA モードへの切り替えを要求しています")
            ack = self._exchange(CommType.OTA_START, self.host_id, self.uid, "start")
            if ack is None:
                raise OtaError("OTA 開始の応答がありません (モータが OTA に対応していない、"
                               "または CAN が 1Mbps でない可能性があります)")
            if not ack.ok:
                raise OtaError(f"モータが OTA 開始を拒否しました (結果 0x{ack.result:02X})。"
                               "MCU 固有 ID が一致していない可能性があります")

            self._emit("info", f"ファイル情報を送信しています ({len(self.data):,} バイト / "
                               f"{self.total:,} パケット)")
            ack = self._exchange(CommType.OTA_INFO, self.host_id, info_payload(len(self.data)), "info")
            if ack is None or not ack.ok:
                code = "応答なし" if ack is None else f"結果 0x{ack.result:02X}"
                raise OtaError(f"ファイル情報が受け付けられませんでした ({code})")

            self._emit("transferring", "書き込み中")
            self._transfer(0)

            for resumes in range(self.max_end_resumes + 1):
                self._emit("finishing", "書き込み完了を通知しています")
                ack = self._exchange(CommType.OTA_END, 0, end_payload(self.total), "end")
                if ack is None:
                    raise OtaError("完了通知の応答がありません")
                if ack.ok:
                    self.p.done = self.total
                    self._emit("done", "書き込みが完了しました", force=True)
                    return self.p
                # 欠落があるとモータは現在の書き込み位置を返す → そこから送り直す
                loc = ack.location
                if loc is None or not 0 <= loc < self.total or resumes == self.max_end_resumes:
                    raise OtaError(f"モータが完了を受け付けませんでした (結果 0x{ack.result:02X}, "
                                   f"位置 {loc})")
                self.p.resends += 1
                self._emit("transferring", f"欠落を検出したため {loc} パケット目から送り直します")
                self._transfer(loc)
            raise OtaError("完了処理に失敗しました")   # 到達しない
        except OtaAborted as exc:
            self._emit("aborted", f"{exc}。モータの電源を入れ直してから再度書き込んでください "
                                  "(マニュアル: 失敗しても内部のプログラムは失われない)", force=True)
            raise
        except OtaError as exc:
            self._emit("failed", str(exc), force=True)
            raise

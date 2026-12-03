"""FastAPI アプリケーション。REST + WebSocket で Web UI に機能を公開する。"""

from __future__ import annotations

import asyncio
import logging
import threading
import time
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Any, Dict, List, Optional

from fastapi import FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

from . import params as P
from .firmware import MAX_FIRMWARE_SIZE, OtaAborted, OtaError, check_firmware, compare_versions
from .firmware_catalog import FIRMWARE_CATALOG
from .models import PROFILES, get_profile, identify
from .motor import BAUD_CODES, PROTOCOL_CODES, MotorClient, MotorError
from .protocol import (
    DEFAULT_HOST_ID,
    CanFrame,
    CommType,
    decode_fault_frame,
    decode_feedback,
    is_version_frame,
    looks_like_frame,
)
from .transport import (
    DEFAULT_BAUDRATE,
    SUPPORTED_BAUDRATES,
    SerialTransport,
    TransportError,
    list_serial_ports,
)

log = logging.getLogger(__name__)

WEB_DIR = Path(__file__).resolve().parent.parent / "web"

#: CAN ログのリングバッファ長
LOG_LIMIT = 500


class AppState:
    def __init__(self) -> None:
        self.transport = SerialTransport()
        self.client = MotorClient(self.transport)
        self.loop: Optional[asyncio.AbstractEventLoop] = None
        self.websockets: List[WebSocket] = []
        self.log: List[dict] = []
        self.telemetry: Dict[int, dict] = {}
        self.armed = False          # 動作許可 (ソフトウェアインターロック)
        # ファームウェア書き込みの状態。書き込み中は他の操作をすべて拒否する。
        self.ota: dict = {"active": False, "state": "idle"}
        self.ota_abort = threading.Event()
        self.transport.subscribe(self._on_event)

    # -- transport スレッドから呼ばれる ------------------------------------
    def _on_event(self, kind: str, payload: Any) -> None:
        ts = time.time()
        entry: dict
        if kind in ("tx", "rx") and isinstance(payload, CanFrame):
            entry = {
                "t": ts, "dir": kind,
                "id": f"{payload.ext_id:08X}",
                "type": payload.comm_type,
                "type_name": _comm_name(payload.comm_type),
                "data": payload.hex(),
                "motor_id": payload.motor_id if kind == "rx" else payload.target_id,
            }
            if kind == "rx":
                self._decode_rx(payload, ts)
        elif kind == "tx_raw":
            entry = {"t": ts, "dir": "tx", "id": "-", "type": None,
                     "type_name": "RAW", "data": str(payload)}
        elif kind == "junk":
            # フレーム化できなかった受信バイト。生の 16 進で残す。
            raw = bytes(payload)
            # 長さ・DLC・末尾 CRLF が揃っているのにヘッダだけ違う = ビット化け。
            # ボーレートやリンク品質の問題を切り分けるための表示。
            label = ("ヘッダ化け (要ボーレート確認)" if looks_like_frame(raw)
                     else f"未解析 {len(raw)}B")
            entry = {"t": ts, "dir": "junk", "id": "-", "type": None,
                     "type_name": label, "data": raw.hex(" ").upper()}
        else:
            entry = {"t": ts, "dir": kind, "id": "-", "type": None,
                     "type_name": kind.upper(), "data": str(payload)}

        self.log.append(entry)
        if len(self.log) > LOG_LIMIT:
            del self.log[: len(self.log) - LOG_LIMIT]
        self._broadcast({"event": "can", "frame": entry})

    def _decode_rx(self, frame: CanFrame, ts: float) -> None:
        """フィードバック/故障フレームを解釈してテレメトリを更新する。"""
        try:
            if is_version_frame(frame):
                return    # 版数応答もタイプ 2 で来る。フィードバックとして復号しない
            if frame.comm_type in (CommType.FEEDBACK, CommType.ACTIVE_REPORT) \
                    and len(frame.data) >= 8:
                pr = self.client.profile(frame.motor_id)
                fb = decode_feedback(frame, pr.p_min, pr.p_max, pr.v_min, pr.v_max,
                                     pr.t_min, pr.t_max)
                data = fb.as_dict()
                data["t"] = ts
                self.telemetry[fb.motor_id] = data
                self._broadcast({"event": "telemetry", "data": data})
            elif frame.comm_type == CommType.FAULT_FEEDBACK:
                self._broadcast({"event": "fault", "data": decode_fault_frame(frame)})
        except Exception:
            log.exception("受信フレームの解釈に失敗")

    def _broadcast(self, message: dict) -> None:
        loop = self.loop
        if loop is None or loop.is_closed():
            return
        loop.call_soon_threadsafe(self._queue_broadcast, message)

    def _queue_broadcast(self, message: dict) -> None:
        for ws in list(self.websockets):
            asyncio.create_task(self._safe_send(ws, message))

    async def _safe_send(self, ws: WebSocket, message: dict) -> None:
        try:
            await ws.send_json(message)
        except Exception:
            if ws in self.websockets:
                self.websockets.remove(ws)


_COMM_NAMES = {
    0x00: "デバイスID", 0x01: "運動制御", 0x02: "フィードバック", 0x03: "運転許可",
    0x04: "停止/版数", 0x06: "原点設定", 0x07: "CAN_ID変更",
    0x0B: "OTA開始", 0x0C: "OTA情報", 0x0D: "OTA転送", 0x0E: "OTA完了",
    0x11: "パラメータ読出", 0x12: "パラメータ書込", 0x13: "文字列パラメータ",
    0x15: "故障通知", 0x16: "保存", 0x17: "ボーレート変更",
    0x18: "能動送信", 0x19: "プロトコル変更",
}


def _comm_name(t: Optional[int]) -> str:
    if t is None:
        return "-"
    return _COMM_NAMES.get(t, f"0x{t:02X}")


state = AppState()


@asynccontextmanager
async def lifespan(app: FastAPI):
    state.loop = asyncio.get_running_loop()
    yield
    state.transport.close()


app = FastAPI(title="RobStride QDD Configurator", lifespan=lifespan)


# --------------------------------------------------------------------------
# リクエストモデル
# --------------------------------------------------------------------------

class ConnectReq(BaseModel):
    port: str
    baudrate: int = DEFAULT_BAUDRATE
    host_id: int = Field(DEFAULT_HOST_ID, ge=0, le=0xFF)


class ScanReq(BaseModel):
    start: int = Field(0, ge=0, le=255)
    end: int = Field(127, ge=0, le=255)
    gap: float = Field(0.008, gt=0, le=0.1)
    settle: float = Field(0.6, gt=0, le=3.0)


class ModelReq(BaseModel):
    model: str


class ParamWriteReq(BaseModel):
    name: Optional[str] = None
    index: Optional[int] = None
    value: float
    type: Optional[str] = None


class ParamReadReq(BaseModel):
    indices: Optional[List[int]] = None


class StopReq(BaseModel):
    clear_fault: bool = False


class CanIdReq(BaseModel):
    new_id: int = Field(..., ge=0, le=127)


class ControlReq(BaseModel):
    torque: float = 0.0
    position: float = 0.0
    velocity: float = 0.0
    kp: float = 0.0
    kd: float = 0.0


class ReportReq(BaseModel):
    enable: bool


class BaudReq(BaseModel):
    baudrate: int


class ProtocolReq(BaseModel):
    protocol: str


class ArmReq(BaseModel):
    armed: bool


class RawReq(BaseModel):
    ext_id: int
    data: str = ""     # 空白区切り hex


class IndexScanReq(BaseModel):
    start: int = Field(0x2000, ge=0, le=0xFFFF)
    end: int = Field(0x202F, ge=0, le=0xFFFF)
    timeout: float = Field(0.12, gt=0, le=1.0)


# --------------------------------------------------------------------------
# 補助
# --------------------------------------------------------------------------

def _require_connection() -> None:
    if not state.transport.connected:
        raise HTTPException(409, "USB-CAN アダプタに接続されていません")
    if state.ota.get("active"):
        raise HTTPException(409, "ファームウェア書き込み中です。完了するまで他の操作はできません")


def _require_armed() -> None:
    if not state.armed:
        raise HTTPException(423, "動作許可 (ARM) が無効です。UI の動作許可を ON にしてください")


async def _call(fn, *args, **kwargs):
    try:
        return await asyncio.to_thread(fn, *args, **kwargs)
    except (MotorError, TransportError) as exc:
        raise HTTPException(502, str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(400, str(exc)) from exc


# --------------------------------------------------------------------------
# 接続
# --------------------------------------------------------------------------

@app.get("/api/ports")
def api_ports():
    return {"ports": list_serial_ports(), "baudrates": SUPPORTED_BAUDRATES,
            "default_baudrate": DEFAULT_BAUDRATE}


@app.get("/api/status")
def api_status():
    t = state.transport
    return {
        "connected": t.connected,
        "port": t.port,
        "baudrate": t.baudrate,
        "host_id": state.client.host_id,
        "tx_count": t.tx_count,
        "rx_count": t.rx_count,
        "junk_count": t.junk_count,
        "last_error": t.last_error,
        "armed": state.armed,
        "motor_models": state.client.motor_models,
        "telemetry": state.telemetry,
        "ota": state.ota,
    }


@app.post("/api/connect")
def api_connect(req: ConnectReq):
    try:
        state.transport.open(req.port, req.baudrate)
    except TransportError as exc:
        raise HTTPException(502, str(exc)) from exc
    state.client.host_id = req.host_id
    return api_status()


@app.post("/api/disconnect")
def api_disconnect():
    if state.ota.get("active"):
        raise HTTPException(409, "ファームウェア書き込み中は切断できません。先に中止してください")
    state.armed = False
    state.transport.close()
    return api_status()


@app.post("/api/adapter/at-mode")
def api_at_mode():
    """アダプタへ ``AT+AT`` を送り透過 (AT) モードへ入れる。

    純正モジュールは既定で AT モードのため通常は不要。無応答時の切り分け用。
    """
    _require_connection()
    state.transport.send_raw(b"AT+AT\r\n")
    return {"ok": True}


@app.post("/api/arm")
def api_arm(req: ArmReq):
    _require_connection()
    if not req.armed:
        # 解除時は保険として既知モータへ停止フレームを送る
        for motor_id in list(state.telemetry) or list(state.client.motor_models):
            try:
                state.client.stop_nowait(motor_id)
            except TransportError:
                pass
    state.armed = req.armed
    return {"armed": state.armed}


@app.post("/api/estop")
def api_estop():
    """非常停止。既知の全モータへ応答待ちなしで停止フレームを送る。

    ファームウェア書き込み中なら書き込みも中止する (書き込み中の機体には送らない)。
    """
    if not state.transport.connected:
        raise HTTPException(409, "USB-CAN アダプタに接続されていません")
    state.armed = False
    flashing = state.ota.get("motor_id") if state.ota.get("active") else None
    if flashing is not None:
        state.ota_abort.set()
    ids = set(state.telemetry) | set(state.client.motor_models)
    stopped = []
    for motor_id in sorted(ids) or [0]:
        if motor_id == flashing:
            continue
        try:
            state.client.stop_nowait(motor_id)
            stopped.append(motor_id)
        except TransportError:
            pass
    return {"ok": True, "stopped": stopped, "ota_aborted": flashing is not None}


# --------------------------------------------------------------------------
# 探索・機種
# --------------------------------------------------------------------------

@app.get("/api/models")
def api_models():
    return {"models": [p.as_dict() for p in PROFILES.values()]}


@app.post("/api/scan")
async def api_scan(req: ScanReq):
    _require_connection()
    if req.end < req.start:
        raise HTTPException(400, "end は start 以上にしてください")
    found = await _call(state.client.scan, req.start, req.end, req.gap, req.settle)
    return {"motors": found}


@app.post("/api/motor/{motor_id}/model")
def api_set_model(motor_id: int, req: ModelReq):
    if req.model.upper() not in PROFILES:
        raise HTTPException(400, f"未知の機種です: {req.model}")
    state.client.set_model(motor_id, req.model.upper())
    return {"motor_id": motor_id, "model": req.model.upper()}


@app.get("/api/motor/{motor_id}/schema")
def api_schema(motor_id: int):
    profile = state.client.profile(motor_id)
    return {
        "profile": profile.as_dict(),
        "groups": [{"key": k, "label": v} for k, v in P.GROUP_LABELS.items()],
        "params": P.schema_for(profile),
        "run_modes": P.RUN_MODE_CHOICES,
        "can_baudrates": sorted(BAUD_CODES),
        "protocols": sorted(PROTOCOL_CODES),
    }


@app.post("/api/motor/{motor_id}/identify")
async def api_identify(motor_id: int):
    """制限値を読んで機種を推定する。複数台で機種が混在する場合に使う。"""
    _require_connection()
    measured = {}
    for name, index in (("limit_torque", 0x700B), ("limit_spd", 0x7017), ("limit_cur", 0x7018)):
        try:
            measured[name] = await _call(state.client.read_param, motor_id, index)
        except HTTPException:
            measured[name] = None
    # 版数は動いているファームウェアの機種系統を示すので最優先の手がかりになる。
    # ただし停止フレームを流用するため、動作許可中は読まない。
    version = None
    if not state.armed:
        try:
            v = await _call(state.client.read_version, motor_id)
            version = v["version"] if v else None
        except HTTPException:
            version = None          # 版数が読めなくても制限値だけで推定を続ける
    result = identify(**measured, firmware_version=version)
    result["motor_id"] = motor_id
    return result


@app.get("/api/motor/{motor_id}/info")
async def api_info(motor_id: int):
    _require_connection()
    info = await _call(state.client.get_device_id, motor_id)
    version = None
    if not state.armed:      # 版数読出は停止フレームを流用するため、動作許可中は行わない
        version = await _call(state.client.read_version, motor_id)
    return {
        "motor_id": motor_id,
        "device": info.__dict__ if info else None,
        "version": version,
        "model": state.client.motor_models.get(motor_id),
    }


# --------------------------------------------------------------------------
# パラメータ
# --------------------------------------------------------------------------

@app.post("/api/motor/{motor_id}/params/read")
async def api_read_params(motor_id: int, req: ParamReadReq):
    _require_connection()
    values = await _call(state.client.read_all, motor_id, req.indices)
    return {"motor_id": motor_id, "values": values}


@app.post("/api/motor/{motor_id}/param")
async def api_write_param(motor_id: int, req: ParamWriteReq):
    _require_connection()
    if req.name:
        pdef = P.PARAMS_BY_NAME.get(req.name)
        if pdef is None:
            raise HTTPException(400, f"未知のパラメータです: {req.name}")
        index, ptype = pdef.index, pdef.type
    elif req.index is not None:
        index = req.index
        pdef = P.PARAMS_BY_INDEX.get(index)
        ptype = req.type or (pdef.type if pdef else P.TYPE_F32)
    else:
        raise HTTPException(400, "name か index のどちらかを指定してください")

    # 指令値の書き込みは動作を伴うため ARM を必須にする
    if pdef is not None and pdef.group == "command":
        _require_armed()

    fb = await _call(state.client.write_param, motor_id, index, req.value, ptype)
    readback = await _call(state.client.read_param, motor_id, index, ptype)
    return {"motor_id": motor_id, "index": index, "written": req.value,
            "readback": readback, "feedback": fb.as_dict() if fb else None}


@app.post("/api/motor/{motor_id}/params/scan")
async def api_index_scan(motor_id: int, req: IndexScanReq):
    """未文書のインデックスを読み出しのみで総当たり調査する。"""
    _require_connection()
    if req.end < req.start:
        raise HTTPException(400, "end は start 以上にしてください")
    if req.end - req.start > 512:
        raise HTTPException(400, "一度に調べられる範囲は 512 個までです")
    found = await _call(state.client.scan_indices, motor_id, req.start, req.end, req.timeout)
    return {"motor_id": motor_id, "found": found}


@app.post("/api/motor/{motor_id}/save")
async def api_save(motor_id: int):
    _require_connection()
    fb = await _call(state.client.save, motor_id)
    return {"ok": True, "feedback": fb.as_dict() if fb else None}


# --------------------------------------------------------------------------
# モータ操作
# --------------------------------------------------------------------------

@app.post("/api/motor/{motor_id}/enable")
async def api_enable(motor_id: int):
    _require_connection()
    _require_armed()
    fb = await _call(state.client.enable, motor_id)
    return {"feedback": fb.as_dict()}


@app.post("/api/motor/{motor_id}/stop")
async def api_stop(motor_id: int, req: StopReq):
    _require_connection()
    fb = await _call(state.client.stop, motor_id, req.clear_fault)
    return {"feedback": fb.as_dict()}


@app.post("/api/motor/{motor_id}/zero")
async def api_zero(motor_id: int):
    _require_connection()
    fb = await _call(state.client.set_zero, motor_id)
    return {"feedback": fb.as_dict()}


@app.post("/api/motor/{motor_id}/can-id")
async def api_can_id(motor_id: int, req: CanIdReq):
    _require_connection()
    info = await _call(state.client.set_can_id, motor_id, req.new_id)
    return {"device": info.__dict__}


@app.post("/api/motor/{motor_id}/control")
async def api_control(motor_id: int, req: ControlReq):
    _require_connection()
    _require_armed()
    fb = await _call(state.client.motion_control, motor_id, req.torque, req.position,
                     req.velocity, req.kp, req.kd)
    return {"feedback": fb.as_dict() if fb else None}


@app.post("/api/motor/{motor_id}/report")
async def api_report(motor_id: int, req: ReportReq):
    _require_connection()
    await _call(state.client.set_active_report, motor_id, req.enable)
    return {"ok": True, "enabled": req.enable}


@app.post("/api/motor/{motor_id}/can-baudrate")
async def api_can_baud(motor_id: int, req: BaudReq):
    _require_connection()
    await _call(state.client.set_can_baudrate, motor_id, req.baudrate)
    return {"ok": True, "note": "モータの再電源投入後に反映されます"}


@app.post("/api/motor/{motor_id}/protocol")
async def api_protocol(motor_id: int, req: ProtocolReq):
    _require_connection()
    await _call(state.client.set_protocol, motor_id, req.protocol)
    return {"ok": True, "note": "モータの再電源投入後に反映されます"}


# --------------------------------------------------------------------------
# ファームウェア (版数読出・OTA 書き込み)
# --------------------------------------------------------------------------

@app.get("/api/motor/{motor_id}/version")
async def api_version(motor_id: int):
    """ファームウェア版数を読む。停止フレームを流用するため動作許可中は拒否する。"""
    _require_connection()
    if state.armed:
        raise HTTPException(423, "版数の読み出しは停止フレームを使うため、動作許可を OFF にしてから行ってください")
    v = await _call(state.client.read_version, motor_id)
    if v is None:
        raise HTTPException(502, f"CAN_ID {motor_id} から版数の応答がありません")
    return v


async def _firmware_check(motor_id: int, request: Request, filename: str):
    data = await request.body()
    if len(data) > MAX_FIRMWARE_SIZE * 2:
        raise HTTPException(413, "ファイルが大きすぎます")
    current = None
    if not state.armed:
        v = await _call(state.client.read_version, motor_id)
        current = v["version"] if v else None
    chk = check_firmware(filename, data, state.client.motor_models.get(motor_id), current)
    return data, chk


@app.post("/api/motor/{motor_id}/firmware/check")
async def api_firmware_check(motor_id: int, request: Request, filename: str):
    """書き込まずにファイルを検査する (UI で確認ダイアログを出す前に使う)。"""
    _require_connection()
    _, chk = await _firmware_check(motor_id, request, filename)
    return chk.as_dict()


def _ota_worker(motor_id: int, data: bytes, chk: dict) -> None:
    def publish():
        state._broadcast({"event": "ota", "data": dict(state.ota)})

    def on_progress(p):
        state.ota.update(p.as_dict())
        state.ota["active"] = True
        publish()

    try:
        state.client.update_firmware(motor_id, data, on_progress=on_progress, abort=state.ota_abort)
        # 書き込み後はモータが再起動する。少し待ってから版数を読み直して確かめる。
        state.ota.update(state="verifying", message="再起動後の版数を確認しています")
        publish()
        time.sleep(3.0)
        new_version = None
        deadline = time.time() + 20
        while time.time() < deadline and new_version is None:
            v = state.client.read_version(motor_id, timeout=0.3)
            new_version = v["version"] if v else None
            if new_version is None:
                time.sleep(1.0)
        expected = chk.get("file_version")
        if new_version is None:
            msg = "書き込みは完了しましたが、再起動後の応答を確認できませんでした。モータの電源を入れ直してください"
            verified = False
        elif expected and compare_versions(new_version, expected) != 0:
            msg = f"書き込みは完了しましたが、版数が {new_version} でファイル名 ({expected}) と一致しません"
            verified = False
        else:
            msg = f"書き込みが完了し、版数 {new_version} で起動したことを確認しました"
            verified = True
        state.ota.update(state="done", message=msg, new_version=new_version, verified=verified)
    except OtaAborted:
        pass    # 状態とメッセージは FirmwareUpdater が設定済み
    except OtaError as exc:
        state.ota.update(state="failed", message=str(exc))
    except Exception as exc:     # 想定外の例外でも状態を残す
        log.exception("ファームウェア書き込みで例外")
        state.ota.update(state="failed", message=f"想定外のエラー: {exc}")
    finally:
        state.ota["active"] = False
        publish()


@app.post("/api/motor/{motor_id}/firmware", status_code=202)
async def api_firmware_start(motor_id: int, request: Request, filename: str):
    """ファームウェアを書き込む。本文は .bin の生バイト列、ファイル名はクエリで渡す。

    書き込みはバックグラウンドで進み、進捗は WebSocket の ota イベントと
    GET /api/firmware で取得できる。
    """
    _require_connection()
    # await を挟む前に「書き込み中」を立てる。そうしないと同時に来た 2 つの要求が
    # 両方ともガードを通り抜け、同じバスへ 2 本の書き込みが走りうる。
    state.ota = {"active": True, "state": "checking", "motor_id": motor_id,
                 "message": "ファイルを検査しています"}
    try:
        data, chk = await _firmware_check(motor_id, request, filename)
    except BaseException:
        state.ota = {"active": False, "state": "idle"}
        raise
    if not chk.ok:
        state.ota = {"active": False, "state": "idle"}
        raise HTTPException(400, {"message": "このファイルは書き込めません", "check": chk.as_dict()})

    state.armed = False
    state.ota_abort.clear()
    state.ota = {
        "active": True, "state": "preparing", "motor_id": motor_id,
        "filename": chk.filename, "file_version": chk.file_version,
        "old_version": chk.current_version, "done": 0, "total": chk.packets,
        "resends": 0, "timeouts": 0, "message": "モータを停止しています", "elapsed": 0.0,
    }
    state._broadcast({"event": "ota", "data": dict(state.ota)})
    threading.Thread(target=_ota_worker, args=(motor_id, data, chk.as_dict()),
                     name="ota", daemon=True).start()
    return {"started": True, "check": chk.as_dict()}


@app.get("/api/firmware/catalog")
def api_firmware_catalog():
    """RobStride 公式の最新ファームウェア一覧 (確認日・入手先・SHA-256)。"""
    return FIRMWARE_CATALOG


@app.get("/api/firmware")
def api_firmware_status():
    return state.ota


@app.post("/api/firmware/abort")
def api_firmware_abort():
    if not state.ota.get("active"):
        raise HTTPException(409, "書き込み中ではありません")
    state.ota_abort.set()
    return {"ok": True}


# --------------------------------------------------------------------------
# 生フレーム / ログ
# --------------------------------------------------------------------------

@app.post("/api/raw")
def api_raw(req: RawReq):
    _require_connection()
    try:
        data = bytes.fromhex(req.data.replace(",", " ").replace("0x", "").strip())
    except ValueError as exc:
        raise HTTPException(400, f"データは 16 進数で指定してください: {exc}") from exc
    if len(data) > 8:
        raise HTTPException(400, "データは最大 8 バイトです")
    try:
        state.transport.send_frame(req.ext_id, data)
    except TransportError as exc:
        raise HTTPException(502, str(exc)) from exc
    return {"ok": True}


@app.get("/api/log")
def api_log(limit: int = 200):
    return {"log": state.log[-limit:]}


@app.delete("/api/log")
def api_clear_log():
    state.log.clear()
    return {"ok": True}


@app.websocket("/ws")
async def ws_endpoint(ws: WebSocket):
    await ws.accept()
    state.websockets.append(ws)
    try:
        await ws.send_json({"event": "hello", "status": api_status()})
        while True:
            await ws.receive_text()   # クライアントからの ping を消費
    except WebSocketDisconnect:
        pass
    finally:
        if ws in state.websockets:
            state.websockets.remove(ws)


# --------------------------------------------------------------------------
# 静的ファイル
# --------------------------------------------------------------------------

@app.get("/")
def index():
    return FileResponse(WEB_DIR / "index.html")


app.mount("/static", StaticFiles(directory=WEB_DIR), name="static")

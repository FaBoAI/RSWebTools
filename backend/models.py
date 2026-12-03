"""機種別プロファイル。

P/V/T/KP/KD のレンジは各機種の公式ユーザーマニュアル
「Control mode instructions / Program sample」章に記載された
``#define P_MIN`` … の値をそのまま採用している (2025-11-12 版マニュアル)。
運動制御モードの 16bit スケーリングとフィードバックの復号に使うため、
ここが機種と一致していないと角度・速度・トルクの値がすべてずれる。

``i_max`` (相電流指令の上限) は RS00 のパラメータ表でしか原典を確認できて
いないため、他機種は None (不明) にしてある。None の場合 UI は電流値の
入力レンジを制限せず、モータから読み出した limit_cur を目安として表示する。

【公式 Python SDK との相違について】
RobStride/Python_Sample の ``robstride_dynamics/table.py`` は速度・トルクの
レンジについて一部異なる値を持つ。KP/KD はマニュアルと完全一致、RS01/RS02/RS04
の速度・トルクも一致するが、以下だけが食い違う。

    機種    マニュアル(本実装)      公式 SDK
    RS00    V=33  T=14            V=50  T=17
    RS03    V=20  T=60            V=50  T=60
    RS05    V=50  T=5.5           V=33  T=17
    RS06    V=50  T=36            V=20  T=60

RS00↔RS05 と RS03↔RS06 で速度値が入れ替わった形になっており、SDK 側の
転記ミスの可能性が高い (RS05 の T=17 は RS01/RS02 と同値で、小型機の仕様
としては不自然)。本実装は各機種の自機マニュアルに書かれた ``#define`` を
採用している。実機の挙動が合わない場合はここの数値を差し替えること。
"""

from __future__ import annotations

from dataclasses import dataclass, asdict
from typing import Dict, Optional


@dataclass(frozen=True)
class MotorProfile:
    key: str
    label: str
    p_min: float
    p_max: float
    v_min: float
    v_max: float
    t_min: float
    t_max: float
    kp_max: float
    kd_max: float
    i_max: Optional[float] = None
    note: str = ""

    def as_dict(self) -> dict:
        return asdict(self)


def _profile(key: str, label: str, v: float, t: float, kp: float, kd: float,
             i_max: Optional[float] = None, note: str = "") -> MotorProfile:
    # P レンジは全機種共通で ±12.57 rad (=±4π)。
    return MotorProfile(
        key=key, label=label,
        p_min=-12.57, p_max=12.57,
        v_min=-v, v_max=v,
        t_min=-t, t_max=t,
        kp_max=kp, kd_max=kd,
        i_max=i_max, note=note,
    )


PROFILES: Dict[str, MotorProfile] = {
    p.key: p
    for p in (
        _profile("RS00", "RobStride 00", v=33.0, t=14.0, kp=500.0, kd=5.0, i_max=16.0,
                 note="電流レンジ ±16A / トルク上限 14Nm はマニュアルのパラメータ表に記載あり"),
        _profile("RS01", "RobStride 01", v=44.0, t=17.0, kp=500.0, kd=5.0),
        _profile("RS02", "RobStride 02", v=44.0, t=17.0, kp=500.0, kd=5.0),
        _profile("RS03", "RobStride 03", v=20.0, t=60.0, kp=5000.0, kd=100.0),
        _profile("RS04", "RobStride 04", v=15.0, t=120.0, kp=5000.0, kd=100.0),
        _profile("RS05", "RobStride 05", v=50.0, t=5.5, kp=500.0, kd=5.0),
        _profile("RS06", "RobStride 06", v=50.0, t=36.0, kp=5000.0, kd=100.0),
    )
}

DEFAULT_PROFILE = "RS02"


def get_profile(key: Optional[str]) -> MotorProfile:
    return PROFILES.get((key or "").upper(), PROFILES[DEFAULT_PROFILE])


# --------------------------------------------------------------------------
# 実機から読んだ制限値による機種推定
# --------------------------------------------------------------------------

@dataclass(frozen=True)
class ModelGuess:
    key: str
    label: str
    exact: bool        # limit_torque が T_MAX と完全一致
    reason: str

    def as_dict(self) -> dict:
        return asdict(self)


def identify(limit_torque: Optional[float] = None,
             limit_spd: Optional[float] = None,
             limit_cur: Optional[float] = None,
             firmware_version: Optional[str] = None,
             tol: float = 1e-3) -> Dict[str, object]:
    """モータから読んだ制限値から機種を推定する。

    ``limit_torque`` は機種の T_MAX を超えて設定できないため、
    **T_MAX より大きい制限値を持つ機種は確実に除外できる**。
    さらに出荷時の limit_torque は T_MAX と一致していることが多く
    (実機の RS00 は 14.0 = T_MAX、RS06 は 36.0 = T_MAX)、
    完全一致した機種を第一候補とする。

    ただし利用者が limit_torque を下げている場合は一致しないため、
    これはあくまで**推定**であり確定ではない。UI では候補として提示し、
    最終的な選択は利用者に委ねること。
    """
    candidates = []
    for pr in PROFILES.values():
        if limit_torque is not None and limit_torque > pr.t_max + tol:
            continue          # T_MAX を超える制限値は設定できない -> 除外
        if limit_spd is not None and limit_spd > pr.v_max + tol:
            continue
        if limit_cur is not None and pr.i_max is not None and limit_cur > pr.i_max + tol:
            continue

        exact = limit_torque is not None and abs(limit_torque - pr.t_max) <= tol
        reasons = []
        if exact:
            reasons.append(f"limit_torque {limit_torque} が T_MAX と一致")
        if limit_spd is not None and abs(limit_spd - pr.v_max) <= tol:
            reasons.append(f"limit_spd {limit_spd} が V_MAX と一致")
        if limit_cur is not None and pr.i_max is not None and abs(limit_cur - pr.i_max) <= tol:
            reasons.append(f"limit_cur {limit_cur} が i_max と一致")
        candidates.append(ModelGuess(
            key=pr.key, label=pr.label, exact=exact,
            reason=" / ".join(reasons) or "制限値と矛盾しない",
        ))

    # 完全一致を優先し、その中では T_MAX が小さい (=より限定的な) 機種を先に
    candidates.sort(key=lambda g: (not g.exact, PROFILES[g.key].t_max))
    best = candidates[0] if candidates else None
    confident = bool(best and best.exact and sum(1 for c in candidates if c.exact) == 1)

    # モータが報告するファームウェア版数 (0.NN.x.y の NN が機種番号) を最優先にする。
    # 制限値は利用者が下げられるが、版数は動いているファームウェアそのものを示し、
    # フィードバックの換算レンジもそのファームウェアが決めるため。
    from .firmware import firmware_family     # firmware -> models の循環を避けて遅延 import
    family = firmware_family(firmware_version)
    if family in PROFILES:
        consistent = any(c.key == family for c in candidates)
        pr = PROFILES[family]
        family_exact = bool(limit_torque is not None and abs(limit_torque - pr.t_max) <= tol)
        # limit_torque が版数の機種ではなく別の機種の T_MAX とだけ一致するなら、証拠が食い違う。
        # 換算は動いているファームウェアに従う (版数の機種を選ぶ) が、確定とは言わない。
        others = [c.key for c in candidates if c.exact and c.key != family]
        reason = f"ファームウェア {firmware_version} は {family} 系"
        if not consistent:
            reason += " (ただし読み出した制限値とは矛盾します)"
        elif others and not family_exact:
            reason += (f" (ただし limit_torque {limit_torque} は {'/'.join(others)} の T_MAX と"
                       "一致します。機体の表示も確認してください)")
        best = ModelGuess(key=family, label=pr.label, exact=family_exact, reason=reason)
        candidates = [best] + [c for c in candidates if c.key != family]
        confident = consistent and not (others and not family_exact)
    elif family is not None:
        confident = False
        reason = f"ファームウェア {firmware_version} は未対応機種 ({family} 系) のものです"
        if best:
            best = ModelGuess(best.key, best.label, best.exact, f"{reason}。制限値からの推定: {best.reason}")

    return {
        "candidates": [c.as_dict() for c in candidates],
        "best": best.as_dict() if best else None,
        "confident": confident,
        "measured": {"limit_torque": limit_torque, "limit_spd": limit_spd,
                     "limit_cur": limit_cur},
        "firmware_version": firmware_version,
        "firmware_family": family,
    }

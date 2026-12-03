#!/usr/bin/env python3
"""RobStride 公式の最新ファームウェア一覧 (backend/firmware_catalog.py) を生成する。

GitHub の Releases API から .bin の名前・サイズ・SHA-256 を取得して書き出す。
SHA-256 は GitHub がアップロード時に計算して公開している digest をそのまま使うので、
バイナリ自体はダウンロードしない。

  python tools/update_firmware_catalog.py                 # 最新リリース
  python tools/update_firmware_catalog.py --tag V26.05.19 # リリースを指定

生成後は python tools/gen_js_tables.py で Web 版 (webserial/tables.js) にも反映すること。
"""
import argparse
import datetime
import json
import pprint
import ssl
import sys
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from backend.firmware import firmware_family, parse_firmware_filename  # noqa: E402

REPO = "RobStride/Product_Information"
OUT = ROOT / "backend" / "firmware_catalog.py"


def _ssl_context() -> ssl.SSLContext:
    # python.org 版の macOS 用 Python は OS の証明書ストアを使わないため、
    # certifi があればその CA で検証する (証明書の検証自体は決して無効にしない)。
    try:
        import certifi
        return ssl.create_default_context(cafile=certifi.where())
    except ImportError:
        return ssl.create_default_context()


def fetch(url: str) -> dict:
    req = urllib.request.Request(url, headers={
        "Accept": "application/vnd.github+json",
        "User-Agent": "RSWebTools-firmware-catalog",
    })
    with urllib.request.urlopen(req, timeout=30, context=_ssl_context()) as r:
        return json.load(r)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", help="リリースのタグ (省略時は最新)")
    ap.add_argument("--checked-at", default=datetime.date.today().isoformat(),
                    help="確認日 (UI と README に「この日時点の最新」として表示する)")
    args = ap.parse_args()

    api = f"https://api.github.com/repos/{REPO}/releases"
    rel = fetch(f"{api}/tags/{args.tag}" if args.tag else f"{api}/latest")
    tag = rel["tag_name"]

    files = []
    changelog = None
    for a in rel["assets"]:
        name = a["name"]
        if name.lower().endswith(".pdf"):
            changelog = a["browser_download_url"]
            continue
        if not name.lower().endswith(".bin"):
            continue
        info = parse_firmware_filename(name)
        digest = a.get("digest") or ""
        if not digest.startswith("sha256:"):
            raise SystemExit(f"{name}: SHA-256 の digest が公開されていません")
        if info["model"] and info["model"].startswith("RS"):
            fam = firmware_family(info["version"])
            if fam != info["model"]:
                raise SystemExit(f"{name}: 版数 {info['version']} の機種系統 {fam} がファイル名と一致しません")
        files.append({
            "model": info["model"],
            "filename": name,
            "version": info["version"],
            "size": a["size"],
            "sha256": digest.split(":", 1)[1],
            "url": a["browser_download_url"],
            "updated_at": a["updated_at"][:10],
        })
    files.sort(key=lambda f: (f["model"] or "", f["filename"]))

    catalog = {
        "checked_at": args.checked_at,
        "release": tag,
        "release_url": rel["html_url"],
        "releases_url": f"https://github.com/{REPO}/releases",
        "published_at": rel["published_at"][:10],
        "changelog_url": changelog,
        "files": files,
    }
    OUT.write_text(
        '"""RobStride 公式の最新ファームウェア一覧。\n\n'
        "自動生成ファイル - 直接編集しないこと。\n"
        "  python tools/update_firmware_catalog.py   # 最新リリースから再生成\n"
        "  python tools/gen_js_tables.py             # Web 版へ反映\n\n"
        "sha256 は GitHub の Releases API が公開している digest。書き込み前に、選ばれた\n"
        "ファイルが公式配布物と一致するかの照合に使う。\n"
        '"""\n\n'
        f"FIRMWARE_CATALOG = {pprint.pformat(catalog, width=100, sort_dicts=False)}\n",
        encoding="utf-8",
    )
    print(f"生成: {OUT}")
    print(f"  リリース {tag} (公開 {catalog['published_at']}) / 確認日 {args.checked_at}")
    for f in files:
        print(f"  {f['model']:5} {f['filename']:22} {f['size']:>7,} B  sha256 {f['sha256'][:16]}…")


if __name__ == "__main__":
    main()

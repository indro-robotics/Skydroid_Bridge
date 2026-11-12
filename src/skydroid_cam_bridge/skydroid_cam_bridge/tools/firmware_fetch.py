"""This tool refreshes the package firmware images and firmware/manifest.json from the vendor update index."""

import argparse
import datetime
import hashlib
import http.client
import json
import os
import re
import sys
import urllib.request
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Tuple
from urllib.parse import urlparse

INDEX_URL = 'http://www.skydroid.xin/download/app/app-Remote-control-mcu-update.json'
# First path segment of an index downloadUrl that this package stores; the others are RC and PC images.
KINDS = ('gimbal', 'camera')
# Index file name of every camera zip; stored under its version to keep each release.
CAMERA_GENERIC_FILE = 'update.zip'
MANIFEST = 'manifest.json'
FIRMWARE_DIRNAME = 'firmware'
INDEX_TIMEOUT_S = 20.0
DOWNLOAD_TIMEOUT_S = 60.0
CHUNK = 65536
DEFAULT_FIRMWARE_DIR = Path(__file__).resolve().parents[2] / FIRMWARE_DIRNAME

_SAFE = re.compile(r'^[A-Za-z0-9][A-Za-z0-9_.-]*$')
_VERSION = re.compile(r'^\d+(\.\d+)*$')
ROW_KEYS = ('name', 'kind', 'version', 'file', 'url', 'size', 'sha256', 'last_modified', 'notes')


class FetchError(Exception):
    pass


@dataclass
class Image:
    name: str
    kind: str
    version: str
    filename: str
    url: str
    notes: str

    @property
    def rel(self) -> str:
        return f'{FIRMWARE_DIRNAME}/{self.kind}/{self.name}/{self.filename}'

    def path(self, firmware_dir: Path) -> Path:
        return firmware_dir / self.kind / self.name / self.filename

    def label(self) -> str:
        return f'{self.kind:<7}{self.name} {self.version}'


def row_path(firmware_dir: Path, rel: str) -> Optional[Path]:
    """Stored path of a manifest row file; None unless it reads firmware/<kind>/<name>/<file>."""
    # The firmware/ prefix names the manifest's directory, whatever that directory is called.
    parts = rel.split('/')
    if len(parts) != 4 or parts[0] != FIRMWARE_DIRNAME or not all(_safe(p) for p in parts[1:]):
        return None
    return firmware_dir.joinpath(*parts[1:])


@dataclass
class Plan:
    add: List[Image] = field(default_factory=list)
    restore: List[Tuple[Image, dict]] = field(default_factory=list)
    current: List[Image] = field(default_factory=list)
    differs: List[Tuple[Image, str]] = field(default_factory=list)
    skipped: List[Tuple[str, str]] = field(default_factory=list)


def _safe(text: str) -> bool:
    return bool(_SAFE.match(text)) and '..' not in text


def image_from_entry(entry) -> Tuple[Optional[Image], str]:
    """Image an index entry describes; None with the reason, or None and '' for a kind not stored."""
    if not isinstance(entry, dict):
        return None, 'entry not an object'
    name = entry.get('name')
    url = entry.get('downloadUrl')
    if not isinstance(url, str) or not url:
        return None, '' if not isinstance(name, str) else 'no downloadUrl'
    parsed = urlparse(url)
    segments = [s for s in parsed.path.split('/') if s]
    kind = segments[0].lower() if segments else ''
    if kind not in KINDS:
        return None, ''
    if parsed.scheme not in ('http', 'https'):
        return None, f'downloadUrl scheme {parsed.scheme!r}, expected http or https'
    if not isinstance(name, str) or not _safe(name):
        return None, f'name {name!r} not a plain file name'
    if kind == 'camera':
        version = entry.get('versionCodeStr')
        if not isinstance(version, str) or not _VERSION.match(version):
            return None, f'versionCodeStr {version!r}, expected digits and dots'
    else:
        code = entry.get('versionCode')
        if isinstance(code, bool) or not isinstance(code, (int, float)):
            return None, f'versionCode {code!r}, expected a number'
        version = str(float(code))
    filename = segments[-1]
    if kind == 'camera' and filename == CAMERA_GENERIC_FILE:
        filename = f'{version.replace(".", "_")}_{CAMERA_GENERIC_FILE}'
    if not _safe(filename):
        return None, f'file name {filename!r} not a plain file name'
    notes = entry.get('briefEn') or entry.get('brief') or ''
    return Image(name, kind, version, filename, url, str(notes)), ''


def load_manifest(firmware_dir: Path) -> dict:
    path = firmware_dir / MANIFEST
    if not path.exists():
        return {'source': INDEX_URL, 'fetched': '', 'images': []}
    try:
        manifest = json.loads(path.read_text(encoding='utf-8'))
    except (OSError, ValueError) as exc:
        raise FetchError(f'manifest  {path}: {exc}') from exc
    if not isinstance(manifest, dict) or not isinstance(manifest.get('images'), list):
        raise FetchError(f'manifest  {path}: no images list')
    return manifest


def fetch_index(url: str, timeout: float = INDEX_TIMEOUT_S) -> list:
    try:
        with urllib.request.urlopen(url, timeout=timeout) as resp:
            body = resp.read()
    except (OSError, http.client.HTTPException) as exc:
        raise FetchError(f'index  {url}: {exc}') from exc
    try:
        index = json.loads(body.decode('utf-8'))
    except ValueError as exc:
        raise FetchError(f'index  {url}: not JSON') from exc
    if not isinstance(index, list):
        raise FetchError(f'index  {url}: {type(index).__name__}, expected a list')
    return index


def make_plan(index: list, manifest: dict, firmware_dir: Path) -> Plan:
    rows: Dict[Tuple[str, str], dict] = {}
    for row in manifest['images']:
        if isinstance(row, dict):
            rows[(row.get('name'), row.get('version'))] = row
    plan = Plan()
    seen = set()
    for entry in index:
        image, reason = image_from_entry(entry)
        if image is None:
            if reason:
                name = entry.get('name') if isinstance(entry, dict) else None
                plan.skipped.append((str(name), reason))
            continue
        if (image.name, image.version) in seen:
            plan.skipped.append((image.name, f'version {image.version} listed twice'))
            continue
        seen.add((image.name, image.version))
        row = rows.get((image.name, image.version))
        if row is not None:
            rel = str(row.get('file', image.rel))
            path = row_path(firmware_dir, rel)
            if path is None:
                plan.differs.append((image, f'{rel} not of the form {FIRMWARE_DIRNAME}/<kind>/<name>/<file>'))
                continue
            image.filename = path.name
            if not path.exists():
                plan.restore.append((image, row))
            elif path.stat().st_size != row.get('size'):
                plan.differs.append((image, f'{row.get("file")} size {path.stat().st_size}, '
                                            f'manifest {row.get("size")}'))
            else:
                plan.current.append(image)
            continue
        path = image.path(firmware_dir)
        if path.exists():
            plan.differs.append((image, f'{image.rel} present without a manifest row'))
            continue
        plan.add.append(image)
    return plan


def download(image: Image, dest: Path, timeout: float = DOWNLOAD_TIMEOUT_S,
             expected_sha256: Optional[str] = None,
             expected_size: Optional[int] = None) -> Tuple[int, str, str]:
    """Stores the image at dest; returns size, sha256 and Last-Modified. Leaves nothing on failure."""
    dest.parent.mkdir(parents=True, exist_ok=True)
    part = dest.with_name(f'.{dest.name}.part')
    digest = hashlib.sha256()
    size = 0
    try:
        with urllib.request.urlopen(image.url, timeout=timeout) as resp, open(part, 'wb') as out:
            expected = resp.headers.get('Content-Length')
            last_modified = resp.headers.get('Last-Modified') or ''
            while True:
                chunk = resp.read(CHUNK)
                if not chunk:
                    break
                digest.update(chunk)
                out.write(chunk)
                size += len(chunk)
        if expected is None:
            raise FetchError('Content-Length missing. Rerun later.')
        if size != int(expected):
            raise FetchError(f'size {size}, expected {expected}')
        if size == 0:
            raise FetchError('size 0')
        sha = digest.hexdigest()
        # Checked on the .part file so dest never holds unverified bytes, even after a kill.
        if expected_sha256 is not None and (sha != expected_sha256 or size != expected_size):
            raise FetchError(f'sha256 {sha[:12]} size {size}, manifest {str(expected_sha256)[:12]} '
                             f'size {expected_size}')
        if dest.exists():
            raise FetchError(f'{dest.name} appeared during the download')
        os.replace(part, dest)
    except (OSError, ValueError, http.client.HTTPException) as exc:
        part.unlink(missing_ok=True)
        raise FetchError(str(exc)) from exc
    except FetchError:
        part.unlink(missing_ok=True)
        raise
    return size, sha, last_modified


def _insert_row(images: list, row: dict) -> None:
    last = max((i for i, r in enumerate(images) if isinstance(r, dict) and r.get('name') == row['name']),
               default=None)
    if last is None:
        images.append(row)
    else:
        images.insert(last + 1, row)


def write_manifest(firmware_dir: Path, manifest: dict) -> None:
    path = firmware_dir / MANIFEST
    tmp = path.with_name(f'.{MANIFEST}.part')
    tmp.write_text(json.dumps(manifest, indent=1, ensure_ascii=False), encoding='utf-8')
    os.replace(tmp, path)


def apply_plan(plan: Plan, manifest: dict, firmware_dir: Path, index_url: str, out=print,
               timeout: float = DOWNLOAD_TIMEOUT_S) -> Tuple[int, int]:
    """Downloads the planned images; returns stored and failed counts."""
    stored = failed = 0
    added = []
    for image, row in [(image, None) for image in plan.add] + plan.restore:
        if row is None:
            dest, expected = image.path(firmware_dir), {}
        else:
            dest = row_path(firmware_dir, str(row.get('file', image.rel)))
            expected = {'expected_sha256': str(row.get('sha256')), 'expected_size': row.get('size')}
        try:
            size, sha, last_modified = download(image, dest, timeout, **expected)
        except FetchError as exc:
            failed += 1
            out(f'failed   {image.label()}  {exc}')
            continue
        stored += 1
        out(f'{"stored  " if row is None else "restored"} {image.label()}  {size} bytes')
        if row is None:
            added.append(dict(zip(ROW_KEYS, (image.name, image.kind, image.version, image.rel, image.url,
                                             size, sha, last_modified, image.notes))))
    if added:
        for row in added:
            _insert_row(manifest['images'], row)
        manifest['source'] = index_url
        manifest['fetched'] = datetime.datetime.now(datetime.timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ')
        write_manifest(firmware_dir, manifest)
    return stored, failed


def run(index_url: str, firmware_dir: Path, apply: bool, out=print,
        timeout: float = DOWNLOAD_TIMEOUT_S) -> int:
    if not firmware_dir.is_dir():
        out(f'firmware dir  {firmware_dir} not found')
        out('FIX: pass --firmware-dir <path>')
        return 2
    try:
        manifest = load_manifest(firmware_dir)
        index = fetch_index(index_url, min(timeout, INDEX_TIMEOUT_S))
    except FetchError as exc:
        out(str(exc))
        out('FIX: check the network and the index URL, then rerun')
        return 2
    plan = make_plan(index, manifest, firmware_dir)
    for name, reason in plan.skipped:
        out(f'skipped  {name}  {reason}')
    for image, reason in plan.differs:
        out(f'kept     {image.label()}  {reason}')
    if not apply:
        for image in plan.add:
            out(f'add      {image.label()}  {image.url}')
        for image, _ in plan.restore:
            out(f'restore  {image.label()}  {image.url}')
        out(f'firmware  {len(plan.add)} to add, {len(plan.restore)} to restore, {len(plan.current)} current')
        if plan.add or plan.restore:
            out('dry run: rerun with --apply to download')
        return 0
    stored, failed = apply_plan(plan, manifest, firmware_dir, index_url, out, timeout)
    out(f'firmware  {stored} stored, {failed} failed, {len(plan.current)} current')
    return 1 if failed else 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(
        description='Refresh firmware/ from the Skydroid update index. Without --apply, list only.',
        epilog='Exit codes: 0 done, 1 an image failed, 2 the index or the firmware directory is unusable.')
    ap.add_argument('--index-url', default=INDEX_URL)
    ap.add_argument('--firmware-dir', type=Path, default=DEFAULT_FIRMWARE_DIR)
    ap.add_argument('--apply', action='store_true',
                    help='download new images and restore missing ones; stored images are never overwritten or deleted')
    ap.add_argument('--timeout', type=float, default=DOWNLOAD_TIMEOUT_S)
    args = ap.parse_args(argv)
    return run(args.index_url, args.firmware_dir, args.apply, timeout=args.timeout)


if __name__ == '__main__':
    sys.exit(main())

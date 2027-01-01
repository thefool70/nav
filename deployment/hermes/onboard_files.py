"""sync_onboard.py 通过 SSH 在已部署的 Linux 笔记本上执行此文件。"""

import fcntl
import hashlib
import json
import os
import sys
import tempfile
from datetime import datetime
from pathlib import Path

MANIFEST = "deployment-hashes.json"
REVISION = "deployment-revision.txt"
LOCAL = "configs/hermes.local.json"


def main():
    stream = sys.stdin.buffer
    target = json.loads(stream.readline())
    root = Path(target["root"])
    if not root.is_absolute() or root.resolve(strict=True) != root or root == Path("/"):
        raise SystemExit("随车目录必须是实际部署目录的绝对路径")
    os.chdir(root)
    if os.path.lexists(".git") or not os.access(".venv/bin/python", os.X_OK):
        raise SystemExit("此脚本只更新已有虚拟环境、按文件部署的随车副本")
    # 锁住目录直到本次 SSH 进程退出，不在随车端留下锁文件。
    lock = os.open(".", os.O_RDONLY)
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    hashes = target["hashes"]
    previous = json.loads(Path(MANIFEST).read_bytes())
    record = Path(REVISION).read_text(encoding="utf-8")
    if manifest_digest(previous) not in record:
        raise SystemExit("随车清单与部署记录不符，无法安全识别旧源码")
    for name in hashes.keys() | previous.keys():
        validate_source_path(name)
    weight = target["weight"]
    if Path(weight).parent != Path("data/models") or not weight.endswith(".pth"):
        raise SystemExit("权重路径不在 data/models/ 下")

    wanted = {**hashes, weight: target["checksum"]}
    names = wanted.keys() | previous.keys() | {LOCAL, MANIFEST, REVISION}
    current = {name: file_digest(name) for name in sorted(names)}
    check_device_config(root, target["local_fields"])
    plan = compare_files(target, previous, record, current, wanted)
    apply = plan["update"] and not target["check"] and not plan["conflicts"]
    if apply:
        require_idle()
    print(json.dumps(plan), flush=True)
    if not apply:
        return

    with tempfile.TemporaryDirectory(dir=root, prefix=".nav-sync-") as directory:
        stage = Path(directory)
        staged = {}
        for name in plan["upload"]:
            path = stage / f"new-{len(staged)}"
            receive(stream, path, wanted[name])
            mode = Path(name).stat().st_mode & 0o777 if current[name] else 0o600
            path.chmod(mode | 0o100 if name in target["executable"] else mode & 0o666)
            staged[name] = path
        if stream.readline() != b"apply\n":
            raise SystemExit("传输未确认，已放弃本次更新")
        staged[MANIFEST] = stage / MANIFEST
        staged[REVISION] = stage / REVISION
        staged[MANIFEST].write_text(json.dumps(hashes, indent=2, sort_keys=True) + "\n", encoding="utf-8")
        staged[REVISION].write_text(revision_text(target, current[LOCAL]), encoding="utf-8")
        require_idle()
        install(stage, staged, plan["remove"], current, wanted, target)


def check_device_config(root, local_fields):
    """仅核对这台随车机的输入和权重位置，绝不把开发机配置复制过来。"""
    if not Path(LOCAL).is_file():
        raise SystemExit("缺少随车配置，请先配置设备和安装外参")
    config = json.loads(Path(LOCAL).read_bytes())
    for group, fields in config.items():
        unsupported = fields.keys() - {"_comments"} - set(local_fields.get(group, ()))
        if unsupported:
            raise SystemExit(f"请先从 {LOCAL} 移除共享或未知参数：{group} {sorted(unsupported)}")
    model_dir = config.get("perception", {}).get("vision_model_dir", "../data/models")
    if (root / "configs" / model_dir).resolve() != root / "data/models":
        raise SystemExit("随车本机配置覆盖了部署权重目录，请先核对 vision_model_dir")
    camera = config.get("camera", {})
    if camera.get("camera_source") == "remote":
        fields = ("height_m", "forward_m", "left_m", "yaw_deg", "pitch_down_deg", "roll_deg")
        if any(camera.get("camera_" + field) is None for field in fields):
            raise SystemExit("随车相机外参缺失，请先核对本机配置")


def validate_source_path(name):
    """旧清单和新清单都只能管理共享代码，不能借删除旧文件触及本机数据。"""
    path = Path(name)
    if (
        not path.parts or path.as_posix() != name or ".." in path.parts
        or path.parts[0] not in {
            ".gitattributes", ".gitignore", "README.md", "pyproject.toml",
            "configs", "deployment", "docs", "src",
        }
        or path.name.endswith((".local.json", ".pth"))
        or any(part.startswith((".rsusb", ".venv")) for part in path.parts)
    ):
        raise SystemExit(f"拒绝部署非共享路径：{name}")


def manifest_digest(hashes):
    canonical = json.dumps(hashes, sort_keys=True, separators=(",", ":"))
    return hashlib.sha256(canonical.encode()).hexdigest()


def file_digest(name):
    path = Path(name)
    if path.resolve() != Path.cwd() / path or path.is_symlink():
        raise SystemExit(f"部署路径包含链接：{name}")
    if not path.exists():
        return None
    if not path.is_file():
        raise SystemExit(f"部署路径不是普通文件：{name}")
    result = hashlib.sha256()
    with path.open("rb") as source:
        for chunk in iter(lambda: source.read(1024 * 1024), b""):
            result.update(chunk)
    return result.hexdigest()


def compare_files(target, previous, record, current, wanted):
    """逐一读取实际文件。只有旧清单内未被本机改过的源码可以删除。"""
    upload, remove, conflicts = [], [], []
    for name in sorted(previous.keys() | wanted.keys()):
        actual = current[name]
        if name != target["weight"] and actual not in (None, previous.get(name), wanted.get(name)):
            conflicts.append(name)
        elif name not in wanted:
            if actual is not None:
                remove.append(name)
        elif actual != wanted[name] or os.access(name, os.X_OK) != (name in target["executable"]):
            upload.append(name)
    revision = record.splitlines()[0].split()[-1]
    update = bool(
        upload or remove or previous != target["hashes"] or revision != target["revision"]
        or current[LOCAL] not in record or target["checksum"] not in record
    )
    return dict(revision=revision, upload=upload, remove=remove, conflicts=conflicts, update=update)


def require_idle():
    for cmdline in Path("/proc").glob("[0-9]*/cmdline"):
        try:
            if cmdline.stat().st_uid != os.getuid():
                continue
            args = cmdline.read_bytes().split(b"\0")
        except (FileNotFoundError, ProcessLookupError):
            continue
        if any(
            arg in (b"robot-nav", b"robot_nav") or arg.startswith(b"robot_nav.")
            or arg.endswith((b"/robot-nav", b"/robot_nav/__main__.py", b"/vision_worker.py"))
            for arg in args
        ):
            raise SystemExit(f"导航或推理进程仍在运行（PID {cmdline.parent.name}），未更新")


def receive(stream, path, expected):
    """按声明长度逐块接收，全部文件校验通过前不修改运行副本。"""
    size = stream.readline().strip()
    if not size.isdigit():
        raise SystemExit("未收到文件长度，放弃本次更新")
    remaining = int(size)
    digest = hashlib.sha256()
    with path.open("xb") as output:
        while remaining > 0:
            chunk = stream.read(min(remaining, 1024 * 1024))
            if not chunk:
                raise SystemExit("文件传输中断")
            output.write(chunk)
            digest.update(chunk)
            remaining -= len(chunk)
    if digest.hexdigest() != expected:
        raise SystemExit("接收文件的 SHA-256 不符")


def revision_text(target, local_digest):
    hashes = target["hashes"]
    return "\n".join([
        f"thefool70/nav main {target['revision']}",
        f"Synced {datetime.now().astimezone().isoformat(timespec='seconds')}",
        f"{len(hashes)} source files. SHA256 of sorted compact JSON source manifest {manifest_digest(hashes)}",
        f"SHA256 {local_digest}  {LOCAL}",
        f"SHA256 {target['checksum']}  {target['weight']}",
        "",
    ])


def install(stage, staged, obsolete, current, wanted, target):
    """暂存本次要替换的旧文件。校验失败就还原，成功后清空临时目录。"""
    record = staged[REVISION].read_bytes()
    for name, original in current.items():
        if file_digest(name) != original:
            raise SystemExit(f"传输期间文件发生变化：{name}")
    saved = {}
    try:
        for name in [*obsolete, *staged]:
            path = Path(name)
            path.parent.mkdir(parents=True, exist_ok=True)
            if current[name] is not None:
                prior = stage / f"old-{len(saved)}"
                os.link(path, prior)
                saved[name] = prior
            else:
                saved[name] = None
            if name in staged:
                os.replace(staged[name], path)
            else:
                path.unlink()
        for name, expected in wanted.items():
            if file_digest(name) != expected or os.access(name, os.X_OK) != (name in target["executable"]):
                raise RuntimeError(f"部署后文件校验失败：{name}")
        if any(Path(name).exists() for name in obsolete) or file_digest(LOCAL) != current[LOCAL]:
            raise RuntimeError("旧源码或本机配置校验失败")
        if json.loads(Path(MANIFEST).read_bytes()) != target["hashes"] or Path(REVISION).read_bytes() != record:
            raise RuntimeError("部署记录校验失败")
    except BaseException:
        for name, prior in reversed(saved.items()):
            if prior is None:
                Path(name).unlink(missing_ok=True)
            else:
                os.replace(prior, name)
        raise


if __name__ == "__main__":
    main()

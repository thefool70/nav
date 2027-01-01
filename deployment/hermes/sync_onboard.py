"""从开发机同步已提交到 origin/main 的版本。只依赖 Python 标准库、Git 和 OpenSSH。"""

from __future__ import annotations

import argparse
import ast
import hashlib
import io
import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
RECEIVER = "deployment/hermes/onboard_files.py"
MODEL = "src/robot_nav/perception/models/vision/model.py"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="仅比较，有差异时返回 1")
    args = parser.parse_args()
    revision = git("rev-parse", "HEAD").decode().strip()
    remote = remote_main()
    changes = git("status", "--porcelain", "--untracked-files=all").decode()
    print(f"本地 HEAD {revision}\n远程 main {remote}", flush=True)
    if changes or revision != remote:
        print(changes + "请先对齐本地工作区、HEAD 和 origin/main，未连接笔记本。", file=sys.stderr)
        return 1

    files, executable = committed_files(revision)
    weight, checksum = model_weight(files)
    # 开发机可以没有安装 robot-nav。只读纯标准库配置定义，和启动层共用本机字段范围。
    sys.dont_write_bytecode = True
    sys.path.insert(0, str(ROOT / "src"))
    from robot_nav.pipeline.config import LOCAL_FIELDS

    request = {
        "root": os.environ.get("ROBOT_NAV_ONBOARD_REPO", "/home/hri/nav"),
        "check": args.check,
        "revision": revision,
        "hashes": {name: hashlib.sha256(data).hexdigest() for name, data in files.items()},
        "executable": executable,
        "local_fields": {k: sorted(v) for k, v in LOCAL_FIELDS.items() if k != "habitat"},
        "weight": weight.relative_to(ROOT).as_posix(),
        "checksum": checksum,
    }
    different = sync(request, files, weight)
    if args.check and different:
        return 1
    print(f"三端已对齐，共 {len(files)} 个共享文件。权重 {weight.name} SHA-256 {checksum}")
    return 0


def git(*args: str) -> bytes:
    return subprocess.check_output(
        ["git", "--no-optional-locks", "-c", "core.quotePath=false", *args], cwd=ROOT,
    )


def remote_main() -> str:
    return git("ls-remote", "--exit-code", "origin", "refs/heads/main").split()[0].decode()


def committed_files(revision: str) -> tuple[dict[str, bytes], list[str]]:
    """直接读 Git 对象，避免 Windows 检出时的换行转换和执行位丢失。"""
    entries = {}
    executable = []
    for line in git("ls-tree", "-rz", revision).split(b"\0"):
        if not line:
            continue
        description, raw_name = line.split(b"\t", 1)
        mode, kind, oid = description.split()
        name = raw_name.decode()
        if kind != b"blob" or mode not in (b"100644", b"100755"):
            raise SystemExit(f"不支持部署链接或子模块：{name}")
        entries[name] = oid
        if mode == b"100755":
            executable.append(name)

    batch = subprocess.run(
        ["git", "cat-file", "--batch"], cwd=ROOT, check=True, stdout=subprocess.PIPE,
        input=b"".join(oid + b"\n" for oid in entries.values()),
    )
    stream = io.BytesIO(batch.stdout)
    files = {}
    for name, oid in entries.items():
        actual, kind, size = stream.readline().split()
        data = stream.read(int(size))
        if actual != oid or kind != b"blob" or stream.read(1) != b"\n":
            raise SystemExit(f"读取 Git 对象失败：{name}")
        files[name] = data
    return files, executable


def model_weight(files: dict[str, bytes]) -> tuple[Path, str]:
    """从提交中的模型声明读取文件名和摘要。部署端无需安装 PyTorch。"""
    values = {}
    for node in ast.parse(files[MODEL]).body:
        if isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name):
            key = node.targets[0].id
            if key in {"WEIGHTS", "SHA256"}:
                values[key] = ast.literal_eval(node.value)
    if values.keys() != {"WEIGHTS", "SHA256"}:
        raise SystemExit(f"请检查 {MODEL} 中的权重文件名和校验值")
    name = values["WEIGHTS"]
    if Path(name).name != name or not name.endswith(".pth"):
        raise SystemExit("视觉权重文件名无效")
    settings = json.loads(files["configs/navigation.json"])["perception"]
    path = ROOT / "data/models" / name
    if (ROOT / "configs" / settings["vision_model_dir"]).resolve() != path.parent or path.resolve() != path:
        raise SystemExit(f"共享配置和实际文件应指向项目内的 {path}")
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for chunk in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(chunk)
    if digest.hexdigest() != values["SHA256"]:
        raise SystemExit(f"本地权重与提交声明不符：{path}")
    return path, digest.hexdigest()


def sync(request: dict, files: dict[str, bytes], weight: Path) -> bool:
    """同一次 SSH 连接内先比较，再按对端返回的清单发送文件。"""
    host = os.environ.get("ROBOT_NAV_ONBOARD_HOST", "slamtec-base")
    # 用目标提交的接收程序，不依赖笔记本上一次部署的版本。
    command = shlex.join(["python3", "-I", "-B", "-S", "-c", files[RECEIVER].decode()])
    ssh = [
        "ssh", "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=10",
        "-o", "ServerAliveInterval=10", "-o", "ServerAliveCountMax=3", "--", host, command,
    ]
    with subprocess.Popen(ssh, stdin=subprocess.PIPE, stdout=subprocess.PIPE) as peer:
        peer.stdin.write(json.dumps(request).encode() + b"\n")
        peer.stdin.flush()
        line = peer.stdout.readline()
        if not line:
            raise SystemExit("未收到随车文件清单，请检查 SSH 和部署记录。")
        plan = json.loads(line)
        print(f"随车 {host} {plan['revision']}")
        for key, label in (("upload", "更新"), ("remove", "移除旧源码"), ("conflicts", "需处理")):
            for name in plan[key]:
                print(f"  {label}  {name}")
        if plan["conflicts"]:
            raise SystemExit("发现随车本机修改，未覆盖文件。")
        if plan["update"]:
            print("  需更新部署记录")
        print("权重待同步" if request["weight"] in plan["upload"] else "权重已匹配，无需传输", flush=True)
        if plan["update"] and not request["check"]:
            send_files(peer.stdin, plan["upload"], files, weight)
            current = git("rev-parse", "HEAD").decode().strip()
            if current != request["revision"] or remote_main() != current or git("status", "--porcelain"):
                raise SystemExit("传输期间版本已变化，本次不切换。")
            peer.stdin.write(b"apply\n")
        peer.stdin.close()
        if peer.wait() != 0:
            raise SystemExit("随车同步未完成，请查看上方错误，重新核对部署状态。")
        return plan["update"]


def send_files(stream, names, files, weight):
    """只从提交内容和已校验的单份权重取数据，不按远端路径读取开发机。"""
    for name in names:
        if name == weight.relative_to(ROOT).as_posix():
            with weight.open("rb") as source:
                stream.write(f"{os.fstat(source.fileno()).st_size}\n".encode())
                shutil.copyfileobj(source, stream, length=1024 * 1024)
        else:
            data = files[name]
            stream.write(f"{len(data)}\n".encode())
            stream.write(data)
    stream.flush()


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, subprocess.CalledProcessError) as error:
        sys.exit(f"部署中止：{error}")

"""Owned immutable checkpoint groups below one private control directory."""

import os
import re
import stat
from hashlib import sha256
from pathlib import Path
from struct import Struct

_GROUP = re.compile(r"(?:stage-)?[0-9a-f]{32}\Z")
_MEMBERS = {
    "map.posegraph",
    "map.data",
    "map.fixed",
    "map.observation-cut",
    "map.runtime",
    ".owner",
}
_OWNER = b"minimal-vehicle-checkpoint-v1\n"
_OWNER_HEADER = Struct("<8sIB16s32s")
_OWNER_MAGIC = b"MVCPGRP\0"
_OWNER_SIZE = _OWNER_HEADER.size + 32


# 按运行时文件是否存在选择标记版本，将组标识、截点信息和头部摘要一起编码。
def _owner_bytes(key: str, cut: bytes | None, *, runtime: bool = False) -> bytes:
    header = _OWNER_HEADER.pack(
        _OWNER_MAGIC,
        3 if runtime else 2,
        int(cut is not None),
        bytes.fromhex(key),
        sha256(cut).digest() if cut is not None else bytes(32),
    )
    return header + sha256(header).digest()


# 禁止跟随符号链接，核对普通文件类型及大小后限量读取。
def read_regular(path: Path, limit: int) -> bytes:
    descriptor = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    try:
        info = os.fstat(descriptor)
        if not stat.S_ISREG(info.st_mode):
            raise ValueError("checkpoint member is not a regular file")
        if info.st_size > limit:
            raise ValueError("checkpoint member exceeds its byte limit")
        with os.fdopen(descriptor, "rb", closefd=False) as stream:
            return stream.read(limit + 1)
    finally:
        os.close(descriptor)


# 验证归属标记的版本、组标识与摘要，返回截点摘要及运行时文件声明。
def _owner_proof(group: Path) -> tuple[bytes | None, bool]:
    if (group / ".owner").is_symlink():
        raise ValueError("checkpoint owner is a symlink")
    content = read_regular(group / ".owner", _OWNER_SIZE)
    if content == _OWNER:
        # //Compatible: exact historical owner bytes make no cut coverage claim.
        return None, False
    if len(content) != _OWNER_SIZE or sha256(content[:-32]).digest() != content[-32:]:
        raise ValueError("invalid checkpoint owner length or checksum")
    magic, version, required, key, cut_digest = _OWNER_HEADER.unpack(content[:-32])
    if (
        magic != _OWNER_MAGIC
        or version not in (2, 3)
        or (version == 3 and required != 1)
        or required not in (0, 1)
        or key.hex() != group.name.removeprefix("stage-")
        or (not required and cut_digest != bytes(32))
    ):
        raise ValueError("checkpoint owner group or format differs")
    return cut_digest if required else None, version == 3


# 同步目录描述符，使目录项变更落盘。
def sync_directory(path: Path) -> None:
    descriptor = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


class CheckpointFiles:
    # 创建私有地图目录，拒绝符号链接和向组或其他用户开放的权限。
    def __init__(self, root: Path) -> None:
        self.root = root.resolve()
        self.directory = self.root / "map-files"
        if self.directory.is_symlink():
            raise ValueError("checkpoint directory is a symlink")
        self.directory.mkdir(mode=0o700, parents=True, exist_ok=True)
        if self.directory.stat().st_mode & 0o077:
            raise ValueError("checkpoint directory must be private")
        sync_directory(self.root)

    # 校验引用层级、组名及归属标记，拒绝链接和异常文件类型，允许可选成员缺失。
    def member(self, relative: str, suffix: str) -> Path:
        path = Path(relative)
        if (
            len(path.parts) != 3
            or path.parts[0] != "map-files"
            or not re.fullmatch(r"[0-9a-f]{32}", path.parts[1])
            or path.name != "map" + suffix
        ):
            raise ValueError("invalid checkpoint reference")
        result = self.root / path
        if result.parent.is_symlink() or result.is_symlink():
            raise ValueError("checkpoint reference is a symlink")
        _, has_runtime = _owner_proof(result.parent)
        if suffix == ".runtime" and not has_runtime:
            raise ValueError("checkpoint owner does not authenticate a runtime member")
        try:
            mode = result.lstat().st_mode
        except FileNotFoundError:
            pass  # Optional historical members are handled by their reader.
        else:
            if not stat.S_ISREG(mode):
                raise ValueError("checkpoint member is not a regular file")
        return result

    # 按归属标记核验观测截点的存在性和摘要，同时返回运行时文件标志。
    def observation_cut(self, relative: str, size: int) -> tuple[bytes | None, bool]:
        path = self.member(relative, ".observation-cut")
        digest, has_runtime = _owner_proof(path.parent)
        if digest is None:
            if path.exists():
                raise ValueError("checkpoint owner does not authenticate an observation cut")
            return None, False
        # A required missing/unreadable cut is an error, never a legacy fallback.
        content = read_regular(path, size)
        if sha256(content).digest() != digest:
            raise ValueError("observation cut differs from checkpoint owner")
        return content, has_runtime

    # 检查成员组合，逐个写入并同步暂存文件，再重命名目录并返回相对路径。
    def install(self, key: str, members: dict[str, bytes]) -> tuple[str, str]:
        if not re.fullmatch(r"[0-9a-f]{32}", key) or not set(members) <= _MEMBERS - {".owner"}:
            raise ValueError("invalid checkpoint group or members")
        if "map.runtime" in members and "map.observation-cut" not in members:
            raise ValueError("runtime requires an authenticated observation cut")
        stage = self.directory / ("stage-" + key)
        target = self.directory / key
        stage.mkdir(mode=0o700)
        # //Compatible: no-cut groups retain the exact rollback-readable v1 marker.
        owner = (
            _owner_bytes(key, members["map.observation-cut"], runtime="map.runtime" in members)
            if "map.observation-cut" in members
            else _OWNER
        )
        for name, content in {".owner": owner, **members}.items():
            with (stage / name).open("xb") as handle:
                handle.write(content)
                handle.flush()
                os.fsync(handle.fileno())
        sync_directory(stage)
        stage.rename(target)
        sync_directory(self.directory)
        prefix = target.relative_to(self.root) / "map"
        return str(prefix.with_suffix(".posegraph")), str(prefix.with_suffix(".data"))

    # 仅清理归属可验证且成员全部已知的组，最后删除标记并同步目录。
    def remove(self, group: Path) -> None:
        """Never follow links or delete unknown files, even in an owned group."""
        if group.parent != self.directory or not _GROUP.fullmatch(group.name):
            return
        if group.is_symlink() or not group.is_dir():
            return
        members = list(group.iterdir())
        if any(p.is_symlink() or not p.is_file() or p.name not in _MEMBERS for p in members):
            return
        owner = group / ".owner"
        try:
            _, has_runtime = _owner_proof(group)
            if not has_runtime and any(p.name == "map.runtime" for p in members):
                return
        except (OSError, ValueError):
            return
        for member in members:
            if member != owner:
                member.unlink()
        owner.unlink()
        group.rmdir()
        sync_directory(self.directory)

    # 对数据库未引用的目录逐个尝试安全清理。
    def recover(self, references: set[str]) -> None:
        for group in self.directory.iterdir():
            if group.name not in references:
                self.remove(group)

"""Owned immutable checkpoint groups below one private control directory."""

import os
import re
from pathlib import Path

_GROUP = re.compile(r"(?:stage-)?[0-9a-f]{32}\Z")
_MEMBERS = {"map.posegraph", "map.data", "map.fixed", ".owner"}
_OWNER = b"minimal-vehicle-checkpoint-v1\n"


def sync_directory(path: Path) -> None:
    descriptor = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


class CheckpointFiles:
    def __init__(self, root: Path) -> None:
        self.root = root.resolve()
        self.directory = self.root / "map-files"
        if self.directory.is_symlink():
            raise ValueError("checkpoint directory is a symlink")
        self.directory.mkdir(mode=0o700, parents=True, exist_ok=True)
        if self.directory.stat().st_mode & 0o077:
            raise ValueError("checkpoint directory must be private")
        sync_directory(self.root)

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
        owner = result.parent / ".owner"
        if owner.is_symlink() or owner.read_bytes() != _OWNER:
            raise ValueError("checkpoint ownership differs")
        return result

    def install(self, key: str, members: dict[str, bytes]) -> tuple[str, str]:
        stage = self.directory / ("stage-" + key)
        target = self.directory / key
        stage.mkdir(mode=0o700)
        for name, content in {".owner": _OWNER, **members}.items():
            with (stage / name).open("xb") as handle:
                handle.write(content)
                handle.flush()
                os.fsync(handle.fileno())
        sync_directory(stage)
        stage.rename(target)
        sync_directory(self.directory)
        prefix = target.relative_to(self.root) / "map"
        return str(prefix.with_suffix(".posegraph")), str(prefix.with_suffix(".data"))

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
        if not owner.is_file() or owner.read_bytes() != _OWNER:
            return
        for member in members:
            if member != owner:
                member.unlink()
        owner.unlink()
        group.rmdir()
        sync_directory(self.directory)

    def recover(self, references: set[str]) -> None:
        for group in self.directory.iterdir():
            if group.name not in references:
                self.remove(group)

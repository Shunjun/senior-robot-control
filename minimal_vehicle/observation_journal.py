"""Private, immutable observation batches for one map content generation.

The caller serializes all access: there is no second writer, SDK, clock or database
owner here. Sequence numbers start at 1 and continue after a *committed* baseline
watermark supplied by the caller. Payloads are uninterpreted bytes.

Publication uses an exclusive hard link in the same directory (atomic, without
replacement), after file fsync; directory fsync precedes confirmation. A failure
after publication has an unknown outcome. Recovery/retry validates and fsyncs
visible complete batches before confirming them, so retries never add records
twice. Unpublished pending files are ignored, retained and charged to the budget.
"""

from __future__ import annotations

import os
import re
import stat
from collections.abc import Iterator, Sequence
from contextlib import contextmanager
from dataclasses import dataclass
from hashlib import sha256
from pathlib import Path
from struct import Struct
from typing import BinaryIO
from uuid import uuid4

from minimal_vehicle.checkpoint_files import sync_directory

_UINT64_MAX = (1 << 64) - 1
_MAGIC = b"MVOBS\0\0\0"
_VERSION = 1
_PREFIX = Struct("<8sI32sQQQQ")
_LENGTH = Struct("<Q")
_HEADER_SIZE = _PREFIX.size + 32
_BATCH_NAME = re.compile(r"([0-9]{20})-([0-9]{20})\.batch\Z")


class JournalCorruption(ValueError):
    """A published batch, ownership proof or contiguous prefix is invalid."""


class JournalConflict(ValueError):
    """The proposed sequence range conflicts with already committed records."""


class JournalCapacityError(OSError):
    """The supplied journal byte budget cannot admit another complete batch."""


@dataclass(frozen=True)
class JournalRecord:
    sequence: int
    payload: bytes


@dataclass(frozen=True)
class ObservationCut:
    """A synced input prefix; the upper owner must prove its baseline includes it.

    Generation identifies map content (maps.generation), not active selection.
    """

    map_id: str
    generation: int
    watermark: int

    # 校验地图标识、内容代次与观测水位。
    def __post_init__(self) -> None:
        if not isinstance(self.map_id, str) or not self.map_id:
            raise ValueError("invalid cut map identity")
        _uint64(self.generation)
        _uint64(self.watermark)


@dataclass(frozen=True)
class AppendResult:
    first_sequence: int
    last_sequence: int
    created: bool


@dataclass(frozen=True)
class _Batch:
    path: Path
    first: int
    last: int
    records: tuple[JournalRecord, ...]


# 严格检查无符号整数范围，按调用要求决定是否允许零。
def _uint64(value: int, *, zero: bool = True) -> int:
    if type(value) is not int or not (0 if zero else 1) <= value <= _UINT64_MAX:
        raise ValueError("expected a uint64 value")
    return value


# 创建或核验私有目录，拒绝链接和宽松权限并同步父目录。
def _private_directory(path: Path) -> bool:
    try:
        path.mkdir(mode=0o700)
    except FileExistsError:
        created = False
    else:
        created = True
    mode = path.lstat().st_mode
    if not stat.S_ISDIR(mode) or mode & 0o077:
        raise JournalCorruption("journal directory must be private and not a symlink")
    # Retry must also confirm an entry left by an earlier failed parent fsync.
    sync_directory(path.parent)
    return created


# 以禁止跟随链接的方式打开日志成员，核实为普通文件后交给调用方。
@contextmanager
def _regular_file(path: Path) -> Iterator[BinaryIO]:
    try:
        descriptor = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    except OSError as error:
        raise JournalCorruption("unreadable journal member") from error
    with os.fdopen(descriptor, "rb") as stream:
        if not stat.S_ISREG(os.fstat(stream.fileno()).st_mode):
            raise JournalCorruption("journal member is not a regular file")
        yield stream


# 检查是否完整写入，再刷新缓冲并同步文件。
def _write_synced(stream: BinaryIO, content: bytes) -> None:
    if stream.write(content) != len(content):
        raise OSError("short journal write")
    stream.flush()
    os.fsync(stream.fileno())


class ObservationJournal:
    """Single-owner POSIX journal below an existing control root.

    ``max_bytes`` charges this generation's directory entries by lstat size,
    including ownership, pending and unknown files; it is not a filesystem free
    space reservation or a global budget across maps. Lowering it never removes
    existing data. The upper owner must pass its committed baseline again on
    reopen after collection. Lost terminal files cannot be inferred without an
    external expected watermark; gaps followed by later batches always fail.

    Normal append trusts this single owner's verified in-memory prefix; it does
    not revalidate old bodies against external edits. Reopen, read_after and
    collect perform full validation. Exact retry and uncertain publication touch
    only their target batch. Owner initialization stages outside the generation
    are retained after termination and counted by identity-prefixed lstat size.
    """

    # 校验地图身份、代次和容量，准备归属标记并从磁盘恢复连续记录范围。
    def __init__(
        self,
        root: Path,
        map_id: str,
        generation: int,
        *,
        max_bytes: int,
        committed_baseline: int = 0,
    ) -> None:
        if not isinstance(map_id, str) or not map_id or len(map_id.encode("utf-8")) > 65535:
            raise ValueError("invalid map identity")
        _uint64(generation)
        self._map_id = map_id
        self._generation = generation
        self._baseline = _uint64(committed_baseline)
        if type(max_bytes) is not int or max_bytes <= 0:
            raise ValueError("journal budget must be a positive integer")
        self._max_bytes = max_bytes
        self._owner = b"minimal-vehicle-observation-v1\0" + _LENGTH.pack(generation)
        self._owner += map_id.encode("utf-8")
        self._identity = sha256(self._owner).digest()
        if max_bytes < len(self._owner):
            raise JournalCapacityError("journal budget cannot hold ownership metadata")
        self._root = Path(root).resolve(strict=True)
        self._parent = self._root / "observation-journal"
        _private_directory(self._parent)
        self.directory = self._parent / self._identity.hex()
        _private_directory(self.directory)
        self._initialize_owner()
        self._committed_through = self._baseline
        self._uncertain: tuple[int, int] | None = None
        self._refresh()

    # 按本日志身份前缀筛出初始化遗留的暂存项。
    def _initial_stages(self) -> list[Path]:
        prefix = f".owner-{self._identity.hex()}-"
        return [path for path in self._parent.iterdir() if path.name.startswith(prefix)]

    # 检查现有成员和容量，通过暂存文件发布归属标记并同步目录。
    def _initialize_owner(self) -> None:
        entries = list(self.directory.iterdir())
        if any(path.name == ".owner" for path in entries):
            return  # Full validation follows; never replace even a broken owner.
        if entries:
            raise JournalCorruption("ownerless generation is not empty")
        # Stage outside the generation: a crash before publication leaves a
        # provably empty generation, never a partially written .owner inside it.
        # Orphan stages remain untouched and charged to this identity's budget.
        used = sum(path.lstat().st_size for path in self._initial_stages())
        if used + len(self._owner) > self._max_bytes:
            raise JournalCapacityError("journal budget cannot stage ownership metadata")
        pending = self._parent / f".owner-{self._identity.hex()}-{uuid4().hex}"
        descriptor = os.open(pending, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        try:
            with os.fdopen(descriptor, "wb") as stream:
                _write_synced(stream, self._owner)
            os.link(pending, self.directory / ".owner", follow_symlinks=False)
            sync_directory(self.directory)
            pending.unlink()
            sync_directory(self._parent)
        except Exception:
            # This attempt's path is known; other stages are not adopted/deleted.
            pending.unlink(missing_ok=True)
            sync_directory(self._parent)
            raise

    # 返回已经完成文件及目录同步的连续前缀末序号。
    @property
    def committed_through(self) -> int:
        """Last prefix confirmed by successful file and directory synchronization."""
        return self._committed_through

    # 在已确认范围内生成观测截点，不推断后端是否已应用。
    def synced_cut(self, watermark: int | None = None) -> ObservationCut:
        """Snapshot a confirmed prefix without claiming SDK application.

        A lower cut permits a full baseline captured before the latest synced
        inputs. The caller owns the mapping from that baseline to source order.
        Unconfirmed publication never extends this upper bound.
        """
        watermark = self._committed_through if watermark is None else _uint64(watermark)
        if not self._baseline <= watermark <= self._committed_through:
            raise ValueError("cut must be inside the retained confirmed prefix")
        return ObservationCut(self._map_id, self._generation, watermark)

    # 复核目录权限与归属，按序校验批次并检查基线后的缺口或重叠，重建水位。
    def _refresh(self) -> list[_Batch]:
        for directory in (self._parent, self.directory):
            mode = directory.lstat().st_mode
            if not stat.S_ISDIR(mode) or mode & 0o077:
                raise JournalCorruption("journal directory ownership changed")
        with _regular_file(self.directory / ".owner") as stream:
            if stream.read(len(self._owner) + 1) != self._owner:
                raise JournalCorruption("journal ownership differs")
            os.fsync(stream.fileno())
        batches = []
        for path in sorted(self.directory.iterdir()):
            match = _BATCH_NAME.fullmatch(path.name)
            if match is not None:
                batches.append(self._read_batch(path, int(match[1]), int(match[2])))
        expected = self._baseline + 1
        previous = 0
        for batch in batches:
            if batch.first <= previous:
                raise JournalCorruption("overlapping journal batches")
            previous = batch.last
            if batch.last <= self._baseline:
                continue
            if batch.first > expected:
                raise JournalCorruption("missing journal batch")
            expected = batch.last + 1
        # Also resolves a prior publication whose directory fsync raised. No
        # confirmed watermark changes until this synchronization succeeds.
        sync_directory(self.directory)
        self._committed_through = max(self._baseline, previous)
        self._uncertain = None
        return batches

    # 用定宽首尾序号生成可按文件名排序的批次路径。
    def _batch_path(self, first: int, last: int) -> Path:
        return self.directory / f"{first:020d}-{last:020d}.batch"

    # 重新读取发布结果不确定的批次，确认同步后推进水位。
    def _resolve_uncertain(self) -> _Batch | None:
        if self._uncertain is None:
            return
        first, last = self._uncertain
        path = self._batch_path(first, last)
        try:
            path.lstat()
        except FileNotFoundError:
            self._uncertain = None
            return
        batch = self._read_batch(path, first, last)
        sync_directory(self.directory)
        self._committed_through = last
        self._uncertain = None
        return batch

    # 核对批次头、长度和摘要，按长度逐条解包并拒绝残余字节。
    def _read_batch(self, path: Path, named_first: int, named_last: int) -> _Batch:
        with _regular_file(path) as stream:
            header = stream.read(_HEADER_SIZE)
            if len(header) != _HEADER_SIZE:
                raise JournalCorruption("incomplete published journal header")
            magic, version, identity, first, last, count, length = _PREFIX.unpack(
                header[: _PREFIX.size]
            )
            if (
                magic != _MAGIC
                or version != _VERSION
                or identity != self._identity
                or first != named_first
                or last != named_last
                or not 1 <= first <= last <= _UINT64_MAX
                or count != last - first + 1
                or count > length // _LENGTH.size
                or length != os.fstat(stream.fileno()).st_size - _HEADER_SIZE
            ):
                raise JournalCorruption("invalid published journal metadata")
            body = stream.read(length)
            if len(body) != length or stream.read(1):
                raise JournalCorruption("incomplete published journal body")
            if sha256(header[: _PREFIX.size] + body).digest() != header[_PREFIX.size :]:
                raise JournalCorruption("journal checksum differs")
            records = []
            offset = 0
            for sequence in range(first, last + 1):
                if offset + _LENGTH.size > len(body):
                    raise JournalCorruption("missing journal record length")
                size = _LENGTH.unpack_from(body, offset)[0]
                offset += _LENGTH.size
                if size > len(body) - offset:
                    raise JournalCorruption("incomplete journal record")
                records.append(JournalRecord(sequence, body[offset : offset + size]))
                offset += size
            if offset != len(body):
                raise JournalCorruption("trailing journal record bytes")
            os.fsync(stream.fileno())
        return _Batch(path, first, last, tuple(records))

    # 只追加连续且容量允许的批次，重试时核对已存内容，发布并同步后确认。
    def append(self, first_sequence: int, payloads: Sequence[bytes]) -> AppendResult:
        """Synchronize one contiguous batch, or confirm an identical stored retry.

        ``created=False`` means the exact range/content already exists, not that
        SDK evidence was applied. A range already collected into the baseline
        cannot be content-checked and is rejected rather than appended again.
        """
        first = _uint64(first_sequence, zero=False)
        if (
            not isinstance(payloads, Sequence)
            or not payloads
            or any(type(payload) is not bytes for payload in payloads)
        ):
            raise ValueError("a batch requires opaque byte records")
        last = _uint64(first + len(payloads) - 1, zero=False)
        resolved = self._resolve_uncertain()
        target = self._batch_path(first, last)
        if first <= self._committed_through:
            try:
                target.lstat()
            except FileNotFoundError as error:
                raise JournalConflict("range has no retained exact batch") from error
            already_synced = resolved is not None and (resolved.first, resolved.last) == (
                first,
                last,
            )
            batch = resolved if already_synced else self._read_batch(target, first, last)
            assert batch is not None
            if any(
                record.payload != payload
                for record, payload in zip(batch.records, payloads, strict=True)
            ):
                raise JournalConflict("retry payload differs")
            if not already_synced:
                sync_directory(self.directory)
            return AppendResult(first, last, False)
        if first != self._committed_through + 1:
            raise JournalConflict("append must follow the confirmed sequence prefix")
        used = sum(path.lstat().st_size for path in self.directory.iterdir())
        used += sum(path.lstat().st_size for path in self._initial_stages())
        required = _HEADER_SIZE + len(payloads) * _LENGTH.size + sum(map(len, payloads))
        if used + required > self._max_bytes:
            raise JournalCapacityError("journal byte budget exhausted")
        values = tuple(payloads)
        body = b"".join(_LENGTH.pack(len(payload)) + payload for payload in values)
        prefix = _PREFIX.pack(_MAGIC, _VERSION, self._identity, first, last, len(values), len(body))
        content = prefix + sha256(prefix + body).digest() + body
        pending = self.directory / (".pending-" + uuid4().hex)
        descriptor = os.open(pending, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        published = False
        try:
            with os.fdopen(descriptor, "wb") as stream:
                _write_synced(stream, content)
            # An exclusive link publishes a whole synced inode without ever
            # replacing an existing file, unlike an overwriting POSIX rename.
            self._uncertain = (first, last)
            os.link(pending, target, follow_symlinks=False)
            published = True
            pending.unlink()
            sync_directory(self.directory)
        except Exception:
            if not published:
                try:
                    pending.unlink()
                    sync_directory(self.directory)
                except OSError:
                    pass
            raise
        self._committed_through = last
        self._uncertain = None
        return AppendResult(first, last, True)

    # 校验全量日志并返回指定水位之后的记录，拒绝早于基线的请求。
    def read_after(self, committed_baseline: int | None = None) -> tuple[JournalRecord, ...]:
        """Validate the entire published log, returning records beyond a baseline."""
        watermark = self._baseline if committed_baseline is None else _uint64(committed_baseline)
        if watermark < self._baseline:
            raise ValueError("baseline cannot precede already collected records")
        return tuple(
            record
            for batch in self._refresh()
            for record in batch.records
            if record.sequence > watermark
        )

    # 返回基线之后需要回放的批次，跨越基线的批次保留完整内容。
    def replay_batches(self) -> tuple[tuple[JournalRecord, ...], ...]:
        """Validate retained batches and preserve the whole batch crossing the baseline."""
        return tuple(batch.records for batch in self._refresh() if batch.last > self._baseline)

    # 只删除完全落在持久水位以内的批次，同步目录并返回删除数量。
    def collect(self, committed_baseline: int) -> int:
        """Remove only whole batches covered by an upper owner's durable baseline.

        This method cannot verify a database transaction. Its argument is an
        explicit caller attestation; never call it with an in-progress cut.
        The new baseline must also be supplied on reopen, including after a
        cleanup error. A crossing batch and all unknown/pending files remain.
        """
        watermark = _uint64(committed_baseline)
        batches = self._refresh()
        if not self._baseline <= watermark <= self._committed_through:
            raise ValueError("collection requires a known committed baseline watermark")
        self._baseline = watermark
        removed = 0
        for batch in batches:
            if batch.last <= watermark:
                batch.path.unlink()
                removed += 1
        sync_directory(self.directory)
        return removed

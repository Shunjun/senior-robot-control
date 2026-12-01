"""The query shape used on both authenticated cloud/vehicle log sockets."""

from typing import Literal

from pydantic import BaseModel, ConfigDict, Field

LOG_WIRE_BYTES = 5 * 1024 * 1024
Level = Literal["DEBUG", "INFO", "WARNING", "ERROR", "CRITICAL"]


class LogQuery(BaseModel):
    model_config = ConfigDict(frozen=True, extra="forbid", strict=True, allow_inf_nan=False)

    after: int = Field(default=0, ge=0, le=2**63 - 1)
    limit: int = Field(default=200, ge=1, le=200)
    levels: tuple[Level, ...] = Field(default=(), max_length=5)
    module: str | None = Field(default=None, max_length=128)
    request_id: str | None = Field(default=None, max_length=128)
    task_id: str | None = Field(default=None, max_length=128)
    since_utc: float | None = None
    until_utc: float | None = None


class LogRequest(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True)
    action: Literal["query", "download", "follow"]
    query: LogQuery


class LogEntry(BaseModel):
    model_config = ConfigDict(frozen=True, extra="forbid", strict=True, allow_inf_nan=False)
    sequence: int = 0
    kind: Literal["event", "gap"] = "event"
    level: Level = "INFO"
    module: str = "vehicle_logs"
    summary: str
    detail: str = ""
    fields_json: str = "{}"
    source_utc: float
    received_utc: float
    request_id: str | None = None
    task_id: str | None = None
    loss_reason: (
        Literal["queue_full", "oversize", "invalid", "storage_error", "restart_unknown"] | None
    ) = None
    loss_count: int | None = 0


class LogGap(BaseModel):
    model_config = ConfigDict(frozen=True, extra="forbid", strict=True, allow_inf_nan=False)
    reason: str
    count: int | None = None
    after: int | None = None
    through: int | None = None
    durable: bool = False


class LogPage(BaseModel):
    model_config = ConfigDict(frozen=True, extra="forbid", strict=True, allow_inf_nan=False)
    entries: tuple[LogEntry, ...] = ()
    gaps: tuple[LogGap, ...] = ()
    next_cursor: int
    high_water: int
    has_more: bool
    scanned: int = 0


class LogDownloadData(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True)
    data: str
    next_cursor: int
    has_more: bool
    gaps: list[LogGap]


class LogSuccess(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True)
    ok: Literal[True]
    data: LogPage | LogDownloadData


class LogFailure(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True)
    ok: Literal[False]
    data: None


class LogQueryRequest(LogRequest):
    action: Literal["query"]


class LogDownloadRequest(LogRequest):
    action: Literal["download"]


class LogFollowRequest(LogRequest):
    action: Literal["follow"]


class LogPageSuccess(LogSuccess):
    data: LogPage


class LogDownloadSuccess(LogSuccess):
    data: LogDownloadData


class AgentLogRequest(LogRequest):
    client: str


class AgentLogClose(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True)
    client: str
    action: Literal["close"]


class AgentLogSuccess(LogSuccess):
    client: str


class AgentLogFailure(LogFailure):
    client: str

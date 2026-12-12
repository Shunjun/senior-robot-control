"""Lightweight host-visible resource measurements from procfs."""

import asyncio
from pathlib import Path
from time import monotonic, time

from senior_contracts.snapshot import PerformancePayload


class Performance:
    """Keep the latest host CPU delta and available-memory measurement."""

    # 记录统计目录并初始化采样序号及 CPU 差分基线。
    def __init__(self, proc: Path = Path("/proc")) -> None:
        self._proc = proc
        self._sequence = 0
        self._previous: tuple[int, int, float] | None = None
        self.latest: PerformancePayload | None = None

    # 每秒在线程中采集一次系统指标，独立于连接上报。
    async def run(self) -> None:
        """Refresh counters independently of socket reports and control."""
        while True:
            self.latest = await asyncio.to_thread(self.sample)
            await asyncio.sleep(1.0)

    # 用相邻计数差计算 CPU 利用率，结合内存总量和可用量生成样本。
    def sample(self) -> PerformancePayload | None:
        """Read the two aggregate files once, with no process enumeration."""
        now = monotonic()
        cpu_count, totals = self._cpu()
        memory_total, memory_available = self._memory()
        previous = self._previous
        self._previous = (*totals, now) if totals is not None else None
        percent = interval = None
        if totals is not None and previous is not None:
            total_delta, idle_delta = totals[0] - previous[0], totals[1] - previous[1]
            if total_delta > 0 and 0 <= idle_delta <= total_delta and now > previous[2]:
                percent = 100 * (total_delta - idle_delta) / total_delta
                interval = now - previous[2]
        if totals is None and memory_total is None:
            return None
        self._sequence += 1
        return PerformancePayload(
            sequence=self._sequence,
            sampled_at=time(),
            interval_s=interval,
            cpu_count=cpu_count,
            cpu_percent=percent,
            memory_total_bytes=memory_total,
            modules=[],
            memory_used_bytes=memory_total - memory_available
            if memory_total is not None
            and memory_available is not None
            and memory_available <= memory_total
            else None,
        )

    # 解析系统 CPU 汇总计数和核心数，将空闲及等待时间合计。
    def _cpu(self) -> tuple[int, tuple[int, int] | None]:
        try:
            with (self._proc / "stat").open(encoding="ascii") as source:
                label, *fields = source.readline().split()
                # Linux already includes guest time in user/nice.
                counters = tuple(map(int, fields[:8]))
                count = 0
                for line in source:
                    if not line.startswith("cpu"):
                        break
                    count += 1
        except (OSError, ValueError):
            return 0, None
        if label != "cpu" or len(counters) < 4 or min(counters) < 0:
            return count, None
        return count, (sum(counters), sum(counters[3:5]))

    # 从内存统计中提取总量和可用量，缺项时保留空值。
    def _memory(self) -> tuple[int | None, int | None]:
        values: dict[str, int] = {}
        try:
            with (self._proc / "meminfo").open(encoding="ascii") as source:
                for line in source:
                    name, _, value = line.partition(":")
                    if name in {"MemTotal", "MemAvailable"}:
                        parts = value.split()
                        if (
                            len(parts) == 2
                            and parts[0].isascii()
                            and parts[0].isdecimal()
                            and parts[1] == "kB"
                        ):
                            values[name] = int(parts[0]) * 1024
                    if len(values) == 2:
                        break
        except (OSError, ValueError):
            return None, None
        return values.get("MemTotal") or None, values.get("MemAvailable")

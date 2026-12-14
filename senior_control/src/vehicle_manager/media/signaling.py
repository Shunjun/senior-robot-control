"""Bounded vehicle-side handling of video frames from the authenticated cloud link."""

import asyncio
import logging
from collections.abc import Awaitable, Callable

from senior_contracts.wire import (
    EmptyPayload,
    SdpPayload,
    VideoCandidateEnvelope,
    VideoCloseEnvelope,
    VideoEnvelope,
    VideoSdpEnvelope,
)

from vehicle_manager.media.stream import SessionDescription, VideoError, VideoLimits, VideoSession

logger = logging.getLogger("vehicle_manager.agent.runtime_bindings")


class VideoSignaling:
    """Own one viewer and its candidate queue for the life of an agent WebSocket."""

    def __init__(
        self,
        robot_id: str,
        epoch: int,
        *,
        send: Callable[[VideoEnvelope], Awaitable[None]],
        make_session: Callable[[], VideoSession | None],
        queue_factory: Callable[[str, int], asyncio.Queue[str]],
    ) -> None:
        self._queue_factory = queue_factory
        self._robot_id = robot_id
        self._epoch = epoch
        self._send = send
        self._make_session = make_session
        self._offer: VideoSdpEnvelope | None = None
        self._session: VideoSession | None = None
        self._task: asyncio.Task[None] | None = None
        self._tasks: set[asyncio.Task[None]] = set()
        self._refusal: asyncio.Task[None] | None = None
        self._candidates: asyncio.Queue[str] = self._new_queue()
        self._closed = False

    def _new_queue(self) -> asyncio.Queue[str]:
        return self._queue_factory("vision.signaling.candidates", VideoLimits().max_candidates)

    def submit(self, frame: VideoEnvelope) -> None:
        """Schedule negotiation separately from the command receive loop."""
        if (
            self._closed
            or frame.robot_id != self._robot_id
            or frame.connection_epoch != self._epoch
        ):
            return
        if isinstance(frame, VideoSdpEnvelope):
            if frame.type != "video.offer":
                return
            if self._offer is not None:
                if frame.session_id != self._offer.session_id:
                    if self._refusal is None or self._refusal.done():
                        self._refusal = asyncio.create_task(self._notify_closed(frame))
                    return
                if frame.seq <= self._offer.seq:
                    return
                # A newer offer supersedes the old one even if its close was lost.
                self._cancel_offer()
            self._offer = frame
            self._candidates = self._new_queue()
            self._task = asyncio.create_task(self._serve(frame, self._candidates))
            self._tasks.add(self._task)
            self._task.add_done_callback(self._tasks.discard)
        elif self._offer is not None and frame.session_id == self._offer.session_id:
            # //Compatible: the relay uses seq=0 on detach, and legacy browsers
            # may use a different request ID for each normal frame.
            relay_close = isinstance(frame, VideoCloseEnvelope) and frame.seq == 0
            if (
                relay_close or frame.session_id.startswith("video-")
            ) and frame.request_id != self._offer.request_id:
                return
            if not relay_close and frame.seq < self._offer.seq:
                return
            if isinstance(frame, VideoCloseEnvelope):
                self._cancel_offer()
            elif isinstance(frame, VideoCandidateEnvelope) and not self._candidates.full():
                self._candidates.put_nowait(frame.payload.candidate)

    def _cancel_offer(self) -> None:
        self._offer = None
        session, self._session = self._session, None
        # //Compatible: injected session implementations may expose only async close.
        retire = getattr(session, "retire", None)
        if retire is not None:
            retire()
        task, self._task = self._task, None
        if task is not None:
            task.cancel()

    def retire(self) -> None:
        """Stop accepting frames and cancel negotiation or media immediately."""
        self._closed = True
        if self._offer is not None:
            self._cancel_offer()
        if self._refusal is not None:
            self._refusal.cancel()

    async def close(self) -> None:
        self.retire()
        tasks = self._tasks | {task for task in (self._refusal,) if task is not None}
        if tasks:
            # A caller's cleanup deadline must not send a second cancellation into peer.close().
            await asyncio.wait(tasks)

    async def _serve(self, offer: VideoSdpEnvelope, candidates: asyncio.Queue[str]) -> None:
        session = None
        try:
            session = self._session = self._make_session()
            if session is None:
                await self._notify_closed(offer)
                return
            answer = await session.offer(
                self._robot_id, SessionDescription("offer", offer.payload.sdp)
            )
            if self._offer is not offer:
                return
            await self._send(
                VideoSdpEnvelope(
                    v=1,
                    robot_id=offer.robot_id,
                    session_id=offer.session_id,
                    connection_epoch=offer.connection_epoch,
                    request_id=offer.request_id,
                    seq=offer.seq,
                    expires_at=offer.expires_at,
                    type="video.answer",
                    payload=SdpPayload(sdp=answer.sdp),
                )
            )
            while self._offer is offer:
                candidate = await candidates.get()
                if self._offer is offer:
                    await session.add_ice_candidate(candidate)
        except (VideoError, ValueError) as error:
            logger.info("video session refused: %s", error)
            if self._offer is offer:
                await self._notify_closed(offer)
        except Exception:
            logger.warning("video signaling failed", exc_info=True)
            if self._offer is offer:
                await self._notify_closed(offer)
        finally:
            if self._task is asyncio.current_task():
                self._offer = None
                self._task = None
                self._session = None
            if session is not None:
                try:
                    await session.close()
                except Exception:
                    logger.warning("video peer cleanup failed", exc_info=True)

    async def _notify_closed(self, offer: VideoSdpEnvelope) -> None:
        try:
            await self._send(
                VideoCloseEnvelope(
                    v=1,
                    robot_id=offer.robot_id,
                    session_id=offer.session_id,
                    connection_epoch=offer.connection_epoch,
                    request_id=offer.request_id,
                    seq=offer.seq,
                    expires_at=offer.expires_at,
                    type="video.close",
                    payload=EmptyPayload(),
                )
            )
        except Exception:
            logger.warning("video close could not be sent", exc_info=True)

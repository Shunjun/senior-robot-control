"""Task 16 contract: authenticated video session, TURN credentials, no touch on the drive path.

Interface assumed by these tests:

* ``VideoSession(robot_id=, viewer=, source=, factory=, ...)`` is the vehicle-side session of
  one authenticated viewer. ``viewer`` carries the identity the cloud already verified on
  ``/ws/control`` (``role`` and the selected ``robot_id``). Nothing here opens a port.
* ``await session.offer(robot_id, SessionDescription)`` returns the answer, or raises
  ``VideoDenied`` / ``VideoUnavailable`` / ``VideoBusy`` / ``NoCommonCodec``.
* ``issue_turn_credentials(session_id, now)`` follows the coturn REST scheme
  (``use-auth-secret``): ``username = "<expiry>:<session_id>"``,
  ``credential = base64(HMAC-SHA1(secret, username))``.
* ``source`` is ``None`` when the robot has no camera. The session then reports
  ``unavailable`` and never produces a frame.
* Peers are built through an injected factory, so no ``aiortc`` import is needed here.
"""

from __future__ import annotations

import asyncio
import base64
import hashlib
import hmac
import json
import time
from dataclasses import dataclass, field
from types import SimpleNamespace

import pytest
from vehicle_manager.agent.supervisor import Supervisor
from vehicle_manager.media.stream import (
    NoCommonCodec,
    PeerRequest,
    PeerStats,
    SessionDescription,
    VideoBusy,
    VideoDenied,
    VideoLimits,
    VideoSession,
    VideoUnavailable,
    ViewerBudget,
    negotiate_codec,
)
from vehicle_manager.media.turn import (
    IceCredentials,
    TurnConfig,
    TurnCredentialIssuer,
    verify_turn_credentials,
)

from vehicle_core.image_frame import ImageFrame

SECRET = b"s" * 32
URLS = ("turn:turn.example.test:3478?transport=udp", "turns:turn.example.test:5349")

OFFER_SDP = (
    "v=0\r\no=- 1 2 IN IP4 127.0.0.1\r\ns=-\r\nt=0 0\r\n"
    "m=audio 9 UDP/TLS/RTP/SAVPF 111\r\na=rtpmap:111 opus/48000/2\r\n"
    "m=video 9 UDP/TLS/RTP/SAVPF {payloads}\r\n{maps}"
)


def video_offer(*codecs: str) -> SessionDescription:
    payloads = " ".join(str(96 + i) for i in range(len(codecs)))
    maps = "".join(f"a=rtpmap:{96 + i} {name}/90000\r\n" for i, name in enumerate(codecs))
    return SessionDescription("offer", OFFER_SDP.format(payloads=payloads, maps=maps))


def rgb_frame(stamp: float) -> ImageFrame:
    return ImageFrame(stamp=stamp, width=1, height=1, encoding="rgb8", data=b"\x01\x02\x03")


# ------------------------------------------------------------------------------- fakes


@dataclass
class Viewer:
    role: str
    robot_id: str


class FakeClock:
    def __init__(self, now: float = 1000.0) -> None:
        self.now = now

    def __call__(self) -> float:
        return self.now


class FakeSource:
    def __init__(self) -> None:
        self._frames: asyncio.Queue[ImageFrame] = asyncio.Queue()

    def feed(self, frame: ImageFrame) -> None:
        self._frames.put_nowait(frame)

    async def next_frame(self, timeout: float) -> ImageFrame | None:
        try:
            return await asyncio.wait_for(self._frames.get(), timeout)
        except asyncio.TimeoutError:
            return None


class FakePeer:
    def __init__(self, factory: FakePeerFactory, request: PeerRequest) -> None:
        self.factory = factory
        self.request = request
        self.pushed: list[ImageFrame] = []
        self.candidates: list[str] = []
        self.connection_state = "connected"
        self.bytes_sent = 0
        self.open = True
        self.retired = False

    def retire(self) -> None:
        self.retired = True

    async def accept_offer(self, offer: SessionDescription) -> SessionDescription:
        return SessionDescription("answer", f"answer-for-{self.request.codec}")

    async def add_remote_candidate(self, candidate: str) -> None:
        self.candidates.append(candidate)

    async def push(self, frame: ImageFrame) -> None:
        if self.factory.congested:
            await asyncio.Event().wait()
        self.pushed.append(frame)

    async def stats(self) -> PeerStats:
        return PeerStats(self.connection_state, self.bytes_sent)

    async def close(self) -> None:
        if self.open:
            self.open = False
            self.factory.encoders -= 1


@dataclass
class FakePeerFactory:
    encoders: int = 0
    opened: int = 0
    congested: bool = False
    peers: list[FakePeer] = field(default_factory=list)

    async def open(self, request: PeerRequest) -> FakePeer:
        self.encoders += 1
        self.opened += 1
        peer = FakePeer(self, request)
        self.peers.append(peer)
        return peer


def make_session(
    *,
    viewer: Viewer | None = None,
    source: FakeSource | None | str = "default",
    factory: FakePeerFactory | None = None,
    clock: FakeClock | None = None,
    limits: VideoLimits | None = None,
    budget: ViewerBudget | None = None,
    turn: TurnCredentialIssuer | None = None,
    relay_only: bool = False,
) -> tuple[VideoSession, FakePeerFactory, FakeSource | None, FakeClock]:
    factory = factory or FakePeerFactory()
    clock = clock or FakeClock()
    camera = FakeSource() if source == "default" else source
    assert not isinstance(camera, str)
    session = VideoSession(
        robot_id="robot-a",
        viewer=viewer or Viewer("control", "robot-a"),
        source=camera,
        factory=factory,
        limits=limits or VideoLimits(frame_poll_ms=10, push_timeout_ms=50),
        budget=budget,
        turn=turn,
        now=clock,
        relay_only=relay_only,
    )
    return session, factory, camera, clock


# -------------------------------------------------------------------------- authorization


async def test_unselected_robot_stream_denied() -> None:
    session, factory, _, _ = make_session()
    with pytest.raises(VideoDenied):
        await session.offer("robot-b", video_offer("VP8"))
    assert factory.opened == 0

    other_selection, factory2, _, _ = make_session(viewer=Viewer("control", "robot-b"))
    with pytest.raises(VideoDenied):
        await other_selection.offer("robot-a", video_offer("VP8"))
    assert factory2.opened == 0

    device_socket, factory3, _, _ = make_session(viewer=Viewer("agent", "robot-a"))
    with pytest.raises(VideoDenied):
        await device_socket.offer("robot-a", video_offer("VP8"))
    assert factory3.opened == 0

    with pytest.raises(VideoDenied):
        await other_selection.add_ice_candidate("candidate:1 1 udp 1 10.0.0.1 9 typ host")
    with pytest.raises(VideoDenied):
        other_selection.turn_credentials(1000)
    await session.close()


async def test_hub_controller_selection_gates_video() -> None:
    pytest.importorskip("fastapi")
    from cloud.limits import CloudLimits
    from cloud.runtime_relay import Hub

    hub = Hub(CloudLimits())
    controller = hub.attach_controller("robot-a", "session-hash")
    assert controller is not None
    allowed, factory, _, _ = make_session(viewer=controller)  # type: ignore[arg-type]
    answer = await allowed.offer("robot-a", video_offer("VP8"))
    assert answer.type == "answer"
    with pytest.raises(VideoDenied):
        await allowed.offer("robot-b", video_offer("VP8"))
    await allowed.close()
    assert factory.encoders == 0

    agent = hub.attach_agent("robot-a")
    device, factory2, _, _ = make_session(viewer=agent)  # type: ignore[arg-type]
    with pytest.raises(VideoDenied):
        await device.offer("robot-a", video_offer("VP8"))
    assert factory2.opened == 0


# ------------------------------------------------------------------------------- TURN


def test_turn_credentials_expire() -> None:
    issuer = TurnCredentialIssuer(TurnConfig(urls=URLS, secret=SECRET, ttl_seconds=600))
    creds = issuer.issue_turn_credentials("session-1", 1000)
    assert isinstance(creds, IceCredentials)
    assert creds.urls == URLS
    assert creds.expires_at == 1600
    assert creds.username == "1600:session-1"
    expected = base64.b64encode(
        hmac.new(SECRET, creds.username.encode(), hashlib.sha1).digest()
    ).decode()
    assert creds.credential == expected

    assert verify_turn_credentials(creds.username, creds.credential, 1000, SECRET)
    assert verify_turn_credentials(creds.username, creds.credential, 1599, SECRET)
    assert not verify_turn_credentials(creds.username, creds.credential, 1600, SECRET)
    assert not verify_turn_credentials(creds.username, creds.credential, 9999, SECRET)
    assert not verify_turn_credentials("1700:session-1", creds.credential, 1000, SECRET)
    assert not verify_turn_credentials(creds.username, creds.credential, 1000, b"t" * 32)
    assert not verify_turn_credentials("session-1", creds.credential, 1000, SECRET)

    later = issuer.issue_turn_credentials("session-1", 5000)
    assert later.expires_at == 5600
    assert later.credential != creds.credential
    assert "secret" not in repr(creds) and creds.credential not in repr(creds)

    with pytest.raises(ValueError):
        issuer.issue_turn_credentials("bad:id", 1000)
    with pytest.raises(ValueError):
        TurnConfig(urls=URLS, secret=b"short")
    with pytest.raises(ValueError):
        TurnConfig(urls=("http://x",), secret=SECRET)
    with pytest.raises(ValueError):
        TurnConfig(urls=URLS, secret=SECRET, ttl_seconds=10**6)


async def test_session_hands_out_credentials_for_an_opaque_session_id() -> None:
    issuer = TurnCredentialIssuer(TurnConfig(urls=URLS, secret=SECRET, ttl_seconds=600))
    session, factory, _, clock = make_session(turn=issuer, relay_only=True)
    creds = session.turn_credentials(int(clock.now))
    assert creds.expires_at == 1600
    assert creds.relay_only is True
    assert "session-hash" not in creds.username
    assert creds.username.split(":", 1)[1] == session.session_id
    await session.offer("robot-a", video_offer("VP8"))
    request = factory.peers[0].request
    assert request.ice is not None and request.ice.urls == URLS
    assert request.relay_only is True
    await session.close()


# --------------------------------------------------------------------------- congestion


async def test_congested_video_keeps_heartbeat_and_stop() -> None:
    session, factory, source, clock = make_session(factory=FakePeerFactory(congested=True))
    assert source is not None
    await session.offer("robot-a", video_offer("VP8"))

    beats = 0

    async def heartbeat() -> None:
        nonlocal beats
        beats += 1

    async def ros(name: str) -> None:
        return None

    supervisor = Supervisor(
        send_heartbeat=heartbeat,
        call_ros=ros,
        heartbeat_ms=10,
    )
    async with supervisor:
        for index in range(300):
            source.feed(rgb_frame(clock.now + index * 0.001))
            if index % 50 == 0:
                await asyncio.sleep(0.01)
        beats_before = beats
        await asyncio.sleep(0.2)

        assert beats > beats_before  # heartbeat kept running under congestion
        await asyncio.sleep(0.05)

    status = await session.status()
    assert status.frames_sent == 0
    assert status.frames_dropped > 0
    assert status.buffered_frames <= 1  # one latest frame, never a growing backlog
    assert factory.peers[0].pushed == []
    await session.close()
    assert factory.encoders == 0


# ------------------------------------------------------------------------------ camera


async def test_no_camera_returns_unavailable() -> None:
    session, factory, _, _ = make_session(source=None)
    assert (await session.status()).state == "unavailable"
    with pytest.raises(VideoUnavailable):
        await session.offer("robot-a", video_offer("VP8"))
    status = await session.status()
    assert status.state == "unavailable"
    assert status.reason == "no_camera"
    assert status.frame_age_s is None
    assert status.frames_sent == 0
    assert factory.opened == 0
    await session.close()


async def test_frame_age_is_measured_not_assumed() -> None:
    session, factory, source, clock = make_session()
    assert source is not None
    await session.offer("robot-a", video_offer("VP8"))
    assert (await session.status()).state == "stalled"  # connected, no frame seen yet
    assert (await session.status()).frame_age_s is None

    source.feed(rgb_frame(clock.now - 0.25))
    await asyncio.sleep(0.1)
    status = await session.status()
    assert status.state == "live"
    assert status.frame_age_s == pytest.approx(0.25)
    assert status.frames_sent == 1

    clock.now += 10.0
    status = await session.status()
    assert status.state == "stalled"
    assert status.frame_age_s == pytest.approx(10.25)

    source.feed(rgb_frame(clock.now - 30.0))  # a stale frame is not forwarded as live
    await asyncio.sleep(0.1)
    assert (await session.status()).frames_sent == 1
    await session.close()


async def test_relay_failure_reports_state_without_video() -> None:
    session, factory, _, _ = make_session(relay_only=True)
    await session.offer("robot-a", video_offer("VP8"))
    factory.peers[0].connection_state = "failed"
    status = await session.status()
    assert status.state == "relay_failed"
    assert status.frames_sent == 0
    await session.close()


def test_ros_camera_strips_padding_and_recovers_from_source_clock_rollback() -> None:
    from senior_sensor_ingress.ros_video import RosCameraSource

    clock = SimpleNamespace(nanoseconds=100 * 10**9)
    node = SimpleNamespace(get_clock=lambda: SimpleNamespace(now=lambda: clock))
    source = RosCameraSource("/camera/color/image_raw", frame_factory=ImageFrame)
    data = b"\x01\x02\x03" + bytes(256) + b"\x04\x05\x06" + bytes(256)
    image = SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=100, nanosec=0)),
        width=1,
        height=2,
        step=259,
        encoding="rgb8",
        data=data,
    )
    source._receive(image, node)
    frame = source._latest
    assert frame is not None
    assert frame.data == b"\x01\x02\x03\x04\x05\x06"

    clock.nanoseconds = 50 * 10**9
    source._receive(image, node)
    assert source._latest is frame
    image.header.stamp.sec = 50
    image.encoding = "16UC1"
    source._receive(image, node)
    assert source._latest is frame
    image.encoding = "rgb8"
    source._receive(image, node)
    assert source._latest is not frame


async def test_independent_video_binding_opens_only_rgb_and_closes_its_owners(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    from senior_sensor_ingress import ros_video

    from minimal_vehicle import media

    events = []

    class Source:
        def __init__(self, topic, *, frame_factory):
            assert frame_factory is ImageFrame
            events.append(topic)

        async def close(self):
            events.append("source closed")

    class Factory:
        def close(self):
            events.append("encoder closed")

    monkeypatch.setattr(ros_video, "RosCameraSource", Source)
    monkeypatch.setattr(media, "AiortcPeerFactory", Factory)
    monkeypatch.setattr(media, "find_spec", lambda _: None)
    binding = media.VehicleVideo("robot-a")
    assert binding.session() is None
    assert events == []
    monkeypatch.setattr(media, "find_spec", lambda _: object())
    session = binding.session()
    assert session is not None
    await session.close()
    assert events == ["/camera/color/image_raw", "source closed", "encoder closed"]


# --------------------------------------------------------------------- close and limits


async def test_session_close_releases_encoder() -> None:
    budget = ViewerBudget(1)
    session, factory, source, clock = make_session(budget=budget)
    assert source is not None
    await session.offer("robot-a", video_offer("VP8"))
    source.feed(rgb_frame(clock.now))
    await asyncio.sleep(0.1)
    assert factory.encoders == 1
    assert budget.active == 1

    await session.close()
    assert factory.encoders == 0
    assert budget.active == 0
    await session.close()  # idempotent
    assert factory.encoders == 0
    assert (await session.status()).state == "closed"
    with pytest.raises(VideoDenied):
        await session.offer("robot-a", video_offer("VP8"))
    source.feed(rgb_frame(clock.now))
    await asyncio.sleep(0.05)
    assert len(factory.peers[0].pushed) <= 1  # nothing is pushed after close


async def test_viewer_limit_and_single_peer_per_session() -> None:
    budget = ViewerBudget(1)
    first, factory, _, _ = make_session(budget=budget)
    second, _, _, _ = make_session(budget=budget, factory=factory)
    await first.offer("robot-a", video_offer("VP8"))
    with pytest.raises(VideoBusy):
        await first.offer("robot-a", video_offer("VP8"))
    with pytest.raises(VideoBusy):
        await second.offer("robot-a", video_offer("VP8"))
    assert factory.opened == 1
    await first.close()
    await second.offer("robot-a", video_offer("VP8"))
    assert budget.active == 1
    await second.close()
    assert budget.active == 0 and factory.encoders == 0


async def test_failed_negotiation_releases_everything() -> None:
    budget = ViewerBudget(1)
    session, factory, _, _ = make_session(budget=budget)

    async def broken(offer: SessionDescription) -> SessionDescription:
        raise RuntimeError("dtls failed")

    original_open = factory.open

    async def open_broken(request: PeerRequest) -> FakePeer:
        peer = await original_open(request)
        peer.accept_offer = broken  # type: ignore[method-assign]
        return peer

    factory.open = open_broken  # type: ignore[method-assign]
    with pytest.raises(RuntimeError):
        await session.offer("robot-a", video_offer("VP8"))
    assert factory.encoders == 0
    assert budget.active == 0
    await session.close()


# --------------------------------------------------------------------- codecs and bounds


def test_codec_follows_what_the_client_actually_offers() -> None:
    assert negotiate_codec(video_offer("H264").sdp) == "H264"
    assert negotiate_codec(video_offer("VP9", "VP8").sdp) == "VP8"
    assert negotiate_codec(video_offer("H264", "VP8").sdp) == "VP8"  # server preference
    assert negotiate_codec(video_offer("h264").sdp) == "H264"
    # An audio-only codec list never counts as video.
    with pytest.raises(NoCommonCodec):
        negotiate_codec(video_offer("AV1", "VP9").sdp)
    audio_only = "v=0\r\nm=audio 9 UDP/TLS/RTP/SAVPF 111\r\na=rtpmap:111 VP8/48000\r\n"
    with pytest.raises(NoCommonCodec):
        negotiate_codec(audio_only)


async def test_negotiated_codec_and_bitrate_cap_reach_the_peer() -> None:
    limits = VideoLimits(max_bitrate_bps=800_000, frame_poll_ms=10, push_timeout_ms=50)
    session, factory, _, _ = make_session(limits=limits)
    answer = await session.offer("robot-a", video_offer("H264"))
    request = factory.peers[0].request
    assert request.codec == "H264"
    assert request.max_bitrate_bps == 800_000
    assert answer.sdp == "answer-for-H264"
    await session.close()

    unsupported, factory2, _, _ = make_session()
    with pytest.raises(NoCommonCodec):
        await unsupported.offer("robot-a", video_offer("AV1"))
    assert factory2.opened == 0


async def test_offer_and_candidates_are_bounded() -> None:
    limits = VideoLimits(max_sdp_bytes=2048, max_candidates=2, frame_poll_ms=10, push_timeout_ms=50)
    session, factory, _, _ = make_session(limits=limits)
    huge = SessionDescription("offer", video_offer("VP8").sdp + "a=x:" + "y" * 4096 + "\r\n")
    with pytest.raises(ValueError):
        await session.offer("robot-a", huge)
    with pytest.raises(ValueError):
        await session.offer("robot-a", SessionDescription("answer", video_offer("VP8").sdp))
    assert factory.opened == 0

    with pytest.raises(VideoDenied):
        await session.add_ice_candidate("candidate:1 1 udp 1 10.0.0.1 9 typ host")  # no peer yet
    await session.offer("robot-a", video_offer("VP8"))
    await session.add_ice_candidate("candidate:1 1 udp 1 10.0.0.1 9 typ host")
    await session.add_ice_candidate("candidate:2 1 udp 1 10.0.0.2 9 typ relay")
    with pytest.raises(ValueError):
        await session.add_ice_candidate("candidate:3 1 udp 1 10.0.0.3 9 typ host")
    with pytest.raises(ValueError):
        await session.add_ice_candidate("x" * 600)
    assert len(factory.peers[0].candidates) == 2
    await session.close()


async def test_relay_only_ignores_non_relay_remote_candidates() -> None:
    session, factory, _, _ = make_session(relay_only=True)
    await session.offer("robot-a", video_offer("VP8"))
    try:
        await session.add_ice_candidate("candidate:1 1 udp 1 10.0.0.1 9 typ host")
        await session.add_ice_candidate("candidate:3 1 udp 1 10.0.0.1 9 typ relayfake")
        await session.add_ice_candidate("candidate:4 1 udp 1 10.0.0.1 9 typ host typ relay")
        await session.add_ice_candidate("candidate:2 1 udp 1 203.0.113.5 9 typ relay")
        assert factory.peers[0].candidates == ["candidate:2 1 udp 1 203.0.113.5 9 typ relay"]
    finally:
        await session.close()


# ------------------------------------------------------------------------ optional aiortc


def test_aiortc_is_not_imported_with_the_package() -> None:
    import subprocess
    import sys

    code = (
        "import sys, senior_perception.vision, vehicle_manager.media.stream, "
        "vehicle_manager.media.turn; "
        "assert not any(n == 'aiortc' or n.startswith('aiortc.') for n in sys.modules)"
    )
    result = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True)
    assert result.returncode == 0, result.stderr


async def test_encode_work_does_not_block_the_session_loop() -> None:
    from vehicle_manager.media.stream import _EncodeLoop

    encode = _EncodeLoop()

    async def block() -> None:
        time.sleep(0.25)

    async def watcher() -> float:
        await asyncio.sleep(0.05)
        return time.monotonic()

    try:
        started = time.monotonic()
        _blocked, seen = await asyncio.gather(encode.submit(block()), watcher())
        assert seen - started < 0.15
    finally:
        encode.close()


async def test_missing_aiortc_reports_unavailable(monkeypatch: pytest.MonkeyPatch) -> None:
    import sys

    from vehicle_manager.media.stream import AiortcPeerFactory

    monkeypatch.setitem(sys.modules, "aiortc", None)  # makes `import aiortc` raise ImportError
    factory = AiortcPeerFactory()
    try:
        with pytest.raises(VideoUnavailable) as raised:
            await factory.open(PeerRequest("VP8", 1_000_000, None, False))
        assert raised.value.reason == "aiortc_not_installed"
    finally:
        factory.close()


@pytest.mark.parametrize("line_end", ["\r\n", "\n"])
@pytest.mark.parametrize("relay_only", [True, False])
async def test_aiortc_applies_only_relay_candidates_in_relay_only_offer(
    line_end: str, relay_only: bool
) -> None:
    from vehicle_manager.media.stream import _AiortcPeer

    host = "a=candidate:host 1 UDP 1 10.0.0.1 9000 typ host"
    relay = "a=candidate:relay 1 UDP 1 192.0.2.1 9000 typ relay"
    incomplete_type = "a=candidate:other 1 UDP 1 192.0.2.2 9000 typ relayfake"
    beginning = ["v=0", "m=video 9 UDP/TLS/RTP/SAVPF 96"]
    ending = ["a=end-of-candidates", ""]
    offer = line_end.join([*beginning, host, relay, incomplete_type, *ending])
    expected = line_end.join([*beginning, relay, *ending]) if relay_only else offer

    class Peer:
        localDescription = SimpleNamespace(sdp=offer)

        def addTransceiver(self, track: object, *, direction: str) -> SimpleNamespace:
            return SimpleNamespace(setCodecPreferences=lambda _: None)

        async def setRemoteDescription(self, description: SimpleNamespace) -> None:
            assert description.sdp == expected

        async def createAnswer(self) -> object:
            return self.localDescription

        async def setLocalDescription(self, description: object) -> None:
            pass

    aiortc = SimpleNamespace(
        RTCRtpSender=SimpleNamespace(getCapabilities=lambda _: SimpleNamespace(codecs=[])),
        RTCSessionDescription=SimpleNamespace,
    )
    peer = _AiortcPeer(aiortc, Peer(), object(), PeerRequest("VP8", 1_500_000, None, relay_only))
    answer = await peer.accept_offer(SessionDescription("offer", offer))
    assert answer.sdp == expected


async def test_aiortc_loopback_delivers_a_real_frame() -> None:
    """Runs only where the `video` extra is installed; uses local sockets, no server."""
    aiortc = pytest.importorskip("aiortc")
    from vehicle_manager.media.stream import AiortcPeerFactory

    class Camera:
        async def next_frame(self, timeout: float) -> ImageFrame | None:
            await asyncio.sleep(0.05)
            return ImageFrame(time.time(), 64, 48, "rgb8", bytes([200, 10, 10]) * 64 * 48)

    factory = AiortcPeerFactory()
    session = VideoSession(
        robot_id="robot-a",
        viewer=Viewer("control", "robot-a"),
        source=Camera(),
        factory=factory,
    )
    client = aiortc.RTCPeerConnection(aiortc.RTCConfiguration(iceServers=[]))
    client.addTransceiver("video", direction="recvonly")
    arrived: asyncio.Future[tuple[int, int]] = asyncio.get_running_loop().create_future()

    @client.on("track")  # type: ignore[untyped-decorator]
    def on_track(track: object) -> None:
        async def read() -> None:
            frame = await track.recv()  # type: ignore[attr-defined]
            arrived.set_result((frame.width, frame.height))

        asyncio.ensure_future(read())

    try:
        await client.setLocalDescription(await client.createOffer())
        offer = SessionDescription("offer", client.localDescription.sdp)
        answer = await session.offer("robot-a", offer)
        assert "H264" not in answer.sdp  # only the negotiated codec is answered
        await client.setRemoteDescription(aiortc.RTCSessionDescription(answer.sdp, "answer"))
        assert await asyncio.wait_for(arrived, 20) == (64, 48)
        assert (await session.status()).state == "live"
    finally:
        await session.close()
        await client.close()
        factory.close()


# ------------------------------------------------------------------- signaling on the wire
#
# Signaling rides the sockets the cloud already authenticated. The tests below drive the real
# `Hub` with the frames a browser and the vehicle would send; no port, client or camera exists.


def wire_frame(kind: str, payload: dict[str, object], **changes: object) -> bytes:
    import json

    data: dict[str, object] = {
        "v": 1,
        "type": kind,
        "robot_id": "robot-a",
        "session_id": "viewer-1",
        "connection_epoch": 1,
        "request_id": f"{kind}-1",
        "seq": 1,
        "expires_at": 9e9,
        "payload": payload,
    }
    data.update(changes)
    return json.dumps(data).encode()


def offer_frame(**changes: object) -> bytes:
    return wire_frame("video.offer", {"sdp": video_offer("VP8").sdp}, **changes)


def answer_frame(offer: bytes, sdp: str) -> bytes:
    """Echo the original offer metadata, as the actual VideoSignaling does."""
    import json

    metadata = json.loads(offer)
    return wire_frame(
        "video.answer",
        {"sdp": sdp},
        **{
            key: metadata[key]
            for key in (
                "robot_id",
                "session_id",
                "connection_epoch",
                "request_id",
                "seq",
                "expires_at",
            )
        },
    )


def candidate_frame(kind: str = "video.candidate", **changes: object) -> bytes:
    return wire_frame(kind, {"candidate": "candidate:1 1 udp 1 10.0.0.1 9 typ host"}, **changes)


async def test_vehicle_signaling_answers_offer_and_closes_peer_with_link() -> None:
    from senior_contracts.wire import VideoSdpEnvelope, validate_frame
    from vehicle_manager.agent.runtime_bindings import VideoSignaling

    sent: asyncio.Queue[VideoSdpEnvelope] = asyncio.Queue()

    async def send(frame):
        await sent.put(frame)

    session, factory, _, _ = make_session()
    signaling = VideoSignaling("robot-a", 1, send=send, make_session=lambda: session)
    offer = validate_frame(offer_frame(), "robot-a")
    assert isinstance(offer, VideoSdpEnvelope)
    try:
        signaling.submit(offer)
        reply = await asyncio.wait_for(sent.get(), 1)
        assert reply.type == "video.answer"
        assert reply.payload.sdp == "answer-for-VP8"
        assert reply.session_id == offer.session_id
        assert reply.request_id == offer.request_id
    finally:
        await signaling.close()
    assert factory.encoders == 0


async def test_vehicle_signaling_refuses_a_second_viewer_without_releasing_the_first() -> None:
    from senior_contracts.wire import VideoEnvelope, VideoSdpEnvelope, validate_frame
    from vehicle_manager.agent.runtime_bindings import VideoSignaling

    sent: asyncio.Queue[VideoEnvelope] = asyncio.Queue()
    session, factory, _, _ = make_session()
    signaling = VideoSignaling("robot-a", 1, send=sent.put, make_session=lambda: session)
    first = validate_frame(offer_frame(), "robot-a")
    second = validate_frame(offer_frame(session_id="second"), "robot-a")
    assert isinstance(first, VideoSdpEnvelope)
    assert isinstance(second, VideoSdpEnvelope)
    try:
        signaling.submit(first)
        assert (await asyncio.wait_for(sent.get(), 1)).type == "video.answer"
        signaling.submit(second)
        reply = await asyncio.wait_for(sent.get(), 1)
        assert reply.type == "video.close"
        assert reply.session_id == "second"
        assert factory.encoders == 1
    finally:
        await signaling.close()
    assert factory.encoders == 0


async def test_vehicle_signaling_closes_offer_when_no_camera_is_available() -> None:
    from senior_contracts.wire import VideoCloseEnvelope, VideoSdpEnvelope, validate_frame
    from vehicle_manager.agent.runtime_bindings import VideoSignaling

    sent: asyncio.Queue[VideoCloseEnvelope] = asyncio.Queue()

    async def send(frame):
        await sent.put(frame)

    session, factory, _, _ = make_session(source=None)
    signaling = VideoSignaling("robot-a", 1, send=send, make_session=lambda: session)
    offer = validate_frame(offer_frame(), "robot-a")
    assert isinstance(offer, VideoSdpEnvelope)
    try:
        signaling.submit(offer)
        reply = await asyncio.wait_for(sent.get(), 1)
        assert reply.type == "video.close"
        assert reply.session_id == offer.session_id
        assert reply.request_id == offer.request_id
    finally:
        await signaling.close()
    assert factory.opened == 0


def stop_frame() -> bytes:
    return wire_frame("drive.stop", {})


def drain_outbox(connection: object) -> list[bytes]:
    from cloud.relay import Outbox

    outbox = connection.outbox  # type: ignore[attr-defined]
    assert isinstance(outbox, Outbox)
    items = [item for kind, item in list(outbox._items) if kind != "control.connection"]
    return items


async def settle(condition: object) -> None:
    for _ in range(100):
        if condition():  # type: ignore[operator]
            return
        await asyncio.sleep(0.01)


class WireRig:
    def __init__(self, outbox_frames: int = 32) -> None:
        from cloud.limits import CloudLimits
        from cloud.runtime_relay import Hub

        self.hub = Hub(CloudLimits(outbox_frames=outbox_frames))
        controller = self.hub.attach_controller("robot-a", "session-hash")
        assert controller is not None
        self.controller = controller
        self.agent = self.hub.attach_agent("robot-a")
        kind, _ = self.controller.outbox._items.popleft()
        assert kind == "control.connection"


async def test_video_offer_on_control_connection_is_accepted_not_closed() -> None:
    pytest.importorskip("fastapi")
    rig = WireRig()
    offer = offer_frame()

    rig.hub.handle_control_frame(rig.controller, offer)
    rig.hub.handle_control_frame(rig.controller, candidate_frame())

    assert not rig.controller.outbox.closed  # an unknown frame used to close with 1007
    assert not rig.agent.outbox.closed
    assert drain_outbox(rig.agent)[0] == offer
    assert len(drain_outbox(rig.agent)) == 2
    assert drain_outbox(rig.controller) == []  # no error answer either

    answer = answer_frame(offer, "answer-for-VP8")
    rig.hub.handle_agent_frame(rig.agent, answer)
    candidate = candidate_frame(connection_epoch=1, request_id="video.offer-1")
    rig.hub.handle_agent_frame(rig.agent, candidate)
    assert not rig.agent.outbox.closed
    assert drain_outbox(rig.controller) == [answer, candidate]


async def test_video_answer_reaches_only_the_viewer_that_offered() -> None:
    pytest.importorskip("fastapi")
    rig = WireRig()
    bystander = rig.hub.attach_controller("robot-a", "other-session-hash")
    assert bystander is not None
    kind, _ = bystander.outbox._items.popleft()
    assert kind == "control.connection"
    offer = offer_frame()
    rig.hub.handle_control_frame(rig.controller, offer)
    rig.hub.handle_agent_frame(
        rig.agent,
        answer_frame(offer, "a"),
    )
    assert len(drain_outbox(rig.controller)) == 1
    assert drain_outbox(bystander) == []
    assert not bystander.outbox.closed


async def test_same_login_video_takeover_retires_the_old_socket_only_for_video() -> None:
    pytest.importorskip("fastapi")
    rig = WireRig()
    replacement = rig.hub.attach_controller("robot-a", "session-hash")
    bystander = rig.hub.attach_controller("robot-a", "different-login")
    assert replacement is not None and bystander is not None
    first = offer_frame(session_id="video-original", request_id="old", seq=10)
    current = offer_frame(session_id="video-refreshed", request_id="new")
    rig.hub.handle_control_frame(rig.controller, first)
    assert await rig.agent.outbox.get() == first
    rig.hub.handle_agent_frame(rig.agent, answer_frame(first, "queued before takeover"))

    rig.hub.handle_control_frame(bystander, current)
    assert rig.agent.outbox.pending == 0
    assert not bystander.outbox.closed

    rig.hub.handle_control_frame(replacement, current)
    frames = drain_outbox(rig.agent)
    assert len(frames) == 2
    retirement = json.loads(frames[0])
    assert (retirement["type"], retirement["request_id"], retirement["seq"]) == (
        "video.close",
        "old",
        0,
    )
    assert frames[1] == current
    assert drain_outbox(rig.controller) == [frames[0]]

    rig.hub.handle_control_frame(
        rig.controller, offer_frame(session_id="video-original", request_id="reclaim", seq=11)
    )
    rig.hub.handle_control_frame(
        rig.controller, wire_frame("video.close", {}, session_id="video-original", seq=12)
    )
    rig.hub.handle_control_frame(replacement, candidate_frame(session_id="viewer-1", seq=12))
    rig.hub.handle_control_frame(
        replacement, candidate_frame(session_id="video-refreshed", request_id="old", seq=13)
    )
    rig.hub.handle_agent_frame(rig.agent, answer_frame(first, "late"))
    rig.hub.handle_agent_frame(
        rig.agent, candidate_frame(session_id="video-refreshed", request_id="old")
    )
    answer = answer_frame(current, "current")
    rig.hub.handle_agent_frame(rig.agent, answer)
    received = drain_outbox(replacement)
    assert [json.loads(frame)["type"] for frame in received] == [
        "response",
        "response",
        "video.answer",
    ]
    assert received[-1] == answer
    assert not rig.controller.outbox.closed
    rig.hub.detach(rig.controller)
    assert drain_outbox(rig.agent) == frames


async def test_takeover_queue_refusal_keeps_the_old_viewer() -> None:
    pytest.importorskip("fastapi")
    rig = WireRig(outbox_frames=2)
    replacement = rig.hub.attach_controller("robot-a", "session-hash")
    assert replacement is not None
    first = offer_frame()
    rig.hub.handle_control_frame(rig.controller, first)
    assert await rig.agent.outbox.get() == first
    assert rig.agent.outbox.put(b"heartbeat", "heartbeat")
    current = offer_frame(session_id="refreshed", request_id="new")
    rig.hub.handle_control_frame(replacement, current)
    assert drain_outbox(rig.agent) == [b"heartbeat"]
    assert not replacement.outbox.closed

    answer = answer_frame(first, "still active")
    rig.hub.handle_agent_frame(rig.agent, answer)
    assert drain_outbox(rig.controller) == [answer]
    assert await rig.agent.outbox.get() == b"heartbeat"
    rig.hub.handle_control_frame(replacement, current)
    assert json.loads(await rig.agent.outbox.get())["type"] == "video.close"
    assert await rig.agent.outbox.get() == current

    rig.hub.handle_control_frame(replacement, wire_frame("video.close", {}, session_id="refreshed"))
    assert json.loads(await rig.agent.outbox.get())["type"] == "video.close"
    rig.hub.handle_control_frame(rig.controller, offer_frame(seq=2, request_id="old-retry"))
    assert rig.agent.outbox.pending == 0
    reopened = offer_frame(session_id="video-reopened", seq=3, request_id="explicit-reopen")
    rig.hub.handle_control_frame(rig.controller, reopened)
    assert drain_outbox(rig.agent) == [reopened]


async def test_late_video_signaling_cannot_remove_the_current_offer_route() -> None:
    pytest.importorskip("fastapi")
    rig = WireRig()
    first = offer_frame(seq=2, request_id="first")
    current = offer_frame(seq=5, request_id="current")
    rig.hub.handle_control_frame(rig.controller, first)
    rig.hub.handle_control_frame(rig.controller, current)
    rig.hub.handle_control_frame(rig.controller, wire_frame("video.close", {}, seq=3))
    rig.hub.handle_control_frame(rig.controller, candidate_frame(seq=4))
    assert drain_outbox(rig.agent) == [first, current]
    for _ in range(2):
        assert json.loads(await rig.controller.outbox.get())["type"] == "response"
    late = answer_frame(first, "late")
    answer = answer_frame(current, "current")
    rig.hub.handle_agent_frame(rig.agent, late)
    rig.hub.handle_agent_frame(rig.agent, answer)
    assert drain_outbox(rig.controller) == [answer]

    rig.agent = rig.hub.attach_agent("robot-a", epoch=2)
    drain_outbox(rig.controller)
    rig.hub.handle_control_frame(rig.controller, offer_frame(seq=6, request_id="old-epoch"))
    assert drain_outbox(rig.agent) == []
    newest = offer_frame(seq=7, request_id="new-epoch", connection_epoch=2)
    rig.hub.handle_control_frame(rig.controller, newest)
    assert drain_outbox(rig.agent) == [newest]
    rig.hub.detach(rig.controller)
    assert close_frames(rig.agent)[0]["request_id"] == "new-epoch"


async def test_malformed_or_misdirected_video_frames_are_refused() -> None:
    pytest.importorskip("fastapi")
    from cloud.relay import CLOSE_BAD_FRAME, CLOSE_POLICY

    rig = WireRig()
    rig.hub.handle_control_frame(rig.controller, offer_frame())
    queued = len(drain_outbox(rig.agent))

    # Another robot, a browser-sent answer, and an unauthorized candidate get a refusal reply.
    rig.hub.handle_control_frame(rig.controller, offer_frame(robot_id="robot-b"))
    rig.hub.handle_control_frame(rig.controller, wire_frame("video.answer", {"sdp": "a"}))
    rig.hub.handle_control_frame(rig.controller, candidate_frame(session_id="never-offered"))
    assert len(drain_outbox(rig.agent)) == queued
    assert len(drain_outbox(rig.controller)) == 3
    assert not rig.controller.outbox.closed

    # An oversized description or a non-candidate string is a bad frame.
    huge = wire_frame("video.offer", {"sdp": "v=0\r\n" + "x" * 20000})
    rig.hub.handle_control_frame(rig.controller, huge)
    assert rig.controller.outbox.closed
    other = WireRig()
    other.hub.handle_control_frame(other.controller, offer_frame())
    junk = wire_frame("video.candidate", {"candidate": "not-a-candidate"})
    other.hub.handle_control_frame(other.controller, junk)
    assert other.controller.outbox.closed
    assert CLOSE_BAD_FRAME == 1007 and CLOSE_POLICY == 1008

    # The agent never sends an offer.
    agent_rig = WireRig()
    agent_rig.hub.handle_agent_frame(agent_rig.agent, offer_frame())
    assert agent_rig.agent.outbox.closed


async def test_video_frame_leaves_the_pending_drive_sample_alone() -> None:
    pytest.importorskip("fastapi")
    rig = WireRig(outbox_frames=3)
    rig.agent.motion_intent = True

    async def queue_velocity(vx: float, seq: int) -> None:
        rig.hub.handle_control_frame(
            rig.controller,
            wire_frame(
                "drive.intent",
                {
                    "authority_id": "vehicle-prepared",
                    "gesture": 1,
                    "sequence": seq,
                    "linear": vx,
                    "turn": 0.0,
                    "gear": "low",
                },
                seq=seq,
            ),
        )

    await queue_velocity(0.2, 2)
    (drive,) = drain_outbox(rig.agent)
    assert json.loads(drive)["payload"]["linear"] == 0.2
    rig.hub.handle_control_frame(rig.controller, offer_frame())
    rig.hub.handle_control_frame(rig.controller, candidate_frame())
    # The outbox is full. A third video frame is refused instead of displacing the sample.
    rig.hub.handle_control_frame(rig.controller, candidate_frame(request_id="c2"))
    assert drain_outbox(rig.agent)[0] == drive
    assert len(drain_outbox(rig.agent)) == 3
    assert len(drain_outbox(rig.controller)) == 1  # the refusal

    # A newer drive sample replaces the old one, evicting video rather than being refused.
    await rig.controller.outbox.get()  # the video refusal
    await queue_velocity(0.4, 4)
    queue = drain_outbox(rig.agent)
    velocities = [
        frame["payload"]["linear"]
        for frame in map(json.loads, queue)
        if frame["type"] == "drive.intent"
    ]
    assert velocities == [0.4] and drive not in queue
    assert not rig.controller.outbox.closed

    # Stop still gets through a queue full of video.
    flooded = WireRig(outbox_frames=2)
    flooded.hub.handle_control_frame(flooded.controller, offer_frame())
    flooded.hub.handle_control_frame(flooded.controller, candidate_frame())
    flooded.hub.handle_control_frame(flooded.controller, stop_frame())
    assert json.loads(stop_frame()) in map(json.loads, drain_outbox(flooded.agent))


async def test_video_frames_remain_video_on_the_agent_wire() -> None:
    pytest.importorskip("fastapi")
    rig = WireRig()
    rig.hub.handle_control_frame(rig.controller, offer_frame())
    rig.hub.handle_control_frame(rig.controller, candidate_frame())
    assert [json.loads(frame)["type"] for frame in drain_outbox(rig.agent)] == [
        "video.offer",
        "video.candidate",
    ]
    assert not rig.controller.outbox.closed


def close_frames(connection: object) -> list[dict[str, object]]:
    import json

    frames = [json.loads(item) for item in drain_outbox(connection)]
    return [frame for frame in frames if frame["type"] == "video.close"]


def end_viewer(rig: WireRig, how: str) -> None:
    if how == "close_session":
        rig.hub.close_session("session-hash")
    elif how == "revoke_robot":
        rig.hub.revoke_robot("robot-a")
    else:
        rig.hub.detach(rig.controller)


@pytest.mark.parametrize("how", ["close_session", "revoke_robot", "detach"])
async def test_ending_the_viewer_tells_the_agent_to_stop_its_video(how: str) -> None:
    pytest.importorskip("fastapi")
    rig = WireRig(outbox_frames=3)
    rig.hub.handle_control_frame(rig.controller, offer_frame())
    rig.hub.handle_control_frame(rig.controller, candidate_frame())
    rig.hub.handle_control_frame(rig.controller, candidate_frame(request_id="c2"))
    assert rig.agent.outbox.pending == 3  # the video queue is full

    end_viewer(rig, how)

    closes = close_frames(rig.agent)
    assert len(closes) == 1  # a full video queue does not evict the close
    assert closes[0]["session_id"] == "viewer-1"
    assert closes[0]["robot_id"] == "robot-a"
    assert closes[0]["connection_epoch"] == rig.agent.epoch
    first = await rig.agent.outbox.get()
    assert isinstance(first, bytes)  # delivered even when the agent socket is being revoked

    end_viewer(rig, "detach")  # a second ending does not repeat the close
    assert len(close_frames(rig.agent)) <= 1


async def test_the_close_frame_survives_a_stop_and_a_video_flood() -> None:
    pytest.importorskip("fastapi")
    rig = WireRig(outbox_frames=3)
    rig.hub.handle_control_frame(rig.controller, offer_frame())
    rig.hub.close_session("session-hash")
    rig.hub.handle_control_frame(
        rig.hub.attach_controller("robot-a", "other-hash"),  # type: ignore[arg-type]
        stop_frame(),
    )
    assert len(close_frames(rig.agent)) == 1
    assert json.loads(stop_frame()) in map(json.loads, drain_outbox(rig.agent))


async def test_close_is_only_sent_for_the_viewer_that_ended() -> None:
    pytest.importorskip("fastapi")
    rig = WireRig()
    bystander = rig.hub.attach_controller("robot-a", "other-hash")
    assert bystander is not None
    kind, _ = bystander.outbox._items.popleft()
    assert kind == "control.connection"
    rig.hub.close_session("other-hash")  # never offered, so nothing to stop
    assert close_frames(rig.agent) == []
    rig.hub.handle_control_frame(rig.controller, offer_frame())
    rig.hub.close_session("someone-else")
    assert close_frames(rig.agent) == []
    rig.hub.close_session("session-hash")
    assert [frame["session_id"] for frame in close_frames(rig.agent)] == ["viewer-1"]


async def test_viewer_can_close_its_own_video_over_the_control_socket() -> None:
    pytest.importorskip("fastapi")
    rig = WireRig()
    rig.hub.handle_control_frame(rig.controller, offer_frame())
    closing = wire_frame("video.close", {})
    rig.hub.handle_control_frame(rig.controller, closing)
    assert not rig.controller.outbox.closed
    assert close_frames(rig.agent)[0]["session_id"] == "viewer-1"
    rig.hub.handle_control_frame(rig.controller, wire_frame("video.close", {}, session_id="x"))
    assert len(drain_outbox(rig.controller)) == 1  # a close for an id it never offered is refused
    rig.hub.detach(rig.controller)
    assert len(close_frames(rig.agent)) == 1


async def test_an_agent_close_for_an_unknown_viewer_is_ignored() -> None:
    pytest.importorskip("fastapi")
    rig = WireRig()
    rig.hub.handle_agent_frame(rig.agent, wire_frame("video.close", {}, connection_epoch=1))
    assert not rig.agent.outbox.closed
    assert drain_outbox(rig.controller) == []


async def test_a_full_controller_queue_drops_video_and_keeps_the_socket() -> None:
    pytest.importorskip("fastapi")
    rig = WireRig(outbox_frames=2)
    offer = offer_frame()
    rig.hub.handle_control_frame(rig.controller, offer)
    answer = answer_frame(offer, "a")
    rig.hub.handle_agent_frame(rig.agent, answer)
    rig.hub.handle_agent_frame(
        rig.agent, candidate_frame(connection_epoch=1, request_id="video.offer-1")
    )
    assert rig.controller.outbox.pending == 2  # the controller's queue is full of video

    late = candidate_frame(connection_epoch=1, request_id="video.offer-1", seq=2)
    rig.hub.handle_agent_frame(rig.agent, late)
    assert not rig.controller.outbox.closed  # a lost candidate must not drop the control socket
    assert not rig.agent.outbox.closed
    assert late not in drain_outbox(rig.controller)
    assert drain_outbox(rig.controller)[0] == answer

    # Stop keeps reaching the agent, and the agent's reply still reaches the controller.
    rig.hub.handle_control_frame(rig.controller, stop_frame())
    assert json.loads(stop_frame()) in map(json.loads, drain_outbox(rig.agent))
    reply = wire_frame("response", {"request_type": "drive.stop", "ok": True}, connection_epoch=1)
    rig.hub.handle_agent_frame(rig.agent, reply)
    assert reply in drain_outbox(rig.controller)
    assert not rig.controller.outbox.closed


def test_encode_loop_close_joins_thread_and_closes_loop() -> None:
    from vehicle_manager.media.stream import _EncodeLoop

    encode = _EncodeLoop()
    encode.close()
    assert not encode._thread.is_alive()
    assert encode._loop.is_closed()


async def test_preview_paces_latest_frame_before_peer_push() -> None:
    session, factory, source, clock = make_session()
    assert isinstance(source, FakeSource)
    try:
        await session.offer("robot-a", video_offer("VP8"))
        peer = factory.peers[0]
        source.feed(rgb_frame(clock.now))
        for _ in range(100):
            if peer.pushed:
                break
            await asyncio.sleep(0.001)
        assert len(peer.pushed) == 1
        started = time.monotonic()
        for index in range(1, 11):
            source.feed(rgb_frame(clock.now + index / 30))
        await asyncio.sleep(0.02)
        assert len(peer.pushed) == 1
        for _ in range(150):
            if len(peer.pushed) == 2:
                break
            await asyncio.sleep(0.001)
        assert len(peer.pushed) == 2
        assert time.monotonic() - started >= 0.05
        assert peer.pushed[-1].stamp == clock.now + 10 / 30
        from vehicle_manager.media.stream import _make_track

        aiortc = pytest.importorskip("aiortc")
        track = _make_track(aiortc)
        try:
            track.push(peer.pushed[0])
            first = await track.recv()
            track.push(peer.pushed[-1])
            last = await track.recv()
            assert first.pts == 0
            assert last.pts == 30000
            assert float(last.time_base) == 1 / 90000
        finally:
            track.stop()
    finally:
        await session.close()


async def test_close_then_reopen_answers_before_previous_session_cleanup() -> None:
    from senior_contracts.wire import validate_frame
    from vehicle_manager.agent.runtime_bindings import VideoSignaling

    first, first_factory, _, _ = make_session()
    second, second_factory, _, _ = make_session()
    closing = asyncio.Event()
    release = asyncio.Event()
    original_close = first.close

    async def delayed_close():
        closing.set()
        await release.wait()
        await original_close()

    first.close = delayed_close
    sessions = iter([first, second])
    sent = asyncio.Queue()
    signaling = VideoSignaling("robot-a", 1, send=sent.put, make_session=lambda: next(sessions))
    offer = offer_frame()
    try:
        signaling.submit(validate_frame(offer, "robot-a"))
        assert (await asyncio.wait_for(sent.get(), 1)).type == "video.answer"
        close = {**json.loads(offer), "type": "video.close", "payload": {}}
        signaling.submit(validate_frame(json.dumps(close).encode(), "robot-a"))
        await asyncio.wait_for(closing.wait(), 1)
        signaling.submit(validate_frame(offer_frame(session_id="replacement"), "robot-a"))
        answer = await asyncio.wait_for(sent.get(), 1)
        assert answer.type == "video.answer"
        assert answer.session_id == "replacement"
        assert first_factory.peers[0].retired
        assert not second_factory.peers[0].retired
        assert first_factory.encoders == 1
        assert second_factory.encoders == 1
        release.set()
        await settle(lambda: first_factory.encoders == 0)
        assert first_factory.encoders == 0
        assert second_factory.encoders == 1
    finally:
        release.set()
        await signaling.close()
    assert second_factory.encoders == 0


async def test_replacing_failed_negotiation_does_not_cancel_peer_cleanup() -> None:
    from senior_contracts.wire import validate_frame
    from vehicle_manager.agent.runtime_bindings import VideoSignaling

    first, first_factory, _, _ = make_session()
    second, second_factory, _, _ = make_session()
    closing = asyncio.Event()
    release = asyncio.Event()
    original_open = first_factory.open

    async def fail_negotiation(_offer):
        raise ValueError("negotiation failed")

    async def open_failing_peer(request):
        peer = await original_open(request)
        original_close = peer.close

        async def close():
            closing.set()
            await release.wait()
            await original_close()

        peer.accept_offer = fail_negotiation
        peer.close = close
        return peer

    first_factory.open = open_failing_peer
    sessions = iter([first, second])
    sent = asyncio.Queue()
    signaling = VideoSignaling("robot-a", 1, send=sent.put, make_session=lambda: next(sessions))
    try:
        signaling.submit(validate_frame(offer_frame(seq=1), "robot-a"))
        await asyncio.wait_for(closing.wait(), 1)
        signaling.submit(validate_frame(offer_frame(seq=2, request_id="current"), "robot-a"))
        answer = await asyncio.wait_for(sent.get(), 1)
        assert answer.type == "video.answer" and answer.request_id == "current"
        release.set()
        await settle(lambda: first_factory.encoders == 0)
        assert first_factory.encoders == 0
        assert sent.empty()
        assert second_factory.encoders == 1
    finally:
        release.set()
        await signaling.close()
    assert second_factory.encoders == 0

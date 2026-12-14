import { act, cleanup, fireEvent, render, screen, waitFor } from "@testing-library/react";
import { afterEach, describe, expect, it, vi } from "vitest";

import { DetectionOverlay, type Detection } from "./DetectionOverlay";
import { VideoPanel } from "./VideoPanel";
import type { VideoSignalEnvelope } from "../../api/protocol";
import { createRef } from "react";
import { ControlStatusOutlet, ControlStatusProvider } from "../devices/ControlStatusRegion";

it("publishes video failure in one outlet and withdraws it when camera is off", async () => {
  const root = createRef<HTMLDivElement>();
  const scope = { mode: "manual", active: true };
  const view = (camera: boolean) => <ControlStatusProvider scope={scope} items={[]}><div ref={root}><ControlStatusOutlet workspaceRef={root} />{camera && <VideoPanel compact enabled />}</div></ControlStatusProvider>;
  const { container, rerender } = render(view(true));
  await screen.findByRole("alert");
  expect(container.querySelector(".video-unavailable")).toBeNull();
  expect(screen.getAllByRole("region", { name: "控制页状态" })).toHaveLength(1);
  rerender(view(false));
  expect(screen.queryByRole("region", { name: "控制页状态" })).toBeNull();
  expect(document.body.textContent).not.toContain("视频不可用");
});

afterEach(cleanup);

describe("video", () => {
  it("test_detection_frame_mismatch_hidden", () => {
    const detection: Detection = {
      frameTimestamp: 10,
      label: "person",
      score: 0.9,
      x: 0.1,
      y: 0.2,
      width: 0.3,
      height: 0.4,
    };
    const { rerender } = render(<DetectionOverlay frameTimestamp={11} detections={[detection]} />);
    expect(screen.queryByText("person 90%")).toBeNull();
    rerender(<DetectionOverlay frameTimestamp={10} detections={[detection]} />);
    expect(screen.getByText("person 90%")).toBeTruthy();
  });

  it("shows unavailable without a camera answer and labels inference honestly", () => {
    render(<VideoPanel />);
    expect(screen.getByText("视频已关闭")).toBeTruthy();
    expect(screen.getByText("推理未启用")).toBeTruthy();
  });
});

it("starts signaling only after explicit enable when the agent becomes live and sends the offer before trickle ICE", async () => {
  class Peer {
    onicecandidate: ((event: { candidate: { candidate: string } }) => void) | null = null;

    addTransceiver() {}
    close() {}

    async createOffer() {
      return { type: "offer", sdp: "offer" };
    }

    async setLocalDescription() {
      this.onicecandidate?.({ candidate: { candidate: "candidate:1" } });
    }
  }

  const sendVideoSignal = vi.fn();
  const link = { sendVideoSignal, subscribeVideo: () => () => {} };
  vi.stubGlobal("RTCPeerConnection", Peer);
  try {
    const { rerender } = render(<VideoPanel link={link} live={false} />);
    expect(sendVideoSignal).not.toHaveBeenCalled();

    rerender(<VideoPanel link={link} live />);
    expect(sendVideoSignal).not.toHaveBeenCalled();
    fireEvent.click(screen.getByRole("button", { name: "开启视频" }));
    await waitFor(() =>
      expect(sendVideoSignal.mock.calls).toEqual([
        ["video.offer", { sdp: "offer" }],
        ["video.candidate", { candidate: "candidate:1" }],
      ]),
    );
  } finally {
    vi.unstubAllGlobals();
  }
});

it("releases hidden previews and resumes with a fresh peer across page lifecycle", async () => {
  let finishRetiredOffer!: (offer: { type: string; sdp: string }) => void;
  const retiredOffer = new Promise<{ type: string; sdp: string }>((resolve) => { finishRetiredOffer = resolve; });
  const peers: Peer[] = [];
  class Peer {
    close = vi.fn();
    setLocalDescription = vi.fn(async () => {});
    constructor() { peers.push(this); }
    addTransceiver() {}
    async createOffer() {
      return peers[0] === this ? retiredOffer : { type: "offer", sdp: "offer" };
    }
  }
  const sendVideoSignal = vi.fn();
  const link = { sendVideoSignal, subscribeVideo: () => () => {} };
  vi.stubGlobal("RTCPeerConnection", Peer);
  let visibility = "hidden";
  vi.spyOn(document, "visibilityState", "get").mockImplementation(() => visibility as DocumentVisibilityState);
  try {
    const { unmount } = render(<VideoPanel link={link} />);
    expect(peers).toHaveLength(0);
    visibility = "visible";
    document.dispatchEvent(new Event("visibilitychange"));
    fireEvent.click(screen.getByRole("button", { name: "开启视频" }));
    await waitFor(() => expect(peers).toHaveLength(1));
    window.dispatchEvent(new Event("pagehide"));
    await waitFor(() => expect(peers[0]!.close).toHaveBeenCalledTimes(1));
    expect(sendVideoSignal).not.toHaveBeenCalled();
    window.dispatchEvent(new Event("pageshow"));
    await waitFor(() => expect(sendVideoSignal).toHaveBeenCalledWith("video.offer", { sdp: "offer" }));
    expect(peers).toHaveLength(2);
    await act(async () => finishRetiredOffer({ type: "offer", sdp: "retired-offer" }));
    expect(peers[0]!.setLocalDescription).not.toHaveBeenCalled();
    visibility = "hidden";
    document.dispatchEvent(new Event("visibilitychange"));
    await waitFor(() => expect(peers[1]!.close).toHaveBeenCalledTimes(1));
    expect(sendVideoSignal).toHaveBeenCalledWith("video.close", {});
    unmount();
    expect(sendVideoSignal.mock.calls.filter(([type]) => type === "video.offer")).toHaveLength(1);
  } finally {
    vi.restoreAllMocks();
    vi.unstubAllGlobals();
  }
});

it('cancels explicit video intent on real epoch or service run replacement', async () => {
  class Peer { addTransceiver() {} close=vi.fn(); async createOffer(){return {type:'offer',sdp:'offer'};} async setLocalDescription(){} }
  vi.stubGlobal('RTCPeerConnection', Peer);
  const sendVideoSignal = vi.fn();
  const link = {sendVideoSignal,subscribeVideo:()=>()=>{}};
  try {
    const {rerender} = render(<VideoPanel link={link} scopeKey="robot:3:run1" />);
    expect(sendVideoSignal).not.toHaveBeenCalled();
    fireEvent.click(screen.getByRole('button',{name:'开启视频'}));
    await waitFor(()=>expect(sendVideoSignal).toHaveBeenCalledWith('video.offer',{sdp:'offer'}));
    rerender(<VideoPanel link={link} scopeKey="robot:4:run1" />);
    expect(screen.getByRole('button',{name:'开启视频'})).toBeTruthy();
    expect(sendVideoSignal.mock.calls.filter(([type])=>type==='video.offer')).toHaveLength(1);
    fireEvent.click(screen.getByRole('button',{name:'开启视频'}));
    await waitFor(()=>expect(sendVideoSignal.mock.calls.filter(([type])=>type==='video.offer')).toHaveLength(2));
    rerender(<VideoPanel link={link} scopeKey="robot:4:run2" />);
    expect(screen.getByRole('button',{name:'开启视频'})).toBeTruthy();
    expect(sendVideoSignal.mock.calls.filter(([type])=>type==='video.offer')).toHaveLength(2);
    expect(sendVideoSignal).toHaveBeenCalledWith('video.close',{});
  } finally {vi.unstubAllGlobals();}
});

describe("preview frame presentation", () => {
  const attempt = {
    v: 1, robot_id: "robot", session_id: "viewer", connection_epoch: 1,
    request_id: "offer", seq: 1, expires_at: 100,
  } as const;

  function mediaFixture(hasFrameCallback = true) {
    const peers: Peer[] = [];
    class Peer {
      ontrack: ((event: { streams: MediaStream[] }) => void) | null = null;
      onconnectionstatechange: (() => void) | null = null;
      connectionState: RTCPeerConnectionState = "new";
      setRemoteDescription = vi.fn(async () => {});
      addIceCandidate = vi.fn(async (_candidate: RTCIceCandidateInit) => {});
      constructor() { peers.push(this); }
      addTransceiver() {}
      close() {}
      async createOffer() { return { type: "offer", sdp: "offer" }; }
      async setLocalDescription() {}
    }
    vi.stubGlobal("RTCPeerConnection", Peer);
    const requests = new Map<HTMLVideoElement, { id: number; callback: VideoFrameRequestCallback }>();
    let nextFrameId = 0;
    const prototype = HTMLVideoElement.prototype;
    const requestDescriptor = Object.getOwnPropertyDescriptor(prototype, "requestVideoFrameCallback");
    const cancelDescriptor = Object.getOwnPropertyDescriptor(prototype, "cancelVideoFrameCallback");
    Object.defineProperties(prototype, {
      requestVideoFrameCallback: {
        configurable: true,
        value: hasFrameCallback ? function (this: HTMLVideoElement, callback: VideoFrameRequestCallback) {
          const id = ++nextFrameId;
          requests.set(this, { id, callback });
          return id;
        } : undefined,
      },
      cancelVideoFrameCallback: {
        configurable: true,
        value(this: HTMLVideoElement, id: number) {
          if (requests.get(this)?.id === id) requests.delete(this);
        },
      },
    });
    function restore() {
      cleanup();
      vi.unstubAllGlobals();
      for (const [name, descriptor] of [
        ["requestVideoFrameCallback", requestDescriptor],
        ["cancelVideoFrameCallback", cancelDescriptor],
      ] as const) {
        if (descriptor) Object.defineProperty(prototype, name, descriptor);
        else Reflect.deleteProperty(prototype, name);
      }
    }
    function media(id: string) {
      const track = new EventTarget();
      return {
        track,
        stream: { id, getVideoTracks: () => [track] } as unknown as MediaStream,
      };
    }
    function present(video: HTMLVideoElement) {
      const request = requests.get(video);
      expect(request).toBeDefined();
      requests.delete(video);
      act(() => request!.callback(0, {} as VideoFrameCallbackMetadata));
    }
    let receive: ((frame: VideoSignalEnvelope) => void) | null = null;
    return {
      peers, media, requests, restore, present,
      receive: (frame: VideoSignalEnvelope) => receive?.(frame),
      link: {
        sendVideoSignal: vi.fn(),
        subscribeVideo(listener: (frame: VideoSignalEnvelope) => void) {
          receive = listener;
          return () => { receive = null; };
        },
      },
    };
  }

  it("mounts the track without withdrawing the wait until the first presented frame", () => {
    const fixture = mediaFixture();
    try {
      const { container } = render(<VideoPanel enabled link={fixture.link} />);
      const { stream } = fixture.media("rgb");
      act(() => fixture.peers[0]!.ontrack?.({ streams: [stream] }));
      const video = container.querySelector("video")!;
      expect(video.srcObject).toBe(stream);
      expect(screen.getByText("等待可用视频帧")).toBeTruthy();
      fireEvent.loadedMetadata(video);
      fireEvent.playing(video);
      expect(screen.getByText("等待可用视频帧")).toBeTruthy();
      fixture.present(video);
      expect(screen.queryByText("等待可用视频帧")).toBeNull();
    } finally {
      fixture.restore();
    }
  });

  it.each(["no answer", "no first frame"])("retries with %s and stops on close", async (failure) => {
    vi.useFakeTimers();
    const fixture = mediaFixture();
    try {
      render(<VideoPanel link={fixture.link} />);
      fireEvent.click(screen.getByRole("button", { name: "开启视频" }));
      await act(() => vi.advanceTimersByTimeAsync(0));
      expect(fixture.link.sendVideoSignal).toHaveBeenCalledTimes(1);
      if (failure === "no first frame") {
        await act(async () => {
          await fixture.receive({ ...attempt, type: "video.answer", payload: { sdp: "answer" } });
        });
      }
      await act(() => vi.advanceTimersByTimeAsync(15_000));
      expect(fixture.peers).toHaveLength(2);
      expect(fixture.link.sendVideoSignal.mock.calls.map(([type]) => type)).toEqual([
        "video.offer", "video.close", "video.offer",
      ]);
      fireEvent.click(screen.getByRole("button", { name: "关闭视频" }));
      await act(() => vi.advanceTimersByTimeAsync(30_000));
      expect(fixture.peers).toHaveLength(2);
    } finally {
      fixture.restore();
      vi.useRealTimers();
    }
  });

  it("cancels a scheduled retry when the page is left", async () => {
    vi.useFakeTimers();
    const fixture = mediaFixture();
    try {
      render(<VideoPanel enabled link={fixture.link} />);
      await act(() => vi.advanceTimersByTimeAsync(12_000));
      expect(fixture.link.sendVideoSignal.mock.calls.map(([type]) => type)).toEqual([
        "video.offer", "video.close",
      ]);
      act(() => { window.dispatchEvent(new Event("pagehide")); });
      await act(() => vi.advanceTimersByTimeAsync(30_000));
      expect(fixture.peers).toHaveLength(1);
    } finally {
      fixture.restore();
      vi.useRealTimers();
    }
  });

  it("recovers a silent stall, ignores retired frames and waits for the next presented frame", async () => {
    vi.useFakeTimers();
    const fixture = mediaFixture();
    try {
      const { container } = render(<VideoPanel enabled link={fixture.link} />);
      const old = fixture.media("old");
      act(() => fixture.peers[0]!.ontrack?.({ streams: [old.stream] }));
      const oldVideo = container.querySelector("video")!;
      const lateFrame = fixture.requests.get(oldVideo)!.callback;
      fixture.present(oldVideo);
      await act(() => vi.advanceTimersByTimeAsync(3_000));
      fixture.present(oldVideo);
      await act(() => vi.advanceTimersByTimeAsync(3_000));
      expect(fixture.peers).toHaveLength(1);
      await act(() => vi.advanceTimersByTimeAsync(3_000));
      expect(fixture.peers).toHaveLength(2);
      const current = fixture.media("current");
      act(() => fixture.peers[1]!.ontrack?.({ streams: [current.stream] }));
      act(() => lateFrame(0, {} as VideoFrameCallbackMetadata));
      const video = container.querySelector("video")!;
      expect(video.srcObject).toBe(current.stream);
      expect(screen.getByText("等待可用视频帧")).toBeTruthy();
      fixture.present(video);
      expect(screen.queryByText("等待可用视频帧")).toBeNull();
    } finally {
      fixture.restore();
      vi.useRealTimers();
    }
  });

  it("queues ICE until the current answer is applied and stops after relay retirement", async () => {
    vi.useFakeTimers();
    const fixture = mediaFixture();
    try {
      render(<VideoPanel enabled link={fixture.link} />);
      await act(() => vi.advanceTimersByTimeAsync(0));
      const first = fixture.peers[0]!;
      let completeAnswer!: () => void;
      first.setRemoteDescription.mockImplementationOnce(() => new Promise<void>((resolve) => {
        completeAnswer = resolve;
      }));
      act(() => {
        fixture.receive({ ...attempt, type: "video.answer", payload: { sdp: "first" } });
        fixture.receive({ ...attempt, type: "video.candidate", payload: { candidate: "candidate:old" } });
      });
      expect(first.addIceCandidate).not.toHaveBeenCalled();
      act(() => {
        first.connectionState = "failed";
        first.onconnectionstatechange?.();
      });
      await act(() => vi.advanceTimersByTimeAsync(2_000));
      await act(async () => completeAnswer());
      expect(first.addIceCandidate).not.toHaveBeenCalled();
      const current = fixture.peers[1]!;
      await act(async () => {
        fixture.receive({ ...attempt, type: "video.candidate", payload: { candidate: "candidate:new" } });
        fixture.receive({ ...attempt, type: "video.answer", payload: { sdp: "new" } });
      });
      expect(current.addIceCandidate.mock.calls).toEqual([[{
        candidate: "candidate:new", sdpMLineIndex: 0,
      }]]);
      await act(async () => {
        await fixture.receive({ ...attempt, type: "video.close", seq: 0, payload: {} });
      });
      await act(() => vi.advanceTimersByTimeAsync(30_000));
      expect(fixture.peers).toHaveLength(2);
    } finally {
      fixture.restore();
      vi.useRealTimers();
    }
  });

  it("covers the old frame after waiting or track mute and resumes on a new frame", () => {
    const fixture = mediaFixture();
    try {
      const { container } = render(<VideoPanel enabled link={fixture.link} />);
      const { stream, track } = fixture.media("rgb");
      act(() => fixture.peers[0]!.ontrack?.({ streams: [stream] }));
      const video = container.querySelector("video")!;
      fixture.present(video);
      fireEvent.waiting(video);
      expect(screen.getByText("等待可用视频帧")).toBeTruthy();
      const queuedBeforeMute = fixture.requests.get(video)!.callback;
      act(() => track.dispatchEvent(new Event("mute")));
      act(() => queuedBeforeMute(0, {} as VideoFrameCallbackMetadata));
      expect(screen.getByText("等待可用视频帧")).toBeTruthy();
      act(() => track.dispatchEvent(new Event("unmute")));
      expect(screen.getByText("等待可用视频帧")).toBeTruthy();
      fixture.present(video);
      expect(screen.queryByText("等待可用视频帧")).toBeNull();
      expect(container.querySelector("video")).toBe(video);
      expect(fixture.peers).toHaveLength(1);
    } finally {
      fixture.restore();
    }
  });

  it("ignores old peer, track and frame events after replacing the viewing scope", () => {
    const fixture = mediaFixture();
    try {
      const { container, rerender } = render(<VideoPanel link={fixture.link} scopeKey="robot:1" />);
      fireEvent.click(screen.getByRole("button", { name: "开启视频" }));
      const old = fixture.media("rgb");
      act(() => fixture.peers[0]!.ontrack?.({ streams: [old.stream] }));
      const oldVideo = container.querySelector("video")!;
      const oldFrame = fixture.requests.get(oldVideo)!.callback;
      rerender(<VideoPanel link={fixture.link} scopeKey="robot:2" />);
      expect(fixture.requests.has(oldVideo)).toBe(false);
      fireEvent.click(screen.getByRole("button", { name: "开启视频" }));
      const current = fixture.media("rgb");
      act(() => fixture.peers[1]!.ontrack?.({ streams: [current.stream] }));
      const video = container.querySelector("video")!;
      expect(video).not.toBe(oldVideo);
      act(() => {
        fixture.peers[0]!.ontrack?.({ streams: [old.stream] });
        oldFrame(0, {} as VideoFrameCallbackMetadata);
        old.track.dispatchEvent(new Event("mute"));
      });
      expect(video.srcObject).toBe(current.stream);
      expect(screen.getByText("等待可用视频帧")).toBeTruthy();
      fixture.present(video);
      expect(screen.queryByText("等待可用视频帧")).toBeNull();
    } finally {
      fixture.restore();
    }
  });

  it("keeps supplied streams playable without signaling and falls back to decoded frames", () => {
    const fixture = mediaFixture(false);
    try {
      const { stream } = fixture.media("supplied");
      const { container, rerender } = render(<VideoPanel link={fixture.link} stream={stream} />);
      const video = container.querySelector("video")!;
      expect(video.srcObject).toBe(stream);
      expect(fixture.peers).toHaveLength(0);
      expect(fixture.link.sendVideoSignal).not.toHaveBeenCalled();
      fireEvent.loadedMetadata(video);
      fireEvent.playing(video);
      expect(screen.getByText("等待可用视频帧")).toBeTruthy();

      Object.defineProperties(video, {
        readyState: { value: HTMLMediaElement.HAVE_CURRENT_DATA },
        videoWidth: { value: 640 },
      });
      fireEvent.loadedData(video);
      expect(screen.queryByText("等待可用视频帧")).toBeNull();
      fireEvent.stalled(video);
      expect(screen.getByText("等待可用视频帧")).toBeTruthy();
      fireEvent.playing(video);
      expect(screen.queryByText("等待可用视频帧")).toBeNull();

      rerender(<VideoPanel link={fixture.link} />);
      expect(container.querySelector("video")).toBeNull();
      expect(video.srcObject).toBeNull();
    } finally {
      fixture.restore();
    }
  });
});

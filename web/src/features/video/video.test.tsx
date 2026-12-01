import { act, cleanup, fireEvent, render, screen, waitFor } from "@testing-library/react";
import { afterEach, describe, expect, it, vi } from "vitest";

import { DetectionOverlay, type Detection } from "./DetectionOverlay";
import { VideoPanel } from "./VideoPanel";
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

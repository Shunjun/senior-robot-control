import { useEffect, useLayoutEffect, useRef, useState, type ReactElement } from "react";
import type { RobotLink } from "../../api/client";
import { DetectionOverlay, type Detection } from "./DetectionOverlay";
import { useControlStatusSource } from "../devices/ControlStatusRegion";

// Complete utility strings keep the finite presentation states visible to Tailwind.
const ui = {
  panel: [
    "video-panel grid gap-3 pt-4 pr-4 pb-4 pl-4 bg-none",
    "bg-graphite-850 border border-solid border-line [&_h3]:mt-0 [&_h3]:mr-0 [&_h3]:mb-0 [&_h3]:ml-0",
    "[&_p]:mt-0 [&_p]:mr-0 [&_p]:mb-0 [&_p]:ml-0 [&[data-compact=true]]:h-full [&[data-compact=true]]:min-h-0 [&[data-compact=true]]:[grid-template-rows:minmax(0,1fr)] [&[data-compact=true]]:pt-0",
    "[&[data-compact=true]]:pr-0 [&[data-compact=true]]:pb-0 [&[data-compact=true]]:pl-0 [&[data-compact=true]]:border-0 [&[data-compact=true]]:border-none [&[data-compact=true]]:border-current [&[data-compact=true]]:gap-0 [&[data-compact=true]>header]:hidden",
    "[&[data-compact=true]>.video-facts]:hidden [&[data-compact=true]_.video-viewport]:h-full [&[data-compact=true]_.video-viewport]:min-h-0 [&[data-compact=true]_.video-viewport]:[aspect-ratio:auto] [&[data-compact=true]_.video-viewport]:border-0 [&[data-compact=true]_.video-viewport]:border-none [&[data-compact=true]_.video-viewport]:border-current [&[data-compact=true]_video]:absolute",
    "[&[data-compact=true]_video]:inset-0 [&[data-compact=true]_video]:w-full [&[data-compact=true]_video]:h-full [&[data-compact=true]_video]:object-contain"
  ].join(" "),
  kicker: [
    "video-kicker text-ink-dim font-normal text-xs leading-[normal] font-data"
  ].join(" "),
  viewport: [
    "video-viewport relative grid min-h-[220px] place-items-center overflow-hidden bg-none bg-video-viewport-background-color",
    "border border-solid border-line [&_video]:block [&_video]:w-full [&_video]:h-auto"
  ].join(" "),
  unavailable: [
    "video-unavailable text-ink-dim font-data"
  ].join(" "),
  facts: [
    "video-facts grid grid-cols-[repeat(2,_1fr)] gap-px mt-0 mr-0 mb-0 ml-0",
    "bg-none bg-line-soft [&_div]:pt-2 [&_div]:pr-2 [&_div]:pb-2 [&_div]:pl-2 [&_div]:bg-none [&_div]:bg-graphite-900",
    "[&_dt]:text-ink-dim [&_dt]:text-xs [&_dd]:mt-0 [&_dd]:mr-0 [&_dd]:mb-0 [&_dd]:ml-0 [&_dd]:font-data"
  ].join(" "),
} as const;

const MAX_PENDING_CANDIDATES = 64;

function useVideoFrame(stream: MediaStream | null, scopeKey: string) {
  const videoRef = useRef<HTMLVideoElement>(null);
  const [presentedStream, setPresentedStream] = useState<MediaStream | null>(null);

  useLayoutEffect(() => {
    const element = videoRef.current;
    if (element === null || stream === null) {
      setPresentedStream(null);
      return;
    }

    const video = element;
    const tracks = stream.getVideoTracks();
    const hasFrameCallback = typeof video.requestVideoFrameCallback === "function";
    let pendingFrame: number | null = null;

    function cancelFrame() {
      if (pendingFrame === null) return;
      const request = pendingFrame;
      pendingFrame = null;
      video.cancelVideoFrameCallback?.(request);
    }

    function clearFrame() {
      cancelFrame();
      setPresentedStream(null);
    }

    function waitForFrame() {
      clearFrame();
      if (!hasFrameCallback) return;
      const request = video.requestVideoFrameCallback(() => {
        if (pendingFrame !== request) return;
        pendingFrame = null;
        setPresentedStream(stream);
      });
      pendingFrame = request;
    }

    //Compatible: use decoded-image readiness when the compositor callback is unavailable.
    function decodedFrame() {
      if (video.readyState >= HTMLMediaElement.HAVE_CURRENT_DATA && video.videoWidth > 0) {
        setPresentedStream(stream);
      }
    }

    const interrupted = ["waiting", "stalled", "emptied"] as const;
    for (const event of interrupted) video.addEventListener(event, waitForFrame);
    video.addEventListener("error", clearFrame);
    video.addEventListener("ended", clearFrame);
    for (const track of tracks) {
      track.addEventListener("mute", waitForFrame);
      track.addEventListener("ended", clearFrame);
    }
    if (!hasFrameCallback) {
      video.addEventListener("loadeddata", decodedFrame);
      video.addEventListener("playing", decodedFrame);
    }
    video.srcObject = stream;
    waitForFrame();

    return () => {
      cancelFrame();
      for (const event of interrupted) video.removeEventListener(event, waitForFrame);
      video.removeEventListener("error", clearFrame);
      video.removeEventListener("ended", clearFrame);
      for (const track of tracks) {
        track.removeEventListener("mute", waitForFrame);
        track.removeEventListener("ended", clearFrame);
      }
      video.removeEventListener("loadeddata", decodedFrame);
      video.removeEventListener("playing", decodedFrame);
      video.srcObject = null;
    };
  }, [stream, scopeKey]);

  return { videoRef, hasFrame: stream !== null && presentedStream === stream };
}

interface VideoPanelProps {
  link?: Pick<RobotLink, "sendVideoSignal" | "subscribeVideo">;
  live?: boolean;
  enabled?: boolean;
  scopeKey?: string;
  blocked?: boolean;
  recoveryCause?: string;
  onLogs?: (() => void) | undefined;
  compact?: boolean;
  stream?: MediaStream | null;
  frameTimestamp?: number | null;
  detections?: Detection[];
}

export function VideoPanel({
  link,
  compact = false, live = true, enabled = false, scopeKey = "standalone", blocked = false, recoveryCause, onLogs,
  stream: suppliedStream = null,
  frameTimestamp = null,
  detections = [],
}: VideoPanelProps): ReactElement {
  const [intent, setIntent] = useState(() => ({ scope: scopeKey, enabled }));
  const requested = intent.scope === scopeKey && intent.enabled && !blocked;
  const [remoteStream, setRemoteStream] = useState<MediaStream | null>(null);
  const [phase, setPhase] = useState<"connecting" | "unavailable">("connecting");
  const [page, setPage] = useState(() => ({ visible: document.visibilityState === "visible", generation: 0 }));
  //Compatible: supplied streams can play without starting a signaling session.
  const stream = suppliedStream ?? (requested && live && page.visible ? remoteStream : null);
  const { videoRef, hasFrame } = useVideoFrame(stream, scopeKey);

  useEffect(() => { if (!live) setIntent({ scope: scopeKey, enabled: false }); }, [live, scopeKey]);

  useEffect(() => {
    const update = (visible: boolean) => setPage((previous) => previous.visible === visible
      ? previous : { visible, generation: previous.generation + 1 });
    const visible = () => update(document.visibilityState === "visible");
    const hidden = () => update(false);
    document.addEventListener("visibilitychange", visible);
    window.addEventListener("pagehide", hidden);
    window.addEventListener("pageshow", visible);
    return () => {
      document.removeEventListener("visibilitychange", visible);
      window.removeEventListener("pagehide", hidden);
      window.removeEventListener("pageshow", visible);
    };
  }, []);

  useEffect(() => {
    if (
      !requested || !live || !page.visible ||
      link?.sendVideoSignal === undefined ||
      link.subscribeVideo === undefined ||
      typeof RTCPeerConnection === "undefined"
    ) return;
    const peer = new RTCPeerConnection();
    setPhase("connecting");
    let active = true;
    let offered = false;
    const pendingCandidates: string[] = [];

    function finish() {
      if (!active) return;
      active = false;
      peer.close();
      setPhase("unavailable");
      setRemoteStream(null);
      if (offered) {
        try {
          link?.sendVideoSignal?.("video.close", {});
        } catch {
          // The control socket may already be gone; media cleanup remains local.
        }
      }
    }

    function sendCandidate(candidate: string) {
      try {
        link?.sendVideoSignal?.("video.candidate", { candidate });
      } catch {
        finish();
      }
    }

    const onVisibility = () => { if (document.visibilityState !== "visible") finish(); };
    // Release synchronously before a hidden page can be frozen in the back-forward cache.
    document.addEventListener("visibilitychange", onVisibility);
    window.addEventListener("pagehide", finish);

    peer.addTransceiver("video", { direction: "recvonly" });
    peer.ontrack = (event) => {
      if (active) setRemoteStream(event.streams[0] ?? new MediaStream([event.track]));
    };
    peer.onconnectionstatechange = () => {
      if (peer.connectionState === "failed") finish();
    };
    peer.onicecandidate = (event) => {
      if (!active || event.candidate === null) return;
      const candidate = event.candidate.candidate;
      if (offered) sendCandidate(candidate);
      else if (pendingCandidates.length < MAX_PENDING_CANDIDATES) pendingCandidates.push(candidate);
    };
    const off = link.subscribeVideo(async (frame) => {
      if (!active) return;
      try {
        if (frame.type === "video.answer") {
          await peer.setRemoteDescription({ type: "answer", sdp: frame.payload.sdp });
        } else if (frame.type === "video.candidate") {
          await peer.addIceCandidate({ candidate: frame.payload.candidate, sdpMLineIndex: 0 });
        } else if (frame.type === "video.close") {
          offered = false;
          finish();
        }
      } catch {
        finish();
      }
    });
    void peer.createOffer()
      .then(async (offer) => {
        if (!active) return;
        await peer.setLocalDescription(offer);
        if (!active || !offer.sdp) return;
        link.sendVideoSignal?.("video.offer", { sdp: offer.sdp });
        offered = true;
        for (const candidate of pendingCandidates.splice(0)) {
          if (!active) break;
          sendCandidate(candidate);
        }
      })
      .catch(finish);
    return () => {
      document.removeEventListener("visibilitychange", onVisibility);
      window.removeEventListener("pagehide", finish);
      off();
      finish();
    };
  }, [link, live, page, requested, scopeKey]);

  const connecting = phase === "connecting" && link?.sendVideoSignal !== undefined &&
    link.subscribeVideo !== undefined && typeof RTCPeerConnection !== "undefined";
  const waiting = stream !== null || connecting;
  const title = stream !== null ? "等待可用视频帧" : connecting ? "正在连接视频…" : "视频不可用";
  const aggregated = useControlStatusSource("video", hasFrame ? [] : [{
    id: "video-stream",
    source: "video",
    causeKey: recoveryCause ?? "video:stream",
    ...(recoveryCause ? { derivedFrom: recoveryCause } : {}),
    severity: waiting ? "progress" : "error",
    title,
    ...(stream === null ? { suggestion: connecting ? "等待可用视频帧。" : "当前没有可用视频帧。" } : {}),
  }], (requested || suppliedStream !== null) && live && page.visible);

  return (
    <section className={ui.panel} data-compact={compact} aria-label="实时视频">
      <header><p className={ui.kicker}>VIDEO / WEBRTC</p><h3>实时视频</h3></header>
      <div className={ui.viewport}>
        {stream !== null && <video key={`${scopeKey}:${stream.id}`} ref={videoRef} autoPlay muted playsInline />}
        {stream !== null && !hasFrame && (
          <div className={`pointer-events-none absolute inset-0 z-[1] grid place-items-center bg-video-viewport-background-color ${ui.unavailable}`}>
            {!aggregated && <p role="status">{title}</p>}
          </div>
        )}
        {stream === null && (
          /* //Compatible: standalone VideoPanel retains its local unavailable description. */
          <div className={!aggregated ? ui.unavailable : "text-ink-dim font-data"}>
            {!aggregated && <p>{requested ? title : "视频已关闭"}</p>}
            {!enabled && <button type="button" disabled={!live || blocked} onClick={() => setIntent({ scope: scopeKey, enabled: !requested })}>{requested ? "关闭视频" : "开启视频"}</button>}
            {blocked && onLogs && <button type="button" onClick={onLogs}>相机故障 · 查看日志</button>}
          </div>
        )}
        {!enabled && stream !== null && <button type="button" className="absolute right-3 bottom-3 z-10 rounded-control bg-graphite-900 px-3 py-2 text-xs text-ink" onClick={() => setIntent({ scope: scopeKey, enabled: false })}>关闭视频</button>}
        <DetectionOverlay frameTimestamp={frameTimestamp} detections={detections} />
      </div>
      <dl className={ui.facts}>
        <div><dt>帧龄 / 延迟</dt><dd>{hasFrame ? "由 WebRTC 媒体统计提供" : "无可用视频帧"}</dd></div>
        <div><dt>视觉推理</dt><dd>推理未启用</dd></div>
      </dl>
    </section>
  );
}

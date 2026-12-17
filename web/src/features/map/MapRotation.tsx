import { useLayoutEffect, useRef, type Dispatch, type SetStateAction } from "react";
import type { MapView, Pose } from "./MapCanvas";

export function wrapAngle(angle: number): number {
  return Math.atan2(Math.sin(angle), Math.cos(angle));
}

// Screen rotation is clockwise. World yaw is counterclockwise from +x.
export function useHeadingFollow(pose: Pose | null, view: MapView, setView: Dispatch<SetStateAction<MapView>>): void {
  const lastFrame = useRef<number | null>(null);
  const x = pose?.x;
  const y = pose?.y;
  const yaw = pose?.yaw;
  useLayoutEffect(() => {
    if (x === undefined || y === undefined || yaw === undefined) {
      lastFrame.current = null;
      return;
    }
    const target = wrapAngle(yaw - Math.PI / 2);
    const rotation = view.rotation ?? 0;
    const delta = wrapAngle(target - rotation);
    const dx = x - view.center.x;
    const dy = y - view.center.y;
    if (Math.hypot(dx, dy) * view.zoom < 0.01 && Math.abs(delta) < 0.00001) {
      lastFrame.current = null;
      if (dx || dy || target !== rotation) setView({ ...view, center: { x, y }, rotation: target });
      return;
    }
    const previous = lastFrame.current ?? performance.now();
    const frame = requestAnimationFrame(now => {
      lastFrame.current = now;
      const weight = 1 - Math.exp(-Math.max(0, now - previous) / 80);
      setView(current => ({
        ...current,
        center: { x: view.center.x + dx * weight, y: view.center.y + dy * weight },
        rotation: wrapAngle(rotation + delta * weight),
      }));
    });
    return () => cancelAnimationFrame(frame);
  }, [x, y, yaw, view, setView]);
}

interface CompassProps {
  rotation: number;
  className: string;
  onRotate: (angle: number) => void;
}

export function Compass({ rotation, className, onRotate }: CompassProps) {
  const drag = useRef<{ id: number; x: number; y: number; rotation: number; axis?: "x" | "y" } | null>(null);
  const moved = useRef(false);
  return (
    <button
      type="button"
      className={className}
      aria-label="指南针"
      title="拖动旋转，单击恢复默认方向"
      style={{ touchAction: "none", cursor: "grab" }}
      onPointerDown={event => {
        if (event.button !== 0 || drag.current) return;
        moved.current = false;
        drag.current = { id: event.pointerId, x: event.clientX, y: event.clientY, rotation };
        event.currentTarget.setPointerCapture?.(event.pointerId);
      }}
      onPointerMove={event => {
        const start = drag.current;
        if (!start || start.id !== event.pointerId) return;
        const dx = event.clientX - start.x;
        const dy = event.clientY - start.y;
        if (!moved.current && Math.hypot(dx, dy) < 4) return;
        start.axis ??= Math.abs(dx) >= Math.abs(dy) ? "x" : "y";
        moved.current = true;
        onRotate(start.rotation + (start.axis === "x" ? dx : -dy) * Math.PI / 180);
      }}
      onPointerUp={event => { if (event.pointerId === drag.current?.id) drag.current = null; }}
      onLostPointerCapture={() => { drag.current = null; }}
      onPointerCancel={() => { drag.current = null; }}
      onClick={event => {
        if (!moved.current || event.detail === 0) onRotate(0);
        moved.current = false;
      }}
    >
      <svg viewBox="0 0 20 20" aria-hidden style={{ width: 18, transform: `rotate(${rotation}rad)` }}>
        <circle cx="10" cy="10" r="9" fill="none" stroke="currentColor" />
        <path d="M10 2L6 10H14Z" fill="#ff7532" />
        <path d="M10 18L6 10H14Z" fill="currentColor" />
      </svg>
    </button>
  );
}

import { createContext, useCallback, useContext, useEffect, useId, useLayoutEffect, useMemo, useRef, useState, type Dispatch, type SetStateAction, type ReactElement, type ReactNode, type RefObject } from "react";
import { createPortal } from "react-dom";
import { AlertTriangle, ChevronDown, CircleCheck, Info, LoaderCircle } from "lucide-react";
import { selectControlStatus, type ControlStatusItem } from "./controlStatus";

interface StatusScope { mode: string; active: boolean }
interface StatusContextValue {
  scope: StatusScope;
  publish: (token: symbol, scope: StatusScope, items: readonly ControlStatusItem[] | null) => void;
}
const StatusContext = createContext<StatusContextValue | null>(null);
const ItemsContext = createContext<readonly ControlStatusItem[]>([]);
export function useControlStatusOwner() { return useContext(StatusContext)?.scope; }
interface ControlStatusProviderProps { scope: StatusScope; items: readonly ControlStatusItem[]; children: ReactNode }
export function ControlStatusProvider({ scope, items, children }: ControlStatusProviderProps): ReactElement {
  const current = useRef(scope);
  current.current = scope;
  const [sources, setSources] = useState(new Map<symbol, { scope: StatusScope; items: readonly ControlStatusItem[] }>());
  const publish = useCallback<StatusContextValue["publish"]>((token, owner, value) => {
    if (current.current !== owner && value !== null) return;
    setSources(previous => {
      if (value === null && !previous.has(token)) return previous;
      const next = new Map(previous);
      if (value === null) next.delete(token); else next.set(token, { scope: owner, items: value });
      return next;
    });
  }, []);
  const context = useMemo(() => ({ scope, publish }), [scope, publish]);
  const all = scope.active ? [...items, ...[...sources.values()].filter(value => value.scope === scope).flatMap(value => value.items)] : [];
  return <StatusContext.Provider value={context}><ItemsContext.Provider value={all}>{children}</ItemsContext.Provider></StatusContext.Provider>;
}

/** Captured setters refuse late feedback after a page/vehicle/link/map owner retires. */
export function useControlFeedback<T>(initial: T, identity: readonly unknown[]): [T, Dispatch<SetStateAction<T>>] {
  const context = useContext(StatusContext);
  const owner = useMemo(() => ({}), [context?.scope, ...identity]);
  const current = useRef(owner);
  current.current = owner;
  const [state, setState] = useState({ owner, value: initial });
  const update = useCallback<Dispatch<SetStateAction<T>>>((value) => {
    if (current.current !== owner) return;
    setState(previous => ({ owner, value: typeof value === "function" ? (value as (old: T) => T)(previous.owner === owner ? previous.value : initial) : value }));
  }, [owner, initial]);
  return [state.owner === owner ? state.value : initial, update];
}

export function useControlStatusSource(source: ControlStatusItem["source"], items: readonly ControlStatusItem[], enabled = true): boolean {
  const context = useContext(StatusContext);
  const token = useRef(Symbol(source));
  const content = JSON.stringify(items);
  const visible = enabled && (source !== "task" || context?.scope.mode === "tasks");
  useLayoutEffect(() => {
    if (!context) return;
    const owner = token.current;
    context.publish(owner, context.scope, visible ? JSON.parse(content) as ControlStatusItem[] : []);
    return () => context.publish(owner, context.scope, null);
  }, [context, content, visible]);
  return context !== null;
}

interface ControlStatusOutletProps { workspaceRef: RefObject<HTMLDivElement | null>; compact?: boolean }
export function ControlStatusOutlet({ workspaceRef, compact = false }: ControlStatusOutletProps): ReactElement {
  const items = useContext(ItemsContext);
  const context = useContext(StatusContext);
  const id = useId();
  const descriptionId = `${id}-summary`;
  const outletElement = useRef<HTMLDivElement>(null);
  const [dialogHost, setDialogHost] = useState<HTMLDivElement | null>(null);
  const [dialogOperation, setDialogOperation] = useState<string | null>(null);
  const [announcement, setAnnouncement] = useControlFeedback<{ text: string; role: "alert" | "status" } | null>(null, []);
  const seen = useRef<{ scope: StatusScope | undefined; summaries: Set<string>; spoken: string | null }>({ scope: context?.scope, summaries: new Set(), spoken: null });
  const visibleItems = dialogOperation ? items.map(item => ({ ...item, foreground: item.details?.operationKind === dialogOperation })) : items;
  const selected = selectControlStatus(visibleItems);
  const first = selected[0];
  const summary = first ? `${first.severity}:${first.causeKey}:${first.title}` : "";
  const present = selected.map(item => `${item.severity}:${item.causeKey}:${item.title}`).join("\n");
  useEffect(() => {
    if (seen.current.scope !== context?.scope) seen.current = { scope: context?.scope, summaries: new Set(), spoken: null };
    const current = new Set(present.split("\n"));
    for (const previous of seen.current.summaries) if (!current.has(previous)) seen.current.summaries.delete(previous);
    if (!first) { seen.current.spoken = null; setAnnouncement(null); return; }
    if (seen.current.summaries.has(summary)) {
      if (seen.current.spoken !== summary && seen.current.spoken !== null) { seen.current.spoken = null; setAnnouncement(null); }
      return;
    }
    seen.current.summaries.add(summary);
    seen.current.spoken = summary;
    setAnnouncement({ text: first.title, role: first.severity === "error" ? "alert" : "status" });
  }, [summary, present, context?.scope, setAnnouncement]);
  useEffect(() => {
    const workspace = workspaceRef.current;
    if (!workspace) return;
    //Compatible: nonvisual hosts without matchMedia keep the normal anchored outlet.
    const media = typeof window.matchMedia === "function" ? window.matchMedia("(max-height: 500px)") : null;
    let host: HTMLDivElement | null = null;
    const described = new Map<Element, string | null>();
    const associate = () => {
      const dialog = workspace.querySelector('[role="dialog"], [role="alertdialog"]');
      setDialogOperation(dialog?.getAttribute("data-control-operation") ?? null);
      for (const [previousDialog, previous] of described) {
        if (previousDialog === dialog) continue;
        if (previous === null) previousDialog.removeAttribute("aria-describedby"); else previousDialog.setAttribute("aria-describedby", previous);
        described.delete(previousDialog);
      }
      if (dialog && !described.has(dialog)) {
        const before = dialog.getAttribute("aria-describedby");
        described.set(dialog, before);
        dialog.setAttribute("aria-describedby", [before, descriptionId].filter(Boolean).join(" "));
      }
      if (dialog && media?.matches) {
        if (!host || host.parentElement !== dialog) {
          host?.remove(); host = document.createElement("div");
          dialog.insertBefore(host, dialog.children[1] ?? null); setDialogHost(host);
        }
      } else if (host) { host.remove(); host = null; setDialogHost(null); }
    };
    const observer = new MutationObserver(associate);
    observer.observe(workspace, { childList: true, subtree: true });
    media?.addEventListener("change", associate); associate();
    return () => {
      observer.disconnect(); media?.removeEventListener("change", associate); host?.remove();
      for (const [dialog, previous] of described) { if (previous === null) dialog.removeAttribute("aria-describedby"); else dialog.setAttribute("aria-describedby", previous); }
    };
  }, [workspaceRef, descriptionId]);
  const content = <div ref={outletElement} id={id} data-control-status-outlet className={dialogHost ? "relative z-[1] mb-3 min-w-0" : compact ? "min-w-0 w-full" : "min-w-0 overflow-y-auto overscroll-contain"}>
    <ControlStatusRegion items={visibleItems} descriptionId={descriptionId} compact={compact && dialogHost === null} />
    <span className="sr-only" role={announcement?.role ?? "status"} aria-atomic="true">{announcement?.text ?? ""}</span>
  </div>;
  return dialogHost ? createPortal(content, dialogHost) : content;
}

const tones = {
  error: "border-red/60 text-alert-ink",
  warning: "border-amber/50 text-warning-ink",
  progress: "border-line text-ink-soft",
  info: "border-line text-ink-soft",
};
const icons = { error: AlertTriangle, warning: AlertTriangle, progress: LoaderCircle, info: CircleCheck };
const labels = { error: "错误", warning: "需关注", progress: "进行中", info: "提示" };
const detailLabels = { errorCode: "错误码", status: "状态", operationKind: "操作", operationId: "操作编号" } as const;

interface ControlStatusRegionProps {
  items: readonly ControlStatusItem[];
  announce?: boolean;
  descriptionId?: string;
  compact?: boolean;
}

export function ControlStatusRegion({ items, announce = false, descriptionId, compact = false }: ControlStatusRegionProps): ReactElement | null {
  const id = useId();
  const all = selectControlStatus(items);
  const recovery = all.filter(item => item.source === "recovery");
  const selected = all.filter(item => item.source !== "recovery");
  const recoverySummary = recovery[0];
  const first = compact ? all[0] : selected[0] ?? recoverySummary;
  if (!first) return null;
  const Icon = icons[first.severity] ?? Info;
  const recoveryAction = recoverySummary && <button type="button" onClick={recoverySummary.onActivate} className={`flex w-full min-w-0 items-center gap-2 rounded-md border bg-graphite-900/95 px-3 py-2 text-left ${tones[recoverySummary.severity]}`}>
    <AlertTriangle size={15} className="shrink-0" aria-hidden="true" />
    <span className="truncate">{recoverySummary.title}</span>
    {recovery.length > 1 && <span className="shrink-0">另 {recovery.length - 1} 项</span>}
  </button>;
  const detailRows = selected.map(item => (
    <article key={item.causeKey} className="border-b border-line-soft py-2.5 last:border-0">
      <p className="m-0 break-words leading-relaxed text-ink">{item.onActivate ? <button type="button" className="cursor-pointer text-left underline" onClick={item.onActivate}>{item.title}</button> : item.title}</p>
      {item.suggestion && <p className="m-0 mt-1 break-words leading-relaxed text-ink-dim">{item.suggestion}</p>}
      {item.related?.map(related => <p key={related.id} className="m-0 mt-1 text-ink-dim">{related.title}</p>)}
      {[item, ...(item.related ?? [])].filter(value => value.details).map(value => <dl key={value.id} className="m-0 mt-2 flex flex-wrap gap-x-4 gap-y-1 text-ink-dim">
        {(Object.keys(detailLabels) as Array<keyof typeof detailLabels>).map(key => value.details?.[key] ? (
          <div key={key} className="min-w-0"><dt className="inline">{detailLabels[key]} · </dt><dd className="m-0 inline break-all font-data">{value.details[key]}</dd></div>
        ) : null)}
      </dl>)}
    </article>
    ));

  if (compact) {
    return (
      <section aria-label="控制页状态" className="pointer-events-auto min-w-0 text-xs text-ink">
        <details>
          <summary id={descriptionId} aria-controls={id} className={`flex h-7 min-w-0 cursor-pointer list-none items-center gap-1.5 rounded-md border bg-graphite-900/95 px-2 [&::-webkit-details-marker]:hidden ${tones[first.severity]}`}>
            <Icon size={13} className="shrink-0" aria-hidden="true" />
            <span className="sr-only">{labels[first.severity]}：</span>
            <span className="min-w-0 flex-1 truncate" title={first.title}>{first.title}</span>
            {all.length > 1 && <span className="shrink-0 text-ink-dim">另 {all.length - 1} 项</span>}
            <ChevronDown size={12} className="shrink-0" aria-hidden="true" />
          </summary>
          <div id={id} className="absolute right-0 top-full mt-2 max-h-[var(--notice-details-height,144px)] w-[var(--map-info-width,240px)] overflow-auto overscroll-contain rounded-md border border-line bg-graphite-900 px-2 shadow-workspace-toast">
            {recoveryAction}
            {detailRows}
          </div>
        </details>
      </section>
    );
  }
  return (
    <section aria-label="控制页状态" className="pointer-events-auto min-w-0 text-xs text-ink">
      {recoveryAction}
      {selected.length > 0 && <details className={`group rounded-md border bg-graphite-900/95 shadow-workspace-toast ${tones[first.severity]}`}>
        <summary id={descriptionId} className="flex cursor-pointer list-none items-center gap-2 px-3 py-2 [&::-webkit-details-marker]:hidden" aria-controls={id}>
          <Icon size={15} className="shrink-0" aria-hidden="true" />
          <span className="sr-only">{labels[first.severity]}：</span>
          <span className="min-w-0 flex-1 truncate" title={first.title}>{first.title}</span>
          {selected.length > 1 && <span className="shrink-0 text-ink-dim">另 {selected.length - 1} 项</span>}
          <span className="shrink-0 text-ink-dim group-open:hidden">详情</span>
          <span className="hidden shrink-0 text-ink-dim group-open:inline">收起</span>
          <ChevronDown size={14} className="shrink-0 group-open:rotate-180" aria-hidden="true" />
        </summary>
        <div id={id} className="max-h-[min(22vh,220px)] overflow-y-auto overscroll-contain border-t border-line px-3 [@media(max-height:500px)]:max-h-[80px]">
          {detailRows}
        </div>
      </details>}
      {/* //Compatible: independent consumers retain a single local announcement. */}
      {announce && <span className="sr-only" role={first.severity === "error" ? "alert" : "status"} aria-atomic="true">{first.title}</span>}
    </section>
  );
}

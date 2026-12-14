/**
 * Timeline with editable tracks: phases, hand contacts, foot plants, and the
 * clean-up stretches. Click or drag empty space to scrub.
 *
 * Editing: drag a phase boundary; drag a bar's end to resize it or its middle
 * to move it; double-click an empty track to add a bar. The playhead follows
 * whatever you drag, so the pose at that frame is on screen.
 */
import { useEffect, useRef } from "preact/hooks";
import type { ClipAnalysis } from "../core/analysis";
import {
  movePhaseBoundary, PHASE_LABELS, setInterval, shiftInterval,
  type Annotations, type ContactTrack, type Interval, type PhaseKind,
} from "../core/annotations";
import type { Player } from "./player";
import { SIDE_COLORS } from "./skeletonView";

export interface Selection {
  track: ContactTrack;
  index: number;
}

export interface CleanupMark extends Interval {
  enabled: boolean;
}

interface Props {
  player: Player;
  analysis: ClipAnalysis | null;
  annotations: Annotations | null;
  cleanup: CleanupMark[];
  /** Contact stretches the tool adds (not editable), drawn outlined. */
  added?: Partial<Record<ContactTrack, Interval[]>>;
  selection: Selection | null;
  onSelect: (s: Selection | null) => void;
  /** A drag edit starts (snapshot for undo), continues, and ends. */
  onEditBegin: () => void;
  onEdit: (next: Annotations) => void;
  onEditEnd: () => void;
  onAdd: (track: ContactTrack, frame: number) => void;
}

export const TRACKS: { id: ContactTrack; label: string; side: "left" | "right"; hand: boolean }[] = [
  { id: "leftHand", label: "Left hand", side: "left", hand: true },
  { id: "rightHand", label: "Right hand", side: "right", hand: true },
  { id: "leftFoot", label: "Left foot", side: "left", hand: false },
  { id: "rightFoot", label: "Right foot", side: "right", hand: false },
];

export const PHASE_COLORS: Record<PhaseKind, string> = {
  approach: "#dfe4ea",
  reach: "#f2dcae",
  lift: "#cfe5c6",
  carry: "#c4dbf2",
  place: "#f1cfc3",
  after: "#e1dbee",
  motion: "#e5e7eb",
};

const LABEL_W = 96;
const PAD = 12;
const RULER_H = 20;
const ROW_H = 20;
const EDGE_PX = 5;

type Row = { kind: "phases" } | { kind: "contact"; track: ContactTrack } | { kind: "cleanup" };

type Hit =
  | { kind: "ruler" }
  | { kind: "boundary"; index: number }
  | { kind: "edge"; track: ContactTrack; index: number; side: "start" | "end" }
  | { kind: "bar"; track: ContactTrack; index: number }
  | { kind: "empty"; track: ContactTrack | null }
  | { kind: "none" };

type Drag =
  | { kind: "scrub" }
  | { kind: "boundary"; index: number }
  | { kind: "edge"; track: ContactTrack; index: number; side: "start" | "end" }
  | { kind: "move"; track: ContactTrack; index: number; grab: number; original: Interval };

export function timelineHeight(hasCleanup: boolean) {
  return RULER_H + ROW_H * (1 + TRACKS.length + (hasCleanup ? 1 : 0)) + 4;
}

export function Timeline(props: Props) {
  const canvas = useRef<HTMLCanvasElement>(null);
  const latest = useRef(props);
  latest.current = props;
  const drag = useRef<Drag | null>(null);
  const redraw = useRef<() => void>(() => {});

  const rows = (): Row[] => [
    { kind: "phases" },
    ...TRACKS.map((t) => ({ kind: "contact" as const, track: t.id })),
    ...(latest.current.cleanup.length ? [{ kind: "cleanup" as const }] : []),
  ];
  const geometry = () => {
    const el = canvas.current!;
    const w = el.clientWidth;
    const n = latest.current.player.frameCount;
    const x0 = LABEL_W + PAD, x1 = w - PAD;
    return {
      w,
      x: (f: number) => x0 + (f / Math.max(1, n - 1)) * (x1 - x0),
      frameAt: (px: number) => Math.round(((px - x0) / Math.max(1, x1 - x0)) * (n - 1)),
    };
  };

  const hitTest = (px: number, py: number): Hit => {
    if (py < RULER_H) return { kind: "ruler" };
    if (px < LABEL_W) return { kind: "none" };
    const row = rows()[Math.floor((py - RULER_H) / ROW_H)];
    const ann = latest.current.annotations;
    if (!row || !ann) return { kind: "empty", track: null };
    const { x } = geometry();
    if (row.kind === "phases") {
      for (let i = 0; i < ann.phases.length - 1; i++) {
        if (Math.abs(px - x(ann.phases[i + 1].start - 0.5)) <= EDGE_PX) return { kind: "boundary", index: i };
      }
      return { kind: "empty", track: null };
    }
    if (row.kind === "cleanup") return { kind: "empty", track: null };
    const list = ann.contacts[row.track];
    for (let i = 0; i < list.length; i++) {
      const xs = x(list[i].start - 0.5), xe = x(list[i].end + 0.5);
      const ds = Math.abs(px - xs), de = Math.abs(px - xe);
      if (Math.min(ds, de) <= EDGE_PX) return { kind: "edge", track: row.track, index: i, side: ds <= de ? "start" : "end" };
      if (px > xs && px < xe) return { kind: "bar", track: row.track, index: i };
    }
    return { kind: "empty", track: row.track };
  };

  useEffect(() => {
    const el = canvas.current!;
    const ctx = el.getContext("2d")!;
    const draw = () => {
      const { player, annotations: ann, analysis, cleanup, selection } = latest.current;
      const dpr = window.devicePixelRatio || 1;
      const w = el.clientWidth, h = el.clientHeight;
      if (el.width !== Math.round(w * dpr) || el.height !== Math.round(h * dpr)) {
        el.width = Math.round(w * dpr);
        el.height = Math.round(h * dpr);
      }
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      ctx.clearRect(0, 0, w, h);
      const { x } = geometry();
      const n = player.frameCount;
      const duration = (n - 1) * player.frameTime;
      ctx.font = "11px system-ui, 'Segoe UI', sans-serif";
      ctx.textBaseline = "middle";

      // Ruler.
      ctx.fillStyle = "#f6f7f9";
      ctx.fillRect(0, 0, w, RULER_H);
      ctx.strokeStyle = "#c4c9d1";
      ctx.fillStyle = "#5b6270";
      ctx.textAlign = "center";
      for (let t = 0; t <= duration + 1e-9; t += 0.5) {
        const px = Math.round(x(t / player.frameTime)) + 0.5;
        const whole = Math.abs(t - Math.round(t)) < 1e-9;
        ctx.beginPath();
        ctx.moveTo(px, whole ? 12 : 15);
        ctx.lineTo(px, RULER_H);
        ctx.stroke();
        if (whole) ctx.fillText(`${t.toFixed(0)} s`, px, 6);
      }
      for (const r of analysis?.reaches ?? []) {
        const px = x(r.frame);
        ctx.fillStyle = SIDE_COLORS[r.hand];
        ctx.beginPath();
        ctx.moveTo(px, RULER_H - 6);
        ctx.lineTo(px - 4, RULER_H);
        ctx.lineTo(px + 4, RULER_H);
        ctx.closePath();
        ctx.fill();
      }

      // Rows.
      rows().forEach((row, i) => {
        const y = RULER_H + i * ROW_H;
        ctx.fillStyle = i % 2 ? "#fafbfc" : "#ffffff";
        ctx.fillRect(0, y, w, ROW_H);
        ctx.strokeStyle = "#eceef1";
        ctx.beginPath();
        ctx.moveTo(0, y + ROW_H + 0.5);
        ctx.lineTo(w, y + ROW_H + 0.5);
        ctx.stroke();
        ctx.textAlign = "left";
        ctx.fillStyle = "#4b5260";
        const label = row.kind === "phases" ? "Phases" : row.kind === "cleanup" ? "Clean-up" : TRACKS.find((t) => t.id === row.track)!.label;
        ctx.fillText(label, 10, y + ROW_H / 2);
        if (!ann) return;

        if (row.kind === "phases") {
          for (const p of ann.phases) {
            const xs = x(p.start - 0.5), xe = x(p.end + 0.5);
            ctx.fillStyle = PHASE_COLORS[p.kind];
            ctx.fillRect(xs, y + 2, xe - xs, ROW_H - 4);
            // Full label if it fits, else its first word ("Reach down" -> "Reach").
            const full = PHASE_LABELS[p.kind];
            const text = [full, full.split(" ")[0]].find((s) => ctx.measureText(s).width + 8 < xe - xs);
            if (text) {
              ctx.fillStyle = "#2f343c";
              ctx.fillText(text, xs + 4, y + ROW_H / 2);
            }
          }
          ctx.fillStyle = "#596170";
          for (let k = 1; k < ann.phases.length; k++) ctx.fillRect(Math.round(x(ann.phases[k].start - 0.5)) - 1, y + 1, 2, ROW_H - 2);
        } else if (row.kind === "contact") {
          const t = TRACKS.find((tt) => tt.id === row.track)!;
          for (const iv of latest.current.added?.[row.track] ?? []) {
            const xs = x(iv.start - 0.5), xe = x(iv.end + 0.5);
            ctx.fillStyle = SIDE_COLORS[t.side];
            ctx.globalAlpha = 0.22;
            roundRect(ctx, xs, y + 4, Math.max(2, xe - xs), ROW_H - 8, 3);
            ctx.fill();
            ctx.globalAlpha = 1;
            ctx.strokeStyle = SIDE_COLORS[t.side];
            ctx.setLineDash([4, 3]);
            roundRect(ctx, xs + 0.5, y + 4.5, Math.max(2, xe - xs) - 1, ROW_H - 9, 3);
            ctx.stroke();
            ctx.setLineDash([]);
          }
          ann.contacts[row.track].forEach((iv, k) => {
            const xs = x(iv.start - 0.5), xe = x(iv.end + 0.5);
            ctx.globalAlpha = t.hand ? 1 : 0.55;
            ctx.fillStyle = SIDE_COLORS[t.side];
            roundRect(ctx, xs, y + 4, Math.max(2, xe - xs), ROW_H - 8, 3);
            ctx.fill();
            ctx.globalAlpha = 1;
            if (selection && selection.track === row.track && selection.index === k) {
              ctx.strokeStyle = "#1f2329";
              ctx.lineWidth = 2;
              roundRect(ctx, xs - 1, y + 3, Math.max(2, xe - xs) + 2, ROW_H - 6, 4);
              ctx.stroke();
              ctx.lineWidth = 1;
            }
          });
        } else {
          for (const m of cleanup) {
            const xs = x(m.start - 0.5), xe = x(m.end + 0.5);
            ctx.fillStyle = m.enabled ? "#c2410c" : "transparent";
            ctx.strokeStyle = "#c2410c";
            ctx.globalAlpha = m.enabled ? 0.6 : 1;
            ctx.fillRect(xs, y + 6, Math.max(3, xe - xs), ROW_H - 12);
            ctx.globalAlpha = 1;
            if (!m.enabled) ctx.strokeRect(xs + 0.5, y + 6.5, Math.max(3, xe - xs) - 1, ROW_H - 13);
          }
        }
      });

      // Label column divider and playhead.
      ctx.fillStyle = "#e3e6ea";
      ctx.fillRect(LABEL_W - 1, RULER_H, 1, h - RULER_H);
      const ph = Math.round(x(player.frame)) + 0.5;
      ctx.strokeStyle = "#d1343a";
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(ph, 0);
      ctx.lineTo(ph, h);
      ctx.stroke();
      ctx.lineWidth = 1;
    };
    redraw.current = draw;
    draw();
    const unsub = props.player.subscribe(draw);
    const ro = new ResizeObserver(draw);
    ro.observe(el);
    return () => {
      unsub();
      ro.disconnect();
    };
  }, [props.player]);

  // Redraw when anything else shown changes.
  useEffect(() => redraw.current(), [props.annotations, props.analysis, props.cleanup, props.added, props.selection]);

  const local = (e: PointerEvent | MouseEvent) => {
    const r = canvas.current!.getBoundingClientRect();
    return [e.clientX - r.left, e.clientY - r.top] as const;
  };

  const onPointerDown = (e: PointerEvent) => {
    if (e.button !== 0) return;
    const [px, py] = local(e);
    const { frameAt } = geometry();
    const p = latest.current;
    const hit = hitTest(px, py);
    canvas.current!.setPointerCapture(e.pointerId);
    p.player.pause();
    if (hit.kind === "boundary") {
      p.onEditBegin();
      drag.current = { kind: "boundary", index: hit.index };
    } else if (hit.kind === "edge") {
      p.onSelect({ track: hit.track, index: hit.index });
      p.onEditBegin();
      drag.current = { kind: "edge", track: hit.track, index: hit.index, side: hit.side };
    } else if (hit.kind === "bar") {
      p.onSelect({ track: hit.track, index: hit.index });
      p.onEditBegin();
      drag.current = { kind: "move", track: hit.track, index: hit.index, grab: frameAt(px), original: { ...p.annotations!.contacts[hit.track][hit.index] } };
      canvas.current!.style.cursor = "grabbing";
    } else if (hit.kind !== "none") {
      if (hit.kind === "empty") p.onSelect(null);
      drag.current = { kind: "scrub" };
      p.player.seek(frameAt(px));
    }
  };

  const onPointerMove = (e: PointerEvent) => {
    const [px, py] = local(e);
    const el = canvas.current!;
    const d = drag.current;
    if (!d || !el.hasPointerCapture(e.pointerId)) {
      const hit = hitTest(px, py);
      el.style.cursor = hit.kind === "boundary" || hit.kind === "edge" ? "ew-resize" : hit.kind === "bar" ? "grab" : hit.kind === "none" ? "default" : "pointer";
      return;
    }
    const p = latest.current;
    const f = geometry().frameAt(px);
    const ann = p.annotations;
    if (d.kind === "scrub" || !ann) {
      p.player.seek(f);
      return;
    }
    if (d.kind === "boundary") {
      const next = movePhaseBoundary(ann, d.index, f);
      p.onEdit(next);
      p.player.seek(next.phases[d.index + 1].start);
    } else if (d.kind === "edge") {
      const iv = ann.contacts[d.track][d.index];
      const next = setInterval(ann, d.track, d.index, d.side === "start" ? { start: f, end: iv.end } : { start: iv.start, end: f });
      p.onEdit(next);
      const nv = next.contacts[d.track][d.index];
      p.player.seek(d.side === "start" ? nv.start : nv.end);
    } else {
      p.onEdit(shiftInterval(ann, d.track, d.index, d.original, f - d.grab));
    }
  };

  const onPointerUp = (e: PointerEvent) => {
    const d = drag.current;
    drag.current = null;
    canvas.current!.releasePointerCapture(e.pointerId);
    if (d && d.kind !== "scrub") latest.current.onEditEnd();
    onPointerMove(e);
  };

  const onDoubleClick = (e: MouseEvent) => {
    const [px, py] = local(e);
    const hit = hitTest(px, py);
    if (hit.kind === "empty" && hit.track) latest.current.onAdd(hit.track, geometry().frameAt(px));
  };

  const hasCleanup = props.cleanup.length > 0;
  return (
    <canvas
      ref={canvas}
      class="timeline"
      style={{ height: `${timelineHeight(hasCleanup)}px` }}
      aria-label="Timeline with phase, hand, foot and clean-up tracks. Click or drag empty space to move through the motion."
      onPointerDown={onPointerDown}
      onPointerMove={onPointerMove}
      onPointerUp={onPointerUp}
      onPointerCancel={onPointerUp}
      onDblClick={onDoubleClick}
    />
  );
}

function roundRect(ctx: CanvasRenderingContext2D, x: number, y: number, w: number, h: number, r: number) {
  const rr = Math.min(r, w / 2, h / 2);
  ctx.beginPath();
  ctx.moveTo(x + rr, y);
  ctx.arcTo(x + w, y, x + w, y + h, rr);
  ctx.arcTo(x + w, y + h, x, y + h, rr);
  ctx.arcTo(x, y + h, x, y, rr);
  ctx.arcTo(x, y, x + w, y, rr);
  ctx.closePath();
}

import { setInterval, type Annotations, type FootFloat } from "../core/annotations";
import { SIDE_COLORS } from "./skeletonView";
import { TRACKS, type Selection } from "./Timeline";

interface Props {
  annotations: Annotations;
  frameTime: number;
  selection: Selection | null;
  floats: FootFloat[];
  canUndo: boolean;
  canRedo: boolean;
  edited: boolean;
  onCommit: (next: Annotations) => void;
  onDelete: () => void;
  onSelect: (s: Selection | null) => void;
  onSeek: (frame: number) => void;
  onUndo: () => void;
  onRedo: () => void;
  onReset: () => void;
}

export function AnnotationPanel(p: Props) {
  const dt = p.frameTime;
  const t = (f: number) => (f * dt).toFixed(2);
  const sel = p.selection;
  const selIv = sel ? p.annotations.contacts[sel.track][sel.index] : null;
  const selTrack = sel ? TRACKS.find((x) => x.id === sel.track)! : null;
  const worstFloat = p.floats.reduce<FootFloat | null>((m, x) => (!m || x.cm > m.cm ? x : m), null);

  const edit = (field: "start" | "end", seconds: number) => {
    if (!sel || !selIv || !Number.isFinite(seconds)) return;
    const f = Math.round(seconds / dt);
    p.onCommit(setInterval(p.annotations, sel.track, sel.index, field === "start" ? { start: f, end: selIv.end } : { start: selIv.start, end: f }));
  };

  return (
    <section>
      <h2>Phases and contacts</h2>
      {sel && selIv && selTrack ? (
        <div class="selected">
          <div class="selected-title">
            <span class="dot" style={{ background: SIDE_COLORS[selTrack.side] }} />
            <strong>{selTrack.label} {selTrack.hand ? "holds the object" : "planted"}</strong>
            <span class="muted">{sel.index + 1} of {p.annotations.contacts[sel.track].length}</span>
          </div>
          <div class="times">
            <label>From <input class="num" type="number" step={0.01} min={0} value={t(selIv.start)}
              onChange={(e) => edit("start", Number(e.currentTarget.value))} /> s</label>
            <label>to <input class="num" type="number" step={0.01} min={0} value={t(selIv.end)}
              onChange={(e) => edit("end", Number(e.currentTarget.value))} /> s</label>
          </div>
          <div class="row-buttons">
            <button onClick={() => p.onSeek(selIv.start)}>Go to start</button>
            <button onClick={() => p.onSeek(selIv.end)}>Go to end</button>
            <button class="link danger" onClick={p.onDelete}>Delete</button>
          </div>
        </div>
      ) : (
        <p class="muted">Select a bar on the timeline to edit it.</p>
      )}

      <ul class="tracks">
        {TRACKS.map((tr) => {
          const list = p.annotations.contacts[tr.id];
          return (
            <li>
              <span class="dot" style={{ background: SIDE_COLORS[tr.side], opacity: tr.hand ? 1 : 0.55 }} />
              <span>{tr.label}</span>
              <span class="muted">
                {list.length === 0 ? "none" : list.length <= 2
                  ? list.map((r, i) => (
                    <button class="row-link" onClick={() => { p.onSelect({ track: tr.id, index: i }); p.onSeek(r.start); }}>
                      {t(r.start)}–{t(r.end)} s
                    </button>
                  ))
                  : `${list.length} ${tr.hand ? "contacts" : "plants"}`}
              </span>
            </li>
          );
        })}
      </ul>

      {worstFloat && worstFloat.cm > 2 && (
        <p class="note warn">
          Planted feet float up to <strong>{worstFloat.cm.toFixed(1)} cm</strong> above where they normally rest
          ({worstFloat.foot === "leftFoot" ? "left" : "right"} foot, {t(worstFloat.frame)} s). That is in the capture data; "Keep planted feet on the floor" under Clean-up fixes it.
        </p>
      )}

      <div class="row-buttons">
        <button onClick={p.onUndo} disabled={!p.canUndo} title="Undo (Ctrl+Z)">Undo</button>
        <button onClick={p.onRedo} disabled={!p.canRedo} title="Redo (Ctrl+Y)">Redo</button>
        <button onClick={p.onReset} disabled={!p.edited}>Reset to detected</button>
      </div>
      <p class="note muted">
        On the timeline: drag a bar's end to resize it, its middle to move it, or a phase boundary to shift it.
        Double-click an empty track to add a bar; Delete removes the selected one.
      </p>
    </section>
  );
}

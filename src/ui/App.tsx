import { useEffect, useMemo, useRef, useState } from "preact/hooks";
import { analyzeClip, guessClipUnits, LENGTH_UNITS, reachRole, type ClipAnalysis, type Hand, type UnitGuess } from "../core/analysis";
import {
  addInterval, detectAnnotations, footFloat, PHASE_LABELS, phaseAt, removeInterval,
  type Annotations, type ContactTrack,
} from "../core/annotations";
import { parseBvh, scaleClip, type BvhClip } from "../core/bvh";
import { findArm, palmFacing } from "../core/armIk";
import { adaptBody, syncHands } from "../core/body";
import { bodyMotion, handGaps, holdOf, objectTrack } from "../core/carry";
import { applyCleanup, detectJitter, JITTER } from "../core/cleanup";
import { groundFeet } from "../core/feet";
import { planGrasps, withEdits } from "../core/grasp";
import type { Vec3 } from "../core/math";
import { guessObjectUnits, guessUpAxis } from "../core/objectUnits";
import { computeTrajectories, type Trajectories } from "../core/skeleton";
import { AnnotationPanel } from "./AnnotationPanel";
import { CleanupPanel, type CleanupState } from "./CleanupPanel";
import { bvhBlob, fileBase, glbBlob, saveFile } from "./exportFiles";
import { ExportPanel } from "./ExportPanel";
import { loadObjectFiles, OBJECT_ACCEPT, sampleObject } from "./objectLoader";
import { ObjectPanel, type ObjectState } from "./ObjectPanel";
import { PlacedObject, type ObjectSettings } from "./placedObject";
import { Player } from "./player";
import { SIDE_COLORS } from "./skeletonView";
import { Timeline, type Selection } from "./Timeline";
import { Viewport } from "./viewport";

interface MotionState {
  name: string;
  raw: BvhClip;
  unit: UnitGuess;
  guessedUnit: UnitGuess;
  /** The motion as loaded, in cm. The ghost shows this. */
  original: BvhClip;
  analysis: ClipAnalysis;
}

/** Annotations with undo and redo. `detected` is what "Reset to detected" goes back to. */
interface AnnState {
  detected: Annotations;
  present: Annotations;
  past: Annotations[];
  future: Annotations[];
}

const HISTORY_LIMIT = 200;
const ROLE_TITLE = { pickup: "Pickup", setDown: "Set down", reach: "Reach" };
const message = (e: unknown) => (e instanceof Error ? e.message : String(e));
const fmt = (v: number, d = 1) => v.toFixed(d);

function makeCleanup(original: BvhClip, thresholdDeg: number, prev?: CleanupState): CleanupState {
  const regions = detectJitter(original, { ...JITTER, thresholdDeg });
  // Keep the user's "off" choices: a region found again at a new threshold
  // grows or shrinks, so match it by overlap on the same joint.
  const off = prev?.regions.filter((_, i) => !prev.enabled[i]) ?? [];
  const enabled = regions.map((r) => !off.some((o) => o.joint === r.joint && o.start <= r.end && r.start <= o.end));
  return { thresholdDeg, regions, enabled, clip: applyCleanup(original, regions.filter((_, i) => enabled[i])) };
}

export function App() {
  const player = useMemo(() => new Player(), []);
  const viewHost = useRef<HTMLDivElement>(null);
  const viewport = useRef<Viewport | null>(null);
  const bvhInput = useRef<HTMLInputElement>(null);
  const objectInput = useRef<HTMLInputElement>(null);

  const [motion, setMotion] = useState<MotionState | null>(null);
  const [cleanup, setCleanup] = useState<CleanupState | null>(null);
  const [ann, setAnn] = useState<AnnState | null>(null);
  const [selection, setSelection] = useState<Selection | null>(null);
  const [obj, setObj] = useState<ObjectState | null>(null);
  const [view, setView] = useState({ follow: true, ghost: true, markers: true, contacts: true });
  const [feetOnFloor, setFeetOnFloor] = useState(true);
  const [error, setError] = useState<string | null>(null);
  const [notice, setNotice] = useState<string | null>(null);
  const [busy, setBusy] = useState<string | null>(null);
  const [dragging, setDragging] = useState(false);
  const dragStart = useRef<Annotations | null>(null);

  // Edits read the latest state through this, and write through it, so that
  // several edits before the next render (fast clicks, key repeat) all count.
  const live = useRef({ ann, selection, cleanup });
  live.current = { ann, selection, cleanup };
  const putAnn = (s: AnnState) => {
    live.current.ann = s;
    setAnn(s);
  };

  useEffect(() => {
    const v = new Viewport(viewHost.current!);
    viewport.current = v;
    const unsub = player.subscribe(() => v.setFrame(player.frame));
    if (import.meta.env.DEV) (window as unknown as { __mocap: unknown }).__mocap = { viewport: v, player };
    // Dragging a grasp point over the object's surface.
    v.graspDrag = {
      start: () => player.pause(),
      move: (hand, point, normal) =>
        setObj((o) => o && { ...o, edits: { ...o.edits, [hand]: { hand, point, normal, edited: true } } }),
      end: () => {},
    };
    return () => {
      unsub();
      player.pause();
      v.dispose();
    };
  }, [player]);

  useEffect(() => {
    if (!notice) return;
    const t = setTimeout(() => setNotice(null), 3500);
    return () => clearTimeout(t);
  }, [notice]);

  const clip = cleanup?.clip ?? null;
  const tr = useMemo<Trajectories | null>(() => (clip ? computeTrajectories(clip) : null), [clip]);

  const showMotion = (name: string, raw: BvhClip, unit: UnitGuess, guessedUnit: UnitGuess, keepFrame = false) => {
    const original = scaleClip(raw, unit.toCm);
    const cl = makeCleanup(original, cleanup?.thresholdDeg ?? JITTER.thresholdDeg);
    const analysis = analyzeClip(cl.clip);
    const detected = detectAnnotations(cl.clip, analysis);
    const frame = player.frame;
    setMotion({ name, raw, unit, guessedUnit, original, analysis });
    live.current.cleanup = cl;
    setCleanup(cl);
    putAnn({ detected, present: detected, past: [], future: [] });
    setSelection(null);
    viewport.current?.setClip(cl.clip, analysis, original);
    viewport.current?.setAnnotations(detected);
    player.setClip(original.frameCount, original.frameTime);
    if (keepFrame) player.seek(frame);
  };

  /** Clean-up changed: swap the motion in place and re-detect, keeping the user's edits if there are any. */
  const changeCleanup = (change: (c: CleanupState, original: BvhClip) => CleanupState) => {
    const cur = live.current.cleanup, s = live.current.ann;
    if (!motion || !cur || !s) return;
    const next = change(cur, motion.original);
    live.current.cleanup = next;
    setCleanup(next); // the viewport picks up the new motion with the arm IK below
    const detected = detectAnnotations(next.clip, motion.analysis);
    const edited = s.present !== s.detected;
    putAnn({ ...s, detected, present: edited ? s.present : detected });
    if (!edited) setSelection(null);
  };
  const toggleCleanup = (i: number) => changeCleanup((c, original) => {
    const enabled = c.enabled.map((e, k) => (k === i ? !e : e));
    return { ...c, enabled, clip: applyCleanup(original, c.regions.filter((_, k) => enabled[k])) };
  });

  const loadMotionText = (name: string, text: string) => {
    try {
      const raw = parseBvh(text);
      const guess = guessClipUnits(raw);
      showMotion(name, raw, guess, guess);
      setError(null);
    } catch (e) {
      setError(`Could not read ${name}: ${message(e)}`);
    }
  };

  useEffect(() => {
    fetch("samples/69_70.bvh")
      .then((r) => {
        if (!r.ok) throw new Error(`HTTP ${r.status}`);
        return r.text();
      })
      .then((t) => loadMotionText("69_70.bvh", t))
      .catch((e) => setError(`Could not load the sample motion: ${message(e)}`));
  }, []);

  useEffect(() => viewport.current?.setAnnotations(ann?.present ?? null), [ann?.present]);

  // ---- annotation edits and history ----

  const commit = (next: Annotations) => {
    const s = live.current.ann;
    if (!s || next === s.present) return;
    putAnn({ ...s, present: next, past: [...s.past, s.present].slice(-HISTORY_LIMIT), future: [] });
  };
  const undo = () => {
    const s = live.current.ann;
    if (!s || s.past.length === 0) return;
    putAnn({ ...s, present: s.past[s.past.length - 1], past: s.past.slice(0, -1), future: [s.present, ...s.future] });
  };
  const redo = () => {
    const s = live.current.ann;
    if (!s || s.future.length === 0) return;
    putAnn({ ...s, present: s.future[0], past: [...s.past, s.present], future: s.future.slice(1) });
  };
  const deleteSelected = () => {
    const { ann: s, selection: sel } = live.current;
    if (!s || !sel || !s.present.contacts[sel.track][sel.index]) return;
    commit(removeInterval(s.present, sel.track, sel.index));
    setSelection(null);
  };
  const addAt = (track: ContactTrack, frame: number) => {
    const s = live.current.ann;
    if (!s) return;
    const half = Math.round((track.endsWith("Hand") ? 0.25 : 0.15) / player.frameTime);
    const r = addInterval(s.present, track, frame, half);
    if (!r) {
      setNotice("No room there: that frame is already covered.");
      return;
    }
    commit(r.annotations);
    setSelection({ track, index: r.index });
  };

  const timelineEdit = {
    onEditBegin: () => { dragStart.current = live.current.ann?.present ?? null; },
    onEdit: (next: Annotations) => {
      const s = live.current.ann;
      if (s) putAnn({ ...s, present: next });
    },
    onEditEnd: () => {
      const s = live.current.ann, before = dragStart.current;
      dragStart.current = null;
      if (!s || !before || before === s.present) return;
      // A drag that ends where it started is not an edit.
      if (JSON.stringify(before) === JSON.stringify(s.present)) {
        putAnn({ ...s, present: before });
        return;
      }
      putAnn({ ...s, past: [...s.past, before].slice(-HISTORY_LIMIT), future: [] });
    },
  };

  // A selection can point past the end of a track after undo, redo or reset.
  const sel = selection && ann?.present.contacts[selection.track][selection.index] ? selection : null;

  // ---- objects ----

  const installObject = (loaded: ReturnType<typeof sampleObject>) => {
    const guess = guessObjectUnits(loaded.maxDim, loaded.format);
    const placed = new PlacedObject(loaded);
    viewport.current?.setObject(placed);
    setObj({
      placed,
      settings: { unit: guess.unit, upAxis: guessUpAxis(loaded.format), scale: 1, yawDeg: 0, graspMode: "auto", keepUpright: true, moveArms: true, fitBody: true, bothHands: true },
      unitNote: guess.reason,
      edits: {},
    });
  };

  const loadObject = async (files: File[]) => {
    setBusy("Loading object…");
    try {
      installObject(await loadObjectFiles(files));
      setError(null);
    } catch (e) {
      setError(message(e));
    } finally {
      setBusy(null);
    }
  };

  const loadFiles = async (files: File[]) => {
    const bvh = files.find((f) => f.name.toLowerCase().endsWith(".bvh"));
    if (bvh) loadMotionText(bvh.name, await bvh.text());
    else if (files.length) await loadObject(files);
  };

  /** Change object settings. Grasp points the user moved are dropped when the object's shape or the hands used change. */
  const updateSettings = (patch: Partial<ObjectSettings>, note?: string) => {
    setObj((o) => {
      if (!o) return o;
      const reshaped = ["unit", "upAxis", "scale", "graspMode"].some((k) => k in patch);
      return { ...o, settings: { ...o.settings, ...patch }, unitNote: note ?? o.unitNote, edits: reshaped ? {} : o.edits };
    });
  };

  useEffect(() => viewport.current?.setFollow(view.follow), [view.follow]);
  useEffect(() => viewport.current?.setGhostVisible(view.ghost), [view.ghost]);
  useEffect(() => viewport.current?.setMarkersVisible(view.markers), [view.markers]);
  useEffect(() => viewport.current?.setContactsVisible(view.contacts), [view.contacts]);

  // Keyboard: Space play/pause, arrows step, Home/End, undo/redo, Delete, Escape.
  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      const t = e.target as HTMLElement;
      if (t.closest("input, select, textarea")) return;
      const mod = e.ctrlKey || e.metaKey;
      const k = e.key.toLowerCase();
      if (mod && k === "z") e.shiftKey ? redo() : undo();
      else if (mod && k === "y") redo();
      else if (mod) return;
      else if (e.key === " " && t.closest("button")) return; // Space presses the focused button
      else if (e.key === " ") player.toggle();
      else if (e.key === "ArrowLeft") player.step(e.shiftKey ? -12 : -1);
      else if (e.key === "ArrowRight") player.step(e.shiftKey ? 12 : 1);
      else if (e.key === "Home") player.seek(0);
      else if (e.key === "End") player.seek(player.frameCount - 1);
      else if (e.key === "Delete" || e.key === "Backspace") deleteSelected();
      else if (e.key === "Escape") setSelection(null);
      else return;
      e.preventDefault();
    };
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, [player]);

  // Drag and drop anywhere on the page.
  useEffect(() => {
    let depth = 0;
    const enter = (e: DragEvent) => {
      if (!e.dataTransfer?.types.includes("Files")) return;
      e.preventDefault();
      depth++;
      setDragging(true);
    };
    const over = (e: DragEvent) => e.preventDefault();
    const leave = () => {
      depth = Math.max(0, depth - 1);
      if (depth === 0) setDragging(false);
    };
    const drop = (e: DragEvent) => {
      e.preventDefault();
      depth = 0;
      setDragging(false);
      void loadFiles(Array.from(e.dataTransfer?.files ?? []));
    };
    window.addEventListener("dragenter", enter);
    window.addEventListener("dragover", over);
    window.addEventListener("dragleave", leave);
    window.addEventListener("drop", drop);
    return () => {
      window.removeEventListener("dragenter", enter);
      window.removeEventListener("dragover", over);
      window.removeEventListener("dragleave", leave);
      window.removeEventListener("drop", drop);
    };
  }, []);

  const a = motion?.analysis;

  // ---- the object's grasp and motion, derived from everything above ----

  const settings = obj?.settings;
  const size = useMemo<Vec3 | null>(
    () => (obj && settings ? obj.placed.apply(settings) : null),
    [obj?.placed, settings?.unit, settings?.upAxis, settings?.scale],
  );
  const preferred: Hand | null = a?.pickup?.hand ?? null;
  const held = ann && a ? holdOf(ann.present, preferred) : null;
  const holder: Hand = held?.holder ?? preferred ?? "right";
  // Planted feet on the floor and held still (the motion everything below starts from).
  const ground = useMemo(
    () => (clip && a && ann && feetOnFloor ? groundFeet(clip, a, ann.present) : null),
    [clip, a, ann?.present, feetOnFloor],
  );
  const base = ground?.clip ?? clip;
  const body = useMemo(() => (base && a ? bodyMotion(base, a) : null), [base, a]);
  // Which way the holding palm faces when it grabs: one hand grasps the object there.
  const grabFrame = held?.hold.start ?? -1;
  const palmAtGrab = useMemo(
    () => (base && a && body && grabFrame >= 0 ? palmFacing(base, findArm(base, a.rig, holder), grabFrame, body.yaw[grabFrame]) : null),
    [base, a, body, holder, grabFrame],
  );
  const plan = useMemo(
    () => (obj && settings && size
      ? withEdits(planGrasps(obj.placed.surface, size, holder, settings.graspMode, settings.yawDeg, palmAtGrab), obj.edits)
      : null),
    [obj?.placed, size, holder, settings?.graspMode, settings?.yawDeg, obj?.edits, palmAtGrab],
  );
  const track = useMemo(
    () => body && ann && a && plan && size && settings
      ? objectTrack(body, ann.present, preferred, { size, plan, yawDeg: settings.yawDeg, keepUpright: settings.keepUpright, setsDown: !!a.setDown }, a.pickup?.frame ?? 0)
      : null,
    [body, ann?.present, plan, size, settings?.yawDeg, settings?.keepUpright],
  );
  const gaps = useMemo(() => (body && track && plan && ann ? handGaps(body, track, plan, ann.present) : []), [body, track, plan, ann?.present]);
  // Two-hand grasps: both hands hold for as long as the holding hand does.
  const sync = useMemo(
    () => (ann && plan && settings?.bothHands ? syncHands(ann.present, plan, holder) : null),
    [ann?.present, plan, holder, settings?.bothHands],
  );
  // The actor's body fitted and arms moved onto the grasp points (or the motion as it is).
  const adapted = useMemo(
    () => (base && a && ann && body && track && plan && size && obj && settings?.moveArms
      ? adaptBody(base, a.rig, {
        track, plan, ann: sync?.ann ?? ann.present, surface: obj.placed.surface, size, floorY: a.floorY,
        yaw: body.yaw, fit: settings.fitBody, avoid: true,
      })
      : null),
    [base, a, ann?.present, body, track, plan, size, obj?.placed, settings?.moveArms, settings?.fitBody, sync],
  );
  useEffect(() => {
    if (base) viewport.current?.replaceMotion(adapted?.arms.clip ?? base);
  }, [adapted, base]);
  const added = useMemo(
    () => (sync && adapted ? { leftHand: sync.added.left, rightHand: sync.added.right } : undefined),
    [sync, adapted],
  );
  const shownTrack = adapted?.track ?? track;
  useEffect(() => viewport.current?.setObjectTrack(shownTrack), [shownTrack]);
  useEffect(() => viewport.current?.setGrasps(plan?.grasps ?? []), [plan]);
  const floats = useMemo(
    () => (clip && a && ann && tr ? footFloat(clip, a, ann.present, tr) : []),
    [clip, a, ann?.present, tr],
  );
  // ---- export ----

  const shownClip = adapted?.arms.clip ?? base;
  const exportChanges = [
    cleanup?.enabled.some((e) => e) ? "clean-up" : "",
    ground ? "feet on the floor" : "",
    adapted?.fit ? "body fitted" : "",
    adapted ? "hands on the object" : "",
  ].filter(Boolean);
  const objectName = obj ? obj.placed.loaded.name : null;
  const exportObject = obj && shownTrack ? { placed: obj.placed, name: objectName!, track: shownTrack } : null;
  const exportName = () => fileBase(motion!.name) + (exportObject ? `_${fileBase(exportObject.name)}` : "");
  const saveBvh = async () => {
    if (!motion || !shownClip) return;
    const name = `${exportName()}.bvh`;
    setBusy("Saving BVH…");
    try {
      await saveFile(name, bvhBlob(shownClip, motion.unit.toCm));
      setNotice(`Saved ${name}`);
    } catch (e) {
      setError(`${name} was not saved: ${message(e)}`);
    } finally {
      setBusy(null);
    }
  };
  const saveGlb = async () => {
    if (!motion || !shownClip || !a) return;
    setBusy("Writing GLB…");
    try {
      const name = `${exportName()}.glb`;
      const { blob, texturesLost } = await glbBlob({ name: fileBase(motion.name), clip: shownClip, rig: a.rig, object: exportObject });
      try {
        await saveFile(name, blob);
      } catch (e) {
        setError(`${name} was not saved: ${message(e)}`);
        return;
      }
      setNotice(`Saved ${name} (${(blob.size / 1e6).toFixed(1)} MB)` +
        (texturesLost ? `; ${texturesLost} texture${texturesLost > 1 ? "s" : ""} could not be read and ${texturesLost > 1 ? "were" : "was"} left out` : ""));
    } catch (e) {
      setError(`Could not write the GLB: ${message(e)}`);
    } finally {
      setBusy(null);
    }
  };

  // Development: the files the buttons would save, for checking without a download.
  useEffect(() => {
    const w = window as unknown as { __mocap?: Record<string, unknown> };
    if (!import.meta.env.DEV || !w.__mocap || !motion || !shownClip || !a) return;
    w.__mocap.exports = {
      name: exportName(),
      bvh: () => bvhBlob(shownClip, motion.unit.toCm),
      glb: async () => (await glbBlob({ name: fileBase(motion.name), clip: shownClip, rig: a.rig, object: exportObject })).blob,
    };
  });

  const cleanupMarks = useMemo(
    () => cleanup?.regions.map((r, i) => ({ start: r.start, end: r.end, enabled: cleanup.enabled[i] })) ?? [],
    [cleanup],
  );

  return (
    <div class="app">
      <header>
        <h1>Mocap variation</h1>
        <span class="file">{motion ? motion.name : "No motion loaded"}</span>
        <div class="spacer" />
        <button onClick={() => bvhInput.current?.click()}>Load motion (BVH)…</button>
        <button class="primary" onClick={() => objectInput.current?.click()}>Load object…</button>
        <input ref={bvhInput} type="file" accept=".bvh" hidden
          onChange={(e) => { const i = e.currentTarget; void loadFiles(Array.from(i.files ?? [])); i.value = ""; }} />
        <input ref={objectInput} type="file" accept={OBJECT_ACCEPT} multiple hidden
          onChange={(e) => { const i = e.currentTarget; void loadObject(Array.from(i.files ?? [])); i.value = ""; }} />
      </header>

      <main>
        <div class="view" ref={viewHost}>
          {error && (
            <div class="banner error" role="alert">
              <span>{error}</span>
              <button class="link" onClick={() => setError(null)}>Dismiss</button>
            </div>
          )}
          {busy && <div class="banner">{busy}</div>}
          {notice && !error && !busy && <div class="banner" role="status">{notice}</div>}
          {dragging && <div class="drop">Drop a BVH motion, or an object (GLB, glTF, OBJ, STL, PLY)</div>}
          <div class="hint">Drag to orbit · right-drag to pan · scroll to zoom · Space play/pause · ←/→ step</div>
        </div>

        <aside>
          <section>
            <h2>Motion</h2>
            {motion && a ? (
              <>
                <dl>
                  <dt>Length</dt>
                  <dd>{motion.original.frameCount} frames · {fmt((motion.original.frameCount - 1) * motion.original.frameTime, 2)} s · {fmt(1 / motion.original.frameTime, 0)} fps</dd>
                  <dt>File units</dt>
                  <dd>
                    <select value={motion.unit.label} onChange={(e) => {
                      const u = LENGTH_UNITS.find((x) => x.label === e.currentTarget.value)!;
                      showMotion(motion.name, motion.raw, u, motion.guessedUnit, true);
                    }}>
                      {LENGTH_UNITS.map((u) => <option value={u.label}>{u.label}{u.label === motion.guessedUnit.label ? " (guessed)" : ""}</option>)}
                    </select>
                  </dd>
                  <dt>Pelvis height</dt>
                  <dd>{fmt(a.rootHeight)} cm</dd>
                  <dt>Floor</dt>
                  <dd>y = {fmt(a.floorY)} cm</dd>
                </dl>
                <h3>Hand reaches to the floor</h3>
                {a.reaches.length === 0 && <p class="muted">None found: no hand goes below 30% of pelvis height.</p>}
                <ul class="reaches">
                  {a.reaches.map((r) => (
                    <li>
                      <button class="row" onClick={() => player.seek(r.frame)}>
                        <span class="dot" style={{ background: SIDE_COLORS[r.hand] }} />
                        <span>{ROLE_TITLE[reachRole(a, r)]} · {r.hand} hand</span>
                        <span class="muted">{fmt(r.time, 2)} s · {fmt(r.height)} cm up</span>
                      </button>
                    </li>
                  ))}
                </ul>
              </>
            ) : (
              <p class="muted">Loading…</p>
            )}
          </section>

          <ObjectPanel
            obj={obj}
            size={size}
            plan={plan}
            gaps={gaps}
            arms={adapted?.arms.hands ?? null}
            body={adapted?.fit?.report ?? null}
            bodyInside={adapted?.bodyInside ?? null}
            moved={adapted?.moved ?? null}
            collar={adapted?.collar ?? null}
            added={sync?.added ?? null}
            hold={track?.hold ?? null}
            holder={track?.holder ?? null}
            frameTime={motion?.original.frameTime ?? 1 / 120}
            onSettings={updateSettings}
            onResetGrasps={() => setObj((o) => o && { ...o, edits: {} })}
            onSeek={(f) => player.seek(f)}
            onSample={(k) => installObject(sampleObject(k))}
            onRemove={() => { viewport.current?.setObject(null); setObj(null); }}
          />

          {ann && motion && (
            <AnnotationPanel
              annotations={ann.present}
              frameTime={motion.original.frameTime}
              selection={sel}
              floats={feetOnFloor ? [] : floats}
              canUndo={ann.past.length > 0}
              canRedo={ann.future.length > 0}
              edited={ann.present !== ann.detected}
              onCommit={commit}
              onDelete={deleteSelected}
              onSelect={setSelection}
              onSeek={(f) => player.seek(f)}
              onUndo={undo}
              onRedo={redo}
              onReset={() => { const s = live.current.ann; if (s) commit(s.detected); setSelection(null); }}
            />
          )}

          {cleanup && motion && (
            <CleanupPanel
              cleanup={cleanup}
              joints={motion.original.joints}
              frameTime={motion.original.frameTime}
              ground={ground}
              feetOnFloor={feetOnFloor}
              onFeetOnFloor={setFeetOnFloor}
              onToggle={toggleCleanup}
              onThreshold={(deg) => changeCleanup((c, original) => makeCleanup(original, deg, c))}
              onSeek={(f) => player.seek(f)}
            />
          )}

          {motion && shownClip && (
            <ExportPanel
              motionName={motion.name}
              unitLabel={motion.unit.label}
              frameCount={shownClip.frameCount}
              frameTime={shownClip.frameTime}
              objectName={exportObject ? objectName : null}
              objectNote={obj && !exportObject ? "The object has no motion yet (no hand holds it), so the GLB holds only the actor." : null}
              changes={exportChanges}
              busy={!!busy}
              onBvh={() => void saveBvh()}
              onGlb={() => void saveGlb()}
            />
          )}

          <section>
            <h2>View</h2>
            <label class="check"><input type="checkbox" checked={view.follow} onChange={(e) => setView({ ...view, follow: e.currentTarget.checked })} /> Follow the actor</label>
            <label class="check"><input type="checkbox" checked={view.ghost} onChange={(e) => setView({ ...view, ghost: e.currentTarget.checked })} /> Show original motion (ghost)</label>
            <label class="check"><input type="checkbox" checked={view.markers} onChange={(e) => setView({ ...view, markers: e.currentTarget.checked })} /> Show pickup and set-down spots</label>
            <label class="check"><input type="checkbox" checked={view.contacts} onChange={(e) => setView({ ...view, contacts: e.currentTarget.checked })} /> Show contacts, grasp points and hand gaps</label>
          </section>
        </aside>
      </main>

      <footer>
        <PlaybackBar player={player} annotations={ann?.present ?? null} />
        <Timeline
          player={player}
          analysis={a ?? null}
          annotations={ann?.present ?? null}
          cleanup={cleanupMarks}
          added={added}
          selection={sel}
          onSelect={setSelection}
          onAdd={addAt}
          {...timelineEdit}
        />
      </footer>
    </div>
  );
}

function PlaybackBar({ player, annotations }: { player: Player; annotations: Annotations | null }) {
  const [, rerender] = useState(0);
  useEffect(() => player.subscribe(() => rerender((n) => n + 1)), [player]);
  const t = player.frame * player.frameTime;
  const phase = annotations ? phaseAt(annotations, player.frame) : null;
  return (
    <div class="playbar">
      <button class="icon" title="Go to start (Home)" aria-label="Go to start" onClick={() => player.seek(0)}>
        <svg viewBox="0 0 16 16"><path d="M3 3h2v10H3zM14 3v10L6 8z" /></svg>
      </button>
      <button class="icon" title="Previous frame (←)" aria-label="Previous frame" onClick={() => player.step(-1)}>
        <svg viewBox="0 0 16 16"><path d="M11 3v10L4 8z" /></svg>
      </button>
      <button class="icon play" title="Play or pause (Space)" aria-label={player.playing ? "Pause" : "Play"} onClick={() => player.toggle()}>
        {player.playing
          ? <svg viewBox="0 0 16 16"><path d="M4 3h3v10H4zM9 3h3v10H9z" /></svg>
          : <svg viewBox="0 0 16 16"><path d="M4 2.5v11L13.5 8z" /></svg>}
      </button>
      <button class="icon" title="Next frame (→)" aria-label="Next frame" onClick={() => player.step(1)}>
        <svg viewBox="0 0 16 16"><path d="M5 3v10l7-5z" /></svg>
      </button>
      <span class="readout">{t.toFixed(2)} s <span class="muted">· frame {player.frame + 1} / {player.frameCount}</span></span>
      {phase && <span class="phase-chip">{PHASE_LABELS[phase.kind]}</span>}
      <div class="spacer" />
      <label class="inline">Speed
        <select value={String(player.speed)} onChange={(e) => player.setSpeed(Number(e.currentTarget.value))}>
          {[0.1, 0.25, 0.5, 1, 2].map((s) => <option value={String(s)}>{s}×</option>)}
        </select>
      </label>
      <label class="inline"><input type="checkbox" checked={player.loop} onChange={(e) => player.setLoop(e.currentTarget.checked)} /> Loop</label>
    </div>
  );
}

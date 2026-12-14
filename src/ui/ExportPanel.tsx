interface Props {
  motionName: string;
  unitLabel: string;
  frameCount: number;
  frameTime: number;
  /** The object to include, or why there is none. */
  objectName: string | null;
  objectNote: string | null;
  /** What the motion has been changed by, for the summary line. */
  changes: string[];
  busy: boolean;
  onBvh: () => void;
  onGlb: () => void;
}

export function ExportPanel({ motionName, unitLabel, frameCount, frameTime, objectName, objectNote, changes, busy, onBvh, onGlb }: Props) {
  const seconds = ((frameCount - 1) * frameTime).toFixed(2), fps = (1 / frameTime).toFixed(0);
  return (
    <section>
      <h2>Export</h2>
      <p class="muted">
        The motion as the actor shows it{changes.length ? ` (${changes.join(", ")})` : ""}: {frameCount} frames, {seconds} s at {fps} fps.
      </p>
      <div class="export-row">
        <button onClick={onBvh} disabled={busy}>Download BVH</button>
        <span class="muted note">
          The actor only, in the units of {motionName} ({unitLabel}), with its skeleton and channel order. BVH has no place for the object.
        </span>
      </div>
      <div class="export-row">
        <button class="primary" onClick={onGlb} disabled={busy}>Download GLB</button>
        <span class="muted note">
          The actor as a figure on the same skeleton{objectName ? <>, and the {objectName}</> : null}, animated. Metres, Y up; opens in Blender, game engines and web viewers.
        </span>
      </div>
      {objectNote && <p class="note warn">{objectNote}</p>}
    </section>
  );
}

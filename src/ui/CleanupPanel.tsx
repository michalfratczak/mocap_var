import type { BvhClip } from "../core/bvh";
import type { JitterRegion } from "../core/cleanup";

export interface CleanupState {
  thresholdDeg: number;
  regions: JitterRegion[];
  enabled: boolean[];
  /** The motion with the enabled regions smoothed. */
  clip: BvhClip;
}

interface Props {
  cleanup: CleanupState;
  joints: BvhClip["joints"];
  frameTime: number;
  onToggle: (index: number) => void;
  onThreshold: (deg: number) => void;
  onSeek: (frame: number) => void;
}

export function CleanupPanel({ cleanup, joints, frameTime, onToggle, onThreshold, onSeek }: Props) {
  const t = (f: number) => (f * frameTime).toFixed(2);
  return (
    <section>
      <h2>Clean-up</h2>
      {cleanup.regions.length === 0 ? (
        <p class="muted">No joint shakes more than {cleanup.thresholdDeg}° from its smoothed motion.</p>
      ) : (
        <>
          <p class="muted">Stretches where a joint shakes faster than a body can move. Ticked ones are smoothed.</p>
          <ul class="cleanup">
            {cleanup.regions.map((r, i) => (
              <li>
                <input type="checkbox" checked={cleanup.enabled[i]} onChange={() => onToggle(i)}
                  aria-label={`Smooth ${joints[r.joint].name} from ${t(r.start)} to ${t(r.end)} seconds`} />
                <button class="row-link" onClick={() => onSeek(r.start)}>
                  <strong>{joints[r.joint].name}</strong> · {t(r.start)}–{t(r.end)} s <span class="muted">· up to {r.peakDeg.toFixed(0)}°</span>
                </button>
              </li>
            ))}
          </ul>
        </>
      )}
      <label class="field">
        <span>Sensitivity</span>
        <input type="range" min={4} max={20} step={1} value={cleanup.thresholdDeg}
          onChange={(e) => onThreshold(Number(e.currentTarget.value))} />
        <span class="num-readout">{cleanup.thresholdDeg}°</span>
      </label>
      <p class="note muted">Flags shaking larger than this. Lower finds more, including quick toe flicks that may be real. Compare with the ghost of the original.</p>
    </section>
  );
}

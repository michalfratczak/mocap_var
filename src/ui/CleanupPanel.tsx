import type { Extreme } from "../core/armIk";
import type { BvhClip } from "../core/bvh";
import type { JitterRegion } from "../core/cleanup";
import { FEET, type GroundResult } from "../core/feet";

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
  ground: GroundResult | null;
  feetOnFloor: boolean;
  onFeetOnFloor: (on: boolean) => void;
  onToggle: (index: number) => void;
  onThreshold: (deg: number) => void;
  onSeek: (frame: number) => void;
}

/** Worst of an extreme over both feet. */
function worst(list: Extreme[]): Extreme | null {
  return list.filter((e) => e.frame >= 0).reduce<Extreme | null>((m, e) => (!m || e.value > m.value ? e : m), null);
}

export function CleanupPanel({ cleanup, joints, frameTime, ground, feetOnFloor, onFeetOnFloor, onToggle, onThreshold, onSeek }: Props) {
  const t = (f: number) => (f * frameTime).toFixed(2);
  const kept = ground?.feet.filter((r) => r.status === "kept") ?? [];
  const at = (e: Extreme | null, text: string) =>
    e && e.frame >= 0 ? <button class="row-link" onClick={() => onSeek(e.frame)}>{text} at {t(e.frame)} s</button> : <span>{text}</span>;
  const slideB = worst(kept.map((r) => r.slideBefore)), slideA = worst(kept.map((r) => r.slideAfter));
  const floatB = worst(kept.map((r) => r.floatBefore)), floatA = worst(kept.map((r) => r.floatAfter));
  const miss = worst(kept.map((r) => r.miss));
  const tol = FEET.toleranceCm;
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

      <h3>Feet</h3>
      <label class="check">
        <input type="checkbox" checked={feetOnFloor} onChange={(e) => onFeetOnFloor(e.currentTarget.checked)} />
        Keep planted feet on the floor
      </label>
      {feetOnFloor && ground && (
        kept.length === 0 ? (
          <p class="note muted">The hips, knees and ankles were not found in the skeleton, so the feet are left as captured.</p>
        ) : (
          <>
            <table class="checks">
              <thead><tr><th>While planted</th><th>Captured</th><th>Now</th><th>Target</th></tr></thead>
              <tbody>
                {[
                  { name: "Floating or sinking", b: floatB, a: floatA },
                  { name: "Sliding", b: slideB, a: slideA },
                ].map((row) => {
                  const ok = !row.a || row.a.value <= tol + 0.05;
                  return (
                    <tr class={ok ? "ok" : "bad"}>
                      <td>{row.name}</td>
                      <td>{row.b ? `${row.b.value.toFixed(1)} cm` : "–"}</td>
                      <td>{row.a ? at(row.a, `${row.a.value.toFixed(1)} cm`) : "–"}</td>
                      <td><span class="mark" aria-label={ok ? "met" : "not met"}>{ok ? "✓" : "✗"}</span> ≤ {tol} cm</td>
                    </tr>
                  );
                })}
              </tbody>
            </table>
            <p class="note muted">
              {ground.loweredMax.frame >= 0 && ground.loweredMax.value >= 0.5
                ? <>Where both feet float, the body is lowered: by up to {at(ground.loweredMax, `${ground.loweredMax.value.toFixed(1)} cm`)}. </>
                : null}
              The parts of each foot on the floor are held still; the legs bend to follow.
            </p>
            {miss && miss.value > tol && (
              <p class="note warn">A leg cannot bend far enough to keep its foot in place: {at(miss, `${miss.value.toFixed(1)} cm off`)}.</p>
            )}
          </>
        )
      )}
    </section>
  );
}

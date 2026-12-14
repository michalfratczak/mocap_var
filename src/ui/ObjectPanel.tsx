import type { ComponentChild } from "preact";
import type { Hand } from "../core/analysis";
import type { Interval } from "../core/annotations";
import { ARM_IK, type Extreme, type HandReport } from "../core/armIk";
import { BODY, type BodyPart, type BodyReport } from "../core/body";
import { FEET } from "../core/feet";
import type { HandGap } from "../core/carry";
import type { Grasp, GraspMode, GraspPlan } from "../core/grasp";
import type { Vec3 } from "../core/math";
import { OBJECT_UNITS, type UpAxis } from "../core/objectUnits";
import type { SampleKind } from "./objectLoader";
import type { ObjectSettings, PlacedObject } from "./placedObject";
import { SIDE_COLORS } from "./skeletonView";

export interface ObjectState {
  placed: PlacedObject;
  settings: ObjectSettings;
  unitNote: string;
  /** Grasp points the user moved, by hand (object local frame). */
  edits: Partial<Record<Hand, Grasp>>;
}

interface Props {
  obj: ObjectState | null;
  size: Vec3 | null;
  plan: GraspPlan | null;
  gaps: HandGap[];
  /** Arm IK results per hand, or null when the hands are not moved. */
  arms: HandReport[] | null;
  /** What fitting the body did, or null when it is off. */
  body: BodyReport | null;
  /** Contact stretches added so both hands hold together. */
  added: Record<Hand, Interval[]> | null;
  /** How deep the legs or torso go into the object, and how far it was moved forward to clear them. */
  bodyInside: (Extreme & { part: BodyPart | null }) | null;
  moved: Extreme | null;
  /** How far a collarbone turns to reach further. */
  collar: Extreme | null;
  hold: Interval | null;
  holder: Hand | null;
  frameTime: number;
  onSettings: (patch: Partial<ObjectSettings>, note?: string) => void;
  onResetGrasps: () => void;
  onSample: (k: SampleKind) => void;
  onRemove: () => void;
  onSeek: (frame: number) => void;
}

const fmt = (v: number) => v.toFixed(1);
const HAND_NAME: Record<Hand, string> = { left: "Left hand", right: "Right hand" };

const PART_NAME = { forearm: "forearm", hand: "hand", fingers: "fingers" };
const LIMIT_NAME = {
  elbow: `elbow bends past ${ARM_IK.elbowMaxFlexDeg}°`,
  wrist: `wrist bends past ${ARM_IK.wristMaxBendDeg}°`,
  forearm: `forearm turns past ${ARM_IK.forearmMaxTurnDeg}°`,
};

/** Worst of an extreme over several hands. */
function worst<T extends Extreme>(list: T[]): T | null {
  return list.filter((e) => e.frame >= 0).reduce<T | null>((m, e) => (!m || e.value > m.value ? e : m), null);
}

function describeGrasp(g: Grasp): string {
  const where = g.normal[1] > 0.7 ? "top" : g.normal[1] < -0.7 ? "underneath" : "side";
  return `${where}, ${fmt(g.point[1])} cm up`;
}

export function ObjectPanel(p: Props) {
  const { obj, size, plan } = p;
  const t = (f: number) => (f * p.frameTime).toFixed(2);
  const modes: [GraspMode, string][] = [["auto", "Auto"], ["one", "One hand"], ["two", "Two hands"]];
  const edited = plan?.grasps.some((g) => g.edited) ?? false;
  const other = p.holder === "left" ? "right" : "left";
  const otherGap = p.gaps.find((g) => g.hand === other);
  const lateJoin = plan?.hands === 2 && p.hold && otherGap
    && (otherGap.startFrame < 0 || otherGap.startFrame > p.hold.start + Math.round(0.3 / p.frameTime));

  return (
    <section>
      <h2>Object</h2>
      {!obj ? (
        <>
          <p class="muted">Load a GLB, glTF, OBJ, STL or PLY file, or drop it on the view. With glTF or OBJ, include the .bin, .mtl and texture files.</p>
          <div class="samples">
            <span class="muted">Or try:</span>
            {(["box", "bottle", "ball"] as SampleKind[]).map((k) => (
              <button onClick={() => p.onSample(k)}>{k[0].toUpperCase() + k.slice(1)}</button>
            ))}
          </div>
        </>
      ) : (
        <>
          <dl>
            <dt>File</dt>
            <dd class="ellipsis" title={obj.placed.loaded.name}>{obj.placed.loaded.name}</dd>
            <dt>Triangles</dt>
            <dd>{obj.placed.loaded.triangles.toLocaleString()}</dd>
            <dt>Size</dt>
            <dd><strong>{size ? `${fmt(size[0])} × ${fmt(size[1])} × ${fmt(size[2])} cm` : "–"}</strong><br /><span class="muted">width × height × depth</span></dd>
          </dl>
          <label class="field">
            <span>File units</span>
            <select value={obj.settings.unit.label} onChange={(e) =>
              p.onSettings({ unit: OBJECT_UNITS.find((u) => u.label === e.currentTarget.value)! }, "set by you")}>
              {OBJECT_UNITS.map((u) => <option value={u.label}>{u.label}</option>)}
            </select>
          </label>
          <p class="note muted">{obj.unitNote}</p>
          <div class="field">
            <span>Up axis</span>
            <div class="segmented" role="radiogroup" aria-label="Up axis">
              {(["Y", "Z", "X"] as UpAxis[]).map((ax) => (
                <button role="radio" aria-checked={obj.settings.upAxis === ax} class={obj.settings.upAxis === ax ? "on" : ""}
                  onClick={() => p.onSettings({ upAxis: ax })}>{ax} up</button>
              ))}
            </div>
          </div>
          <label class="field">
            <span>Scale</span>
            <input type="range" min={0.1} max={4} step={0.01} value={obj.settings.scale}
              onInput={(e) => p.onSettings({ scale: Number(e.currentTarget.value) })} />
            <input class="num" type="number" min={0.01} max={100} step={0.05} value={obj.settings.scale}
              onChange={(e) => { const v = Number(e.currentTarget.value); if (v > 0) p.onSettings({ scale: v }); }} />
          </label>
          <label class="field">
            <span>Turn</span>
            <input type="range" min={-180} max={180} step={1} value={obj.settings.yawDeg}
              onInput={(e) => p.onSettings({ yawDeg: Number(e.currentTarget.value) })} />
            <span class="num-readout">{obj.settings.yawDeg}°</span>
          </label>
          <p class="note muted">Turn is relative to the actor: at 0° the object's width runs across the actor's body.</p>

          <h3>Grasp</h3>
          <div class="segmented wide" role="radiogroup" aria-label="Hands used">
            {modes.map(([m, label]) => (
              <button role="radio" aria-checked={obj.settings.graspMode === m} class={obj.settings.graspMode === m ? "on" : ""}
                onClick={() => p.onSettings({ graspMode: m })}>{label}</button>
            ))}
          </div>
          {plan && <p class="note muted">{plan.hands === 1 ? "One hand" : "Two hands"}: {plan.reason}</p>}
          {plan && (
            <ul class="grasps">
              {plan.grasps.map((g) => (
                <li>
                  <span class="dot" style={{ background: SIDE_COLORS[g.hand] }} />
                  <span>{HAND_NAME[g.hand]}</span>
                  <span class="muted">{describeGrasp(g)}{g.edited ? " · moved by you" : ""}</span>
                </li>
              ))}
            </ul>
          )}
          <div class="row-buttons">
            <span class="note muted">Drag a grasp point on the object to move it.</span>
            {edited && <button class="link" onClick={p.onResetGrasps}>Reset grasp points</button>}
          </div>
          <label class="check">
            <input type="checkbox" checked={obj.settings.keepUpright} onChange={(e) => p.onSettings({ keepUpright: e.currentTarget.checked })} />
            Keep upright while carried
          </label>

          {plan && p.hold && (
            <>
              <h3>Hands</h3>
              <label class="check">
                <input type="checkbox" checked={obj.settings.moveArms} onChange={(e) => p.onSettings({ moveArms: e.currentTarget.checked })} />
                Move the hands onto the grasp points
              </label>
              {obj.settings.moveArms && (
                <div class="sub-options">
                  <label class="check">
                    <input type="checkbox" checked={obj.settings.fitBody} onChange={(e) => p.onSettings({ fitBody: e.currentTarget.checked })} />
                    Squat and bend so the hands reach
                  </label>
                  {plan.hands === 2 && (
                    <label class="check">
                      <input type="checkbox" checked={obj.settings.bothHands} onChange={(e) => p.onSettings({ bothHands: e.currentTarget.checked })} />
                      Both hands hold the whole time
                    </label>
                  )}
                </div>
              )}
              {p.arms ? (
                <ArmResults arms={p.arms} body={p.body} added={p.added} bodyInside={p.bodyInside} moved={p.moved} collar={p.collar}
                  fitting={obj.settings.fitBody} t={t} onSeek={p.onSeek} />
              ) : (
                <>
                  <ul class="grasps">
                    {p.gaps.map((g) => (
                      <li>
                        <span class="dot" style={{ background: SIDE_COLORS[g.hand] }} />
                        <span>{HAND_NAME[g.hand]}</span>
                        <span class="muted">
                          {!g.used ? "not used by a one-hand grasp"
                            : g.startFrame < 0 ? "never holds the object in the motion"
                            : (
                              <>
                                <button class="row-link" onClick={() => p.onSeek(g.startFrame)}>{fmt(g.atStart)} cm at {t(g.startFrame)} s</button>
                                {g.maxFrame >= 0 && g.max > g.atStart + 0.5 && (
                                  <>, up to <button class="row-link" onClick={() => p.onSeek(g.maxFrame)}>{fmt(g.max)} cm at {t(g.maxFrame)} s</button></>
                                )}
                              </>
                            )}
                        </span>
                      </li>
                    ))}
                  </ul>
                  <p class="note muted">
                    How far each palm is from its grasp point while it holds, in the captured motion (dashed lines in the view).
                  </p>
                </>
              )}
              {lateJoin && otherGap && !(p.arms && obj.settings.bothHands) && (
                <p class="note warn">
                  The {other} hand {otherGap.startFrame < 0 ? "never holds" : `only holds from ${t(otherGap.startFrame)} s`}, after
                  the pickup at {t(p.hold.start)} s. With "Both hands hold the whole time" it reaches for the object together with the {p.holder} hand.
                </p>
              )}
            </>
          )}
          <button class="link danger" onClick={p.onRemove}>Remove object</button>
        </>
      )}
    </section>
  );
}

/** What the arm IK and the body fit achieved: each hand's state, and the checks against the targets. */
const BODY_PART_NAME: Record<BodyPart, string> = { leftLeg: "left leg", rightLeg: "right leg", torso: "torso" };

function ArmResults({ arms, body, added, bodyInside, moved, collar, fitting, t, onSeek }: {
  arms: HandReport[];
  body: BodyReport | null;
  added: Record<Hand, Interval[]> | null;
  bodyInside: (Extreme & { part: BodyPart | null }) | null;
  moved: Extreme | null;
  collar: Extreme | null;
  fitting: boolean;
  t: (f: number) => string;
  onSeek: (f: number) => void;
}) {
  const used = arms.filter((r) => r.status === "moved" && r.holdFrames > 0);
  const tol = ARM_IK.toleranceCm;
  const seek = (e: Extreme | null, text: string) =>
    e && e.frame >= 0 ? <button class="row-link" onClick={() => onSeek(e.frame)} title={`Go to ${t(e.frame)} s`}>{text}</button> : <span>{text}</span>;
  const reach = worst(used.map((r) => r.reach));
  const slip = worst(used.map((r) => r.slip));
  const inside = worst(used.map((r) => r.inside));
  const limits = used.map((r) => r.limitFirst).filter((l) => l.frame >= 0).sort((a, b) => a.frame - b.frame)[0] ?? null;
  const limitFrames = used.reduce((n, r) => n + r.limitFrames, 0);
  const out = used.filter((r) => r.outOfReach > 0);
  const passing = worst([...used.map((r) => ({ ...r.insideNear, hand: r.hand })), ...used.map((r) => ({ ...r.insideElsewhere, hand: r.hand }))]);
  const kneeOver = body && body.knee.value > FEET.kneeMaxFlexDeg + 0.5 ? body.knee : null;
  const rows: { name: string; result: ComponentChild; target: string; ok: boolean }[] = [
    { name: "Palm to grasp point", result: seek(reach, reach ? `${fmt(reach.value)} cm` : "–"), target: `≤ ${tol} cm`, ok: !reach || reach.value <= tol },
    { name: "Sliding over it", result: seek(slip, slip ? `${fmt(slip.value)} cm` : "–"), target: `≤ ${tol} cm`, ok: !slip || slip.value <= tol },
    {
      name: "Inside the object",
      result: seek(inside, inside && inside.value > 0.05 ? `${fmt(inside.value)} cm (${PART_NAME[inside.part!]})` : "none"),
      target: `≤ ${tol} cm`, ok: !inside || inside.value <= tol,
    },
    {
      name: "Arm joint limits",
      result: limits ? seek(limits, `${LIMIT_NAME[limits.joint!]}, ${t(limitFrames)} s in all`) : "within",
      target: "within", ok: !limits,
    },
  ];
  if (bodyInside) {
    rows.push({
      name: "Object in the legs or torso",
      result: seek(bodyInside, bodyInside.value > 0.05 ? `${fmt(bodyInside.value)} cm (${BODY_PART_NAME[bodyInside.part!]})` : "none"),
      target: `≤ ${tol} cm`, ok: bodyInside.value <= tol,
    });
  }
  if (body) {
    rows.push({
      name: "Feet kept in place",
      result: body.footMissFrames ? seek(body.footMiss, `${fmt(body.footMiss.value)} cm off`) : "yes",
      target: `≤ ${FEET.toleranceCm} cm`, ok: body.footMiss.value <= FEET.toleranceCm,
    });
  }
  const join = (hand: Hand) => {
    const ivs = added?.[hand] ?? [];
    if (!ivs.length) return null;
    const total = ivs.reduce((n, iv) => n + iv.end - iv.start + 1, 0);
    return <>; holds {t(total)} s more than captured, with the other hand</>;
  };
  return (
    <>
      <ul class="grasps">
        {arms.map((r) => (
          <li>
            <span class="dot" style={{ background: SIDE_COLORS[r.hand] }} />
            <span>{HAND_NAME[r.hand]}</span>
            <span class="muted">
              {r.status === "unused" ? "not used by a one-hand grasp"
                : r.status === "noArm" ? "its shoulder, elbow and wrist were not found in the skeleton"
                : r.holdFrames === 0 ? "never holds the object in the motion"
                : r.outOfReach > 0 ? <>out of reach for {t(r.outOfReach)} s, {seek(r.shortBy, `up to ${fmt(r.shortBy.value)} cm short at ${t(r.shortBy.frame)} s`)}</>
                : <>on its grasp point, moved {seek(r.moved, `up to ${fmt(r.moved.value)} cm`)}</>}
              {r.status === "moved" && join(r.hand)}
            </span>
          </li>
        ))}
      </ul>
      {body && (body.squat.frame >= 0 || body.lean.frame >= 0) && (
        <p class="note">
          Body: {body.squat.frame >= 0 && body.squat.value >= 0.5 ? <>squats {seek(body.squat, `up to ${fmt(body.squat.value)} cm deeper`)}</> : "squats no deeper"},
          {" "}{body.lean.frame >= 0 && body.lean.value >= 0.5 ? <>bends {seek(body.lean, `up to ${body.lean.value.toFixed(0)}° further forward`)}</> : "bends no further"}
          {kneeOver ? <>; knees bend up to {kneeOver.value.toFixed(0)}°, as captured</> : null}
          {collar && collar.frame >= 0 && collar.value >= 0.5 ? <>; where that is not enough, a collarbone {seek(collar, `turns up to ${collar.value.toFixed(0)}°`)} to reach further</> : null}.
        </p>
      )}
      {moved && moved.frame >= 0 && moved.value >= 0.5 && (
        <p class="note">
          The object is held {seek(moved, `up to ${fmt(moved.value)} cm further forward`)} than in the capture, to keep it out of the legs and torso.
        </p>
      )}
      {used.length > 0 && (
        <table class="checks">
          <thead><tr><th>While holding</th><th>Worst</th><th>Target</th></tr></thead>
          <tbody>
            {rows.map((row) => (
              <tr class={row.ok ? "ok" : "bad"}>
                <td>{row.name}</td>
                <td>{row.result}</td>
                <td><span class="mark" aria-label={row.ok ? "met" : "not met"}>{row.ok ? "✓" : "✗"}</span> {row.target}</td>
              </tr>
            ))}
          </tbody>
        </table>
      )}
      {out.length > 0 && (
        <p class="note warn">
          Where its grasp point is beyond reach, the {out.map((r) => r.hand).join(" and ")} hand stops short (dashed line in the view).
          {fitting
            ? ` Squatting (knees up to ${FEET.kneeMaxFlexDeg}°) and bending forward (up to ${BODY.maxLeanDeg}° more) is not enough there: try a grasp point nearer the actor, or turn the object.`
            : ` Tick "Squat and bend so the hands reach" to let the body help.`}
        </p>
      )}
      {passing && passing.value > tol && (
        <p class="note warn">
          Before or after it holds the object, the {passing.hand} hand's {PART_NAME[passing.part!]} {passing.part === "fingers" ? "go" : "goes"}
          {" "}{seek(passing, `${fmt(passing.value)} cm into it at ${t(passing.frame)} s`)}.
        </p>
      )}
      <p class="note muted">The actor shows the adapted motion; the ghost shows the captured one.</p>
    </>
  );
}

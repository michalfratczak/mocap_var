# Mocap variation

A browser tool that takes a BVH motion of a person picking up and setting down
an object, and adapts it to a new object mesh. Everything runs in the browser;
uploaded files never leave the machine.

**Status: milestone 4 of 6.** Viewer, playback, BVH core, mesh upload
(milestone 1); phase and contact detection, editable timeline tracks with undo,
jitter clean-up (milestone 2); grasp points on the object's surface, automatic
one- or two-hand grasps, grasp editing, and the object moving with the hand
(milestone 3); arm IK that puts the hands on their grasp points, with joint
limits and contact checks (milestone 4). The body (legs, spine) is not changed
yet: reaching further by bending or squatting is milestone 5.

## Run

```
npm install
npm run dev        # http://localhost:5173
npm test           # core tests (Vitest, Node)
npm run build      # type-check, then static files in dist/
```

## Using it

- The sample `69_70.bvh` (CMU subject 69, trial 70) loads at start. Load or drop
  another BVH to replace it. Length units are guessed from body size and can be
  changed in the Motion panel.
- **Phases and contacts** are detected on load and shown as timeline tracks:
  phases (approach, reach down, lift, carry, set down, after release), when each
  hand holds the object, and when each foot is planted. In the 3D view, a sphere
  marks a hand that holds and a disc marks a planted foot.
- **Editing the tracks:** drag a phase boundary; drag a bar's end to resize it,
  or its middle to move it; double-click an empty track to add a bar; select a
  bar and press Delete to remove it, or type exact times in the panel. The
  playhead follows what you drag. Ctrl+Z undoes, Ctrl+Y or Ctrl+Shift+Z redoes,
  and "Reset to detected" goes back to the automatic result (also undoable).
- **Clean-up** lists stretches where a joint shakes faster than a body can move
  (in 69_70: the left foot and toe at 7.1–7.6 s). Ticked ones are smoothed; the
  actor shows the cleaned motion and the ghost shows the original. Sensitivity
  sets how large the shaking must be (default 10°).
- Load or drop an object: GLB, glTF, OBJ, STL or PLY. For glTF and OBJ, drop the
  `.bin`, `.mtl` and texture files together with it. Units and up axis are
  guessed (glTF metres, STL millimetres and Z up, others by size) and can be
  changed. "Turn" is relative to the actor: at 0° the object's width runs
  across the actor's body.
- **Grasp:** one hand for objects up to 15 cm across and 40 cm tall, two hands
  for anything bigger (on the sides facing the actor's left and right, at half
  height). One hand holds the object where its palm faces when it grabs in the
  captured motion (in 69_70: the far side near the top of a cube, the far side
  of a bottle), so the wrist hardly has to turn; tried against "top" and "side
  facing the actor", this keeps every joint within its limits instead of
  breaking them for half the hold. Override with One hand / Two hands. Grasp
  points sit on the real mesh surface; drag one over the object to move it
  ("Reset grasp points" undoes that).
- **Object motion:** the object rests on the floor where the holding hand
  reaches, moves with that hand from the grab, and ends upright on the floor at
  the set-down. Timing comes from the hand contact bars, so editing them moves
  the pickup and set-down. With two hands the object is centred between the
  hands. "Keep upright while carried" (on by default) never tilts it: in two
  hands it turns with the body, in one hand about the vertical with the hand
  (as a bottle does). Off, it follows the wrist fully, which in 69_70 tilts it
  by up to 70°.
- **Hands:** with "Move the hands onto the grasp points" (on by default) the
  actor's arms are bent so each palm sits on its grasp point, facing the
  surface, for as long as the hand's contact bar lasts; the ghost shows the
  captured arms. The panel lists each hand and checks, while holding: palm to
  grasp point, sliding over the object, hand or forearm inside it, and joint
  limits, against the targets (0.5 cm). Click a result to go to its worst
  frame. Where a grasp point is beyond the arm's reach the hand stops short, a
  dashed line shows what is left, and the panel says for how long. Off, the
  panel shows how far the captured palms are from their grasp points.
- Keys: Space play/pause, ←/→ one frame (Shift: 0.1 s), Home/End, Delete,
  Escape (clear selection), Ctrl+Z / Ctrl+Y.

## How detection works

- **Holding hand:** the hand that reaches lowest first holds from when it
  arrives at the object (within 4 cm of its lowest point, slower than 35 cm/s)
  until it leaves after the set-down.
- **Other hand:** holds while the two hands move together. The vector between
  them, seen from the body's facing direction, changes slower than 30 cm/s for at
  least 0.4 s.
- **Feet:** planted when the heel, ball or toe tip is still (under 25 cm/s) and
  within 12 cm of its lowest height. The limit is loose because in 69_70 the
  feet float 8–10 cm above the floor during the squats. The panel reports how
  far planted feet float. Pinning them to the floor is milestone 5.
- **Phases** split at the holding hand's contact and where the pelvis is back to
  standing height.
- **Arm IK**, per frame and per arm, from the captured pose of that frame:
  the hand takes the smallest turn that makes its palm face the surface, the
  elbow bends about its own hinge axis (measured from the frames where it is
  clearly bent), and the shoulder swings the arm to the target, keeping the
  elbow on the side it was on. The fingers straighten to the skeleton's rest
  pose while holding, because captured finger angles are rough (in 69_70 they
  bend backwards by up to 60°, which pushed the knuckles into the object). The
  change eases in over 0.3 s before a contact and out over 0.3 s after, keeping
  the captured hand motion shifted towards the target, so the hand arrives at
  the speed it arrived at the original object. Only the shoulder, elbow, wrist
  and finger joints of holding arms change.
- **Limits:** elbow bent at most 150° and never locked straight; wrist bent at
  most 80° from the forearm line, kept by turning the hand about the palm
  normal (the palm stays on the surface) before tilting it; forearm rotation
  at most 90° either way from neutral (palm facing the body's middle). A limit
  the captured motion already exceeds is not held against the IK.
- **Body facing** (which way the object turns with the body) comes from the
  line between the hips, smoothed.

Thresholds are in `DETECT` (`src/core/annotations.ts`), `JITTER`
(`src/core/cleanup.ts`), `GRASP` (`src/core/grasp.ts`), `CARRY`
(`src/core/carry.ts`) and `ARM_IK` (`src/core/armIk.ts`).

## Layout

```
src/core/     no browser code; runs in Node
  bvh.ts          BVH read/write, unit scaling
  skeleton.ts     forward kinematics (quaternions)
  rig.ts          finds hands, feet, head, left/right by joint name
  analysis.ts     floor, pelvis height, unit guess, hand reaches (pickup/set-down)
  annotations.ts  phase and contact detection, editing operations
  cleanup.ts      jitter detection and smoothing
  surface.ts      ray and nearest-point queries on the object mesh (three-mesh-bvh)
  grasp.ts        one/two-hand choice, grasp points on the surface
  carry.ts        body facing, palms, the object's motion, hand-to-grasp gaps
  armIk.ts        arm joints, two-bone IK, wrist limits, blending, contact checks
  euler.ts        Euler angles <-> quaternions, all six axis orders
  objectUnits.ts  object unit and up-axis guess
src/ui/       Preact panels, three.js viewport, canvas timeline, mesh loading
test/         golden joint positions from the original CMU ASF/AMC files,
              BVH round trip, analysis, detection, clean-up, editing, surface,
              grasp, object-motion and arm IK checks (the plan's test objects:
              10 cm cube, bottle, 40×30×30 box, 60 cm vase, 70×5×40 tray, ball);
              fixtures/meshes has a test box per format
scripts/make-test-meshes.mjs   regenerates those test boxes
scripts/asfamc2bvh.py          converts CMU (Acclaim ASF/AMC) motions to BVH
```

The golden data in `test/golden/` was computed from CMU's original ASF/AMC
files, independently of the BVH, so the forward kinematics is checked against
the source motion (to 0.001 cm).

## CMU motions

The BVH files in `test/fixtures/` and `public/samples/` were converted from the
[CMU Graphics Lab Motion Capture Database](http://mocap.cs.cmu.edu/) (subject 69
trial 70, subject 115 trial 1) with `scripts/asfamc2bvh.py`. It is plain
Python 3 with no dependencies:

```
python scripts/asfamc2bvh.py 69.asf 69_70.amc 69_70.bvh
```

Output is in centimetres at 120 fps, Y up (`--units m|in|asf`, `--fps 60` for
the few CMU trials captured at 60 fps). The BVH rest pose is the ASF rest pose
with every joint frame aligned to the world axes, and the rotation channels are
Z Y X, unwrapped so they don't jump at ±180°.

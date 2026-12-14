![alt text](image.png)

# Mocap variation

A browser tool that takes a BVH motion of a person picking up and setting down
an object, and adapts it to a new object mesh. Everything runs in the browser;
uploaded files never leave the machine.

**Status: all six milestones done.** Viewer, playback, BVH core, mesh upload
(milestone 1); phase and contact detection, editable timeline tracks with undo,
jitter clean-up (milestone 2); grasp points on the object's surface, automatic
one- or two-hand grasps, grasp editing, and the object moving with the hand
(milestone 3); arm IK that puts the hands on their grasp points, with joint
limits and contact checks (milestone 4); the whole body: planted feet held on
the floor, squatting and bending forward so the hands reach, both hands holding
together, and the object and hands kept out of the body (milestone 5);
export as BVH and GLB, checked by reading the files back, with the plan's test
objects (milestone 6).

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
- **Feet:** with "Keep planted feet on the floor" (Clean-up, on by default),
  planted feet rest on the floor and stay still. In 69_70 the captured feet
  float up to 10 cm and slide 5 cm while planted; after, both are within 1 cm.
  Where both feet float, the whole body is lowered (in 69_70 up to about 7 cm,
  during the squats). The table lists floating and sliding as captured and
  now, against the target (1 cm); click a value to go to its worst frame.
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
- **Body:** with "Squat and bend so the hands reach" (on by default), where a
  grasp point is lower or further than the captured hand went, the actor
  squats deeper and bends forward, by the least of both, easing in before the
  grab and out after the release. The feet stay where they are. Where the knees
  and spine are at their limits and a hand is still short, the collarbone turns
  (up to 25°) to bring the shoulder closer: in 69_70, lifting the 70×5×40 tray
  off the floor. The panel says how much deeper and further, and checks the
  feet. A small object (the cube, the bottle) changes nothing.
- **Both hands:** with two-hand grasps, "Both hands hold the whole time" (on by
  default) makes the other hand hold for as long as the holding hand does: in
  69_70 the captured left hand holds only from 4.0 to 6.4 s, the right from 2.9
  to 7.4 s, which would leave a box held by one side for two seconds. Added
  stretches show dashed on the timeline.
- **Clearance:** the object is held further forward where it would be inside
  the legs or torso (the panel says how much; in 69_70 the sample 30×20×20
  box about 12 cm), and a hand coming in or leaving is lifted along the grasp's normal
  where it would pass through the object.
- **Export** saves the motion as the actor shows it (clean-up, feet, body and
  hands), at its own frame rate:
  - **BVH:** the actor only, in the units of the loaded file, with its
    skeleton, joint names and channel order, so it opens wherever that file
    did. BVH has no place for the object.
  - **GLB:** the actor as the figure the view draws, skinned on the same
    skeleton (one bone per BVH joint, plus End Sites), and the object with its
    materials and colour textures, both animated. Metres, Y up. Opens in
    Blender, game engines and web viewers.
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
  far planted feet float and slide.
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
- **Feet on the floor:** each planted foot's lowest point (heel, ball or toe
  tip) is moved to where that point rests on the floor and held there, weighted
  by how fully each point is down, so the foot can still roll onto its toes.
  Where every planted foot floats, the pelvis is lowered by the least float,
  smoothed. The hip and knee are then bent to put each ankle there; the foot
  keeps its captured rotation, and only the root and legs change. The knee
  bends at most 155° and is never locked straight: within 0.5 cm of the leg's
  full length the ankle gives a little instead, so the knee does not snap when
  it bends again.
- **Squat and lean:** for each frame where a hand holds, the body tries spine
  bends up to 35° more than captured and, for each, the least squat that
  brings every holding shoulder within reach of its grasp point (with the
  elbow still slightly bent). It takes the cheapest (15 cm of squat weighs as
  much as 20° of bend), as deep as the knees allow; the result eases in
  and out over about 0.6 s. The lean is spread over the spine joints below
  the arms. Where the arm IK still falls short, the body is asked for that
  much more.
- **Collarbone:** where a hand is still short with the body at its limits, the
  collarbone (the shoulder's parent joint, such as CMU `lclavicle`) turns the
  shoulder towards the grasp point, by the shortfall plus 1 cm of slack, at
  most 25°, eased like the squat. The whole arm turns with it before the arm
  IK runs.
- **Clearance:** the legs (hip to toes) and torso (root to head) are sampled
  every 3 cm and tested against the mesh. Where they are inside the object,
  the object's path is moved forward (in the body's facing) by as much as it
  takes, plus 1 cm, easing in and out over about 0.6 s. Where a hand or
  forearm passes through the object while reaching or letting go, it is moved
  out along the grasp's normal (up to three passes), fading out as it closes
  on the grasp point.
- **GLB file:** one node per BVH joint at its OFFSET (rest pose: every
  rotation 0) and a `<joint>_end` node per End Site; the figure's parts are
  bound rigidly to the joint that moves them; one animation, sampled at every
  frame (LINEAR), with a rotation track per joint, a translation track for the
  root, and the object's translation and rotation. Written by
  `src/core/glb.ts` rather than three's exporter, so the tests can read back
  exactly what the app saves.
- **Body facing** (which way the object turns with the body) comes from the
  line between the hips, smoothed.

Thresholds are in `DETECT` (`src/core/annotations.ts`), `JITTER`
(`src/core/cleanup.ts`), `GRASP` (`src/core/grasp.ts`), `CARRY`
(`src/core/carry.ts`), `ARM_IK` (`src/core/armIk.ts`), `FEET`
(`src/core/feet.ts`), and `BODY` and `AVOID` (`src/core/body.ts`).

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
  feet.ts         planted feet on the floor: pelvis lowering, leg IK
  body.ts         squat and lean, both hands holding, clearance; runs it all
  vec.ts          small vector, quaternion and smoothing helpers
  actorShape.ts   the actor's figure (bones, joint balls, head, side colours)
  glb.ts          GLB writer (skinned figure, skeleton, object, animation) and reader
  meshExport.ts   the loaded object's meshes and materials, for the GLB
  euler.ts        Euler angles <-> quaternions, all six axis orders
  objectUnits.ts  object unit and up-axis guess
src/ui/       Preact panels, three.js viewport, canvas timeline, mesh loading,
              file export (texture encoding, downloads)
test/         golden joint positions from the original CMU ASF/AMC files,
              BVH round trip, analysis, detection, clean-up, editing, surface,
              grasp, object-motion, arm IK, feet and body checks, and export:
              BVH and GLB read back (also through three's GLTFLoader) and
              compared with the motion, frame by frame and vertex by vertex
              (the plan's test objects: 10 cm cube, 40×30×30 box, 60 cm vase,
              70×5×40 tray, ball, plus a bottle; pipeline.ts runs them all);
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

/** Forward kinematics: joint positions and rotations in world space for a frame. */
import type { BvhClip } from "./bvh";
import { qAxis, qMul, qRotate } from "./math";

export interface Pose {
  /** World position of each joint, 3 values per joint. */
  pos: Float64Array;
  /** World rotation of each joint as a quaternion [x, y, z, w], 4 values per joint. */
  rot: Float64Array;
  /** World position of each joint's End Site, 3 values per joint; NaN where the joint has none. */
  end: Float64Array;
}

export function createPose(clip: BvhClip): Pose {
  const n = clip.joints.length;
  return {
    pos: new Float64Array(n * 3),
    rot: new Float64Array(n * 4),
    end: new Float64Array(n * 3).fill(NaN),
  };
}

const local = new Float64Array(4);
const axisQ = new Float64Array(4);
const tmpQ = new Float64Array(4);
const tmpV = new Float64Array(3);

/** Compute the world pose of `frame` (clamped to the clip) into `out`. */
export function computePose(clip: BvhClip, frame: number, out: Pose = createPose(clip)): Pose {
  const f = Math.max(0, Math.min(clip.frameCount - 1, Math.round(frame)));
  const base = f * clip.channelCount;
  const { joints, data } = clip;
  const { pos, rot, end } = out;
  for (let j = 0; j < joints.length; j++) {
    const jt = joints[j];
    let tx = jt.offset[0], ty = jt.offset[1], tz = jt.offset[2];
    local[0] = 0; local[1] = 0; local[2] = 0; local[3] = 1;
    for (let c = 0; c < jt.channelCodes.length; c++) {
      const code = jt.channelCodes[c];
      const v = data[base + jt.channelOffset + c];
      if (code === 0) tx += v;
      else if (code === 1) ty += v;
      else if (code === 2) tz += v;
      else {
        qAxis(code - 3, v, axisQ, 0);
        qMul(local, 0, axisQ, 0, tmpQ, 0);
        local.set(tmpQ);
      }
    }
    const p3 = j * 3, p4 = j * 4;
    if (jt.parent < 0) {
      pos[p3] = tx; pos[p3 + 1] = ty; pos[p3 + 2] = tz;
      rot.set(local, p4);
    } else {
      const q3 = jt.parent * 3, q4 = jt.parent * 4;
      qRotate(rot, q4, tx, ty, tz, tmpV, 0);
      pos[p3] = pos[q3] + tmpV[0];
      pos[p3 + 1] = pos[q3 + 1] + tmpV[1];
      pos[p3 + 2] = pos[q3 + 2] + tmpV[2];
      qMul(rot, q4, local, 0, rot, p4);
    }
    if (jt.endSite) {
      qRotate(rot, p4, jt.endSite[0], jt.endSite[1], jt.endSite[2], tmpV, 0);
      end[p3] = pos[p3] + tmpV[0];
      end[p3 + 1] = pos[p3 + 1] + tmpV[1];
      end[p3 + 2] = pos[p3 + 2] + tmpV[2];
    }
  }
  return out;
}

/** Joint and End Site positions for every frame (frame-major, 3 values per joint). */
export interface Trajectories {
  joints: number;
  pos: Float64Array;
  end: Float64Array;
}

export function computeTrajectories(clip: BvhClip): Trajectories {
  const n = clip.joints.length;
  const pos = new Float64Array(clip.frameCount * n * 3);
  const end = new Float64Array(clip.frameCount * n * 3);
  const pose = createPose(clip);
  for (let f = 0; f < clip.frameCount; f++) {
    computePose(clip, f, pose);
    pos.set(pose.pos, f * n * 3);
    end.set(pose.end, f * n * 3);
  }
  return { joints: n, pos, end };
}

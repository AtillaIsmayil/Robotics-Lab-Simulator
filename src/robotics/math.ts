import type { JointVector, Mat3, Mat4, Vec3 } from "./types";

export const add3 = (a: Vec3, b: Vec3): Vec3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
export const sub3 = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
export const scale3 = (a: Vec3, s: number): Vec3 => [a[0] * s, a[1] * s, a[2] * s];
export const dot3 = (a: Vec3, b: Vec3): number => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
export const cross3 = (a: Vec3, b: Vec3): Vec3 => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
export const length3 = (a: Vec3): number => Math.sqrt(dot3(a, a));
export const normalize3 = (a: Vec3): Vec3 => { const n = length3(a) || 1; return scale3(a, 1 / n); };
export const lerp3 = (a: Vec3, b: Vec3, t: number): Vec3 => add3(a, scale3(sub3(b, a), t));
export const identity3: Mat3 = [1, 0, 0, 0, 1, 0, 0, 0, 1];
export const identity4: Mat4 = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
export const translate4 = (x: number, y: number, z: number): Mat4 => [1, 0, 0, x, 0, 1, 0, y, 0, 0, 1, z, 0, 0, 0, 1];
export const rotation4 = (m: Mat3): Mat4 => [m[0], m[1], m[2], 0, m[3], m[4], m[5], 0, m[6], m[7], m[8], 0, 0, 0, 0, 1];
export const mat4Mul = (a: Mat4, b: Mat4): Mat4 => {
  const out = new Array(16).fill(0) as Mat4;
  for (let r = 0; r < 4; r++) for (let c = 0; c < 4; c++) for (let k = 0; k < 4; k++) out[r * 4 + c] += a[r * 4 + k] * b[k * 4 + c];
  return out;
};
export const transformPoint4 = (m: Mat4, v: Vec3): Vec3 => [m[0] * v[0] + m[1] * v[1] + m[2] * v[2] + m[3], m[4] * v[0] + m[5] * v[1] + m[6] * v[2] + m[7], m[8] * v[0] + m[9] * v[1] + m[10] * v[2] + m[11]];
export const transformDirection4 = (m: Mat4, v: Vec3): Vec3 => [m[0] * v[0] + m[1] * v[1] + m[2] * v[2], m[4] * v[0] + m[5] * v[1] + m[6] * v[2], m[8] * v[0] + m[9] * v[1] + m[10] * v[2]];
export const mat3Mul = (a: Mat3, b: Mat3): Mat3 => {
  const out = new Array(9).fill(0) as Mat3;
  for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) for (let k = 0; k < 3; k++) out[r * 3 + c] += a[r * 3 + k] * b[k * 3 + c];
  return out;
};
export const rotX = (q: number): Mat3 => { const c = Math.cos(q), s = Math.sin(q); return [1, 0, 0, 0, c, -s, 0, s, c]; };
export const rotY = (q: number): Mat3 => { const c = Math.cos(q), s = Math.sin(q); return [c, 0, s, 0, 1, 0, -s, 0, c]; };
export const rotZ = (q: number): Mat3 => { const c = Math.cos(q), s = Math.sin(q); return [c, -s, 0, s, c, 0, 0, 0, 1]; };
export const mat3Vec = (m: Mat3, v: Vec3): Vec3 => [m[0] * v[0] + m[1] * v[1] + m[2] * v[2], m[3] * v[0] + m[4] * v[1] + m[5] * v[2], m[6] * v[0] + m[7] * v[1] + m[8] * v[2]];
export const transpose3 = (m: Mat3): Mat3 => [m[0], m[3], m[6], m[1], m[4], m[7], m[2], m[5], m[8]];
export const orientationErrorVector = (target: Mat3, current: Mat3): Vec3 => {
  const r = mat3Mul(target, transpose3(current));
  const cosine = Math.min(1, Math.max(-1, (r[0] + r[4] + r[8] - 1) * 0.5));
  const angle = Math.acos(cosine);
  const axis: Vec3 = [r[7] - r[5], r[2] - r[6], r[3] - r[1]];
  const n = length3(axis);
  if (angle < 1e-9) return [0, 0, 0];
  if (n > 1e-7) return scale3(axis, angle / n);
  // At pi the skew part vanishes; recover an axis from the symmetric diagonal.
  const candidates: Vec3 = [Math.sqrt(Math.max(0, (r[0] + 1) / 2)), Math.sqrt(Math.max(0, (r[4] + 1) / 2)), Math.sqrt(Math.max(0, (r[8] + 1) / 2))];
  if (r[1] + r[3] < 0) candidates[1] *= -1;
  if (r[2] + r[6] < 0) candidates[2] *= -1;
  return scale3(normalize3(candidates), angle);
};
export const orientationDistance = (a: Mat3, b: Mat3): number => length3(orientationErrorVector(a, b));
export const rotationFromVector = (vector: Vec3): Mat3 => {
  const angle = length3(vector);
  if (angle < 1e-10) return identity3;
  const [x, y, z] = scale3(vector, 1 / angle);
  const c = Math.cos(angle), s = Math.sin(angle), t = 1 - c;
  return [t * x * x + c, t * x * y - s * z, t * x * z + s * y,
    t * x * y + s * z, t * y * y + c, t * y * z - s * x,
    t * x * z - s * y, t * y * z + s * x, t * z * z + c];
};
export const interpolateOrientation = (from: Mat3, to: Mat3, t: number): Mat3 => mat3Mul(rotationFromVector(scale3(orientationErrorVector(to, from), t)), from);
export const eulerXYZ = (x: number, y: number, z: number): Mat3 => mat3Mul(mat3Mul(rotZ(z), rotY(y)), rotX(x));
export const clampJoints = (q: JointVector, limits: ReadonlyArray<readonly [number, number]>): JointVector => q.map((v, i) => Math.min(limits[i][1], Math.max(limits[i][0], v))) as JointVector;
export const jointDistance = (a: JointVector, b: JointVector): number => Math.sqrt(a.reduce((s, v, i) => s + (v - b[i]) ** 2, 0));
export const lerpJoints = (a: JointVector, b: JointVector, t: number): JointVector => a.map((v, i) => v + (b[i] - v) * t) as JointVector;

export function solveLinear(matrix: number[][], vector: number[]): number[] | null {
  const n = vector.length;
  const a = matrix.map((row, i) => [...row, vector[i]]);
  for (let col = 0; col < n; col++) {
    let pivot = col;
    for (let r = col + 1; r < n; r++) if (Math.abs(a[r][col]) > Math.abs(a[pivot][col])) pivot = r;
    if (Math.abs(a[pivot][col]) < 1e-12) return null;
    [a[col], a[pivot]] = [a[pivot], a[col]];
    const divisor = a[col][col];
    for (let c = col; c <= n; c++) a[col][c] /= divisor;
    for (let r = 0; r < n; r++) if (r !== col) { const factor = a[r][col]; for (let c = col; c <= n; c++) a[r][c] -= factor * a[col][c]; }
  }
  return a.map(row => row[n]);
}

export const zeroJoints: JointVector = [0, 0, 0, 0, 0, 0];

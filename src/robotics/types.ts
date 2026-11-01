export type Vec3 = [number, number, number];
export type Mat3 = [number, number, number, number, number, number, number, number, number];
export type Mat4 = [number, number, number, number, number, number, number, number, number, number, number, number, number, number, number, number];
export type JointVector = [number, number, number, number, number, number];
export type Pose = { position: Vec3; orientation: Mat3 };

export type Obstacle = {
  id: string;
  label: string;
  kind: "sphere" | "box";
  position: Vec3;
  radius?: number;
  size?: Vec3;
};

export type RobotModel = {
  baseHeight: number;
  shoulderOffset: number;
  upperArm: number;
  forearm: number;
  wristLink: number;
  toolLength: number;
  jointLimits: ReadonlyArray<readonly [number, number]>;
  linkRadii: number[];
};

export type FKResult = { pose: Pose; joints: Vec3[]; axes: Vec3[] };
export type IKResult = {
  success: boolean;
  joints: JointVector;
  positionError: number;
  orientationError: number;
  iterations: number;
  reason?: string;
};

export type PlanningStrategy = "joint" | "cartesian" | "rrt";
export type Trajectory = {
  success: boolean;
  strategy: PlanningStrategy;
  configurations: JointVector[];
  positions: Vec3[];
  verified: boolean;
  collision: boolean;
  minimumClearance: number;
  warning?: string;
  reason?: string;
};

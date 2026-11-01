"use client";

import { useEffect, useMemo, useRef } from "react";
import { Canvas, useFrame, useThree } from "@react-three/fiber";
import { ContactShadows, Line, OrbitControls } from "@react-three/drei";
import * as THREE from "three";
import { forwardKinematics } from "@/robotics/model";
import { mat3Vec } from "@/robotics/math";
import { useLabStore } from "@/state/store";
import type { Vec3 } from "@/robotics/types";
import type { Shape, SceneObject } from "@/simulation/engine";

const COLORS: Record<string, string> = { red: "#ef5b56", blue: "#5298f4", green: "#46c98c", yellow: "#ecc64e" };

function Segment({ a, b, radius, color, metalness = 0.62 }: { a: Vec3; b: Vec3; radius: number; color: string; metalness?: number }) {
  const from = new THREE.Vector3(...a), to = new THREE.Vector3(...b);
  const direction = to.clone().sub(from);
  if (direction.length() < 1e-5) return null;
  const quaternion = new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 1, 0), direction.clone().normalize());
  return <mesh position={from.add(to).multiplyScalar(0.5)} quaternion={quaternion} castShadow>
    <cylinderGeometry args={[radius * 0.82, radius, direction.length(), 32, 1]} />
    <meshStandardMaterial color={color} metalness={metalness} roughness={0.29} />
  </mesh>;
}

function ObjectMesh({ item }: { item: SceneObject }) {
  const color = COLORS[item.color];
  const size = item.size;
  const shape: Shape = item.shape;
  return <group position={item.position}>
    {shape === "box" && <mesh castShadow receiveShadow><boxGeometry args={[size, size, size]} /><meshStandardMaterial color={color} metalness={0.2} roughness={0.31} /></mesh>}
    {shape === "sphere" && <mesh castShadow receiveShadow><sphereGeometry args={[size * 0.56, 28, 22]} /><meshStandardMaterial color={color} metalness={0.18} roughness={0.26} /></mesh>}
    {shape === "cylinder" && <mesh castShadow receiveShadow><cylinderGeometry args={[size * 0.47, size * 0.47, size, 28]} /><meshStandardMaterial color={color} metalness={0.22} roughness={0.3} /></mesh>}
    {item.status === "attached" && <mesh><sphereGeometry args={[size * 0.78, 20, 14]} /><meshBasicMaterial color="#ffffff" wireframe transparent opacity={0.5} /></mesh>}
    {item.status === "failed" && <mesh><sphereGeometry args={[size * 0.78, 18, 12]} /><meshBasicMaterial color="#ff5e56" wireframe transparent opacity={0.7} /></mesh>}
  </group>;
}

function RobotArm() {
  const simulation = useLabStore(state => state.simulation);
  const fk = useMemo(() => forwardKinematics(simulation.joints), [simulation.joints]);
  const pose = fk.pose;
  const matrix = new THREE.Matrix4().set(pose.orientation[0], pose.orientation[1], pose.orientation[2], 0,
    pose.orientation[3], pose.orientation[4], pose.orientation[5], 0,
    pose.orientation[6], pose.orientation[7], pose.orientation[8], 0,
    0, 0, 0, 1);
  const wristQuaternion = new THREE.Quaternion().setFromRotationMatrix(matrix);
  const fingerGap = simulation.gripperWidth / 2;
  return <group>
    <mesh position={[0, 0.2, 0]} castShadow><cylinderGeometry args={[0.3, 0.36, 0.4, 48]} /><meshStandardMaterial color="#252e36" metalness={0.68} roughness={0.31} /></mesh>
    <mesh position={[0, 0.42, 0]} castShadow><cylinderGeometry args={[0.23, 0.25, 0.08, 48]} /><meshStandardMaterial color="#d58b52" metalness={0.7} roughness={0.27} /></mesh>
    {fk.joints.slice(0, -1).map((point, i) => <Segment key={`link-${i}`} a={point} b={fk.joints[i + 1]} radius={[0.14, 0.105, 0.083, 0.067, 0.055][i] ?? 0.05} color={i === 0 ? "#b3bec6" : i === 1 ? "#d2d8dc" : "#b7c0c6"} />)}
    {fk.joints.slice(0, 5).map((point, i) => <group key={`joint-${i}`} position={point}>
      <mesh castShadow><sphereGeometry args={[i === 0 ? 0.16 : 0.115, 32, 24]} /><meshStandardMaterial color={i === 0 ? "#d58b52" : "#394750"} metalness={0.8} roughness={0.25} /></mesh>
      <mesh rotation={[Math.PI / 2, 0, 0]}><torusGeometry args={[i === 0 ? 0.13 : 0.093, 0.014, 8, 30]} /><meshStandardMaterial color="#f2ac66" metalness={0.72} roughness={0.22} /></mesh>
    </group>)}
    <group position={pose.position} quaternion={wristQuaternion}>
      <mesh position={[0.03, 0, 0]} castShadow><boxGeometry args={[0.13, 0.12, 0.17]} /><meshStandardMaterial color="#343f47" metalness={0.84} roughness={0.24} /></mesh>
      <mesh position={[0.11, 0, 0]} castShadow><boxGeometry args={[0.1, 0.16, 0.19]} /><meshStandardMaterial color="#d58b52" metalness={0.73} roughness={0.28} /></mesh>
      <mesh position={[0.19, 0.04, fingerGap]} castShadow><boxGeometry args={[0.2, 0.06, 0.035]} /><meshStandardMaterial color="#d6dde1" metalness={0.83} roughness={0.22} /></mesh>
      <mesh position={[0.19, 0.04, -fingerGap]} castShadow><boxGeometry args={[0.2, 0.06, 0.035]} /><meshStandardMaterial color="#d6dde1" metalness={0.83} roughness={0.22} /></mesh>
      <mesh position={[0.27, 0, 0]}><sphereGeometry args={[0.035, 20, 14]} /><meshStandardMaterial color="#f1b26e" metalness={0.62} roughness={0.2} /></mesh>
    </group>
  </group>;
}

function Workcell() {
  const simulation = useLabStore(state => state.simulation);
  const beltRollers = useMemo(() => Array.from({ length: 14 }, (_, i) => -1.38 + i * 0.19), []);
  const lineColor = simulation.trajectoryStatus === "collision" ? "#fa5d56" : simulation.trajectoryStatus === "warning" ? "#f2c24e" : simulation.trajectoryStatus === "safe" ? "#3bd9a1" : "#b6c2c9";
  return <>
    <color attach="background" args={["#10161b"]} />
    <fog attach="fog" args={["#10161b", 8, 17]} />
    <ambientLight intensity={0.55} />
    <hemisphereLight args={["#d9e4ed", "#182126", 1.05]} />
    <directionalLight position={[4, 7, 4]} intensity={2.6} castShadow shadow-mapSize={[2048, 2048]} shadow-camera-near={0.1} shadow-camera-far={16} shadow-camera-left={-4} shadow-camera-right={4} shadow-camera-top={4} shadow-camera-bottom={-4} />
    <pointLight position={[-3, 3, -2]} intensity={35} color="#559db0" distance={9} />
    <pointLight position={[1, 2.8, 4]} intensity={24} color="#f1b16f" distance={7} />
    <mesh rotation={[-Math.PI / 2, 0, 0]} position={[0, -0.012, 0]} receiveShadow><planeGeometry args={[24, 24]} /><meshStandardMaterial color="#171e23" roughness={0.89} metalness={0.1} /></mesh>
    <gridHelper args={[12, 60, "#40505a", "#29343b"]} position={[0, 0.002, 0]} />
    <axesHelper args={[0.35]} position={[0, 0.025, 0]} />
    <mesh position={[-0.15, 0.07, 0.8]} castShadow receiveShadow><boxGeometry args={[2.75, 0.14, 1.56]} /><meshStandardMaterial color="#202930" metalness={0.7} roughness={0.37} /></mesh>
    <mesh position={[-0.15, 0.154, 0.8]}><boxGeometry args={[2.65, 0.025, 1.46]} /><meshStandardMaterial color="#353f44" metalness={0.42} roughness={0.56} /></mesh>
    {beltRollers.map((x, i) => <mesh key={`roller-${i}`} position={[x, 0.145, 0.8]} rotation={[Math.PI / 2, 0, 0]} castShadow><cylinderGeometry args={[0.031, 0.031, 1.48, 14]} /><meshStandardMaterial color="#7c8b91" metalness={0.8} roughness={0.27} /></mesh>)}
    <mesh position={[-0.15, 0.2, 0.04]}><boxGeometry args={[2.7, 0.11, 0.035]} /><meshStandardMaterial color="#d38a4e" metalness={0.63} roughness={0.31} /></mesh>
    <mesh position={[-0.15, 0.2, 1.56]}><boxGeometry args={[2.7, 0.11, 0.035]} /><meshStandardMaterial color="#d38a4e" metalness={0.63} roughness={0.31} /></mesh>
    {simulation.containers.map((container, i) => <group key={container.id} position={container.position}>
      <mesh position={[0, -0.085, 0]} receiveShadow><boxGeometry args={[0.32, 0.025, 0.32]} /><meshStandardMaterial color={container.color} metalness={0.35} roughness={0.46} transparent opacity={0.58} /></mesh>
      <mesh position={[0, 0.045, 0.15]}><boxGeometry args={[0.32, 0.24, 0.025]} /><meshStandardMaterial color={container.color} metalness={0.26} roughness={0.38} transparent opacity={0.3} /></mesh>
      <mesh position={[0, 0.045, -0.15]}><boxGeometry args={[0.32, 0.24, 0.025]} /><meshStandardMaterial color={container.color} metalness={0.26} roughness={0.38} transparent opacity={0.3} /></mesh>
      <mesh position={[0.15, 0.045, 0]}><boxGeometry args={[0.025, 0.24, 0.28]} /><meshStandardMaterial color={container.color} metalness={0.26} roughness={0.38} transparent opacity={0.3} /></mesh>
      <mesh position={[-0.15, 0.045, 0]}><boxGeometry args={[0.025, 0.24, 0.28]} /><meshStandardMaterial color={container.color} metalness={0.26} roughness={0.38} transparent opacity={0.3} /></mesh>
      <mesh position={[0, 0.172, 0]}><boxGeometry args={[0.32, 0.012, 0.32]} /><meshStandardMaterial color={container.color} emissive={container.color} emissiveIntensity={0.25} transparent opacity={0.7} /></mesh>
    </group>)}
    {simulation.obstacles.map(obstacle => <group key={obstacle.id} position={obstacle.position}>
      {obstacle.kind === "sphere" ? <mesh castShadow><sphereGeometry args={[obstacle.radius ?? 0.15, 32, 24]} /><meshStandardMaterial color="#f0a350" metalness={0.32} roughness={0.32} transparent opacity={0.8} /></mesh>
        : <mesh castShadow><boxGeometry args={obstacle.size ?? [0.25, 0.25, 0.25]} /><meshStandardMaterial color="#f0a350" metalness={0.32} roughness={0.32} transparent opacity={0.75} /></mesh>}
      <mesh><sphereGeometry args={[obstacle.kind === "sphere" ? (obstacle.radius ?? 0.15) + 0.035 : 0.2, 16, 12]} /><meshBasicMaterial color="#ffbc68" wireframe transparent opacity={0.2} /></mesh>
    </group>)}
    {simulation.objects.map(item => <ObjectMesh key={item.id} item={item} />)}
    <RobotArm />
    {simulation.trajectory.length > 1 && <Line points={simulation.trajectory} color={lineColor} lineWidth={2.2} transparent opacity={0.84} />}
    <group position={simulation.targetPose.position}>
      <mesh rotation={[Math.PI / 2, 0, 0]}><torusGeometry args={[0.105, 0.009, 8, 40]} /><meshBasicMaterial color={simulation.ikStatus?.success === false ? "#fb5d56" : "#63d6ca"} /></mesh>
      <mesh><sphereGeometry args={[0.025, 16, 12]} /><meshBasicMaterial color={simulation.ikStatus?.success === false ? "#fb5d56" : "#63d6ca"} /></mesh>
    </group>
    <ContactShadows position={[0, 0.006, 0]} opacity={0.26} scale={5} blur={2.5} far={2.5} resolution={256} />
    <SceneClock />
  </>;
}

function SceneClock() {
  const tick = useLabStore(state => state.tick);
  const hasMotion = useLabStore(state => state.simulation.running || state.simulation.objects.some(object => object.status === "on-belt"));
  useFrame((_, delta) => { if (hasMotion) tick(delta); });
  return null;
}

function CameraRig() {
  const cameraView = useLabStore(state => state.camera);
  const { camera } = useThree();
  useEffect(() => {
    const views = { isometric: [3.65, 2.65, 4.25], front: [0, 2.5, 5.2], top: [0.2, 6.5, 0.1] } as const;
    const [x, y, z] = views[cameraView]; camera.position.set(x, y, z); camera.lookAt(0.25, 0.48, 0.05);
  }, [cameraView, camera]);
  return <OrbitControls makeDefault target={[0.25, 0.48, 0.05]} minDistance={2.6} maxDistance={10} maxPolarAngle={Math.PI * 0.49} enableDamping dampingFactor={0.08} />;
}

export default function RobotScene({ className = "" }: { className?: string }) {
  return <div className={`robot-scene ${className}`}>
    <Canvas shadows dpr={[1, 1.45]} camera={{ position: [3.65, 2.65, 4.25], fov: 41, near: 0.1, far: 70 }} gl={{ antialias: true, alpha: false, powerPreference: "high-performance" }}>
      <Workcell />
      <CameraRig />
    </Canvas>
  </div>;
}

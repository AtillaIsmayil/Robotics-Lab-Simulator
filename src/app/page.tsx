"use client";

import dynamic from "next/dynamic";

const RoboticsLab = dynamic(() => import("@/components/RoboticsLab"), {
  ssr: false,
  loading: () => <main className="lab-shell app-loading"><div className="brand-mark">RL</div><span>Loading robotics cell…</span><i /></main>,
});

export default function Page() {
  return <RoboticsLab />;
}

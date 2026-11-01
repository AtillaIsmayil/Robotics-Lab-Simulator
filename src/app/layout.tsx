import type { Metadata } from "next";
import "./globals.css";

export const metadata: Metadata = {
  title: "Robotics Lab — 6-DOF Sorting Simulator",
  description: "Interactive robotics engineering lab for kinematics, motion planning, collision checks, and repeatable sorting experiments.",
};

export default function RootLayout({ children }: Readonly<{ children: React.ReactNode }>) {
  return <html lang="en"><body>{children}</body></html>;
}

"use client";

export default function ErrorPage({ reset }: { error: Error & { digest?: string }; reset: () => void }) {
  return <main className="lab-shell error-screen"><div className="error-mark">!</div><p className="eyebrow">WORKSPACE ERROR</p><h1>The robotics workspace could not load.</h1><p>Refresh the application to restart the simulator. No experiment results have been changed.</p><button className="action-button button-primary" onClick={reset}>Try again</button></main>;
}

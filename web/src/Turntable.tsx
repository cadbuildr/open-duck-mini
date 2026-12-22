import { useCallback, useEffect, useRef, useState } from "react";

const FRAMES = 36;
const START = 3;
const src = (i: number) => `assets/turn/${String(i).padStart(2, "0")}.webp`;

/** The duck on a turntable: drag, swipe or use the arrow keys. One picture every 10 degrees. */
export function Turntable() {
  const [frame, setFrame] = useState(START);
  const [touched, setTouched] = useState(false);
  const drag = useRef<{ x: number; frame: number } | null>(null);

  useEffect(() => {
    const load = () => { for (let i = 0; i < FRAMES; i++) new Image().src = src(i); };
    if (document.readyState === "complete") load();
    else window.addEventListener("load", load, { once: true });
    return () => window.removeEventListener("load", load);
  }, []);

  const turn = useCallback((to: number) => {
    setFrame(((Math.round(to) % FRAMES) + FRAMES) % FRAMES);
    setTouched(true);
  }, []);

  return (
    <div
      className="turntable"
      role="slider"
      tabIndex={0}
      aria-label="Turn the duck"
      aria-valuemin={0}
      aria-valuemax={350}
      aria-valuenow={frame * 10}
      aria-valuetext={`${frame * 10} degrees`}
      onPointerDown={(e) => {
        drag.current = { x: e.clientX, frame };
        e.currentTarget.setPointerCapture(e.pointerId);
      }}
      onPointerMove={(e) => {
        if (drag.current) turn(drag.current.frame - (e.clientX - drag.current.x) / 14);
      }}
      onPointerUp={() => (drag.current = null)}
      onPointerCancel={() => (drag.current = null)}
      onKeyDown={(e) => {
        if (e.key === "ArrowLeft") turn(frame + 1);
        else if (e.key === "ArrowRight") turn(frame - 1);
        else return;
        e.preventDefault();
      }}
    >
      <img src={src(frame)} width={900} height={1000} draggable={false} alt="Open Duck Mini: a small two-legged robot with a wide head, round eyes and two orange antennas" />
      <span className={touched ? "hint gone" : "hint"}>Drag to turn</span>
    </div>
  );
}

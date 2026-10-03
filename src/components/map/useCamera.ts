import { useCallback, useEffect, useRef, type RefObject } from 'react';
import type { Point, SiteMap } from '../../core/models';

interface Cam { cx: number; cy: number; w: number }

const PAD = 0.6;
const clamp = (v: number, lo: number, hi: number) => Math.min(hi, Math.max(lo, v));

/**
 * Pan / zoom / fit for an SVG whose viewBox is in map metres. State lives in refs and is written
 * straight to the viewBox, so dragging never re-renders React. `onChange` receives pixels per metre.
 */
export function useCamera(
  rootRef: RefObject<HTMLElement | null>,
  svgRef: RefObject<SVGSVGElement | null>,
  map: SiteMap | null,
  onChange: (pxPerMetre: number) => void,
  /** While true, a left-drag on the map is left to the caller (e.g. drawing a pose) instead of panning. */
  blockPan: () => boolean = () => false,
) {
  const cam = useRef<Cam>({ cx: 25, cy: 15, w: 60 });
  const fitW = useRef(60);
  const userMoved = useRef(false);
  const tween = useRef<{ from: Cam; to: Cam; t0: number } | null>(null);
  const robotScale = useRef(1);
  const dragged = useRef(false);
  const mapRef = useRef(map);
  const onChangeRef = useRef(onChange);
  const blockPanRef = useRef(blockPan);
  blockPanRef.current = blockPan;
  mapRef.current = map;
  onChangeRef.current = onChange;

  const rect = () => svgRef.current?.getBoundingClientRect();

  const apply = useCallback(() => {
    const svg = svgRef.current;
    const r = svg?.getBoundingClientRect();
    if (!svg || !r || !r.width || !r.height) return;
    const c = cam.current;
    const h = (c.w * r.height) / r.width;
    svg.setAttribute('viewBox', `${c.cx - c.w / 2} ${c.cy - h / 2} ${c.w} ${h}`);
    robotScale.current = clamp(Math.pow(c.w / fitW.current, 0.6), 0.45, 2.2);
    onChangeRef.current(r.width / c.w);
  }, [svgRef]);

  const computeFitW = () => {
    const m = mapRef.current;
    const r = rect();
    if (!m || !r || !r.width || !r.height) return fitW.current;
    const f = m.focus;
    return Math.max(f.maxX - f.minX + PAD * 2, ((f.maxY - f.minY + PAD * 2) * r.width) / r.height);
  };

  const clampW = (w: number) => clamp(w, fitW.current / 6, fitW.current * 3);

  const animateTo = useCallback(
    (to: Cam) => {
      tween.current = { from: { ...cam.current }, to, t0: performance.now() };
      const step = (now: number) => {
        const tw = tween.current;
        if (!tw) return;
        const k = Math.min(1, (now - tw.t0) / 280);
        const e = 1 - Math.pow(1 - k, 3);
        cam.current = {
          cx: tw.from.cx + (tw.to.cx - tw.from.cx) * e,
          cy: tw.from.cy + (tw.to.cy - tw.from.cy) * e,
          w: tw.from.w + (tw.to.w - tw.from.w) * e,
        };
        apply();
        if (k < 1) requestAnimationFrame(step);
        else tween.current = null;
      };
      requestAnimationFrame(step);
    },
    [apply],
  );

  const fit = useCallback(
    (animate = true) => {
      const m = mapRef.current;
      if (!m) return;
      fitW.current = computeFitW();
      userMoved.current = false;
      const target = { cx: (m.focus.minX + m.focus.maxX) / 2, cy: (m.focus.minY + m.focus.maxY) / 2, w: fitW.current };
      if (animate) animateTo(target);
      else {
        tween.current = null;
        cam.current = target;
        apply();
      }
    },
    [animateTo, apply],
  );

  const toWorld = useCallback((clientX: number, clientY: number): Point => {
    const r = rect()!;
    const c = cam.current;
    const h = (c.w * r.height) / r.width;
    return { x: c.cx - c.w / 2 + ((clientX - r.left) / r.width) * c.w, y: c.cy - h / 2 + ((clientY - r.top) / r.height) * h };
  }, []);

  const zoomBy = useCallback(
    (factor: number, at?: Point) => {
      userMoved.current = true;
      const c = tween.current ? tween.current.to : cam.current;
      const w = clampW(c.w * factor);
      const p = at ?? { x: c.cx, y: c.cy };
      const target = { cx: p.x - (p.x - c.cx) * (w / c.w), cy: p.y - (p.y - c.cy) * (w / c.w), w };
      if (at) {
        tween.current = null;
        cam.current = target;
        apply();
      } else animateTo(target);
    },
    [animateTo, apply],
  );

  useEffect(() => {
    if (map) fit(false);
  }, [map, fit]);

  useEffect(() => {
    const svg = svgRef.current;
    const root = rootRef.current;
    if (!svg || !root) return;

    const ro = new ResizeObserver(() => {
      const m = mapRef.current;
      fitW.current = computeFitW();
      if (m && !userMoved.current) cam.current = { cx: (m.focus.minX + m.focus.maxX) / 2, cy: (m.focus.minY + m.focus.maxY) / 2, w: fitW.current };
      apply();
    });
    ro.observe(svg);

    const onWheel = (e: WheelEvent) => {
      e.preventDefault();
      const delta = e.deltaY * (e.deltaMode === 1 ? 16 : 1);
      zoomBy(Math.exp(delta * 0.0012), toWorld(e.clientX, e.clientY));
    };

    let drag: { x: number; y: number; cx: number; cy: number; id: number; moved: boolean } | null = null;
    const onDown = (e: PointerEvent) => {
      dragged.current = false;
      if (e.button !== 0 || blockPanRef.current()) return;
      drag = { x: e.clientX, y: e.clientY, cx: cam.current.cx, cy: cam.current.cy, id: e.pointerId, moved: false };
    };
    const onMove = (e: PointerEvent) => {
      if (!drag) return;
      const dx = e.clientX - drag.x;
      const dy = e.clientY - drag.y;
      if (!drag.moved) {
        if (Math.hypot(dx, dy) < 5) return;
        drag.moved = true;
        svg.setPointerCapture(drag.id);
        root.classList.add('panning');
      }
      const r = rect()!;
      const k = cam.current.w / r.width;
      const m = mapRef.current;
      tween.current = null;
      userMoved.current = true;
      cam.current = {
        ...cam.current,
        cx: m ? clamp(drag.cx - dx * k, m.focus.minX - 15, m.focus.maxX + 15) : drag.cx - dx * k,
        cy: m ? clamp(drag.cy - dy * k, m.focus.minY - 15, m.focus.maxY + 15) : drag.cy - dy * k,
      };
      apply();
    };
    const onUp = () => {
      if (drag?.moved) dragged.current = true;
      drag = null;
      root.classList.remove('panning');
    };

    svg.addEventListener('wheel', onWheel, { passive: false });
    svg.addEventListener('pointerdown', onDown);
    svg.addEventListener('pointermove', onMove);
    svg.addEventListener('pointerup', onUp);
    svg.addEventListener('pointercancel', onUp);
    return () => {
      ro.disconnect();
      svg.removeEventListener('wheel', onWheel);
      svg.removeEventListener('pointerdown', onDown);
      svg.removeEventListener('pointermove', onMove);
      svg.removeEventListener('pointerup', onUp);
      svg.removeEventListener('pointercancel', onUp);
    };
  }, [apply, zoomBy, toWorld]);

  return {
    fit,
    zoomBy,
    robotScale,
    /** True if the pointer gesture that produced the current click was a pan. */
    wasDrag: () => dragged.current,
    toWorld,
  };
}

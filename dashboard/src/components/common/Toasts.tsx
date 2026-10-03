import { useEffect, useState } from 'react';
import type { FleetEvent } from '../../core/models';
import { onFleetEvent } from '../../state/fleetStore';

const MAX = 4;
const TTL_MS = 4500;

export function Toasts() {
  const [items, setItems] = useState<(FleetEvent & { key: number })[]>([]);

  useEffect(() => {
    let seq = 0;
    const timers = new Set<ReturnType<typeof setTimeout>>();
    const off = onFleetEvent(e => {
      const key = ++seq;
      setItems(list => [{ ...e, key }, ...list].slice(0, MAX));
      const timer = setTimeout(() => {
        timers.delete(timer);
        setItems(list => list.filter(i => i.key !== key));
      }, TTL_MS);
      timers.add(timer);
    });
    return () => {
      off();
      timers.forEach(clearTimeout);
    };
  }, []);

  return (
    <div className="toasts" aria-live="polite">
      {items.map(t => (
        <div key={t.key} className="toast anim-slide-left" data-tone={t.level}>
          <span className="dot" />
          {t.message}
        </div>
      ))}
    </div>
  );
}

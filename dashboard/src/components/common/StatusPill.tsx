import { TONE, statusLabel, type DisplayStatus } from '../../core/models';

export function StatusPill({ status }: { status: DisplayStatus }) {
  return (
    <span className="pill" data-tone={TONE[status]} data-status={status}>
      <span key={status} className="pill-text anim-rise">
        {statusLabel(status)}
      </span>
    </span>
  );
}

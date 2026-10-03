import { TriangleAlert } from 'lucide-react';
import { createContext, useCallback, useContext, useEffect, useRef, useState, type ReactNode } from 'react';

export interface ConfirmOptions {
  title: string;
  body: ReactNode;
  confirmLabel?: string;
  cancelLabel?: string;
  danger?: boolean;
}

type ConfirmFn = (opts: ConfirmOptions) => Promise<boolean>;
const ConfirmContext = createContext<ConfirmFn | null>(null);

export function useConfirm(): ConfirmFn {
  const fn = useContext(ConfirmContext);
  if (!fn) throw new Error('useConfirm must be used inside <ConfirmProvider>');
  return fn;
}

export function ConfirmProvider({ children }: { children: ReactNode }) {
  const [req, setReq] = useState<(ConfirmOptions & { resolve: (ok: boolean) => void }) | null>(null);

  const confirm = useCallback<ConfirmFn>(
    opts =>
      new Promise(resolve => {
        setReq(prev => {
          prev?.resolve(false);
          return { ...opts, resolve };
        });
      }),
    [],
  );

  const close = (ok: boolean) => {
    req?.resolve(ok);
    setReq(null);
  };

  return (
    <ConfirmContext.Provider value={confirm}>
      {children}
      {req && <Dialog key={req.title} req={req} onClose={close} />}
    </ConfirmContext.Provider>
  );
}

function Dialog({ req, onClose }: { req: ConfirmOptions; onClose: (ok: boolean) => void }) {
  const cancelRef = useRef<HTMLButtonElement>(null);
  const okRef = useRef<HTMLButtonElement>(null);
  const restoreRef = useRef<Element | null>(document.activeElement);
  const closeRef = useRef(onClose);
  closeRef.current = onClose;

  useEffect(() => {
    (req.danger ? cancelRef : okRef).current?.focus();
    const restore = restoreRef.current;
    const onKey = (e: KeyboardEvent) => {
      if (e.key === 'Escape') {
        e.preventDefault();
        closeRef.current(false);
      } else if (e.key === 'Tab') {
        e.preventDefault();
        (document.activeElement === cancelRef.current ? okRef : cancelRef).current?.focus();
      }
    };
    window.addEventListener('keydown', onKey);
    return () => {
      window.removeEventListener('keydown', onKey);
      if (restore instanceof HTMLElement) restore.focus();
    };
  }, [req.danger]);

  return (
    <div className="modal-backdrop anim-fade" onMouseDown={e => e.target === e.currentTarget && onClose(false)}>
      <div
        className={`modal anim-pop${req.danger ? ' modal-danger' : ''}`}
        role="alertdialog"
        aria-modal="true"
        aria-labelledby="modal-title"
      >
        <div className="modal-head">
          {req.danger && <TriangleAlert size={18} />}
          <h2 id="modal-title">{req.title}</h2>
        </div>
        <div className="modal-body">{req.body}</div>
        <div className="modal-actions">
          <button ref={cancelRef} className="btn" onClick={() => onClose(false)}>
            {req.cancelLabel ?? 'Cancel'}
          </button>
          <button ref={okRef} className={`btn ${req.danger ? 'btn-danger' : 'btn-primary'}`} onClick={() => onClose(true)}>
            {req.confirmLabel ?? 'Confirm'}
          </button>
        </div>
      </div>
    </div>
  );
}

import { useEffect, useRef } from 'react'
import { AlertTriangle } from 'lucide-react'

interface ConfirmDialogProps {
  open: boolean
  title: string
  description: string
  confirmLabel: string
  pending?: boolean
  onConfirm: () => void
  onCancel: () => void
}

export function ConfirmDialog({
  open,
  title,
  description,
  confirmLabel,
  pending = false,
  onConfirm,
  onCancel,
}: ConfirmDialogProps) {
  const cancelBtnRef = useRef<HTMLButtonElement>(null)

  useEffect(() => {
    if (!open) return
    requestAnimationFrame(() => cancelBtnRef.current?.focus())
    const onKey = (e: KeyboardEvent) => {
      if (e.key === 'Escape') {
        e.preventDefault()
        onCancel()
      }
    }
    window.addEventListener('keydown', onKey)
    return () => window.removeEventListener('keydown', onKey)
  }, [open, onCancel])

  if (!open) return null

  return (
    <div
      className="fixed inset-0 z-50 flex items-center justify-center bg-canvas/80 px-4"
      role="dialog"
      aria-modal="true"
      aria-labelledby="confirm-dialog-title"
      onClick={onCancel}
    >
      <div
        className="w-full max-w-md rounded-xl border border-border-strong bg-elevated p-4"
        onClick={(e) => e.stopPropagation()}
      >
        <div className="flex items-start gap-3">
          <div className="mt-0.5 flex h-8 w-8 shrink-0 items-center justify-center rounded-md border border-status-danger-border bg-status-danger-bg text-status-danger">
            <AlertTriangle className="h-4 w-4" strokeWidth={1.75} aria-hidden="true" />
          </div>
          <div className="min-w-0 flex-1">
            <h2 id="confirm-dialog-title" className="text-sm font-semibold text-text-primary">
              {title}
            </h2>
            <p className="mt-1 text-[13px] leading-5 text-text-secondary">{description}</p>
          </div>
        </div>

        <div className="mt-4 flex items-center justify-end gap-2 border-t border-border-subtle pt-3">
          <button
            ref={cancelBtnRef}
            type="button"
            disabled={pending}
            onClick={onCancel}
            className="h-8 rounded-md border border-border-default bg-surface px-3 text-[13px] font-medium text-text-secondary hover:bg-hover hover:text-text-primary disabled:opacity-50 cursor-pointer focus-ring"
          >
            Cancel
          </button>
          <button
            type="button"
            disabled={pending}
            onClick={onConfirm}
            className="h-8 rounded-md border border-status-danger-border bg-status-danger-bg px-3 text-[13px] font-medium text-status-danger hover:bg-status-danger hover:text-text-primary disabled:opacity-50 cursor-pointer focus-ring transition-colors duration-150"
          >
            {pending ? 'Executing...' : confirmLabel}
          </button>
        </div>
      </div>
    </div>
  )
}

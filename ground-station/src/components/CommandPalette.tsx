import { useEffect, useMemo, useRef, useState } from 'react'
import { CornerDownLeft, Search } from 'lucide-react'

export interface CommandItem {
  id: string
  group: string
  label: string
  hint?: string
  shortcut?: string
  onSelect: () => void
}

interface CommandPaletteProps {
  open: boolean
  onClose: () => void
  items: CommandItem[]
}

export function CommandPalette({ open, onClose, items }: CommandPaletteProps) {
  const [query, setQuery] = useState('')
  const [activeIdx, setActiveIdx] = useState(0)
  const inputRef = useRef<HTMLInputElement>(null)

  const filtered = useMemo(() => {
    const q = query.trim().toLowerCase()
    if (!q) return items
    return items.filter(
      (item) =>
        item.label.toLowerCase().includes(q) ||
        item.group.toLowerCase().includes(q) ||
        (item.hint && item.hint.toLowerCase().includes(q)),
    )
  }, [items, query])

  useEffect(() => {
    if (open) {
      setQuery('')
      setActiveIdx(0)
      requestAnimationFrame(() => inputRef.current?.focus())
    }
  }, [open])

  useEffect(() => {
    if (activeIdx >= filtered.length) {
      setActiveIdx(Math.max(0, filtered.length - 1))
    }
  }, [filtered.length, activeIdx])

  if (!open) return null

  const handleKeyDown = (e: React.KeyboardEvent) => {
    if (e.key === 'Escape') {
      e.preventDefault()
      onClose()
    } else if (e.key === 'ArrowDown') {
      e.preventDefault()
      setActiveIdx((i) => (filtered.length ? (i + 1) % filtered.length : 0))
    } else if (e.key === 'ArrowUp') {
      e.preventDefault()
      setActiveIdx((i) => (filtered.length ? (i - 1 + filtered.length) % filtered.length : 0))
    } else if (e.key === 'Enter' && filtered[activeIdx]) {
      e.preventDefault()
      filtered[activeIdx].onSelect()
      onClose()
    }
  }

  return (
    <div
      className="fixed inset-0 z-50 flex items-start justify-center bg-canvas/80 pt-[14vh] px-4"
      role="dialog"
      aria-modal="true"
      aria-label="Flight OS Command Palette"
      onClick={onClose}
    >
      <div
        className="w-full max-w-lg overflow-hidden rounded-xl border border-border-strong bg-elevated"
        onClick={(e) => e.stopPropagation()}
        onKeyDown={handleKeyDown}
      >
        <div className="flex items-center gap-2 border-b border-border-subtle px-3 h-11">
          <Search className="h-4 w-4 shrink-0 text-text-muted" strokeWidth={1.75} aria-hidden="true" />
          <input
            ref={inputRef}
            type="text"
            value={query}
            onChange={(e) => {
              setQuery(e.target.value)
              setActiveIdx(0)
            }}
            placeholder="Run telecommand, inject fault, or switch view..."
            aria-label="Command search"
            className="w-full bg-transparent text-[13px] text-text-primary placeholder:text-text-muted focus:outline-none"
          />
          <kbd className="kbd-badge shrink-0">Esc</kbd>
        </div>

        <div className="max-h-72 overflow-y-auto p-1.5" role="listbox">
          {filtered.length === 0 ? (
            <div className="px-3 py-6 text-center text-[13px] text-text-muted">
              No matching command for &quot;{query}&quot;
            </div>
          ) : (
            filtered.map((item, idx) => {
              const isSelected = idx === activeIdx
              return (
                <button
                  key={item.id}
                  type="button"
                  role="option"
                  aria-selected={isSelected}
                  onMouseEnter={() => setActiveIdx(idx)}
                  onClick={() => {
                    item.onSelect()
                    onClose()
                  }}
                  className={`flex w-full items-center justify-between gap-2 rounded-md px-2.5 h-8 text-left text-[13px] transition-colors duration-100 cursor-pointer focus-ring ${
                    isSelected ? 'bg-accent-muted text-text-primary' : 'text-text-secondary hover:bg-hover'
                  }`}
                >
                  <div className="flex min-w-0 items-center gap-2">
                    <span className="shrink-0 font-mono text-[10px] uppercase tracking-wider text-text-muted w-16">
                      {item.group}
                    </span>
                    <span className="truncate font-medium">{item.label}</span>
                    {item.hint && (
                      <span className="hidden sm:inline truncate text-[11px] text-text-muted">
                        {item.hint}
                      </span>
                    )}
                  </div>
                  <div className="flex shrink-0 items-center gap-1.5">
                    {item.shortcut && <kbd className="kbd-badge">{item.shortcut}</kbd>}
                    {isSelected && (
                      <CornerDownLeft className="h-3.5 w-3.5 text-accent" strokeWidth={1.75} aria-hidden="true" />
                    )}
                  </div>
                </button>
              )
            })
          )}
        </div>
      </div>
    </div>
  )
}

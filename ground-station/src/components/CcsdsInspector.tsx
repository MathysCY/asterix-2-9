import { useMemo, useState } from 'react'
import { Search, ShieldCheck, X } from 'lucide-react'
import type { CcsdsPacketView, DumpFrame, FdirEvent } from '../types'

interface CcsdsInspectorProps {
  packets: CcsdsPacketView[]
  events: FdirEvent[]
  dumpFrames: DumpFrame[]
  aosVisible: boolean
  umbilicalOverride: boolean
  onEnableUmbilical?: () => void
  expanded?: boolean
}

export function CcsdsInspector({
  packets,
  events,
  dumpFrames,
  aosVisible,
  umbilicalOverride,
  onEnableUmbilical,
  expanded = false,
}: CcsdsInspectorProps) {
  const [typeFilter, setTypeFilter] = useState<'ALL' | 'TM' | 'TC'>('ALL')
  const [query, setQuery] = useState('')

  const filtered = useMemo(() => {
    const q = query.trim().toLowerCase()
    return packets.filter((pkt) => {
      if (typeFilter !== 'ALL' && pkt.type !== typeFilter) return false
      if (!q) return true
      return (
        pkt.apid_name.toLowerCase().includes(q) ||
        pkt.apid.toLowerCase().includes(q) ||
        pkt.pus.toLowerCase().includes(q)
      )
    })
  }, [packets, typeFilter, query])

  const hasFilters = typeFilter !== 'ALL' || query.trim().length > 0
  const maxBodyH = expanded ? 'max-h-[420px]' : 'max-h-40'

  return (
    <div className="grid grid-cols-1 gap-2.5 lg:grid-cols-12">
      {/* CCSDS Hex Bus Inspector */}
      <section className="min-w-0 lg:col-span-7 rounded-lg border border-border-default bg-surface overflow-hidden">
        <div className="flex flex-wrap items-center justify-between gap-2 border-b border-border-subtle px-3 py-2">
          <div className="flex items-center gap-2 min-w-0">
            <h3 className="truncate text-[11px] font-medium uppercase tracking-wider text-text-muted">
              CCSDS 133.0-B-2 Bus
            </h3>
            <div className="hidden sm:flex items-center gap-2 font-mono text-[10px] text-text-muted">
              <span className="text-accent">PRI</span>
              <span className="text-status-warn">PUS</span>
              <span className="text-text-secondary">DATA</span>
              <span className="text-status-ok">CRC16</span>
            </div>
          </div>

          <div className="flex items-center gap-1.5">
            <div className="flex rounded-md border border-border-default bg-elevated p-0.5 font-mono text-[10px]">
              {(['ALL', 'TM', 'TC'] as const).map((t) => (
                <button
                  key={t}
                  type="button"
                  onClick={() => setTypeFilter(t)}
                  className={`rounded px-1.5 py-0.5 cursor-pointer focus-ring ${
                    typeFilter === t ? 'bg-active text-text-primary font-semibold' : 'text-text-muted hover:text-text-secondary'
                  }`}
                >
                  {t}
                </button>
              ))}
            </div>

            <div className="relative flex items-center">
              <Search className="pointer-events-none absolute left-2 h-3 w-3 text-text-muted" strokeWidth={1.75} aria-hidden="true" />
              <input
                type="text"
                value={query}
                onChange={(e) => setQuery(e.target.value)}
                placeholder="Filter APID"
                aria-label="Filter CCSDS packets by APID or name"
                className="h-6 w-28 sm:w-36 rounded-md border border-border-default bg-elevated pl-6 pr-5 font-mono text-[11px] text-text-primary placeholder:text-text-muted focus:outline-none focus:border-accent"
              />
              {query && (
                <button
                  type="button"
                  aria-label="Clear packet filter"
                  onClick={() => setQuery('')}
                  className="absolute right-1 text-text-muted hover:text-text-primary cursor-pointer"
                >
                  <X className="h-3 w-3" strokeWidth={1.75} aria-hidden="true" />
                </button>
              )}
            </div>
          </div>
        </div>

        <div className={`${maxBodyH} overflow-y-auto overflow-x-auto`}>
          {!aosVisible && !umbilicalOverride ? (
            <div className="flex flex-col items-start gap-2 p-3 text-[12px]">
              <p className="font-mono text-status-warn">
                LOS Blackout — Ground link silent. Frames are buffered in the OBC 512-slot ring buffer.
              </p>
              {onEnableUmbilical && (
                <button
                  type="button"
                  onClick={onEnableUmbilical}
                  className="h-7 rounded-md border border-border-default bg-elevated px-2.5 font-mono text-[11px] text-text-primary hover:bg-hover cursor-pointer focus-ring"
                >
                  Enable Umbilical View
                </button>
              )}
            </div>
          ) : packets.length === 0 ? (
            <div className="p-4 text-center font-mono text-[12px] text-text-muted">
              No CCSDS frames received yet. Waiting for telemetry stream...
            </div>
          ) : filtered.length === 0 ? (
            <div className="flex flex-col items-center justify-center gap-2 p-4 text-center">
              <span className="font-mono text-[12px] text-text-muted">
                No packets match active filter ({typeFilter}{query ? ` / "${query}"` : ''}).
              </span>
              {hasFilters && (
                <button
                  type="button"
                  onClick={() => {
                    setTypeFilter('ALL')
                    setQuery('')
                  }}
                  className="h-7 rounded-md border border-border-default bg-elevated px-2.5 font-mono text-[11px] text-text-primary hover:bg-hover cursor-pointer focus-ring"
                >
                  Reset filters
                </button>
              )}
            </div>
          ) : (
            <table className="w-full border-collapse text-left font-mono text-[11px] tabular-nums">
              <thead className="sticky top-0 z-10 border-b border-border-default bg-surface text-[10px] uppercase text-text-muted">
                <tr>
                  <th className="px-3 py-1.5 font-medium">Type</th>
                  <th className="px-2 py-1.5 font-medium">APID</th>
                  <th className="px-2 py-1.5 font-medium">PUS</th>
                  <th className="px-2 py-1.5 font-medium">Seq</th>
                  <th className="px-2 py-1.5 font-medium">Hex Payload</th>
                  <th className="px-3 py-1.5 text-right font-medium">CRC</th>
                </tr>
              </thead>
              <tbody className="divide-y divide-border-subtle">
                {filtered.slice(0, expanded ? 30 : 10).map((pkt, idx) => (
                  <tr key={`${pkt.apid}-${pkt.seq_count}-${idx}`} className="hover:bg-hover/60">
                    <td className="px-3 py-1.5">
                      <span
                        className={`inline-block rounded px-1 py-0.5 text-[10px] ${
                          pkt.type === 'TC'
                            ? 'bg-accent-muted text-accent'
                            : 'bg-elevated text-text-secondary'
                        }`}
                      >
                        {pkt.type}
                      </span>
                    </td>
                    <td className="px-2 py-1.5 text-text-primary whitespace-nowrap">
                      {pkt.apid_name} <span className="text-text-muted">({pkt.apid})</span>
                    </td>
                    <td className="px-2 py-1.5 text-text-secondary whitespace-nowrap">{pkt.pus}</td>
                    <td className="px-2 py-1.5 text-text-muted">#{pkt.seq_count}</td>
                    <td className="max-w-[260px] truncate px-2 py-1.5" title={`${pkt.primary_hex} ${pkt.secondary_hex} ${pkt.payload_hex} ${pkt.crc_hex}`}>
                      <span className="text-accent">{pkt.primary_hex}</span>{' '}
                      <span className="text-status-warn">{pkt.secondary_hex}</span>{' '}
                      <span className="text-text-secondary">{pkt.payload_hex}</span>{' '}
                      <span className="text-status-ok">{pkt.crc_hex}</span>
                    </td>
                    <td className="px-3 py-1.5 text-right whitespace-nowrap">
                      <span className={pkt.crc_ok ? 'text-status-ok' : 'text-status-danger'}>
                        {pkt.size_bytes}B {pkt.crc_ok ? 'OK' : 'ERR'}
                      </span>
                    </td>
                  </tr>
                ))}
              </tbody>
            </table>
          )}
        </div>
      </section>

      {/* FDIR Events & Blackout Dumps */}
      <section className="min-w-0 lg:col-span-5 rounded-lg border border-border-default bg-surface overflow-hidden">
        <div className="flex items-center justify-between border-b border-border-subtle px-3 h-9">
          <h3 className="truncate text-[11px] font-medium uppercase tracking-wider text-text-muted">
            FDIR Events &amp; Recorder Dumps
          </h3>
          <span className="shrink-0 font-mono text-[10px] tabular-nums text-text-muted">
            EV {events.length} · DMP {dumpFrames.length}
          </span>
        </div>

        <div className={`${maxBodyH} divide-y divide-border-subtle overflow-y-auto font-mono text-[11px]`}>
          {events.length === 0 && dumpFrames.length === 0 ? (
            <div className="flex items-center justify-center gap-2 p-5 text-[12px] text-text-muted">
              <ShieldCheck className="h-4 w-4 text-status-ok" strokeWidth={1.75} aria-hidden="true" />
              <span>Nominal flight — zero FDIR events logged.</span>
            </div>
          ) : (
            <>
              {events.map((ev) => (
                <div
                  key={`${ev.seq}-${ev.mission_time_s}`}
                  className="flex items-center justify-between gap-2 px-3 py-1.5 hover:bg-hover/60"
                >
                  <div className="min-w-0 flex-1 truncate">
                    <span
                      className={`mr-1.5 inline-block h-1.5 w-1.5 rounded-full ${
                        ev.state === 'CLEARED' ? 'bg-status-ok' : 'bg-status-danger'
                      }`}
                    />
                    <span className="text-text-muted tabular-nums">[{ev.mission_time_s.toFixed(1)}s]</span>{' '}
                    <span className="text-text-primary">{ev.fault_name}</span>{' '}
                    <span className="text-text-secondary">→ {ev.action}</span>
                  </div>
                  <span
                    className={`shrink-0 rounded px-1.5 py-0.5 text-[10px] border ${
                      ev.state === 'CLEARED'
                        ? 'border-status-ok-border bg-status-ok-bg text-status-ok'
                        : 'border-status-danger-border bg-status-danger-bg text-status-danger'
                    }`}
                  >
                    {ev.state}
                  </span>
                </div>
              ))}
              {dumpFrames.slice(0, expanded ? 15 : 5).map((df, i) => (
                <div
                  key={`${df.recorded_time_s}-${i}`}
                  className="flex items-center justify-between gap-2 px-3 py-1.5 hover:bg-hover/60"
                >
                  <span className="min-w-0 truncate text-text-secondary tabular-nums">
                    [DUMP @{df.recorded_time_s.toFixed(1)}s] {df.mode} · SoC {df.battery_soc}% · Err {df.pointing_error_deg}°
                  </span>
                  <span className="shrink-0 text-[10px] text-accent">PUS 15/2</span>
                </div>
              ))}
            </>
          )}
        </div>
      </section>
    </div>
  )
}

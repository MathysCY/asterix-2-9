import { RotateCcw, Send } from 'lucide-react'
import type { FdirState, InjectedFaults } from '../types'

interface FaultPanelProps {
  mode: string
  fdir: FdirState
  pendingAction: string | null
  lastAck: {
    cmd_id: number
    status_code: number
    status: string
    timestamp?: number
  } | null
  onToggleFault: (name: keyof InjectedFaults, active: boolean) => void
  onSendTc: (cmdId: number, paramU32?: number, paramF1?: number) => void
  compact?: boolean
}

const FAULT_DEFINITIONS: {
  key: keyof InjectedFaults
  id: string
  bit: number
  title: string
  trigger: string
  recovery: string
}[] = [
  {
    key: 'eps_undervoltage',
    id: 'FDIR-01',
    bit: 1 << 0,
    title: 'EPS Under-Voltage',
    trigger: 'V_bat < 10.8 V / SoC < 20%',
    recovery: 'Shed payload -> SAFE (SUN)',
  },
  {
    key: 'rw_x_stall',
    id: 'FDIR-02',
    bit: 1 << 1,
    title: 'RW-X Stall',
    trigger: '|tau| > 0.15 mN·m & Δω < 0.25',
    recovery: 'Isolate RW-X + boost MTQ',
  },
  {
    key: 'gyro_drift',
    id: 'FDIR-03',
    bit: 1 << 2,
    title: 'Gyro Drift',
    trigger: 'MEKF innov > 0.25 or stuck',
    recovery: 'Isolate gyro -> TRIAD mode',
  },
  {
    key: 'thermal_runaway',
    id: 'FDIR-04',
    bit: 1 << 3,
    title: 'Thermal Runaway',
    trigger: 'T_obc > 65 °C or T_bat > 50 °C',
    recovery: 'Derate 50% -> SAFE (THERMAL)',
  },
  {
    key: 'ground_watchdog',
    id: 'FDIR-05',
    bit: 1 << 4,
    title: 'Ground Watchdog',
    trigger: 'No valid TC > 12 s timeout',
    recovery: 'Autonomous SAFE + RingBuf',
  },
]

export function FaultPanel({
  mode,
  fdir,
  pendingAction,
  lastAck,
  onToggleFault,
  onSendTc,
  compact = true,
}: FaultPanelProps) {
  const modeButtons = [
    { label: 'DETUMBLE', match: 'DETUMBLING', modeId: 1 },
    { label: 'SAFE', match: 'SAFE', modeId: 2 },
    { label: 'NOMINAL', match: 'NOMINAL', modeId: 3 },
    { label: 'PAYLOAD', match: 'PAYLOAD', modeId: 4 },
  ]

  return (
    <div className="flex flex-col gap-3">
      {/* Telecommand Panel */}
      <section className="rounded-lg border border-border-default bg-surface p-3">
        <div className="mb-2 flex items-center justify-between gap-2">
          <h3 className="text-[11px] font-medium uppercase tracking-wider text-text-muted">
            CCSDS Telecommands
          </h3>
          {lastAck && (
            <span
              className={`inline-flex items-center gap-1 rounded px-1.5 py-0.5 font-mono text-[10px] border ${
                lastAck.status_code === 0
                  ? 'border-status-ok-border bg-status-ok-bg text-status-ok'
                  : 'border-status-danger-border bg-status-danger-bg text-status-danger'
              }`}
            >
              PUS {lastAck.status}
            </span>
          )}
        </div>

        <div className="grid grid-cols-2 gap-1.5 font-mono text-[11px]">
          {modeButtons.map((btn) => {
            const active = mode === btn.match
            const key = `tc-2-${btn.modeId}`
            const busy = pendingAction === key
            return (
              <button
                key={btn.modeId}
                type="button"
                disabled={Boolean(pendingAction)}
                onClick={() => onSendTc(2, btn.modeId)}
                className={`h-7 rounded-md border px-2 text-left transition-colors duration-150 cursor-pointer focus-ring disabled:opacity-60 ${
                  active
                    ? 'border-accent-border bg-accent-muted text-text-primary font-semibold'
                    : 'border-border-default bg-elevated text-text-secondary hover:bg-hover hover:text-text-primary'
                }`}
              >
                {busy ? 'Sending...' : btn.label}
              </button>
            )
          })}
        </div>

        <div className="mt-2 grid grid-cols-2 gap-1.5 font-mono text-[11px]">
          <button
            type="button"
            disabled={Boolean(pendingAction)}
            onClick={() => onSendTc(3, 0)}
            className="h-7 rounded-md border border-border-default bg-elevated px-2 text-text-secondary hover:bg-hover hover:text-text-primary disabled:opacity-60 cursor-pointer focus-ring"
          >
            TARGET NADIR
          </button>
          <button
            type="button"
            disabled={Boolean(pendingAction)}
            onClick={() => onSendTc(3, 1)}
            className="h-7 rounded-md border border-border-default bg-elevated px-2 text-text-secondary hover:bg-hover hover:text-text-primary disabled:opacity-60 cursor-pointer focus-ring"
          >
            TARGET SUN
          </button>
          <button
            type="button"
            disabled={Boolean(pendingAction)}
            onClick={() => onSendTc(1, 0)}
            className="flex h-7 items-center justify-center gap-1 rounded-md border border-border-default bg-elevated px-2 text-text-secondary hover:bg-hover hover:text-text-primary disabled:opacity-60 cursor-pointer focus-ring"
          >
            <Send className="h-3 w-3" strokeWidth={1.75} aria-hidden="true" />
            <span>PING</span>
          </button>
          <button
            type="button"
            disabled={Boolean(pendingAction)}
            onClick={() => onSendTc(5, 0)}
            className="h-7 rounded-md border border-border-default bg-elevated px-2 text-text-secondary hover:bg-hover hover:text-text-primary disabled:opacity-60 cursor-pointer focus-ring tabular-nums"
          >
            DUMP ({fdir.stored_frames})
          </button>
        </div>

        <button
          type="button"
          disabled={Boolean(pendingAction)}
          onClick={() => onSendTc(4, 0x1f)}
          className="mt-2 flex h-8 w-full items-center justify-center gap-1.5 rounded-md border border-border-strong bg-elevated px-2.5 font-mono text-[11px] font-medium text-text-primary hover:bg-hover disabled:opacity-60 cursor-pointer focus-ring"
        >
          <RotateCcw className="h-3.5 w-3.5 text-accent" strokeWidth={1.75} aria-hidden="true" />
          <span>TC_FDIR_RESET</span>
        </button>
      </section>

      {/* FDIR Fault Injection List */}
      <section className="rounded-lg border border-border-default bg-surface overflow-hidden">
        <div className="flex items-center justify-between border-b border-border-subtle px-3 h-9">
          <h3 className="text-[11px] font-medium uppercase tracking-wider text-text-muted">
            FDIR Fault Matrix
          </h3>
          <span className="font-mono text-[11px] tabular-nums text-text-muted">
            0x{fdir.fault_mask.toString(16).padStart(2, '0').toUpperCase()}
          </span>
        </div>

        <div className="divide-y divide-border-subtle">
          {FAULT_DEFINITIONS.map((def) => {
            const isInjected = fdir.injected[def.key]
            const isDetected = (fdir.fault_mask & def.bit) !== 0
            const pendingKey = `fault-${def.key}`
            const isBusy = pendingAction === pendingKey

            return (
              <div
                key={def.key}
                className="flex items-center justify-between gap-2.5 px-3 py-2 hover:bg-hover/60 transition-colors duration-150"
              >
                <div className="min-w-0 flex-1">
                  <div className="flex items-center gap-2">
                    <span
                      className={`h-1.5 w-1.5 shrink-0 rounded-full ${
                        isDetected ? 'bg-status-danger' : isInjected ? 'bg-status-warn' : 'bg-status-ok'
                      }`}
                    />
                    <span className="font-mono text-[10px] text-text-muted shrink-0">{def.id}</span>
                    <span className="truncate text-[13px] font-medium text-text-primary">{def.title}</span>
                  </div>
                  <div className="mt-0.5 truncate pl-3.5 text-[11px] text-text-secondary">
                    {compact ? def.recovery : `${def.trigger} · ${def.recovery}`}
                  </div>
                </div>

                <button
                  type="button"
                  disabled={Boolean(pendingAction)}
                  onClick={() => onToggleFault(def.key, !isInjected)}
                  className={`h-7 shrink-0 rounded-md border px-2.5 font-mono text-[11px] font-medium transition-colors duration-150 cursor-pointer focus-ring disabled:opacity-60 ${
                    isInjected
                      ? 'border-status-danger-border bg-status-danger-bg text-status-danger hover:bg-status-danger hover:text-text-primary'
                      : 'border-border-default bg-elevated text-text-secondary hover:bg-hover hover:text-text-primary'
                  }`}
                >
                  {isBusy ? '...' : isInjected ? 'Clear' : 'Inject'}
                </button>
              </div>
            )
          })}
        </div>
      </section>
    </div>
  )
}

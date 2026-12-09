import { useCallback, useEffect, useMemo, useState } from 'react'
import {
  Activity,
  Command,
  Download,
  LayoutGrid,
  Menu,
  Pause,
  Play,
  Radio,
  RotateCcw,
  Satellite,
  ShieldAlert,
  Terminal,
  X,
} from 'lucide-react'
import { OrbitalScene } from './components/OrbitalScene'
import { CubeSatScene } from './components/CubeSatScene'
import { TelemetryCharts } from './components/TelemetryCharts'
import { FaultPanel } from './components/FaultPanel'
import { CcsdsInspector } from './components/CcsdsInspector'
import { CommandPalette, type CommandItem } from './components/CommandPalette'
import { ConfirmDialog } from './components/ConfirmDialog'
import { AppSkeleton } from './components/AppSkeleton'
import { usePwaInstall } from './hooks/usePwaInstall'
import type { InjectedFaults, TelemetrySnapshot } from './types'

type NavView = 'overview' | 'telemetry' | 'fdir' | 'ccsds'
type ViewportMode = 'SPLIT' | 'ORBITAL' | 'ATTITUDE'

function formatMet(sec: number): string {
  const s = Math.floor(sec)
  const h = Math.floor(s / 3600)
  const m = Math.floor((s % 3600) / 60)
  const rem = s % 60
  return `T+${String(h).padStart(2, '0')}:${String(m).padStart(2, '0')}:${String(rem).padStart(2, '0')}`
}

function getInitialView(): NavView {
  if (typeof window === 'undefined') return 'overview'
  const v = new URLSearchParams(window.location.search).get('view')
  if (v === 'telemetry' || v === 'fdir' || v === 'ccsds') return v
  return 'overview'
}

export function App() {
  const [snap, setSnap] = useState<TelemetrySnapshot | null>(null)
  const [connected, setConnected] = useState(false)
  const [connError, setConnError] = useState<string | null>(null)
  const [actionError, setActionError] = useState<string | null>(null)
  const [pendingAction, setPendingAction] = useState<string | null>(null)
  const [activeView, setActiveView] = useState<NavView>(getInitialView)
  const [viewportMode, setViewportMode] = useState<ViewportMode>('SPLIT')
  const [mobileNavOpen, setMobileNavOpen] = useState(false)
  const [paletteOpen, setPaletteOpen] = useState(false)
  const [resetConfirmOpen, setResetConfirmOpen] = useState(false)
  const [retrySeq, setRetrySeq] = useState(0)

  const pwa = usePwaInstall()

  useEffect(() => {
    let ws: WebSocket | null = null
    let timer: number | null = null
    let closed = false

    const connect = () => {
      if (closed) return
      const proto = window.location.protocol === 'https:' ? 'wss' : 'ws'
      ws = new WebSocket(`${proto}://${window.location.host}/ws/telemetry`)
      ws.onopen = () => {
        setConnected(true)
        setConnError(null)
      }
      ws.onmessage = (ev) => {
        try {
          setSnap(JSON.parse(ev.data) as TelemetrySnapshot)
          setConnError(null)
        } catch {
          // ignore malformed packet
        }
      }
      ws.onerror = () => {
        setConnected(false)
      }
      ws.onclose = () => {
        setConnected(false)
        if (!closed) {
          setConnError('Telemetry link offline — unable to reach SIL bridge on /ws/telemetry.')
          timer = window.setTimeout(connect, 2000)
        }
      }
    }

    fetch('/api/state')
      .then((r) => (r.ok ? r.json() : Promise.reject(new Error(`HTTP ${r.status}`))))
      .then((d) => {
        setSnap(d as TelemetrySnapshot)
        setConnError(null)
      })
      .catch(() => {
        setConnError('Waiting for Astérix 2-9 SIL backend (:8000)...')
      })

    connect()
    return () => {
      closed = true
      if (timer) clearTimeout(timer)
      ws?.close()
    }
  }, [retrySeq])

  const postControl = useCallback(async (body: Record<string, unknown>, label = 'control') => {
    setPendingAction(label)
    setActionError(null)
    try {
      const res = await fetch('/api/control', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(body),
      })
      if (!res.ok) throw new Error(`Control request failed (HTTP ${res.status})`)
      setSnap((await res.json()) as TelemetrySnapshot)
    } catch (err) {
      setActionError(err instanceof Error ? err.message : 'Failed to send simulation control.')
    } finally {
      setPendingAction(null)
    }
  }, [])

  const sendTc = useCallback(async (cmdId: number, paramU32 = 0, paramF1 = 0) => {
    setPendingAction(`tc-${cmdId}-${paramU32}`)
    setActionError(null)
    try {
      const res = await fetch('/api/tc', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ cmd_id: cmdId, param_u32: paramU32, param_f1: paramF1 }),
      })
      if (!res.ok) throw new Error(`Telecommand failed (HTTP ${res.status})`)
      const data = await res.json()
      if (data.state) setSnap(data.state as TelemetrySnapshot)
    } catch (err) {
      setActionError(err instanceof Error ? err.message : 'Telecommand transmission failed.')
    } finally {
      setPendingAction(null)
    }
  }, [])

  const toggleFault = useCallback(async (name: keyof InjectedFaults, active: boolean) => {
    setPendingAction(`fault-${name}`)
    setActionError(null)
    try {
      const res = await fetch('/api/faults', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ name, active }),
      })
      if (!res.ok) throw new Error(`Fault injection failed (HTTP ${res.status})`)
      setSnap((await res.json()) as TelemetrySnapshot)
    } catch (err) {
      setActionError(err instanceof Error ? err.message : 'Fault injector request failed.')
    } finally {
      setPendingAction(null)
    }
  }, [])

  // Global keyboard shortcuts (safe when inside text inputs)
  useEffect(() => {
    const onKeyDown = (e: KeyboardEvent) => {
      const tag = (e.target as HTMLElement | null)?.tagName
      const inInput = tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT' || (e.target as HTMLElement | null)?.isContentEditable

      if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 'k') {
        e.preventDefault()
        setPaletteOpen((v) => !v)
        return
      }
      if (e.key === 'Escape') {
        setMobileNavOpen(false)
        return
      }
      if (inInput || paletteOpen || resetConfirmOpen) return

      if (e.key === '/') {
        e.preventDefault()
        setPaletteOpen(true)
      } else if (e.key === '1') {
        setActiveView('overview')
      } else if (e.key === '2') {
        setActiveView('telemetry')
      } else if (e.key === '3') {
        setActiveView('fdir')
      } else if (e.key === '4') {
        setActiveView('ccsds')
      }
    }
    window.addEventListener('keydown', onKeyDown)
    return () => window.removeEventListener('keydown', onKeyDown)
  }, [paletteOpen, resetConfirmOpen])

  const commandItems = useMemo<CommandItem[]>(() => {
    const items: CommandItem[] = [
      { id: 'v-overview', group: 'VIEW', label: 'Switch to Overview', shortcut: '1', onSelect: () => setActiveView('overview') },
      { id: 'v-telemetry', group: 'VIEW', label: 'Switch to Telemetry & Attitude', shortcut: '2', onSelect: () => setActiveView('telemetry') },
      { id: 'v-fdir', group: 'VIEW', label: 'Switch to FDIR & Fault Matrix', shortcut: '3', onSelect: () => setActiveView('fdir') },
      { id: 'v-ccsds', group: 'VIEW', label: 'Switch to CCSDS Bus Inspector', shortcut: '4', onSelect: () => setActiveView('ccsds') },
      { id: 'tc-nom', group: 'TC', label: 'Set Mode: NOMINAL', hint: '3-axis reaction wheel pointing', onSelect: () => void sendTc(2, 3) },
      { id: 'tc-safe', group: 'TC', label: 'Set Mode: SAFE', hint: 'Sun-pointing survival mode', onSelect: () => void sendTc(2, 2) },
      { id: 'tc-pay', group: 'TC', label: 'Set Mode: PAYLOAD', hint: 'Enable optical payload', onSelect: () => void sendTc(2, 4) },
      { id: 'tc-det', group: 'TC', label: 'Set Mode: DETUMBLING', hint: 'B-dot rate damping', onSelect: () => void sendTc(2, 1) },
      { id: 'tc-ping', group: 'TC', label: 'Send TC_PING', hint: 'Verify PUS 1/7 ACK', onSelect: () => void sendTc(1, 0) },
      { id: 'tc-fdir-rst', group: 'TC', label: 'TC_FDIR_RESET', hint: 'Clear fault latches & isolations', onSelect: () => void sendTc(4, 0x1f) },
      { id: 'tc-dump', group: 'TC', label: 'TC_DUMP_RECORDER', hint: 'Downlink blackout frames', onSelect: () => void sendTc(5, 0) },
      { id: 'sim-1x', group: 'TIME', label: 'Time Warp: 1x (Real-time)', onSelect: () => void postControl({ time_warp: 1 }) },
      { id: 'sim-10x', group: 'TIME', label: 'Time Warp: 10x', onSelect: () => void postControl({ time_warp: 10 }) },
      { id: 'sim-50x', group: 'TIME', label: 'Time Warp: 50x', onSelect: () => void postControl({ time_warp: 50 }) },
      { id: 'sim-reset', group: 'SYSTEM', label: 'Reset Simulation & OBC', hint: 'Requires confirmation', onSelect: () => setResetConfirmOpen(true) },
    ]
    if (snap) {
      const fMap: { k: keyof InjectedFaults; name: string }[] = [
        { k: 'eps_undervoltage', name: 'FDIR-01 EPS Under-Voltage' },
        { k: 'rw_x_stall', name: 'FDIR-02 RW-X Stall' },
        { k: 'gyro_drift', name: 'FDIR-03 Gyroscope Drift' },
        { k: 'thermal_runaway', name: 'FDIR-04 Thermal Runaway' },
        { k: 'ground_watchdog', name: 'FDIR-05 Ground Watchdog' },
      ]
      for (const f of fMap) {
        const active = snap.fdir.injected[f.k]
        items.push({
          id: `flt-${f.k}`,
          group: 'FAULT',
          label: `${active ? 'Clear' : 'Inject'} ${f.name}`,
          onSelect: () => void toggleFault(f.k, !active),
        })
      }
    }
    return items
  }, [snap, sendTc, postControl, toggleFault])

  if (!snap && !connError) {
    return <AppSkeleton />
  }

  if (!snap && connError) {
    return (
      <div className="flex h-screen w-screen flex-col items-center justify-center bg-canvas px-4 text-center">
        <div className="w-full max-w-md rounded-xl border border-border-strong bg-surface p-5">
          <div className="mx-auto mb-3 flex h-9 w-9 items-center justify-center rounded-lg border border-status-danger-border bg-status-danger-bg text-status-danger">
            <Satellite className="h-4 w-4" strokeWidth={1.75} aria-hidden="true" />
          </div>
          <h1 className="text-sm font-semibold text-text-primary">Astérix 2-9 Flight OS — Bridge Offline</h1>
          <p className="mt-1.5 text-[13px] text-text-secondary" role="alert">
            {connError}
          </p>
          <p className="mt-2 font-mono text-[11px] text-text-muted">
            Start the SIL stack with <code className="text-text-primary">.\scripts\run_sil.ps1</code>
          </p>
          <button
            type="button"
            onClick={() => setRetrySeq((s) => s + 1)}
            className="mt-4 h-8 rounded-md bg-accent px-3.5 text-[13px] font-medium text-text-primary hover:bg-accent-hover cursor-pointer focus-ring"
          >
            Retry Connection
          </button>
        </div>
      </div>
    )
  }

  if (!snap) return null

  const navItems: { id: NavView; label: string; shortcut: string; icon: typeof LayoutGrid }[] = [
    { id: 'overview', label: 'Overview', shortcut: '1', icon: LayoutGrid },
    { id: 'telemetry', label: 'Telemetry', shortcut: '2', icon: Activity },
    { id: 'fdir', label: 'FDIR & Faults', shortcut: '3', icon: ShieldAlert },
    { id: 'ccsds', label: 'CCSDS Bus', shortcut: '4', icon: Terminal },
  ]

  const modeDotClass =
    snap.mode === 'SAFE'
      ? 'bg-status-danger'
      : snap.mode === 'DETUMBLING'
      ? 'bg-status-warn'
      : snap.mode === 'PAYLOAD'
      ? 'bg-accent'
      : 'bg-status-ok'

  const activeNavLabel = navItems.find((n) => n.id === activeView)?.label ?? 'Overview'

  const sidebarBody = (
    <div className="flex h-full flex-col">
      <div className="flex h-11 shrink-0 items-center justify-between border-b border-border-subtle px-3">
        <div className="flex items-center gap-2 min-w-0">
          <div className="flex h-6 w-6 shrink-0 items-center justify-center rounded-md border border-border-default bg-elevated text-accent">
            <Satellite className="h-3.5 w-3.5" strokeWidth={1.75} aria-hidden="true" />
          </div>
          <span className="truncate text-[13px] font-semibold tracking-tight text-text-primary">
            Astérix 2-9
          </span>
        </div>
        <button
          type="button"
          aria-label="Close navigation menu"
          onClick={() => setMobileNavOpen(false)}
          className="lg:hidden rounded p-1 text-text-muted hover:text-text-primary focus-ring cursor-pointer"
        >
          <X className="h-4 w-4" strokeWidth={1.75} aria-hidden="true" />
        </button>
      </div>

      <nav aria-label="Flight OS Views" className="flex-1 space-y-1 p-2">
        <div className="px-2 py-1 text-[10px] font-medium uppercase tracking-wider text-text-muted">
          Flight OS
        </div>
        {navItems.map((item) => {
          const Icon = item.icon
          const active = activeView === item.id
          return (
            <button
              key={item.id}
              type="button"
              onClick={() => {
                setActiveView(item.id)
                setMobileNavOpen(false)
              }}
              className={`flex h-8 w-full items-center justify-between rounded-md px-2.5 text-[13px] transition-colors duration-150 cursor-pointer focus-ring ${
                active
                  ? 'bg-active text-text-primary font-medium'
                  : 'text-text-secondary hover:bg-hover hover:text-text-primary'
              }`}
            >
              <span className="flex items-center gap-2 min-w-0">
                <Icon
                  className={`h-3.5 w-3.5 shrink-0 ${active ? 'text-accent' : 'text-text-muted'}`}
                  strokeWidth={1.75}
                  aria-hidden="true"
                />
                <span className="truncate">{item.label}</span>
              </span>
              <kbd className="kbd-badge">{item.shortcut}</kbd>
            </button>
          )
        })}

        <div className="mt-4 px-2 py-1 text-[10px] font-medium uppercase tracking-wider text-text-muted">
          Spacecraft State
        </div>
        <div className="space-y-1 rounded-lg border border-border-subtle bg-elevated/60 p-2.5 font-mono text-[11px] tabular-nums">
          <div className="flex justify-between">
            <span className="text-text-muted">ORBIT</span>
            <span className="text-text-primary">{snap.orbit.alt_km.toFixed(1)} km</span>
          </div>
          <div className="flex justify-between">
            <span className="text-text-muted">LAT / LON</span>
            <span className="text-text-secondary">
              {snap.orbit.lat_deg.toFixed(1)}° / {snap.orbit.lon_deg.toFixed(1)}°
            </span>
          </div>
          <div className="flex justify-between">
            <span className="text-text-muted">BUS V / SoC</span>
            <span className="text-text-primary">
              {snap.eps.voltage_v.toFixed(2)}V · {snap.eps.soc_pct.toFixed(0)}%
            </span>
          </div>
          <div className="flex justify-between">
            <span className="text-text-muted">ILLUM</span>
            <span className={snap.orbit.in_eclipse ? 'text-text-muted' : 'text-status-warn'}>
              {snap.orbit.in_eclipse ? 'ECLIPSE' : 'SUNLIT'}
            </span>
          </div>
        </div>
      </nav>

      {/* Sidebar Footer: SIL Link + Umbilical + PWA Status */}
      <div className="space-y-2 border-t border-border-subtle p-2.5 text-[11px]">
        <button
          type="button"
          onClick={() => void postControl({ umbilical_override: !snap.umbilical_override }, 'umbilical')}
          className="flex h-7 w-full items-center justify-between rounded-md border border-border-default bg-elevated px-2 font-mono text-text-secondary hover:bg-hover hover:text-text-primary cursor-pointer focus-ring"
        >
          <span>Umbilical Link</span>
          <span className={snap.umbilical_override ? 'text-status-ok' : 'text-text-muted'}>
            {snap.umbilical_override ? 'ON' : 'OFF'}
          </span>
        </button>

        <div className="flex items-center justify-between px-1 font-mono text-[10px] text-text-muted">
          <span className="flex items-center gap-1.5">
            <span className={`h-1.5 w-1.5 rounded-full ${connected ? 'bg-status-ok' : 'bg-status-danger'}`} />
            {connected ? 'SIL LIVE' : 'OFFLINE'}
          </span>
          <span>
            {pwa.isInstalled ? 'PWA INSTALLED' : pwa.swReady ? 'PWA READY' : 'WEB'}
          </span>
        </div>
      </div>
    </div>
  )

  return (
    <div className="flex h-screen w-screen overflow-hidden bg-canvas text-text-primary">
      {/* Desktop Fixed Sidebar */}
      <aside className="hidden lg:flex w-[228px] shrink-0 flex-col border-r border-border-subtle bg-surface">
        {sidebarBody}
      </aside>

      {/* Mobile Drawer Sidebar */}
      {mobileNavOpen && (
        <div
          className="fixed inset-0 z-40 flex lg:hidden bg-canvas/75"
          onClick={() => setMobileNavOpen(false)}
        >
          <aside
            className="w-[248px] border-r border-border-default bg-surface"
            onClick={(e) => e.stopPropagation()}
          >
            {sidebarBody}
          </aside>
        </div>
      )}

      {/* Main Content Area */}
      <div className="flex min-w-0 flex-1 flex-col">
        {/* Topbar (44px) */}
        <header className="flex h-11 shrink-0 items-center justify-between gap-2 border-b border-border-subtle bg-surface px-3">
          <div className="flex min-w-0 items-center gap-2.5">
            <button
              type="button"
              aria-label="Open navigation menu"
              onClick={() => setMobileNavOpen(true)}
              className="lg:hidden flex h-7 w-7 items-center justify-center rounded-md border border-border-default bg-elevated text-text-secondary hover:text-text-primary cursor-pointer focus-ring"
            >
              <Menu className="h-4 w-4" strokeWidth={1.75} aria-hidden="true" />
            </button>

            <div className="hidden sm:flex items-center gap-1.5 text-[13px] min-w-0">
              <span className="text-text-muted">Flight OS</span>
              <span className="text-text-muted">/</span>
              <span className="truncate font-medium text-text-primary">{activeNavLabel}</span>
            </div>

            {/* FSM Mode Pill */}
            <span className="inline-flex items-center gap-1.5 rounded-md border border-border-default bg-elevated px-2 h-6 font-mono text-[11px] font-medium text-text-primary shrink-0">
              <span className={`h-1.5 w-1.5 rounded-full ${modeDotClass}`} />
              {snap.mode}
            </span>

            {/* Ground Pass Pill */}
            <span className="hidden md:inline-flex items-center gap-1.5 rounded-md border border-border-subtle bg-elevated px-2 h-6 font-mono text-[11px] text-text-secondary shrink-0 tabular-nums">
              <Radio className={`h-3 w-3 ${snap.orbit.aos_visible ? 'text-status-ok' : 'text-text-muted'}`} strokeWidth={1.75} aria-hidden="true" />
              {snap.orbit.aos_visible ? `AOS ${snap.orbit.active_station}` : `LOS (${snap.fdir.stored_frames})`}
            </span>
          </div>

          <div className="flex shrink-0 items-center gap-1.5 font-mono text-[11px]">
            <span className="hidden sm:inline-flex items-center rounded-md border border-border-subtle bg-elevated px-2 h-7 text-text-secondary tabular-nums">
              {formatMet(snap.sim_time_s)}
            </span>

            <div className="flex rounded-md border border-border-default bg-elevated p-0.5">
              {[1, 10, 50].map((w) => (
                <button
                  key={w}
                  type="button"
                  onClick={() => void postControl({ time_warp: w }, `warp-${w}`)}
                  className={`h-6 rounded px-1.5 text-[11px] cursor-pointer focus-ring tabular-nums ${
                    snap.time_warp === w
                      ? 'bg-accent text-text-primary font-semibold'
                      : 'text-text-secondary hover:text-text-primary'
                  }`}
                >
                  {w}x
                </button>
              ))}
            </div>

            <button
              type="button"
              aria-label={snap.paused ? 'Resume simulation' : 'Pause simulation'}
              onClick={() => void postControl({ paused: !snap.paused }, 'pause')}
              className="flex h-7 items-center gap-1 rounded-md border border-border-default bg-elevated px-2 text-text-secondary hover:bg-hover hover:text-text-primary cursor-pointer focus-ring"
            >
              {snap.paused ? (
                <Play className="h-3.5 w-3.5 text-status-ok" strokeWidth={1.75} aria-hidden="true" />
              ) : (
                <Pause className="h-3.5 w-3.5 text-status-warn" strokeWidth={1.75} aria-hidden="true" />
              )}
              <span className="hidden md:inline">{snap.paused ? 'Resume' : 'Pause'}</span>
            </button>

            <button
              type="button"
              onClick={() => setPaletteOpen(true)}
              aria-label="Open Command Palette"
              className="hidden sm:flex h-7 items-center gap-1.5 rounded-md border border-border-default bg-elevated px-2 text-text-secondary hover:bg-hover hover:text-text-primary cursor-pointer focus-ring"
            >
              <Command className="h-3 w-3" strokeWidth={1.75} aria-hidden="true" />
              <span className="text-[11px]">Cmd</span>
              <kbd className="kbd-badge">Ctrl+K</kbd>
            </button>

            {pwa.canInstall && (
              <button
                type="button"
                onClick={() => void pwa.promptInstall()}
                className="flex h-7 items-center gap-1 rounded-md bg-accent px-2.5 text-[11px] font-sans font-medium text-text-primary hover:bg-accent-hover cursor-pointer focus-ring"
              >
                <Download className="h-3.5 w-3.5" strokeWidth={1.75} aria-hidden="true" />
                <span>Install App</span>
              </button>
            )}

            <button
              type="button"
              aria-label="Reset simulation"
              onClick={() => setResetConfirmOpen(true)}
              className="flex h-7 items-center gap-1 rounded-md border border-border-default bg-elevated px-2 text-text-secondary hover:border-status-danger-border hover:text-status-danger cursor-pointer focus-ring"
            >
              <RotateCcw className="h-3.5 w-3.5" strokeWidth={1.75} aria-hidden="true" />
              <span className="hidden lg:inline">Reset</span>
            </button>
          </div>
        </header>

        {/* Actionable Error / Offline Banner */}
        {(connError || actionError) && (
          <div
            role="alert"
            aria-live="polite"
            className="flex items-center justify-between gap-2 border-b border-status-danger-border bg-status-danger-bg px-3 py-1.5 text-[12px] text-status-danger"
          >
            <span className="truncate">{actionError || connError}</span>
            <button
              type="button"
              onClick={() => {
                setActionError(null)
                setRetrySeq((s) => s + 1)
              }}
              className="shrink-0 rounded border border-status-danger-border bg-surface px-2 py-0.5 font-mono text-[11px] text-text-primary hover:bg-hover cursor-pointer focus-ring"
            >
              Retry
            </button>
          </div>
        )}

        {/* Scrollable Workspace */}
        <main className="min-w-0 flex-1 overflow-y-auto p-3">
          {activeView === 'overview' && (
            <div className="grid grid-cols-1 gap-3 xl:grid-cols-12">
              <div className="min-w-0 space-y-3 xl:col-span-9">
                {/* Viewport Switcher & Precision Metrics */}
                <div className="flex flex-wrap items-center justify-between gap-2">
                  <div className="flex rounded-md border border-border-default bg-surface p-0.5 font-mono text-[11px]">
                    {(['SPLIT', 'ORBITAL', 'ATTITUDE'] as ViewportMode[]).map((vm) => (
                      <button
                        key={vm}
                        type="button"
                        onClick={() => setViewportMode(vm)}
                        className={`h-6 rounded px-2.5 cursor-pointer focus-ring ${
                          viewportMode === vm
                            ? 'bg-active text-text-primary font-medium'
                            : 'text-text-muted hover:text-text-secondary'
                        }`}
                      >
                        {vm}
                      </button>
                    ))}
                  </div>

                  <div className="flex flex-wrap items-center gap-3 font-mono text-[11px] tabular-nums text-text-secondary">
                    <span>
                      MEKF Err <strong className="text-text-primary">{snap.adcs.mekf_est_error_deg.toFixed(2)}°</strong>
                    </span>
                    <span>
                      Pointing <strong className="text-accent">{snap.adcs.pointing_error_deg.toFixed(2)}°</strong>
                    </span>
                    <span>
                      Bus <strong className="text-text-primary">{snap.eps.voltage_v.toFixed(2)} V</strong>
                    </span>
                  </div>
                </div>

                {/* 3D Dual Viewport */}
                <div
                  className={`grid gap-2.5 ${
                    viewportMode === 'SPLIT' ? 'grid-cols-1 md:grid-cols-2' : 'grid-cols-1'
                  } h-[330px] sm:h-[360px]`}
                >
                  {(viewportMode === 'SPLIT' || viewportMode === 'ORBITAL') && (
                    <div className="overflow-hidden rounded-lg border border-border-default bg-canvas">
                      <OrbitalScene orbit={snap.orbit} mode={snap.mode} simTimeS={snap.sim_time_s} />
                    </div>
                  )}
                  {(viewportMode === 'SPLIT' || viewportMode === 'ATTITUDE') && (
                    <div className="overflow-hidden rounded-lg border border-border-default bg-canvas">
                      <CubeSatScene adcs={snap.adcs} orbit={snap.orbit} fdir={snap.fdir} mode={snap.mode} />
                    </div>
                  )}
                </div>

                <TelemetryCharts
                  history={snap.history}
                  adcs={snap.adcs}
                  eps={snap.eps}
                  thermal={snap.thermal}
                />

                <CcsdsInspector
                  packets={snap.recent_packets}
                  events={snap.fdir.events}
                  dumpFrames={snap.dump_frames}
                  aosVisible={snap.orbit.aos_visible}
                  umbilicalOverride={snap.umbilical_override}
                  onEnableUmbilical={() => void postControl({ umbilical_override: true }, 'umbilical')}
                />
              </div>

              <aside className="min-w-0 xl:col-span-3">
                <FaultPanel
                  mode={snap.mode}
                  fdir={snap.fdir}
                  pendingAction={pendingAction}
                  lastAck={snap.last_ack}
                  onToggleFault={(n, a) => void toggleFault(n, a)}
                  onSendTc={(id, u, f) => void sendTc(id, u, f)}
                />
              </aside>
            </div>
          )}

          {activeView === 'telemetry' && (
            <div className="space-y-3">
              <div className="h-[380px] overflow-hidden rounded-lg border border-border-default bg-canvas">
                <CubeSatScene adcs={snap.adcs} orbit={snap.orbit} fdir={snap.fdir} mode={snap.mode} />
              </div>
              <TelemetryCharts
                history={snap.history}
                adcs={snap.adcs}
                eps={snap.eps}
                thermal={snap.thermal}
              />
            </div>
          )}

          {activeView === 'fdir' && (
            <div className="grid grid-cols-1 gap-3 lg:grid-cols-12">
              <div className="min-w-0 lg:col-span-5">
                <FaultPanel
                  mode={snap.mode}
                  fdir={snap.fdir}
                  pendingAction={pendingAction}
                  lastAck={snap.last_ack}
                  onToggleFault={(n, a) => void toggleFault(n, a)}
                  onSendTc={(id, u, f) => void sendTc(id, u, f)}
                  compact={false}
                />
              </div>
              <div className="min-w-0 lg:col-span-7">
                <CcsdsInspector
                  packets={snap.recent_packets}
                  events={snap.fdir.events}
                  dumpFrames={snap.dump_frames}
                  aosVisible={snap.orbit.aos_visible}
                  umbilicalOverride={snap.umbilical_override}
                  onEnableUmbilical={() => void postControl({ umbilical_override: true }, 'umbilical')}
                  expanded
                />
              </div>
            </div>
          )}

          {activeView === 'ccsds' && (
            <CcsdsInspector
              packets={snap.recent_packets}
              events={snap.fdir.events}
              dumpFrames={snap.dump_frames}
              aosVisible={snap.orbit.aos_visible}
              umbilicalOverride={snap.umbilical_override}
              onEnableUmbilical={() => void postControl({ umbilical_override: true }, 'umbilical')}
              expanded
            />
          )}
        </main>
      </div>

      <CommandPalette
        open={paletteOpen}
        onClose={() => setPaletteOpen(false)}
        items={commandItems}
      />

      <ConfirmDialog
        open={resetConfirmOpen}
        title="Reset Orbital Simulation & OBC?"
        description="This will re-initialize the 6-DoF rigid body state, clear buffered blackout frames, and send TC_OBC_RESET to the C++20 flight software."
        confirmLabel="Confirm Reset"
        pending={pendingAction === 'reset'}
        onCancel={() => setResetConfirmOpen(false)}
        onConfirm={() => {
          void postControl({ reset: true }, 'reset').then(() => setResetConfirmOpen(false))
        }}
      />
    </div>
  )
}

export default App

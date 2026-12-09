import type { AdcsState, EpsState, HistoryPoint, ThermalState } from '../types'

interface TelemetryChartsProps {
  history: HistoryPoint[]
  adcs: AdcsState
  eps: EpsState
  thermal: ThermalState
}

function SparkPanel({
  title,
  series,
  height = 70,
}: {
  title: string
  series: { label: string; strokeVar: string; textClass: string; values: number[]; latest: string }[]
  height?: number
}) {
  const width = 280
  const allVals = series.flatMap((s) => s.values)
  const minV = allVals.length ? Math.min(...allVals) : 0
  const maxV = allVals.length ? Math.max(...allVals) : 1
  const span = Math.max(maxV - minV, 1e-3)

  return (
    <section className="min-w-0 rounded-lg border border-border-default bg-surface p-2.5">
      <div className="mb-1 flex flex-col gap-0.5">
        <h3 className="text-[11px] font-medium uppercase tracking-wider text-text-muted">
          {title}
        </h3>
        <div className="flex flex-wrap items-center gap-x-2.5 gap-y-0.5 font-mono text-[11px] tabular-nums">
          {series.map((s) => (
            <span key={s.label} className={s.textClass}>
              {s.label} {s.latest}
            </span>
          ))}
        </div>
      </div>

      {allVals.length < 2 ? (
        <div className="flex h-[68px] items-center justify-center border border-dashed border-border-subtle rounded text-[11px] font-mono text-text-muted">
          Collecting telemetry samples...
        </div>
      ) : (
        <svg viewBox={`0 0 ${width} ${height}`} className="h-[68px] w-full overflow-visible" aria-hidden="true">
          <line
            x1={0}
            y1={height * 0.5}
            x2={width}
            y2={height * 0.5}
            stroke="var(--border-subtle)"
            strokeDasharray="3 3"
          />
          {series.map((s) => {
            if (s.values.length < 2) return null
            const pts = s.values
              .map((v, idx) => {
                const x = (idx / Math.max(s.values.length - 1, 1)) * width
                const y = height - ((v - minV) / span) * (height - 8) - 4
                return `${x.toFixed(1)},${y.toFixed(1)}`
              })
              .join(' ')
            return (
              <polyline
                key={s.label}
                fill="none"
                stroke={s.strokeVar}
                strokeWidth={1.6}
                points={pts}
              />
            )
          })}
        </svg>
      )}
    </section>
  )
}

export function TelemetryCharts({ history, adcs, eps, thermal }: TelemetryChartsProps) {
  const tail = history.slice(-120)
  const axes = ['RW-X', 'RW-Y', 'RW-Z'] as const

  return (
    <div className="grid grid-cols-1 gap-2.5 sm:grid-cols-2 xl:grid-cols-4">
      <SparkPanel
        title="ADCS Rates & Pointing"
        series={[
          {
            label: '|ω|',
            strokeVar: 'var(--status-warn)',
            textClass: 'text-status-warn',
            values: tail.map((p) => p.omega_dps),
            latest: `${adcs.omega_norm_dps.toFixed(2)}°/s`,
          },
          {
            label: 'Err',
            strokeVar: 'var(--accent)',
            textClass: 'text-accent',
            values: tail.map((p) => p.pointing_err_deg),
            latest: `${adcs.pointing_error_deg.toFixed(1)}°`,
          },
        ]}
      />

      <SparkPanel
        title="EPS Bus & Solar"
        series={[
          {
            label: 'SoC',
            strokeVar: 'var(--status-ok)',
            textClass: 'text-status-ok',
            values: tail.map((p) => p.soc_pct),
            latest: `${eps.soc_pct.toFixed(1)}%`,
          },
          {
            label: 'Sol',
            strokeVar: 'var(--text-secondary)',
            textClass: 'text-text-secondary',
            values: tail.map((p) => p.solar_w),
            latest: `${eps.solar_power_w.toFixed(1)}W`,
          },
        ]}
      />

      <SparkPanel
        title="Thermal Nodes"
        series={[
          {
            label: 'OBC',
            strokeVar: 'var(--status-danger)',
            textClass: 'text-status-danger',
            values: tail.map((p) => p.temp_obc),
            latest: `${thermal.temp_obc_c.toFixed(1)}°C`,
          },
          {
            label: 'BAT',
            strokeVar: 'var(--accent)',
            textClass: 'text-accent',
            values: tail.map((p) => p.temp_bat),
            latest: `${thermal.temp_bat_c.toFixed(1)}°C`,
          },
        ]}
      />

      <section className="min-w-0 rounded-lg border border-border-default bg-surface p-2.5">
        <div className="mb-1 flex flex-col gap-0.5">
          <h3 className="text-[11px] font-medium uppercase tracking-wider text-text-muted">
            Reaction Wheels
          </h3>
          <span className="font-mono text-[11px] tabular-nums text-text-secondary">
            MEKF Innov {adcs.mekf_innovation.toFixed(3)}
          </span>
        </div>

        <div className="space-y-1.5">
          {axes.map((ax, i) => {
            const pct = Math.min(100, adcs.rw_sat_pct[i] ?? 0)
            const rpm = adcs.rw_omega_rpm[i] ?? 0
            const barClass =
              pct > 85 ? 'bg-status-danger' : pct > 60 ? 'bg-status-warn' : 'bg-accent'
            return (
              <div key={ax} className="font-mono text-[11px] tabular-nums">
                <div className="flex justify-between text-text-secondary">
                  <span>{ax}</span>
                  <span>
                    {rpm.toFixed(0)} RPM · {pct.toFixed(0)}%
                  </span>
                </div>
                <div className="mt-0.5 h-1.5 w-full overflow-hidden rounded-full bg-elevated">
                  <div className={`h-full ${barClass} transition-all duration-150`} style={{ width: `${pct}%` }} />
                </div>
              </div>
            )
          })}
        </div>
      </section>
    </div>
  )
}

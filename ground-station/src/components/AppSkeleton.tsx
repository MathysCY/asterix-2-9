export function AppSkeleton() {
  return (
    <div className="flex h-screen w-screen overflow-hidden bg-canvas text-text-primary">
      {/* Sidebar skeleton */}
      <aside className="hidden lg:flex w-[228px] shrink-0 flex-col border-r border-border-subtle bg-surface p-3 gap-2">
        <div className="h-7 rounded-md bg-elevated animate-pulse" />
        <div className="mt-3 space-y-1.5">
          {[0, 1, 2, 3].map((i) => (
            <div key={i} className="h-8 rounded-md bg-elevated animate-pulse" />
          ))}
        </div>
        <div className="mt-auto h-16 rounded-md bg-elevated animate-pulse" />
      </aside>

      {/* Main area skeleton */}
      <div className="flex min-w-0 flex-1 flex-col">
        <header className="flex h-11 shrink-0 items-center justify-between border-b border-border-subtle bg-surface px-4">
          <div className="flex items-center gap-3">
            <div className="h-5 w-28 rounded bg-elevated animate-pulse" />
            <div className="h-5 w-20 rounded bg-elevated animate-pulse" />
          </div>
          <div className="flex items-center gap-2">
            <div className="h-7 w-24 rounded bg-elevated animate-pulse" />
            <div className="h-7 w-20 rounded bg-elevated animate-pulse" />
          </div>
        </header>

        <div className="flex flex-1 min-h-0 gap-3 p-3">
          <div className="flex min-w-0 flex-1 flex-col gap-3">
            <div className="grid h-[340px] grid-cols-1 md:grid-cols-2 gap-3">
              <div className="rounded-lg border border-border-default bg-surface animate-pulse" />
              <div className="rounded-lg border border-border-default bg-surface animate-pulse" />
            </div>
            <div className="grid grid-cols-2 lg:grid-cols-4 gap-3">
              {[0, 1, 2, 3].map((i) => (
                <div key={i} className="h-24 rounded-lg border border-border-default bg-surface animate-pulse" />
              ))}
            </div>
            <div className="flex-1 rounded-lg border border-border-default bg-surface animate-pulse" />
          </div>

          <div className="hidden xl:block w-[310px] shrink-0 rounded-lg border border-border-default bg-surface animate-pulse" />
        </div>
      </div>
    </div>
  )
}

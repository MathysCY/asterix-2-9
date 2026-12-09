import { useEffect, useRef } from 'react'
import * as THREE from 'three'
import { WEBGL_PALETTE } from '../threePalette'
import type { AdcsState, FdirState, OrbitState } from '../types'

interface CubeSatSceneProps {
  adcs: AdcsState
  orbit: OrbitState
  fdir: FdirState
  mode: string
}

export function CubeSatScene({ adcs, orbit, fdir, mode }: CubeSatSceneProps) {
  const mountRef = useRef<HTMLDivElement>(null)
  const latestRef = useRef({ adcs, orbit, fdir, mode })
  latestRef.current = { adcs, orbit, fdir, mode }

  useEffect(() => {
    const container = mountRef.current
    if (!container) return

    const scene = new THREE.Scene()
    scene.background = new THREE.Color(WEBGL_PALETTE.canvasBg)

    const camera = new THREE.PerspectiveCamera(
      42,
      container.clientWidth / Math.max(container.clientHeight, 1),
      0.1,
      100,
    )
    let camTheta = 0.85
    let camPhi = 1.05
    let camRadius = 5.4
    const updateCam = () => {
      camera.position.set(
        camRadius * Math.sin(camPhi) * Math.cos(camTheta),
        camRadius * Math.cos(camPhi),
        camRadius * Math.sin(camPhi) * Math.sin(camTheta),
      )
      camera.lookAt(0, 0, 0)
    }
    updateCam()

    const renderer = new THREE.WebGLRenderer({ antialias: true })
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2))
    renderer.setSize(container.clientWidth, container.clientHeight)
    container.appendChild(renderer.domElement)

    scene.add(new THREE.AmbientLight(WEBGL_PALETTE.ambientLight, 1.3))
    const keyLight = new THREE.DirectionalLight(WEBGL_PALETTE.sunLight, 2.2)
    keyLight.position.set(6, 5, 4)
    scene.add(keyLight)
    const rimLight = new THREE.DirectionalLight(WEBGL_PALETTE.accent, 0.7)
    rimLight.position.set(-5, -3, -4)
    scene.add(rimLight)

    const eciRoot = new THREE.Group()
    eciRoot.rotation.x = -Math.PI / 2
    scene.add(eciRoot)

    const grid = new THREE.GridHelper(6, 12, WEBGL_PALETTE.surfaceGridMajor, WEBGL_PALETTE.surfaceGridMinor)
    grid.rotation.x = Math.PI / 2
    eciRoot.add(grid)

    const sunArrow = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, 0, 0), 2.3, 0xf59e0b, 0.20, 0.10)
    const nadirArrow = new THREE.ArrowHelper(new THREE.Vector3(0, 0, -1), new THREE.Vector3(0, 0, 0), 2.1, 0x3b82f6, 0.20, 0.10)
    const magArrow = new THREE.ArrowHelper(new THREE.Vector3(0, 1, 0), new THREE.Vector3(0, 0, 0), 1.9, 0x9ca3af, 0.18, 0.09)
    eciRoot.add(sunArrow, nadirArrow, magArrow)

    const satBody = new THREE.Group()
    eciRoot.add(satBody)

    const chassis = new THREE.Mesh(
      new THREE.BoxGeometry(0.68, 0.68, 2.05),
      new THREE.MeshStandardMaterial({ color: WEBGL_PALETTE.chassis, metalness: 0.72, roughness: 0.28 }),
    )
    satBody.add(chassis)

    const mliBand = new THREE.Mesh(
      new THREE.BoxGeometry(0.70, 0.70, 0.55),
      new THREE.MeshStandardMaterial({ color: WEBGL_PALETTE.mliFoil, metalness: 0.85, roughness: 0.25 }),
    )
    mliBand.position.z = -0.35
    satBody.add(mliBand)

    const railMat = new THREE.MeshStandardMaterial({ color: WEBGL_PALETTE.rail, metalness: 0.85, roughness: 0.2 })
    for (const sx of [-0.34, 0.34]) {
      for (const sy of [-0.34, 0.34]) {
        const rail = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.05, 2.12), railMat)
        rail.position.set(sx, sy, 0)
        satBody.add(rail)
      }
    }

    const panelMat = new THREE.MeshStandardMaterial({
      color: WEBGL_PALETTE.solarPanel,
      emissive: WEBGL_PALETTE.canvasBg,
      metalness: 0.4,
      roughness: 0.25,
    })
    const wingBackMat = new THREE.MeshStandardMaterial({ color: WEBGL_PALETTE.wingBack, metalness: 0.6, roughness: 0.4 })
    for (const sign of [-1, 1]) {
      const wing = new THREE.Group()
      const cells = new THREE.Mesh(new THREE.BoxGeometry(0.03, 1.55, 1.45), panelMat)
      cells.position.x = 0.01
      const back = new THREE.Mesh(new THREE.BoxGeometry(0.02, 1.55, 1.45), wingBackMat)
      back.position.x = -0.01
      wing.add(cells, back)
      wing.position.set(0.36, sign * 1.15, 0.0)
      satBody.add(wing)
    }

    const lensBarrel = new THREE.Mesh(
      new THREE.CylinderGeometry(0.22, 0.24, 0.16, 24),
      new THREE.MeshStandardMaterial({ color: WEBGL_PALETTE.lensBarrel, metalness: 0.8, roughness: 0.2 }),
    )
    lensBarrel.rotation.x = Math.PI / 2
    lensBarrel.position.z = 1.08
    const lensGlass = new THREE.Mesh(
      new THREE.CylinderGeometry(0.17, 0.17, 0.04, 24),
      new THREE.MeshStandardMaterial({ color: WEBGL_PALETTE.lensGlass, emissive: WEBGL_PALETTE.accent, emissiveIntensity: 0.45, roughness: 0.1 }),
    )
    lensGlass.rotation.x = Math.PI / 2
    lensGlass.position.z = 1.16
    satBody.add(lensBarrel, lensGlass)

    const antMat = new THREE.MeshStandardMaterial({ color: WEBGL_PALETTE.antenna, metalness: 0.9, roughness: 0.2 })
    for (const ang of [0, Math.PI / 2, Math.PI, (3 * Math.PI) / 2]) {
      const ant = new THREE.Mesh(new THREE.CylinderGeometry(0.012, 0.012, 0.75, 8), antMat)
      ant.position.set(Math.cos(ang) * 0.24, Math.sin(ang) * 0.24, -1.35)
      ant.rotation.x = Math.PI / 2
      satBody.add(ant)
    }

    const beaconMat = new THREE.MeshBasicMaterial({ color: WEBGL_PALETTE.statusOk })
    const beacon = new THREE.Mesh(new THREE.SphereGeometry(0.06, 12, 12), beaconMat)
    beacon.position.set(0.37, 0, 0.75)
    satBody.add(beacon)

    satBody.add(new THREE.AxesHelper(1.45))

    let dragging = false
    let prevX = 0
    let prevY = 0
    const dom = renderer.domElement
    const onDown = (e: PointerEvent) => { dragging = true; prevX = e.clientX; prevY = e.clientY }
    const onMove = (e: PointerEvent) => {
      if (!dragging) return
      camTheta -= (e.clientX - prevX) * 0.008
      camPhi = Math.max(0.2, Math.min(Math.PI - 0.2, camPhi - (e.clientY - prevY) * 0.008))
      prevX = e.clientX
      prevY = e.clientY
      updateCam()
    }
    const onUp = () => { dragging = false }
    const onWheel = (e: WheelEvent) => {
      e.preventDefault()
      camRadius = Math.max(2.8, Math.min(11, camRadius + e.deltaY * 0.004))
      updateCam()
    }
    dom.addEventListener('pointerdown', onDown)
    window.addEventListener('pointermove', onMove)
    window.addEventListener('pointerup', onUp)
    dom.addEventListener('wheel', onWheel, { passive: false })

    const ro = new ResizeObserver(() => {
      requestAnimationFrame(() => {
        if (!container) return
        camera.aspect = container.clientWidth / Math.max(container.clientHeight, 1)
        camera.updateProjectionMatrix()
        renderer.setSize(container.clientWidth, container.clientHeight)
      })
    })
    ro.observe(container)

    let raf = 0
    const animate = () => {
      raf = requestAnimationFrame(animate)
      const { adcs: a, orbit: o, fdir: f, mode: m } = latestRef.current
      const [w, x, y, z] = a.q_true
      satBody.quaternion.set(-x, -y, -z, w).normalize()

      sunArrow.setDirection(new THREE.Vector3(...o.sun_dir_eci).normalize())
      nadirArrow.setDirection(new THREE.Vector3(...o.nadir_dir_eci).normalize())
      magArrow.setDirection(new THREE.Vector3(...o.mag_dir_eci).normalize())

      beaconMat.color.set(
        f.fault_mask !== 0
          ? WEBGL_PALETTE.statusDanger
          : m === 'DETUMBLING'
          ? WEBGL_PALETTE.statusWarn
          : m === 'PAYLOAD'
          ? WEBGL_PALETTE.accent
          : WEBGL_PALETTE.statusOk,
      )

      renderer.render(scene, camera)
    }
    animate()

    return () => {
      cancelAnimationFrame(raf)
      ro.disconnect()
      dom.removeEventListener('pointerdown', onDown)
      window.removeEventListener('pointermove', onMove)
      window.removeEventListener('pointerup', onUp)
      dom.removeEventListener('wheel', onWheel)
      renderer.dispose()
      if (dom.parentNode === container) container.removeChild(dom)
    }
  }, [])

  return (
    <div ref={mountRef} className="relative h-full w-full cursor-grab active:cursor-grabbing">
      <div className="pointer-events-none absolute left-2.5 top-2.5 flex items-center gap-3 rounded-md border border-border-default bg-surface/90 px-2 py-1 text-[11px] font-mono text-text-secondary">
        <span>3U ATTITUDE</span>
        <span className="flex items-center gap-1 text-[10px]">
          <span className="h-1.5 w-1.5 rounded-full bg-status-warn" /> SUN
        </span>
        <span className="flex items-center gap-1 text-[10px]">
          <span className="h-1.5 w-1.5 rounded-full bg-accent" /> NADIR
        </span>
        <span className="flex items-center gap-1 text-[10px]">
          <span className="h-1.5 w-1.5 rounded-full bg-text-secondary" /> B-FIELD
        </span>
      </div>
    </div>
  )
}

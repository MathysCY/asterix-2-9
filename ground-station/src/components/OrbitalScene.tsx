import { useEffect, useRef } from 'react'
import * as THREE from 'three'
import { WEBGL_PALETTE } from '../threePalette'
import type { OrbitState } from '../types'

interface OrbitalSceneProps {
  orbit: OrbitState
  mode: string
  simTimeS: number
}

const EARTH_RADIUS_KM = 6378.137
const SCALE = 1 / 2000

const EARTH_VERTEX_SHADER = /* glsl */ `
  varying vec2 vUv;
  varying vec3 vWorldPos;
  varying vec3 vWorldNormal;
  varying vec3 vWorldTangent;
  varying vec3 vWorldBitangent;

  void main() {
    vUv = uv;
    vec4 worldPosition = modelMatrix * vec4(position, 1.0);
    vWorldPos = worldPosition.xyz;

    mat3 nMat = mat3(modelMatrix);
    vWorldNormal = normalize(nMat * normal);

    vec3 localTan = vec3(position.z, 0.0, -position.x);
    if (length(localTan) < 0.0001) {
      localTan = vec3(1.0, 0.0, 0.0);
    }
    vWorldTangent = normalize(nMat * normalize(localTan));
    vWorldBitangent = normalize(cross(vWorldNormal, vWorldTangent));

    gl_Position = projectionMatrix * viewMatrix * worldPosition;
  }
`

const EARTH_FRAGMENT_SHADER = /* glsl */ `
  uniform sampler2D uDayMap;
  uniform sampler2D uNightMap;
  uniform sampler2D uSpecMap;
  uniform sampler2D uNormalMap;
  uniform vec3 uSunDir;

  varying vec2 vUv;
  varying vec3 vWorldPos;
  varying vec3 vWorldNormal;
  varying vec3 vWorldTangent;
  varying vec3 vWorldBitangent;

  void main() {
    vec3 N_geom = normalize(vWorldNormal);
    vec3 T = normalize(vWorldTangent);
    vec3 B = normalize(vWorldBitangent);

    vec3 mapN = texture2D(uNormalMap, vUv).xyz * 2.0 - 1.0;
    mapN.xy *= 0.75;
    vec3 N_bump = normalize(T * mapN.x + B * mapN.y + N_geom * mapN.z);

    vec3 L = normalize(uSunDir);
    vec3 V = normalize(cameraPosition - vWorldPos);

    float ndl = dot(N_geom, L);
    float dayFactor = smoothstep(-0.12, 0.22, ndl);
    float nightFactor = smoothstep(0.08, -0.22, ndl);
    float twilight = exp(-pow((ndl + 0.02) / 0.13, 2.0)) * 0.22;

    vec3 dayTex = texture2D(uDayMap, vUv).rgb;
    vec3 nightTex = texture2D(uNightMap, vUv).rgb;
    float specMask = texture2D(uSpecMap, vUv).r;

    float diff = max(dot(N_bump, L), 0.0);
    vec3 dayColor = dayTex * (0.04 + 1.08 * diff);

    vec3 H = normalize(L + V);
    float spec = pow(max(dot(N_bump, H), 0.0), 40.0) * specMask * dayFactor * 0.55;

    vec3 ambientNight = dayTex * 0.025 + vec3(0.008, 0.014, 0.026);
    vec3 cityLights = nightTex * nightFactor * 1.45;

    float fresnel = pow(1.0 - max(dot(N_geom, V), 0.0), 3.4);
    vec3 limbRayleigh = vec3(0.24, 0.56, 0.98) * fresnel * (0.12 + 0.88 * dayFactor) * 0.52;

    vec3 color = mix(ambientNight, dayColor, dayFactor);
    color += vec3(0.95, 0.42, 0.16) * twilight * (1.0 - dayFactor * 0.4);
    color += vec3(0.86, 0.93, 1.0) * spec;
    color += cityLights;
    color += limbRayleigh;

    gl_FragColor = vec4(color, 1.0);
    #include <colorspace_fragment>
  }
`

const ATMO_VERTEX_SHADER = /* glsl */ `
  varying vec3 vWorldPos;
  varying vec3 vWorldNormal;

  void main() {
    vec4 wp = modelMatrix * vec4(position, 1.0);
    vWorldPos = wp.xyz;
    vWorldNormal = normalize(mat3(modelMatrix) * normal);
    gl_Position = projectionMatrix * viewMatrix * wp;
  }
`

const ATMO_FRAGMENT_SHADER = /* glsl */ `
  uniform vec3 uSunDir;
  varying vec3 vWorldPos;
  varying vec3 vWorldNormal;

  void main() {
    vec3 N = normalize(vWorldNormal);
    vec3 V = normalize(cameraPosition - vWorldPos);
    vec3 L = normalize(uSunDir);

    float rim = pow(clamp(0.66 - dot(-N, V), 0.0, 1.0), 3.0);
    float sunVis = smoothstep(-0.25, 0.35, dot(N, L));
    float alpha = rim * (0.12 + 0.88 * sunVis) * 0.72;
    gl_FragColor = vec4(vec3(0.28, 0.62, 1.0), alpha);
  }
`

function latLonToEci(latDeg: number, lonDeg: number, rUnits: number, simTimeS: number): THREE.Vector3 {
  const lat = (latDeg * Math.PI) / 180
  const lon = (lonDeg * Math.PI) / 180 + 7.292115e-5 * simTimeS
  return new THREE.Vector3(
    rUnits * Math.cos(lat) * Math.cos(lon),
    rUnits * Math.cos(lat) * Math.sin(lon),
    rUnits * Math.sin(lat),
  )
}

export function OrbitalScene({ orbit, mode, simTimeS }: OrbitalSceneProps) {
  const mountRef = useRef<HTMLDivElement>(null)
  const latestRef = useRef({ orbit, mode, simTimeS })
  latestRef.current = { orbit, mode, simTimeS }

  useEffect(() => {
    const container = mountRef.current
    if (!container) return

    const scene = new THREE.Scene()
    scene.background = new THREE.Color(WEBGL_PALETTE.canvasBg)

    const camera = new THREE.PerspectiveCamera(
      42,
      container.clientWidth / Math.max(container.clientHeight, 1),
      0.1,
      200,
    )
    let camTheta = 0.55
    let camPhi = 1.02
    let camRadius = 9.4

    const updateCamera = () => {
      camera.position.set(
        camRadius * Math.sin(camPhi) * Math.cos(camTheta),
        camRadius * Math.cos(camPhi),
        camRadius * Math.sin(camPhi) * Math.sin(camTheta),
      )
      camera.lookAt(0, 0, 0)
    }
    updateCamera()

    const renderer = new THREE.WebGLRenderer({ antialias: true })
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2))
    renderer.setSize(container.clientWidth, container.clientHeight)
    container.appendChild(renderer.domElement)

    // Deep space starfield
    const starGeo = new THREE.BufferGeometry()
    const starPos = new Float32Array(900 * 3)
    for (let i = 0; i < starPos.length; i += 3) {
      const r = 45 + Math.random() * 45
      const t = Math.random() * Math.PI * 2
      const p = Math.acos(2 * Math.random() - 1)
      starPos[i] = r * Math.sin(p) * Math.cos(t)
      starPos[i + 1] = r * Math.cos(p)
      starPos[i + 2] = r * Math.sin(p) * Math.sin(t)
    }
    starGeo.setAttribute('position', new THREE.BufferAttribute(starPos, 3))
    scene.add(new THREE.Points(starGeo, new THREE.PointsMaterial({ color: WEBGL_PALETTE.starfield, size: 0.11 })))

    // ECI coordinate root (Z_eci points up +Y in Three.js)
    const eciRoot = new THREE.Group()
    eciRoot.rotation.x = -Math.PI / 2
    scene.add(eciRoot)

    scene.add(new THREE.AmbientLight(WEBGL_PALETTE.ambientLight, 0.25))
    const sunLight = new THREE.DirectionalLight(WEBGL_PALETTE.sunLight, 2.2)
    eciRoot.add(sunLight)

    // Load NASA 2K Earth textures
    const maxAniso = renderer.capabilities.getMaxAnisotropy()
    const loader = new THREE.TextureLoader()
    const loadTex = (url: string, srgb: boolean) => {
      const tex = loader.load(url)
      tex.anisotropy = maxAniso
      if (srgb) tex.colorSpace = THREE.SRGBColorSpace
      return tex
    }

    const dayTex = loadTex('/textures/earth_atmos_2048.jpg', true)
    const nightTex = loadTex('/textures/earth_lights_2048.png', true)
    const specTex = loadTex('/textures/earth_specular_2048.jpg', false)
    const normalTex = loadTex('/textures/earth_normal_2048.jpg', false)
    const cloudsTex = loadTex('/textures/earth_clouds_1024.png', true)

    const earthR = EARTH_RADIUS_KM * SCALE

    // Spin group aligns Earth rotation around +Z_eci with GMST
    const earthSpinGroup = new THREE.Group()
    eciRoot.add(earthSpinGroup)

    const sunDirUniform = { value: new THREE.Vector3(1, 0, 0) }
    const earthMat = new THREE.ShaderMaterial({
      vertexShader: EARTH_VERTEX_SHADER,
      fragmentShader: EARTH_FRAGMENT_SHADER,
      uniforms: {
        uDayMap: { value: dayTex },
        uNightMap: { value: nightTex },
        uSpecMap: { value: specTex },
        uNormalMap: { value: normalTex },
        uSunDir: sunDirUniform,
      },
    })

    const earthMesh = new THREE.Mesh(new THREE.SphereGeometry(earthR, 96, 72), earthMat)
    // Align SphereGeometry (+Y North, +X Greenwich u=0.5) to ECI (+Z North, +X Greenwich)
    earthMesh.rotation.x = Math.PI / 2
    earthSpinGroup.add(earthMesh)

    const cloudsMat = new THREE.MeshStandardMaterial({
      map: cloudsTex,
      transparent: true,
      opacity: 0.68,
      depthWrite: false,
      roughness: 1.0,
      metalness: 0.0,
    })
    const cloudsMesh = new THREE.Mesh(new THREE.SphereGeometry(earthR * 1.009, 72, 54), cloudsMat)
    cloudsMesh.rotation.x = Math.PI / 2
    earthSpinGroup.add(cloudsMesh)

    // Atmospheric Rayleigh Fresnel halo
    const atmoMat = new THREE.ShaderMaterial({
      vertexShader: ATMO_VERTEX_SHADER,
      fragmentShader: ATMO_FRAGMENT_SHADER,
      uniforms: { uSunDir: sunDirUniform },
      side: THREE.BackSide,
      transparent: true,
      blending: THREE.AdditiveBlending,
      depthWrite: false,
    })
    const atmoHalo = new THREE.Mesh(new THREE.SphereGeometry(earthR * 1.048, 64, 48), atmoMat)
    eciRoot.add(atmoHalo)

    // Orbit ring
    const trackGeo = new THREE.BufferGeometry()
    const trackLine = new THREE.LineLoop(
      trackGeo,
      new THREE.LineBasicMaterial({ color: WEBGL_PALETTE.orbitTrack, transparent: true, opacity: 0.55 }),
    )
    eciRoot.add(trackLine)

    // Nadir projection line from satellite to sub-satellite point
    const nadirLineGeo = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(0, 0, 0),
      new THREE.Vector3(0, 0, 0),
    ])
    const nadirLine = new THREE.Line(
      nadirLineGeo,
      new THREE.LineBasicMaterial({ color: WEBGL_PALETTE.accent, transparent: true, opacity: 0.45 }),
    )
    eciRoot.add(nadirLine)

    // Satellite marker + ring
    const satGroup = new THREE.Group()
    const satCore = new THREE.Mesh(
      new THREE.BoxGeometry(0.14, 0.14, 0.34),
      new THREE.MeshStandardMaterial({
        color: WEBGL_PALETTE.satCore,
        emissive: WEBGL_PALETTE.accent,
        emissiveIntensity: 0.55,
      }),
    )
    const satRing = new THREE.Mesh(
      new THREE.RingGeometry(0.22, 0.28, 24),
      new THREE.MeshBasicMaterial({ color: WEBGL_PALETTE.accent, side: THREE.DoubleSide }),
    )
    satGroup.add(satCore, satRing)
    eciRoot.add(satGroup)

    // Ground stations (Toulouse, Toronto, Svalbard)
    const stationMeshes: { code: string; lat: number; lon: number; mesh: THREE.Mesh; ring: THREE.Mesh }[] = []
    for (const st of latestRef.current.orbit.stations) {
      const m = new THREE.Mesh(
        new THREE.SphereGeometry(0.065, 16, 16),
        new THREE.MeshBasicMaterial({ color: WEBGL_PALETTE.statusWarn }),
      )
      const ring = new THREE.Mesh(
        new THREE.RingGeometry(0.12, 0.17, 24),
        new THREE.MeshBasicMaterial({ color: WEBGL_PALETTE.statusOk, transparent: true, opacity: 0.0, side: THREE.DoubleSide }),
      )
      eciRoot.add(m, ring)
      stationMeshes.push({ code: st.code, lat: st.lat, lon: st.lon, mesh: m, ring })
    }

    let dragging = false
    let prevX = 0
    let prevY = 0
    const dom = renderer.domElement
    const onDown = (e: PointerEvent) => {
      dragging = true
      prevX = e.clientX
      prevY = e.clientY
    }
    const onMove = (e: PointerEvent) => {
      if (!dragging) return
      camTheta -= (e.clientX - prevX) * 0.007
      camPhi = Math.max(0.15, Math.min(Math.PI - 0.15, camPhi - (e.clientY - prevY) * 0.007))
      prevX = e.clientX
      prevY = e.clientY
      updateCamera()
    }
    const onUp = () => { dragging = false }
    const onWheel = (e: WheelEvent) => {
      e.preventDefault()
      camRadius = Math.max(4.6, Math.min(20, camRadius + e.deltaY * 0.005))
      updateCamera()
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
    let trackCount = 0
    const tmpWorldSun = new THREE.Vector3()
    const tmpSatPos = new THREE.Vector3()
    const tmpSubSat = new THREE.Vector3()

    const animate = () => {
      raf = requestAnimationFrame(animate)
      const { orbit: o, mode: m, simTimeS: t } = latestRef.current

      // Sun direction in ECI & World space
      sunLight.position.set(o.sun_dir_eci[0] * 30, o.sun_dir_eci[1] * 30, o.sun_dir_eci[2] * 30)
      tmpWorldSun.set(o.sun_dir_eci[0], o.sun_dir_eci[1], o.sun_dir_eci[2]).applyQuaternion(eciRoot.quaternion).normalize()
      sunDirUniform.value.copy(tmpWorldSun)

      // Exact Earth rotation & subtle cloud drift
      earthSpinGroup.rotation.z = 7.292115e-5 * t
      cloudsMesh.rotation.y = t * 0.000018

      if (o.track_eci_km.length > 0 && o.track_eci_km.length !== trackCount) {
        const pts = o.track_eci_km.map(([x, y, z]) => new THREE.Vector3(x * SCALE, y * SCALE, z * SCALE))
        trackGeo.setFromPoints(pts)
        trackCount = o.track_eci_km.length
      }

      tmpSatPos.set(o.r_eci_km[0] * SCALE, o.r_eci_km[1] * SCALE, o.r_eci_km[2] * SCALE)
      satGroup.position.copy(tmpSatPos)
      satRing.lookAt(camera.position)
      const satColor =
        m === 'SAFE' ? WEBGL_PALETTE.statusDanger : m === 'DETUMBLING' ? WEBGL_PALETTE.statusWarn : WEBGL_PALETTE.accent
      ;(satRing.material as THREE.MeshBasicMaterial).color.set(satColor)

      tmpSubSat.copy(tmpSatPos).normalize().multiplyScalar(earthR)
      nadirLineGeo.setFromPoints([tmpSatPos, tmpSubSat])

      for (const st of stationMeshes) {
        const pos = latLonToEci(st.lat, st.lon, earthR * 1.004, t)
        st.mesh.position.copy(pos)
        st.ring.position.copy(pos.clone().multiplyScalar(1.012))
        st.ring.lookAt(pos.clone().multiplyScalar(2))
        const active = o.aos_visible && o.active_station === st.code
        ;(st.mesh.material as THREE.MeshBasicMaterial).color.set(active ? WEBGL_PALETTE.statusOk : WEBGL_PALETTE.statusWarn)
        ;(st.ring.material as THREE.MeshBasicMaterial).opacity = active ? 0.88 : 0.22
      }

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
      dayTex.dispose()
      nightTex.dispose()
      specTex.dispose()
      normalTex.dispose()
      cloudsTex.dispose()
      earthMat.dispose()
      cloudsMat.dispose()
      atmoMat.dispose()
      renderer.dispose()
      if (dom.parentNode === container) container.removeChild(dom)
    }
  }, [])

  return (
    <div ref={mountRef} className="relative h-full w-full cursor-grab active:cursor-grabbing">
      <div className="pointer-events-none absolute left-2.5 top-2.5 flex items-center gap-2 rounded-md border border-border-default bg-surface/90 px-2 py-1 text-[11px] font-mono text-text-secondary">
        <span className="h-1.5 w-1.5 rounded-full bg-accent" />
        <span>ORBITAL · 550 KM SSO · BLUE MARBLE 2K</span>
      </div>
    </div>
  )
}

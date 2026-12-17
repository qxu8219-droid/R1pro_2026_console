import * as THREE from 'three'
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js'
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js'

// Static visual reference, based on the R1 Pro 2026 product photos.
// Dimensions are approximate, in mm until the final bake. No collision or FK data.
type Point = [number, number, number]
type Section = [y: number, halfWidth: number, halfDepth: number, roundness?: number, z?: number]
const sides = [-1, 1]
const quarter = Math.PI / 2

function part(parent: THREE.Group, x = 0, y = 0, z = 0) {
  const piece = new THREE.Group()
  piece.position.set(x, y, z)
  parent.add(piece)
  return piece
}

function add(parent: THREE.Group, geometry: THREE.BufferGeometry, material: THREE.Material, x = 0, y = 0, z = 0) {
  const mesh = new THREE.Mesh(geometry, material)
  mesh.position.set(x, y, z)
  parent.add(mesh)
  return mesh
}

function panel(parent: THREE.Group, mat: THREE.Material, at: Point, size: Point, radius = 0) {
  const geometry = radius
    ? new RoundedBoxGeometry(...size, radius < 5 ? 1 : radius < 15 ? 2 : 4, radius)
    : new THREE.BoxGeometry(...size)
  return add(parent, geometry, mat, ...at)
}

function axle(parent: THREE.Group, mat: THREE.Material, at: Point, radius: number, length: number, axis = 'x') {
  const mesh = add(parent, new THREE.CylinderGeometry(radius, radius, length, radius < 7 ? 12 : 36), mat, ...at)
  if (axis === 'x') mesh.rotation.z = quarter
  if (axis === 'z') mesh.rotation.x = quarter
  return mesh
}

function wire(parent: THREE.Group, mat: THREE.Material, radius: number, ...points: Point[]) {
  const path = new THREE.CatmullRomCurve3(points.map(p => new THREE.Vector3(...p)))
  add(parent, new THREE.TubeGeometry(path, 20, radius, 8), mat)
}

// Sweep rounded cross-sections along the upright axis. Each optional arc is
// the angular half-width of an open front panel in radians, one per section.
function shell(parent: THREE.Group, mat: THREE.Material, sections: Section[], taperRear = 0, arcs?: number[]) {
  const points: number[] = []
  const indices: number[] = []
  const n = 48
  function ring([y, w, d, power = 1, offset = 0]: Section, row = 0) {
    const curve = (a: number) => Math.sign(a) * Math.abs(a) ** power
    for (let i = 0; i < n; i++) {
      const angle = arcs ? arcs[row]! * (2 * i / (n - 1) - 1) : Math.PI * 2 * i / n
      const z = curve(Math.cos(angle))
      points.push(w * curve(Math.sin(angle)) * (1 - taperRear * Math.max(0, -z)), y, d * z + offset)
    }
  }
  sections.forEach(ring)
  for (let i = 0; i < sections.length - 1; i++) {
    for (let j = 0; j < (arcs ? n - 1 : n); j++) {
      const k = i * n + j
      const l = i * n + (j + 1) % n
      indices.push(k, l, k + n, k + n, l, l + n)
    }
  }
  if (!arcs) for (const side of sides) {
    const section = sections[side < 0 ? 0 : sections.length - 1]!
    const center = points.length / 3
    points.push(0, section[0], section[4] ?? 0)
    ring(section)
    for (let j = 0; j < n; j++) {
      const a = center + 1 + j
      const b = center + 1 + (j + 1) % n
      indices.push(center, side < 0 ? b : a, side < 0 ? a : b)
    }
  }
  const geo = new THREE.BufferGeometry()
  geo.setAttribute('position', new THREE.Float32BufferAttribute(points, 3))
  geo.setIndex(indices)
  geo.computeVertexNormals()
  return add(parent, geo, mat)
}

function finish(color: number, metalness: number, roughness: number) {
  // The viewport's fog fades the floor grid, not the robot in the foreground.
  return new THREE.MeshStandardMaterial({ color, metalness, roughness, fog: false })
}

function finishes() {
  return {
    alloy: finish(0xbac2cb, .4, .33),
    pearl: finish(0xcbd1d9, .34, .35),
    steel: finish(0x828e9b, .48, .32),
    graphite: finish(0x333a45, .32, .34),
    black: finish(0x20252e, .22, .38),
    rubber: finish(0x121721, .02, .72),
    glass: finish(0x0b1422, .2, .12),
    optic: finish(0x316396, .45, .15),
    reflection: finish(0x9edbee, .15, .17),
    stop: finish(0xcf342d, .1, .43),
  }
}
type Finishes = ReturnType<typeof finishes>

function chassis(body: THREE.Group, m: Finishes) {
  // Three steering modules, two forward and one on the rear centreline.
  for (const x of [-278, 278, 0]) {
    const wheel = part(body, x, 72, x === 0 ? -243 : 224)
    axle(wheel, m.rubber, [0, 0, 0], 72, 48)
    for (const s of sides) {
      axle(wheel, m.black, [s * 24, 0, 0], 55, 5)
      axle(wheel, m.graphite, [s * 31, 0, 0], 38, 11)
      panel(wheel, m.black, [s * 32, 46, 0], [10, 92, 74], 4)
      axle(wheel, m.black, [s * 38, 0, 0], 27, 5)
      axle(wheel, m.graphite, [s * 41, 0, 0], 20, 2)
    }
    panel(wheel, m.black, [0, 93, 0], [79, 23, 89], 6)
  }
  shell(body, m.black, [
    [49, 188, 238, .4], [60, 213, 255, .4], [154, 220, 274, .4], [173, 229, 286, .4],
  ], .4)
  shell(body, m.graphite, [[165, 328, 307, .34], [179, 334, 315, .34]], .51)
  shell(body, m.alloy, [
    [176, 335, 316, .34], [179, 337.5, 318, .34], [183, 337.5, 318, .34],
    [298, 311, 294, .34], [303, 309, 292, .34], [306, 305, 289, .34],
  ], .51)
  shell(body, m.graphite, [[306, 304, 288, .34], [309, 301, 285, .34]], .51)
  shell(body, m.black, [[309, 131, 274, .4, 9], [311, 125, 272, .4, 9]], .52)
  const apron = part(body, 0, 177, 318)
  apron.rotation.x = -.207
  shell(apron, m.black, [
    [0, 103, 8, .28], [5, 107, 8, .28], [126, 162, 8, .28], [130, 165, 8, .28],
  ])
  panel(apron, m.graphite, [0, 66, 8], [179, 50, 5], 2)
  for (let i = -1; i <= 1; i++) panel(apron, m.rubber, [0, 66 + 8 * i, 11], [143, 4, 3], 1)
  for (const s of sides) {
    const pod = part(body, s * 207, 308, 201)
    axle(pod, m.black, [0, 3, 0], 47, 7, 'y')
    shell(pod, m.graphite, [[5, 45, 45], [16, 34, 34], [18, 29, 29]])
    add(pod, new THREE.SphereGeometry(26, 24, 16), m.glass, 0, 12)
    add(pod, new THREE.SphereGeometry(7, 12, 10), m.optic, 4, 25, 21)
    for (const z of [145, 246]) axle(body, m.rubber, [s * 185, 309, z], 3, 2, 'y')
    const side = part(body, s * 322, 245, 78)
    side.rotation.z = s * .225
    panel(side, m.steel, [0, 0, 0], [6, 64, 59], 3)
    panel(side, m.graphite, [s * 4, 0, 0], [3, 48, 37], 1)
    panel(side, m.alloy, [s * 6, 0, 0], [1, 39, 25])
  }
  const rear = part(body, 0, 243, -307)
  rear.rotation.x = .2
  panel(rear, m.graphite, [0, 0, 0], [50, 89, 15], 7)
  axle(rear, m.black, [0, 14, -10], 20, 6, 'z')
  axle(rear, m.stop, [0, 14, -18], 14, 17, 'z')
  axle(rear, m.rubber, [0, -20, -8], 12, 5, 'z')
}

function spine(body: THREE.Group, m: Finishes) {
  const hinges = [353, 717, 1052]
  for (const y of hinges) {
    axle(body, m.black, [0, y, 0], 61, 170)
    axle(body, m.graphite, [0, y, 0], 61.4, 93)
    for (const s of sides) {
      axle(body, m.steel, [s * 81, y, 0], 64, 12)
      axle(body, m.alloy, [s * 89, y, 0], 65, 13)
      axle(body, m.steel, [s * 97, y, 0], 56, 5)
      axle(body, m.alloy, [s * 102, y, 0], 53, 6)
      axle(body, y === 353 ? m.black : m.pearl, [s * 106, y, 0], 46, 4)
      axle(body, m.black, [s * 39, y + 29, 53], 4, 5, 'z')
    }
  }
  for (const [bottom, top, halfWidth] of [[353, 717, 63], [717, 1052, 83]] as const) {
    const height = top - bottom
    const frame = part(body, 0, bottom + height / 2, 0)
    for (const s of sides) {
      const x = s * halfWidth
      panel(frame, m.alloy, [x, 0, 0], [20, height, 126], 8)
      panel(frame, m.steel, [x - s * 9, 0, 0], [3, height - 72, 115], 1)
      for (const end of sides) {
        const y = end * (height / 2 - 83)
        for (const z of [-48, 48]) axle(frame, m.black, [x + s * 10, y, z], 3.7, 2)
      }
    }
    for (const end of sides) {
      const y = end * (height / 2 - 86)
      panel(frame, m.graphite, [0, y, 0], [2 * halfWidth - 8, 38, 120], 4)
      for (const face of sides) {
        panel(frame, m.rubber, [0, y, face * 60], [2 * halfWidth - 44, 17, 5], 2)
        if (top === 1052 && end === -1 && face === 1)
          panel(frame, m.alloy, [0, y, 63], [113, 12, 3], 1)
      }
    }
    // Recessed cable track behind the opening.
    panel(frame, m.black, [0, 0, -54], [57, height - 139, 13], 3)
    for (let i = -3; i <= 3; i++) {
      panel(frame, m.graphite, [i * 8, 0, -46], [4, height - 167, 5], 1)
    }
  }
  axle(body, m.black, [0, 1115, 0], 36, 53, 'y')
  axle(body, m.graphite, [0, 1136, 0], 55, 13, 'y')
  wire(body, m.rubber, 8, [29, 1070, -44], [35, 1096, -95], [29, 1129, -80], [18, 1154, -48])
}

function torso(body: THREE.Group, m: Finishes) {
  // Separate lower casting, shoulder yoke and slightly proud chest cover.
  shell(body, m.alloy, [
    [1139, 51, 61, .74], [1143, 58, 65, .74], [1178, 110, 84, .68],
    [1185, 116, 87, .67], [1193, 119, 89, .65], [1371, 159, 119, .68],
    [1391, 166, 121, .68], [1399, 169, 121, .68], [1402, 169, 121, .68],
  ])
  shell(body, m.black, [
    [1402, 169, 121, .68], [1408, 173, 120, .67], [1418, 174, 118, .67],
    [1504, 174, 102, .68], [1513, 170, 100, .68], [1533, 114, 86, .77],
    [1544, 87, 78, .84], [1547, 79, 73, .87],
  ])
  shell(body, m.pearl, [
    [1399, 169, 121, .68], [1402, 170, 123, .68], [1408, 175, 122, .67],
    [1418, 176, 120, .67], [1435, 176, 117, .67], [1454, 176, 114, .67],
    [1476, 176, 110, .68], [1496, 176, 106, .68], [1504, 176, 104, .68],
    [1510, 174, 103, .68], [1513, 172, 102, .68],
  ], 0, [1.35, 1.31, 1.17, 1.03, .877, .743, .599, .479, .423, .369, .303])
  // Raised, unbranded trim on the sloping front panel.
  for (const s of sides) {
    const mark = panel(body, m.black, [s * 9, 1459, 113], [12, 34, 5], 2)
    mark.rotation.set(-.18, 0, -.27)
    const cap = panel(body, m.black, [s * 10, 1459 + s * 14, 113 - s * 2.5], [17, 6, 5], 2)
    cap.rotation.x = -.18
    for (let i = 0; i < 3; i++) {
      axle(body, m.black, [s * (125 + i * 12), 1220 + i * 54, 0], 3.5, 5)
    }
  }
  for (let i = -4; i <= 4; i++) {
    const y = i * 5
    panel(body, m.black, [0, 1210 + y, -93 - y * .17], [2 * Math.sqrt(560 - y * y), 2, 4], .8)
  }
  axle(body, m.steel, [0, 1165, -77], 7, 4, 'z')
  axle(body, m.black, [0, 1549, 0], 68, 8, 'y')
  axle(body, m.graphite, [0, 1558, 0], 42, 11, 'y')
  axle(body, m.black, [0, 1573, 0], 35, 30, 'y')
}

function camera(body: THREE.Group, m: Finishes) {
  const head = part(body, 0, 1639, 12)
  const lensBar = part(head)
  lensBar.rotation.x = quarter
  shell(lensBar, m.black, [
    [-102, 62, 43, .74], [-98, 79, 51, .74], [-90, 91, 56, .74],
    [-79, 98, 59, .74], [-64, 100, 61, .74], [55, 100, 61, .74],
    [70, 98, 59, .74], [79, 94, 56, .74], [86, 85, 50, .74], [89, 76, 43, .74],
  ])
  shell(lensBar, m.graphite, [[-67, 100.3, 61.3, .74], [-64, 100.3, 61.3, .74]])
  shell(lensBar, m.graphite, [[83, 84, 31, .63], [90, 83, 31, .63], [94, 78, 28, .63]])
  shell(lensBar, m.glass, [[93, 73, 24, .61], [96, 71, 22, .61]])
  for (const s of sides) {
    const x = s * 58
    axle(head, m.graphite, [x, 0, 96], 13, 5, 'z')
    axle(head, m.black, [x, 0, 99], 11.3, 3, 'z')
    axle(head, m.optic, [x, 0, 101], 8.5, 2, 'z')
    axle(head, m.glass, [x, 0, 102], 6.2, 1.5, 'z')
    axle(head, m.reflection, [x - 3, 3.5, 103], 2.1, 1, 'z')
    const trim = part(head, 99 * s, 1, -5)
    trim.rotation.z = -s * quarter
    shell(trim, m.steel, [[-6, 19, 49, .65], [0, 19, 49, .65], [2, 16, 46, .65]])
    shell(trim, m.graphite, [[2, 13, 43, .56], [3, 13, 43, .56]])
  }
}

function gripper(arm: THREE.Group, m: Finishes) {
  const hand = part(arm, 0, -280, 0)
  axle(hand, m.black, [0, -7, 0], 25, 16, 'y')
  axle(hand, m.steel, [0, -16, 0], 26, 5, 'y')
  axle(hand, m.graphite, [0, -28, 0], 27, 19, 'y')
  axle(hand, m.black, [0, -39, 0], 23, 7, 'y')
  panel(hand, m.black, [0, -65, 0], [59, 59, 42], 11)
  panel(hand, m.graphite, [0, -93, 0], [89, 40, 43], 7)
  panel(hand, m.black, [0, -113, 0], [86, 9, 37], 3)
  panel(hand, m.glass, [0, -107, 0], [92, 8, 13], 3)
  for (const s of sides) {
    for (const face of sides) axle(hand, m.steel, [s * 34, -92, 22 * face], 3, 2, 'z')
    panel(hand, m.steel, [s * 31, -120, 0], [24, 10, 32], 3)
    const finger = panel(hand, m.black, [s * 38, -137, 0], [15, 37, 29], 4)
    finger.rotation.z = s * .34
    panel(hand, m.black, [s * 43, -175, 0], [12, 51, 28], 3)
    panel(hand, m.rubber, [s * 35, -179, 0], [5, 43, 30], 2)
    panel(hand, m.graphite, [s * 42, -201, 0], [13, 7, 24], 2)
    axle(hand, m.steel, [s * 43, -156, 14], 2.5, 2, 'z')
  }
}

function arm(body: THREE.Group, m: Finishes, s: number) {
  const shoulder = part(body, s * 230, 1458, 0)
  axle(shoulder, m.graphite, [-s * 61, 0, 0], 58, 23)
  axle(shoulder, m.black, [-s * 54, 0, 0], 57, 6)
  axle(shoulder, m.alloy, [-s * 35, 0, 0], 55, 38)
  shoulder.rotation.x = .17
  // The upper arms fan out slightly, exposing the inside elbow bearings.
  const upper = part(shoulder)
  upper.rotation.z = s * .12
  shell(upper, m.alloy, [
    [-84, 44, 44], [-68, 44, 44], [-46, 51, 49], [-27, 57, 53],
    [-14, 57, 55], [0, 51, 55], [35, 37, 47], [51, 28, 31], [55, 21, 15],
  ])
  const cap = part(upper, s * 32, 20, 0)
  cap.rotation.z = -s * 1.03
  axle(cap, m.steel, [0, 3, 0], 38, 11, 'y')
  axle(cap, m.black, [0, 10, 0], 34, 9, 'y')
  axle(cap, m.graphite, [0, 15, 0], 26, 3, 'y')
  axle(upper, m.graphite, [0, -85, 0], 43.7, 3, 'y')
  shell(upper, m.alloy, [
    [-254, 34, 34], [-234, 36, 37], [-129, 43, 43], [-87, 44, 44],
  ])
  shell(upper, m.graphite, [
    [-254, 35, 35], [-234, 37, 38], [-187, 40.1, 40.7],
    [-176, 40.9, 41.3], [-171, 41.2, 41.6], [-168, 41.4, 41.8],
  ], 0, [1.1, 1.1, 1.05, .9, .71, .46])
  axle(upper, m.black, [0, -268, 0], 35, 72)
  const forearm = part(upper, 0, -268, 0)
  forearm.rotation.x = -.91
  forearm.rotation.z = -s * .108
  for (const dir of sides) {
    panel(forearm, m.alloy, [dir * 39, -19, 0], [8, 48, 65], 4)
    axle(forearm, m.alloy, [dir * 39, 0, 0], 33, 9)
    axle(forearm, m.steel, [dir * 44, 0, 0], 25, 2)
    axle(forearm, m.pearl, [dir * 45, 0, 0], 23, 2)
  }
  shell(forearm, m.alloy, [
    [-121, 38, 38], [-55, 42, 43], [-41, 43, 41], [-35, 43, 36], [-32, 38, 28],
  ])
  axle(forearm, m.black, [0, -122, 0], 37, 3, 'y')
  shell(forearm, m.alloy, [
    [-211, 21, 19, .75, 10], [-202, 23, 26, .75, 7],
    [-168, 32, 36], [-151, 37, 38], [-124, 38, 38],
  ])
  panel(forearm, m.black, [0, -206, -10], [46, 85, 42], 11)
  for (const dir of sides) {
    const x = dir * 29
    panel(forearm, m.black, [x, -209, -3], [12, 77, 47], 6)
    axle(forearm, m.black, [x, -175, -3], 24, 12)
    axle(forearm, m.black, [x, -245, -3], 24, 12)
    panel(forearm, m.steel, [dir * 35, -209, -3], [5, 73, 42], 2)
    for (const y of [-175, -245]) axle(forearm, m.steel, [dir * 35, y, -3], 21, 5)
    axle(forearm, m.pearl, [dir * 38, -245, -3], 15, 3)
  }
  axle(forearm, m.black, [0, -250, 0], 26, 51, 'z')
  axle(forearm, m.steel, [0, -250, 26], 21, 4, 'z')
  axle(forearm, m.alloy, [0, -250, 29], 17, 3, 'z')
  panel(forearm, m.black, [0, -270, 0], [33, 29, 36], 5)
  wire(forearm, m.rubber, 3, [0, -184, -28], [0, -225, -38], [0, -273, -36], [0, -305, -23])
  gripper(forearm, m)
}

/** Metres, Y up, +Z forward. Each instance owns its geometry and materials. */
export function createRobot(): THREE.Group {
  const source = new THREE.Group()
  const materials = finishes()
  chassis(source, materials)
  spine(source, materials)
  torso(source, materials)
  camera(source, materials)
  for (const side of sides) arm(source, materials, side)

  // Bake static geometry once to keep the viewport at one draw per finish.
  source.scale.setScalar(.001)
  source.updateMatrixWorld(true)
  const groups = new Map<THREE.Material, THREE.BufferGeometry[]>()
  source.traverse(node => {
    if (!(node instanceof THREE.Mesh)) return
    const geo = node.geometry as THREE.BufferGeometry
    geo.deleteAttribute('uv')
    geo.applyMatrix4(node.matrixWorld)
    const list = groups.get(node.material) ?? []
    list.push(geo.index ? geo.toNonIndexed() : geo)
    groups.set(node.material, list)
  })
  const result = new THREE.Group()
  result.name = 'R1 Pro 2026'
  for (const [mat, geometries] of groups) {
    const mesh = add(result, mergeGeometries(geometries), mat)
    mesh.castShadow = true
    mesh.receiveShadow = true
  }
  return result
}

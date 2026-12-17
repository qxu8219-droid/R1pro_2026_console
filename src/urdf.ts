import * as THREE from 'three'
import type {ModelData, Status} from './protocol'

export type Pose = {
  left: number[]
  right: number[]
  torso: number[]
  gripLeft: number
  gripRight: number
}
type Driver = (pose: Pose) => void
export type LiveRobot = { group: THREE.Group, update: Driver }

const MiB = 1024 * 1024
const required = ['arm_left', 'arm_right', 'torso', 'gripper_left', 'gripper_right']

// Keep the remaining lifetime of the oldest observation. Repainting the UI
// or completing a model download must never refresh an old measurement.
export function measuredPose(s: Status, received: number) {
  const {feedback:f, ros} = s.data
  if (!ros.online || s.data.dry_run) return null
  let age = 0
  for (const key of required) {
    const value = ros.feedback_age_s[key]
    if (value == null || !Number.isFinite(value) || value < 0 || value >= .35) return null
    age = Math.max(age, value)
  }
  const left = f.arm_left?.pos, right = f.arm_right?.pos, torso = s.torso
  const gripLeft = f.gripper_left?.pos, gripRight = f.gripper_right?.pos
  if (!Array.isArray(torso) || torso.length !== 4 ||
      !Array.isArray(left) || left.length !== 7 || !Array.isArray(right) || right.length !== 7 ||
      ![...left, ...right, ...torso, gripLeft, gripRight].every(Number.isFinite)) return null
  return {pose:{left, right, torso, gripLeft, gripRight}, expires:received + 350 - age * 1000}
}

export function samePose(a:Pose, b:Pose) {
  return a.gripLeft === b.gripLeft && a.gripRight === b.gripRight &&
    a.left.every((v,i) => v === b.left[i]) && a.right.every((v,i) => v === b.right[i]) &&
    a.torso.every((v,i) => v === b.torso[i])
}

export function interpolate(from:Pose, to:Pose, t:number): Pose {
  const mix = (a:number, b:number) => a + (b - a) * THREE.MathUtils.clamp(t, 0, 1)
  const angles = (a:number[], b:number[]) => a.map((v,i) => mix(v,b[i]))
  return {left:angles(from.left,to.left), right:angles(from.right,to.right),
    torso:angles(from.torso,to.torso), gripLeft:mix(from.gripLeft,to.gripLeft),
    gripRight:mix(from.gripRight,to.gripRight)}
}

// Read only binary STL vertices. Validate the triangle count before allocating,
// and rebuild the normals from the winding instead of trusting the file.
async function readSTL(bytes: Uint8Array, signal: AbortSignal) {
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength)
  const count = view.byteLength >= 84 ? view.getUint32(80, true) : 0
  if (!count || 84 + count * 50 !== view.byteLength) throw new Error('STL 文件格式或长度无效')
  const positions = new Float32Array(count * 9)
  const normals = new Float32Array(count * 9)
  const a = new THREE.Vector3(), b = new THREE.Vector3(), c = new THREE.Vector3()
  const normal = new THREE.Vector3()
  const bounds = new THREE.Box3()
  for (let face = 0; face < count; face++) {
    // Large meshes must not monopolize the renderer's IPC/heartbeat loop.
    if (face && face % 32768 === 0) {
      await new Promise(resolve => setTimeout(resolve, 0))
      signal.throwIfAborted()
    }
    const start = 84 + face * 50 + 12
    for (let j = 0; j < 9; j++) {
      const value = view.getFloat32(start + j * 4, true)
      if (!Number.isFinite(value) || Math.abs(value) > 4) throw new Error('STL 顶点坐标无效')
      positions[face * 9 + j] = value
    }
    const off = face * 9
    a.fromArray(positions,off)
    b.fromArray(positions,off+3)
    c.fromArray(positions,off+6)
    bounds.expandByPoint(a).expandByPoint(b).expandByPoint(c)
    THREE.Triangle.getNormal(a,b,c,normal)
    for(let j=0; j<9; j+=3) normal.toArray(normals,off+j)
  }
  const geometry = new THREE.BufferGeometry()
  geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3))
  geometry.setAttribute('normal', new THREE.BufferAttribute(normals, 3))
  geometry.boundingBox = bounds
  geometry.boundingSphere = bounds.getBoundingSphere(new THREE.Sphere())
  return geometry
}

function vector(raw?: string | null) {
  if (raw == null) return new THREE.Vector3()
  const parts = raw.trim().split(/\s+/).map(Number)
  if (parts.length !== 3 || parts.some(v => !Number.isFinite(v) || Math.abs(v) > 10)) {
    throw new Error('URDF 向量无效')
  }
  return new THREE.Vector3().fromArray(parts)
}

function setOrigin(object: THREE.Object3D, element: Element) {
  const origin = element.querySelector(':scope > origin')
  object.position.copy(vector(origin?.getAttribute('xyz')))
  // URDF uses fixed-axis roll, pitch, yaw (Rz · Ry · Rx).
  const rpy = vector(origin?.getAttribute('rpy'))
  object.rotation.set(rpy.x, rpy.y, rpy.z, 'ZYX')
}

function makeMaterials() {
  const finish = (color: number, metalness: number, roughness: number) =>
    new THREE.MeshStandardMaterial({ color, metalness, roughness, fog:false })
  const pearl = finish(0xc1cbd6, 0.22, 0.29)
  const alloy = finish(0x98a8be, 0.4, 0.34)
  const graphite = finish(0x343d4a, 0.32, 0.36)
  const rubber = finish(0x141923, 0.03, 0.73)
  const optics = finish(0x142237, 0.25, 0.18)
  return (link: string) => {
    if (/camera|lidar|realsense|imu/.test(link)) return optics
    if (/wheel|finger/.test(link)) return rubber
    if (/head_link|steer|gripper|arm_link[46]$|torso_link3$/.test(link)) return graphite
    if (/^base_link$|torso_link[12]$|arm_base|arm_link[27]$/.test(link)) return alloy
    return pearl
  }
}

function bindJoint(joint: Element, link: THREE.Group): Driver | undefined {
  const name = joint.getAttribute('name') ?? ''
  const arm = /^(left|right)_arm_joint([1-7])$/.exec(name)
  const torso = /^torso_joint([1-4])$/.exec(name)
  const finger = /^(left|right)_gripper_finger_joint([12])$/.exec(name)
  if (!arm && !torso && !finger) return
  const axis = vector(joint.querySelector(':scope > axis')?.getAttribute('xyz')).normalize()
  if (!axis.lengthSq() || joint.getAttribute('type') !== (finger ? 'prismatic' : 'revolute')) {
    throw new Error('URDF 关节类型或运动轴无效')
  }
  if (finger) {
    // The gripper reports total opening in mm. Each jaw travels half in metres.
    const key = finger[1] === 'left' ? 'gripLeft' : 'gripRight'
    const sign = finger[2] === '1' ? 1 : -1
    return pose => {
      const opening = pose[key]
      if (Number.isFinite(opening)) {
        link.position.copy(axis).multiplyScalar(sign * THREE.MathUtils.clamp(opening, 0, 100) / 2000)
      }
    }
  }
  const key = torso ? 'torso' : arm?.[1] === 'left' ? 'left' : 'right'
  const index = Number(torso?.[1] ?? arm?.[2]) - 1
  return pose => {
    const radians = pose[key][index]
    if (radians !== undefined && Number.isFinite(radians)) link.quaternion.setFromAxisAngle(axis, radians)
  }
}

export async function loadRobot({ urdf, meshes }: ModelData, signal: AbortSignal): Promise<LiveRobot> {
  signal.throwIfAborted()
  if (typeof urdf !== 'string' || urdf.length > 256 * 1024 || /<!DOCTYPE|<!ENTITY|<\?xml-stylesheet/i.test(urdf)) {
    throw new Error('URDF 文件无效或超出大小限制')
  }
  const doc = new DOMParser().parseFromString(urdf, 'application/xml')
  const root = doc.documentElement
  const links = root.querySelectorAll(':scope > link')
  const joints = root.querySelectorAll(':scope > joint')
  if (root.tagName !== 'robot' || doc.querySelector('parsererror') ||
      links.length > 80 || joints.length !== links.length - 1) {
    throw new Error('URDF 机器人结构无效')
  }

  const material = makeMaterials()
  const groups = new Map<string, THREE.Group>()
  const geometry = new Map<string, THREE.BufferGeometry>()
  let lastYield = performance.now()
  let total = 0
  for (const link of Array.from(links)) {
    const name = link.getAttribute('name')
    if (!name || groups.has(name)) throw new Error('URDF 连杆名称缺失或重复')
    const node = new THREE.Group()
    node.name = name
    groups.set(name, node)
    // Only resolve visual meshes against the supplied in-memory map. Never
    // follow package paths, URLs or collision geometry from the XML.
    for (const visual of Array.from(link.querySelectorAll(':scope > visual'))) {
      const mesh = visual.querySelector(':scope > geometry > mesh')
      const path = mesh?.getAttribute('filename') ?? ''
      const file = /^(?:package:\/\/[\w-]+\/meshes\/)?([\w-]{1,96}\.stl)$/i.exec(path)?.[1]
      if (!file || mesh?.hasAttribute('scale')) throw new Error('URDF 网格引用无效')
      const buffer = meshes[file]
      if (!ArrayBuffer.isView(buffer) || buffer.BYTES_PER_ELEMENT !== 1) throw new Error('模型缺少 ' + file)
      total += buffer.byteLength
      if (total > 48 * MiB || buffer.byteLength > 16 * MiB) throw new Error('模型超出大小限制')
      if (performance.now() - lastYield > 6) {
        await new Promise(resolve => setTimeout(resolve, 0))
        signal.throwIfAborted()
        lastYield = performance.now()
      }
      if (!geometry.has(file)) geometry.set(file, await readSTL(buffer, signal))
      const part = new THREE.Mesh(geometry.get(file), material(name))
      part.name = file
      part.castShadow = part.receiveShadow = true
      setOrigin(part, visual)
      node.add(part)
    }
  }

  const drivers = new Map<string, Driver>()
  for (const joint of Array.from(joints)) {
    const parent = groups.get(joint.querySelector(':scope > parent')?.getAttribute('link') ?? '')
    const child = groups.get(joint.querySelector(':scope > child')?.getAttribute('link') ?? '')
    if (!parent || !child || child.parent || child.name === 'base_link') throw new Error('URDF 关节连接无效')
    for (let ancestor: THREE.Object3D | null = parent; ancestor; ancestor = ancestor.parent) {
      if (ancestor === child) throw new Error('URDF 关节形成闭环')
    }
    // Parent → static joint origin → local rotation/slide of the child link.
    const pivot = new THREE.Group()
    pivot.name = joint.getAttribute('name') ?? ''
    setOrigin(pivot, joint)
    parent.add(pivot)
    pivot.add(child)
    const driver = bindJoint(joint, child)
    if (driver) drivers.set(pivot.name, driver)
  }
  const base = groups.get('base_link')
  if (!base || drivers.size !== 7 * 2 + 4 + 2 * 2 || !total) throw new Error('模型与 R1 Pro 2026 不匹配')

  const group = new THREE.Group()
  // ROS (+X forward, +Y left, +Z up) → viewer (+Z forward, +X left, +Y up).
  base.quaternion.set(-0.5, -0.5, -0.5, 0.5)
  base.position.y = -new THREE.Box3().setFromObject(base, true).min.y
  group.add(base)
  return { group, update: pose => drivers.forEach(apply => apply(pose)) }
}

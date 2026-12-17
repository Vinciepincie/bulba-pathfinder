// Default-parity golden (route-hosting plan, F0/F6): PF_GOLDEN=record writes, PF_GOLDEN=check compares, unset does nothing.
// Per test in the fixture files below: every key, look and other bot write, the body per tick, every event, listener
// registrations, interrupt grants (not those of the deadline timer) and solver slices, in order. One JSON per file in test/golden/, keyed by full title.
// A check leaves out the slices that ran out of time on both sides (see canon).
// Every fixture bot must also stay off route hosting, its route branch never entered (checked, not recorded).
// test/defaultParity.test.ts runs the check in every `npm test`.
// Recorded on the five files alone, with this file first:
//   PF_GOLDEN=check npx mocha --no-config --require tsx/esm --extension ts --timeout 30000 --exit \
//     test/golden/parity.test.ts test/executor.test.ts test/pause.test.ts test/interrupt.test.ts \
//     test/physicalStop.test.ts test/fallRecovery.test.ts
// `PF_GOLDEN=check npm test` checks the same files inside the whole suite.
import { EventEmitter } from 'node:events'
import { existsSync, mkdirSync, readFileSync, writeFileSync } from 'node:fs'
import { tmpdir } from 'node:os'
import { basename, dirname, join } from 'node:path'
import { fileURLToPath } from 'node:url'
import { Solver } from '../../src/solver.js'
import { InterruptController } from '../../src/interrupt.js'

export const FIXTURES = ['executor', 'pause', 'interrupt', 'physicalStop', 'fallRecovery'].map(n => `${n}.test.ts`)

const MODE = process.env.PF_GOLDEN
const here = dirname(fileURLToPath(import.meta.url))

type Entry = unknown[]
interface Running { file: string, key: string, trace: Entry[] }
interface Tag { id: number, test: string, ticks: number }

/** Bot methods whose calls are recorded (keys, looks, hands, packets). */
const WRITES = [
  'setControlState', 'clearControlStates', 'look', 'lookAt', 'setQuickBarSlot', 'clickWindow', 'activateItem',
  'deactivateItem', 'swingArm', 'equip', 'unequip', 'activateBlock', 'dig', 'stopDigging', 'placeBlock', 'consume'
]
/** Payload keys that carry wall-clock time. */
const TIMED = /^(time|.*Ms|.*At|elapsed|duration|deadline|since)$/
/** Event arguments that are wall-clock time, by position. */
const TIMED_ARGS: Record<string, number[]> = { 'pathfinder:resumed': [1] }
/** Payload keys added after the fixtures were recorded (no-path flags), left out so the fixtures stay as they are. */
const ADDITIVE = new Set(['boundaryLimited', 'unloadedLimited', 'radiusLimited'])

let current: Running | null = null
let dropped = 0
const tags = new WeakMap<object, Tag>()
/** The tracked bot whose emit is on the stack, so prototype records land on its test. */
const ctx: Tag[] = []
const byFile = new Map<string, Map<string, Entry[]>>()

function sanitize (v: unknown, depth = 0): unknown {
  if (v === null || v === undefined) return null
  if (typeof v === 'number') return Number.isFinite(v) ? v : String(v)
  if (typeof v === 'string' || typeof v === 'boolean') return v
  if (typeof v === 'function') return '<fn>'
  if (typeof v !== 'object') return String(v)
  if (v instanceof Error) return { error: v.name, message: v.message, reason: (v as { reason?: unknown }).reason ?? null }
  if (v instanceof Set) return { set: v.size }
  if (v instanceof Map) return { map: v.size }
  const o = v as Record<string, unknown>
  if (typeof o.x === 'number' && typeof o.y === 'number' && typeof o.z === 'number' && typeof o.name !== 'string') {
    return [o.x, o.y, o.z]
  }
  if (typeof o.name === 'string' && o.position !== undefined && (o.stateId !== undefined || o.type !== undefined)) {
    return { block: o.name, at: sanitize(o.position, depth + 1) }
  }
  if (depth >= 3) return '<deep>'
  if (Array.isArray(v)) return v.map(x => sanitize(x, depth + 1))
  const out: Record<string, unknown> = {}
  for (const k of Object.keys(o)) {
    if (TIMED.test(k) || ADDITIVE.has(k) || typeof o[k] === 'function') continue
    out[k] = sanitize(o[k], depth + 1)
  }
  return out
}

function body (bot: Record<string, any>): unknown[] | null {
  const e = bot.entity
  if (e === undefined || e === null || e.position === undefined) return null
  const p = e.position; const v = e.velocity ?? { x: null, y: null, z: null }
  return [p.x, p.y, p.z, v.x, v.y, v.z, e.onGround === true ? 1 : 0, e.yaw ?? null, e.pitch ?? null]
}

function label (fn: unknown): string {
  const f = ((fn as { listener?: unknown }).listener ?? fn) as { name?: string, toString: () => string }
  if (typeof f !== 'function') return String(f)
  if (f.name !== undefined && f.name !== '') return f.name
  return 'anon:' + f.toString().replace(/\s+/g, ' ').slice(0, 60)
}

function record (tag: Tag | null, entry: Entry): void {
  if (current === null) { dropped++; return }
  const t = tag ?? ctx[ctx.length - 1] ?? null
  if (t !== null && t.test !== current.key) { dropped++; return }
  current.trace.push(entry)
}

/** Wrap a writer so reassigning it later is recorded too; nested calls through it record once. */
function wrapWrite (target: Record<string, any>, name: string, tag: Tag, prefix: string): void {
  let inner = target[name]
  if (typeof inner !== 'function') return
  let depth = 0
  const wrapped = function (this: unknown, ...args: unknown[]): unknown {
    if (depth === 0) record(tag, [prefix + name, tag.id, ...args.map(a => sanitize(a))])
    depth++
    try { return inner.apply(this, args) } finally { depth-- }
  }
  Object.defineProperty(target, name, {
    configurable: true,
    enumerable: true,
    get: () => wrapped,
    set: (fn: unknown) => { inner = fn }
  })
}

function track (bot: object): Tag | null {
  const known = tags.get(bot)
  if (known !== undefined) return known
  if (current === null) return null
  const tag: Tag = { id: countBots(), test: current.key, ticks: 0 }
  tags.set(bot, tag)
  const b = bot as Record<string, any>
  for (const name of WRITES) wrapWrite(b, name, tag, '')
  if (b._client !== undefined && b._client !== null) wrapWrite(b._client, 'write', tag, 'client.')
  record(tag, ['bot', tag.id, body(b)])
  return tag
}

let botsInTest = 0
function countBots (): number { return botsInTest++ }

/** An emitter is a bot once pf or a test listens on it for a tick or a pf event. */
function botEvent (name: unknown): boolean {
  return typeof name === 'string' && (name === 'physicsTick' || name.startsWith('pathfinder:') ||
    ['path_update', 'goal_reached', 'goal_updated', 'path_reset', 'path_stop'].includes(name))
}

function patchEmitters (): void {
  const proto = EventEmitter.prototype as unknown as Record<string, any>
  for (const m of ['on', 'addListener', 'prependListener', 'removeListener', 'off', 'removeAllListeners']) {
    const orig = proto[m]
    proto[m] = function (this: object, name: unknown, fn: unknown) {
      let tag = tags.get(this) ?? null
      const adds = m === 'on' || m === 'addListener' || m === 'prependListener'
      if (tag === null && current !== null && adds && (botEvent(name) || (this as Record<string, unknown>).entity !== undefined)) {
        tag = track(this)
      }
      if (tag !== null) record(tag, [m, tag.id, String(name), fn === undefined ? null : label(fn)])
      return orig.apply(this, arguments)
    }
  }
  const emit = proto.emit
  proto.emit = function (this: Record<string, any>, name: unknown, ...args: unknown[]) {
    let tag = tags.get(this) ?? null
    if (tag === null && current !== null && name === 'physicsTick' && this.entity !== undefined) tag = track(this)
    if (tag === null) return emit.apply(this, arguments)
    ctx.push(tag)
    try {
      if (name === 'physicsTick') {
        if (tag.ticks++ === 0) {
          record(tag, ['listeners', tag.id, 'physicsTick', this.listeners('physicsTick').map(label)])
        }
        const before = body(this)
        record(tag, ['tick', tag.id, before])
        const r = emit.apply(this, arguments)
        const after = body(this)
        if (JSON.stringify(after) !== JSON.stringify(before)) record(tag, ['end', tag.id, after])
        offDefault(tag, this.pathfinder)
        return r
      }
      const timed = TIMED_ARGS[String(name)] ?? []
      record(tag, ['emit', tag.id, String(name), ...args.map((a, i) => timed.includes(i) ? '<ms>' : sanitize(a))])
      return emit.apply(this, arguments)
    } finally {
      ctx.pop()
    }
  }
}

const ROUTE_STATS = Symbol.for('bulba-pathfinder.routeStats')
/** Fixture bots off the default path: route hosting on, or the route branch entered. Kept out of the traces. */
const offPath = new Set<string>()
function offDefault (tag: Tag, pf: Record<string | symbol, any> | null | undefined): void {
  if (current === null || tag.test !== current.key || pf === null || pf === undefined) return
  if (pf.routeHosting === true) offPath.add(`${current.key}: routeHosting is on`)
  const s = pf[ROUTE_STATS] as { entered: number, ticks: number } | undefined
  if (s !== undefined && (s.entered !== 0 || s.ticks !== 0)) offPath.add(`${current.key}: the route branch ran (${JSON.stringify(s)})`)
}

function patchClasses (): void {
  const sp = Solver.prototype as unknown as Record<string, any>
  const compute = sp.compute
  sp.compute = function (this: unknown, ...args: unknown[]) {
    const r = compute.apply(this, args) as { status: string, path: unknown[], cost: number }
    record(null, ['solve', r.status, r.path.length, r.cost])
    return r
  }
  const ip = InterruptController.prototype as unknown as Record<string, any>
  for (const m of ['gate', 'acquire', 'close']) {
    const orig = ip[m]
    ip[m] = function (this: { bot: object }, ...args: unknown[]) {
      const tag = tags.get(this.bot) ?? null
      if (m === 'gate') {
        const r = orig.apply(this, args)
        if (r === true && deadlineGates === 0) record(tag, ['gate', tag?.id ?? -1, true])
        return r
      }
      record(tag, [m, tag?.id ?? -1, ...args.map(a => sanitize(a))])
      if (m !== 'acquire') return orig.apply(this, args)
      // acquire schedules its deadline timer synchronously; mark that timer's gate() calls.
      const st = globalThis.setTimeout
      globalThis.setTimeout = ((fn: (...a: unknown[]) => void, ms?: number, ...rest: unknown[]) => st((...a: unknown[]) => {
        deadlineGates++
        try { fn(...a) } finally { deadlineGates-- }
      }, ms, ...rest)) as typeof setTimeout
      try { return orig.apply(this, args) } finally { globalThis.setTimeout = st }
    }
  }
}

/**
 * gate() calls from an interrupt's deadline timer. Their grant is not recorded: the timer fires by wall clock, so
 * where it lands among a test's ticks varies (with Windows' 15.6 ms timer, a 15 ms wait can outlast a 17 ms deadline).
 * What such a grant causes (paused, resumed, keys) is still recorded.
 */
let deadlineGates = 0

/**
 * Drops a tick group (a tick and what follows it up to the next tick) equal to the one before it. Some fixtures
 * wait on wall-clock timers, so how many still, identical ticks they pump varies from run to run.
 */
function collapse (trace: Entry[]): Entry[] {
  const out: Entry[] = []
  let prev = ''
  let group: Entry[] = []
  const flush = (): void => {
    const s = JSON.stringify(group)
    if (group.length === 0 || group[0][0] !== 'tick' || s !== prev) out.push(...group)
    if (group.length > 0 && group[0][0] === 'tick') prev = s
    group = []
  }
  for (const e of trace) {
    if (e[0] === 'tick') flush()
    group.push(e)
  }
  flush()
  return out
}

/**
 * What is compared: a trace without its solver slices that ran out of time ('partial'), collapsed again. A slice is
 * bounded by tickTimeout in real milliseconds, so on a loaded machine a search takes more of them.
 */
function canon (trace: Entry[]): Entry[] {
  return collapse(trace.filter(e => !(e[0] === 'solve' && e[1] === 'partial')))
}

function goldenPath (file: string): string {
  return join(here, basename(file).replace(/\.test\.ts$/, '.json'))
}

/** One entry per line, so a diff points at the first different write. */
function serialize (tests: Map<string, Entry[]>): string {
  const parts: string[] = []
  for (const [key, trace] of tests) {
    parts.push(`  ${JSON.stringify(key)}: [\n${trace.map(e => '    ' + JSON.stringify(e)).join(',\n')}\n  ]`)
  }
  return `{\n${parts.join(',\n')}\n}\n`
}

function compare (): string[] {
  const out: string[] = []
  const actualDir = process.env.PF_GOLDEN_ACTUAL ?? join(tmpdir(), 'pf-golden-actual')
  for (const [file, tests] of byFile) {
    const path = goldenPath(file)
    if (!existsSync(path)) { out.push(`${basename(file)}: no golden at ${path}`); continue }
    const want = JSON.parse(readFileSync(path, 'utf8')) as Record<string, Entry[]>
    let bad = false
    for (const [key, full] of tests) {
      if (want[key] === undefined) { out.push(`${key}: not in the golden`); bad = true; continue }
      const exp = canon(want[key])
      const trace = canon(full)
      const n = Math.max(exp.length, trace.length)
      for (let i = 0; i < n; i++) {
        const a = JSON.stringify(exp[i]); const b = JSON.stringify(trace[i])
        if (a !== b) {
          out.push(`${key}: entry ${i} of ${exp.length}/${trace.length}\n      golden ${a}\n      actual ${b}`)
          bad = true
          break
        }
      }
    }
    for (const key of Object.keys(want)) {
      if (!tests.has(key)) out.push(`${key}: in the golden but did not run`)
    }
    if (bad) {
      mkdirSync(actualDir, { recursive: true })
      writeFileSync(join(actualDir, basename(goldenPath(file))), serialize(tests))
    }
  }
  return out
}

/** Root-level hooks, so they wrap every test of the run; a no-op unless PF_GOLDEN is set. */
function install (): void {
  if (MODE !== 'record' && MODE !== 'check') throw new Error(`PF_GOLDEN must be record or check, not ${MODE}`)
  patchEmitters()
  patchClasses()
  beforeEach(function () {
    const t = this.currentTest
    current = null
    botsInTest = 0
    if (t?.file === undefined || !FIXTURES.includes(basename(t.file))) return
    current = { file: t.file, key: t.fullTitle(), trace: [] }
  })
  afterEach(function () {
    const t = this.currentTest
    if (current === null || t === undefined) return
    let tests = byFile.get(current.file)
    if (tests === undefined) { tests = new Map(); byFile.set(current.file, tests) }
    let key = current.key
    for (let i = 2; tests.has(key); i++) key = `${current.key} #${i}`
    current.trace.push(['result', t.state ?? 'unknown'])
    tests.set(key, collapse(current.trace))
    current = null
  })
  after(function () {
    if (offPath.size > 0) throw new Error('a fixture left the default path:\n  ' + [...offPath].join('\n  '))
    if (MODE === 'record') {
      for (const [file, tests] of byFile) writeFileSync(goldenPath(file), serialize(tests))
      console.log(`[golden] recorded ${[...byFile.keys()].map(f => basename(f)).join(', ')} (${dropped} records outside their test)`)
      return
    }
    const diffs = compare()
    console.log(`[golden] checked ${[...byFile.values()].reduce((n, t) => n + t.size, 0)} tests, ${diffs.length} differences`)
    if (diffs.length > 0) throw new Error('default-parity golden differs:\n  ' + diffs.join('\n  '))
  })
}

if (MODE !== undefined && MODE !== '') install()

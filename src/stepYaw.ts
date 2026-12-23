// Vanilla turns, then moves, then sends both: a movement packet carries the yaw its step was made with. Mineflayer
// moves, then emits physicsTick, then sends, so a turn made in physicsTick went out one step early, and an unforced
// one was smoothed over several ticks on top. Here the packet of a tick keeps the yaw of that tick's step; the turn is
// in the body at once and on the wire with the first step it steers.

interface TurnBot {
  entity?: { yaw: number, pitch: number }
  look: (yaw: number, pitch: number, force?: boolean) => unknown
  physics?: { yawSpeed?: number, pitchSpeed?: number }
}

export class StepYaw {
  private stepYaw = 0
  private stepPitch = 0
  /** The yaw of the last turn made here, until the wire has it. */
  private turned: number | null = null
  private speeds: { yaw: number, pitch: number } | null = null

  /**
   * The look as it was at load. end() turns nobody, so it stays out of wrappers put on later: a limiter there would
   * count it as a second look a tick, and drop the real turn that waits in it.
   */
  private readonly ownLook: TurnBot['look'] | undefined

  constructor (private readonly host: object) {
    this.ownLook = (host as Partial<TurnBot>).look
  }

  /** First in physicsTick, before anything turns: what the step just made was made with. */
  begin (): void {
    this.restore()
    const e = (this.host as TurnBot).entity
    if (e === undefined) return
    this.stepYaw = e.yaw
    this.stepPitch = e.pitch
  }

  /** A turn that steers the walk, in a tick or between two. */
  turn (...look: [yaw: number, pitch: number, force?: boolean]): void {
    const bot = this.host as TurnBot
    void bot.look(...look)
    this.turned = bot.entity?.yaw ?? null
  }

  /** Last in physicsTick: the packet about to leave carries the step's yaw. */
  end (): void {
    if (this.turned === null) return
    const bot = this.host as TurnBot
    const e = bot.entity
    const physics = bot.physics
    // Someone else has turned since, to dig or to click: that look goes out as it was made.
    if (e === undefined || e.yaw !== this.turned || typeof physics?.yawSpeed !== 'number' || typeof physics.pitchSpeed !== 'number') {
      this.turned = null
      return
    }
    const { yaw, pitch } = e
    // Mineflayer skips a look at the yaw it already has, so its last sent yaw is set from the other side.
    e.yaw = this.stepYaw + Math.PI
    void (this.ownLook ?? bot.look).call(bot, this.stepYaw, this.stepPitch, true)
    e.yaw = yaw
    e.pitch = pitch
    // No smoothing towards the new yaw in this one packet.
    this.speeds = { yaw: physics.yawSpeed, pitch: physics.pitchSpeed }
    physics.yawSpeed = 0
    physics.pitchSpeed = 0
    queueMicrotask(() => { this.restore() })
    if (yaw === this.stepYaw && pitch === this.stepPitch) this.turned = null
  }

  /** Give mineflayer its turning speed back. */
  restore (): void {
    const physics = (this.host as TurnBot).physics
    if (this.speeds !== null && physics !== undefined) {
      physics.yawSpeed = this.speeds.yaw
      physics.pitchSpeed = this.speeds.pitch
    }
    this.speeds = null
  }
}

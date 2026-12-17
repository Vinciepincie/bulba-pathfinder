// Door, gate and trapdoor recognition by block name, so new wood and copper families need no list update.
import { interactableBlocks } from './interactableBlocks.js'

export type HandOpenableKind = 'door' | 'gate' | 'trapdoor'

function bare (name: string): string {
  const n = name.toLowerCase()
  const colon = n.indexOf(':')
  return colon >= 0 ? n.slice(colon + 1) : n
}

/** What a hand click opens: a two-block door, a fence gate or a trapdoor. Iron ones need redstone: null. */
export function handOpenableKind (name: string): HandOpenableKind | null {
  const n = bare(name)
  if (n === 'iron_door' || n === 'iron_trapdoor') return null
  if (n === 'fence_gate' || n.endsWith('_fence_gate')) return 'gate'
  // Before 'door': the 1.8 'trap_door' ends in '_door'.
  if (n === 'trapdoor' || n === 'trap_door' || n.endsWith('_trapdoor')) return 'trapdoor'
  if (n.endsWith('_door')) return 'door'
  return null
}

const STATIC = new Set(interactableBlocks)
// Blocks a click opens or uses instead of placing against: fall/guard.ts's pattern plus the 1.8-1.12 noteblock and bed.
const INTERACTABLE = /(chest|barrel|furnace|smoker|crafting_table|anvil|door|trapdoor|fence_gate|button|lever|_bed$|^bed$|noteblock|shulker_box|hopper|dispenser|dropper|note_block|jukebox|enchanting_table|beacon|brewing_stand|cake|comparator|repeater|daylight_detector|lectern|loom|grindstone|stonecutter|cartography_table|smithing_table|bell|campfire|composter|cauldron|respawn_anchor|crafter|decorated_pot|chiseled_bookshelf|flower_pot|_sign$|command_block|structure_block|jigsaw|ender_chest|redstone_ore|dragon_egg|vault|trial_spawner)/

/** Whether right-clicking this block does something other than place against it. */
export function isInteractable (name: string): boolean {
  return STATIC.has(name) || INTERACTABLE.test(bare(name))
}

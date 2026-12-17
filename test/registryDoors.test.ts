// Door and gate sets come from the registry: new wood and copper families on 1.21.x, the same old names on 1.8.9.
import { expect } from 'chai'
import minecraftData from 'minecraft-data'
import { Movements } from '../src/movements.js'
import { handOpenableKind, isInteractable } from '../src/doorTypes.js'

function profile (version: string): { m: Movements, names: (s: Set<number>) => string[] } {
  const registry = minecraftData(version)
  const m = new Movements({ registry, version, physics: {} } as never)
  const names = (s: Set<number>): string[] => [...s].map(id => registry.blocks[id].name).sort()
  return { m, names }
}

describe('registry doors and gates', () => {
  describe('handOpenableKind', () => {
    it('classifies by exact suffix', () => {
      expect(handOpenableKind('oak_door')).to.equal('door')
      expect(handOpenableKind('waxed_oxidized_copper_door')).to.equal('door')
      expect(handOpenableKind('wooden_door')).to.equal('door')
      expect(handOpenableKind('cherry_fence_gate')).to.equal('gate')
      expect(handOpenableKind('fence_gate')).to.equal('gate')
      expect(handOpenableKind('bamboo_trapdoor')).to.equal('trapdoor')
      expect(handOpenableKind('trapdoor')).to.equal('trapdoor')
      expect(handOpenableKind('trap_door')).to.equal('trapdoor')
      expect(handOpenableKind('minecraft:Cherry_Door')).to.equal('door')
    })

    it('leaves iron and look-alikes out', () => {
      for (const n of ['iron_door', 'iron_trapdoor', 'minecraft:iron_door', 'end_gateway', 'door', 'oak_fence', 'stone']) {
        expect(handOpenableKind(n), n).to.equal(null)
      }
    })
  })

  describe('isInteractable', () => {
    it('covers the static list and newer clickable blocks', () => {
      for (const n of ['chest', 'hopper', 'cherry_trapdoor', 'copper_door', 'pale_oak_fence_gate', 'lectern', 'crafter', 'oak_sign']) {
        expect(isInteractable(n), n).to.equal(true)
      }
      for (const n of ['stone', 'oak_planks', 'oak_fence', 'glass']) {
        expect(isInteractable(n), n).to.equal(false)
      }
    })

    it('covers the 1.8 to 1.12 note block and bed names', () => {
      for (const version of ['1.8.9', '1.12.2']) {
        const registry = minecraftData(version)
        for (const n of ['noteblock', 'bed', 'wooden_door', 'trapdoor', 'fence_gate', 'chest', 'lit_furnace', 'unpowered_repeater']) {
          expect(registry.blocksByName[n], `${version} ${n}`).to.not.equal(undefined)
          expect(isInteractable(n), `${version} ${n}`).to.equal(true)
        }
      }
      for (const n of ['bedrock', 'red_bed_frame']) expect(isInteractable(n), n).to.equal(false)
    })
  })

  for (const version of ['1.21.4', '1.21.11']) {
    it(`${version}: every non-iron door and every fence gate`, () => {
      const { m, names } = profile(version)
      const doors = names(m.doors)
      for (const n of ['oak_door', 'cherry_door', 'bamboo_door', 'mangrove_door', 'crimson_door', 'warped_door', 'pale_oak_door', 'copper_door', 'waxed_oxidized_copper_door']) {
        expect(doors, n).to.include(n)
      }
      expect(doors).to.not.include('iron_door')
      expect(doors.every(n => n.endsWith('_door') && !n.endsWith('trapdoor'))).to.equal(true)
      const registry = minecraftData(version)
      const allGates = registry.blocksArray.map(b => b.name).filter(n => n.endsWith('_fence_gate')).sort()
      expect(names(m.openable)).to.deep.equal(allGates)
      // Trapdoors are clickable but never route steps.
      const trapdoorIds = registry.blocksArray.filter(b => b.name.endsWith('trapdoor')).map(b => b.id)
      for (const id of trapdoorIds) {
        expect(m.doors.has(id) || m.openable.has(id)).to.equal(false)
      }
      expect(m.interactableBlocks.has('cherry_trapdoor')).to.equal(true)
      expect(m.interactableBlocks.has('copper_door')).to.equal(true)
      expect(m.interactableBlocks.has('iron_door')).to.equal(true) // the static list keeps it
    })
  }

  it('1.8.9: the old names, plus the oak door under its legacy name', () => {
    const { m, names } = profile('1.8.9')
    expect(names(m.openable)).to.deep.equal(['acacia_fence_gate', 'birch_fence_gate', 'dark_oak_fence_gate', 'fence_gate', 'jungle_fence_gate', 'spruce_fence_gate'])
    expect(names(m.doors)).to.deep.equal(['acacia_door', 'birch_door', 'dark_oak_door', 'jungle_door', 'spruce_door', 'wooden_door'])
  })
})

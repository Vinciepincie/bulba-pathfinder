// Cost-volume grid encoding shared by the rasterizer, both cores and the executor.
// One u16 per snapshot cell: 0 free, VOL_FORBIDDEN forbidden, else v / VOL_SCALE cost.

/** A cell no node or move may enter. */
export const VOL_FORBIDDEN = 0xFFFF
/** Fixed-point scale: cell value v costs v / VOL_SCALE (exact in f64). */
export const VOL_SCALE = 256
/** Largest cost value; sums saturate here (255.99). */
export const VOL_MAX = 0xFFFE

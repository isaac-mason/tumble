import * as Low from '../generated/tumble.js';
import { defaultsOf, over } from '../settings.js';
import type { Density, Material, Shape } from './shapes.js';

/** a cylinder along y, made as a convex hull: a prism of `sides` sides */
export type CylinderShapeSettings = {
    halfHeight: number;
    radius: number;
    /** 3 to 32, 16 by default */
    sides?: number;
} & Density &
    Material;

const cylinderDefaults = defaultsOf(Low.Cylinder.defaultSettings, Low.CylinderSettings.create);

/** a convex hull shape, read with convexHull */
export function create(settings: CylinderShapeSettings): Shape {
    Low.errorClear();
    return Low.Cylinder.create(over(cylinderDefaults(), settings));
}

# TinyLuaPhysics2D API Reference

Version: **0.6.1**  
**English** | [简体中文](API_ZhCn.md) · [README](../README.md)

This reference documents every public module, field and function of TinyLuaPhysics2D, including the optional object-oriented layer. The library is loaded as one table:

```lua
local TLP2D = dofile("dist/TinyLuaPhysics2D.lua")
-- or add dist/?.lua to package.path and use: local TLP2D = require("TinyLuaPhysics2D")
-- minified build: local TLP2D = dofile("dist/TinyLuaPhysics2DMinified.lua")
```

Both forms return the `TLP2D` module table. All functionality is available through the functional API (`TLP2D.World`, `TLP2D.Material`, ...); `TLP2D.WorldObject` / `TLP2D.BodyObject` are optional wrappers over it. The standard and minified builds run on Lua 5.1–5.5, LuaJIT 2.0/2.1, the WOS mod sandbox and Luau.

## 1. Conventions and types

### Coordinates, units and shapes

- World coordinates are 2D values `(x, y)`. Units are arbitrary as long as one convention is used consistently (for example meters or tiles).
- Rotations and angular velocities are in radians and radians per second. Positive rotation uses the standard mathematical convention: a local +X direction rotates toward +Y (counter-clockwise when +Y is up).
- Gravity is an acceleration in units/s². The engine does not assume a direction; `World.setGravity(0, -9.8)` is a common choice.
- Circle shapes store a positive `radius`. Rectangles store full `width` and `height` centered on the body origin (not half-extents). Polygons store convex vertices in body-local space; input winding is normalized to counter-clockwise.
- Vertices and points are two-element arrays `{x, y}`; read them with `v[1]` and `v[2]`. Collision helpers that take polygon vertices expect **world-space** vertices (as returned by `World.getBodyVertices`), while `World.setBodyShapePolygon` accepts **body-local** vertices.
- Body-local origin `(0, 0)` is the reference point for position, rotation and rotational inertia. Polygon inertia is computed about the body origin `(0, 0)`.
- Dynamic mass is `density × area`; static and kinematic bodies are treated as infinite mass (mass/inverse mass and inertia/inverse inertia are returned as 0).

### Public types

| Type | Definition / meaning |
|---|---|
| `TLP2D.WorldID` | Positive integer identifying a live world; 0 marks an invalid/deleted OO wrapper. |
| `TLP2D.BodyID` | Positive, monotonic ID of a body within one world; 0 marks an invalid/deleted OO wrapper. |
| `TLP2D.MaterialID` | Positive ID returned by `Material.register`. |
| `TLP2D.MaterialName` | Unique, case-sensitive registered material name. |
| `TLP2D.MaterialData` | Material record: `id, name, density, restitution, staticFriction, dynamicFriction, frictionCombine, linearDrag, angularDrag`. |
| `TLP2D.MaterialRef` | Anything accepted as a material: `MaterialID | MaterialName | MaterialData`. |
| `TLP2D.Vertex` | Point/vertex array `{x, y}`. |
| `TLP2D.AABB` | Four-number array `{minX, minY, maxX, maxY}`. |
| `TLP2D.ShapeData` | Circle radius (number), rectangle `{width, height}`, polygon `TLP2D.Vertex[]`, or 0 for no shape. |
| `TLP2D.BodyType` | Body type enum: `Static = 1`, `Kinematic = 2`, `Dynamic = 3`. |
| `TLP2D.BodyShape` | Shape type enum: `None = 0`, `Circle = 1`, `Rectangle = 2`, `Polygon = 3`. |
| `TLP2D.FrictionCombineMode` | Friction combine rule enum: `Average = 1`, `Minimum = 2`, `Maximum = 3`, `Multiply = 4`. |
| `TLP2D.ContactPoint` | Debug contact point: `x, y, depth, featureID, normalImpulse, tangentImpulse`. |
| `TLP2D.ContactSnapshot` | Debug contact: `bodyID1, bodyID2, normalX, normalY, depth, pointCount, solve, points`. |
| `TLP2D.PointContact` | `{count, list}` where each list slot is `{x, y}`; `count` is 0 or 1. |
| `TLP2D.PolygonContact` | `{count, list}` where each point is `{x, y, featureID, depth}`. |
| `TLP2D.DynAABBTreeElement` | Tree element record: `elementID, customData, placed, minX, minY, maxX, maxY`. |
| `TLP2D.SpatialHashMapElement` | Hash element record: `elementID, customData, minX, minY, maxX, maxY`. |
| `TLP2D.SerializerModule` | Serializer module table with field `type`. |

### Validation and ownership

- Numeric setters validate that arguments are finite numbers (and apply documented domain checks such as `> 0` or `[0, 1]`). Invalid input raises an error and leaves the previous state unchanged.
- Functions that operate on a world/body/material raise if the ID or reference does not exist. `World.exists`, `World.hasBody` and `Material.contains` are provided for non-throwing checks.
- Getters return numbers or detached copies of tables/vertex lists; mutating returned data does not mutate engine state.
- Body IDs increase monotonically within a world during normal creation and `World.clearBodies`; destroyed IDs are never reused. `World.deserialize` restores the snapshot's `latestBodyID` (and body IDs) as part of replacing the world's bodies.
- Destroyed/cleared bodies invalidate their OO wrappers; other `BodyObject` methods then raise through the underlying World API.

## 2. TLP2D top-level fields

| Field | Type | Description |
|---|---|---|
| `TLP2D.version` | string | Library semantic version, currently `"0.6.1"`. |
| `TLP2D.Object` | boolean | True when the object-oriented API (`WorldObject` / `BodyObject`) is available in this runtime. |
| `TLP2D.Vector` | table | Scalar vector math helpers (section 3). |
| `TLP2D.Utils` | table | Array/copy/serialization utilities (section 4). |
| `TLP2D.DynAABBTree` | table | Dynamic AABB tree broadphase container (section 5). |
| `TLP2D.SpatialHashMap` | table | Uniform-grid spatial hash and public default settings used by worlds (section 6). |
| `TLP2D.Collision` | table | Low-level overlap, intersection and contact helpers (section 7). |
| `TLP2D.Material` | table | Material registry and property accessors (section 8). |
| `TLP2D.Shape` | table | Shape type enum and predefined polygon registry (section 9). |
| `TLP2D.Body` | table | Body type enum and active default-material field (section 10). |
| `TLP2D.Serializer` | table | Snapshot encode/decode functions (section 11). |
| `TLP2D.World` | table | World creation, bodies, solver/timestep/sleep settings, stepping and serialization (section 12). |
| `TLP2D.WorldObject`, `TLP2D.BodyObject` | tables | Optional OO wrappers (section 13); present when `TLP2D.Object` is true. |

## 3. TLP2D.Vector

All functions are pure scalar helpers; none allocate tables. Vectors are passed as separate `x, y` numbers.

| Function | Returns | Description |
|---|---|---|
| `Vector.cross(x1, y1, x2, y2)` | number | 2D cross product z component `x1 * y2 - y1 * x2`. |
| `Vector.distance(x1, y1, x2, y2)` | number | Euclidean distance between two points. |
| `Vector.dot(x1, y1, x2, y2)` | number | Dot product `x1 * x2 + y1 * y2`. |
| `Vector.magnitude(x, y)` | number | Euclidean length `sqrt(x² + y²)`. |
| `Vector.normalize(x, y)` | `nx, ny` | Unit vector. Zero or non-finite input returns `TLP2D.Vector.normalizeFallback` (default `{1, 0}`). Large/small magnitudes are rescaled to avoid overflow/underflow. |
| `Vector.squareDistance(x1, y1, x2, y2)` | number | Squared distance (avoids a square root). |
| `Vector.squareMagnitude(x, y)` | number | Squared length. |
| `Vector.findClosestPointToSegment(x, y, x1, y1, x2, y2)` | `px, py, distSq` | Closest point on segment `(x1,y1)-(x2,y2)` to `(x,y)` and its squared distance. A zero-length segment returns its endpoint. |

`TLP2D.Vector.normalizeFallback` is a two-number table `{ x, y }` (default `{1, 0}`) returned by `normalize` for zero/non-finite vectors; assign a new table to change the fallback if needed.

## 4. TLP2D.Utils

| Function | Returns | Description |
|---|---|---|
| `Utils.clamp(min, value, max)` | number | Clamp `value` into inclusive `[min, max]`. |
| `Utils.copyArray(list, depth?)` | table | Copy the array part of `list`. `depth` defaults to 0 (outer array only) and is floored; depth N recursively copies nested tables up to N levels. Shared references are preserved and cyclic tables are copied without infinite recursion. |
| `Utils.listFastRemoveFirst(list, value)` | integer? | Remove the first element `== value` in O(n) by moving the last element into its slot (order is not preserved). Returns the removed index or `nil` when absent. |
| `Utils.serializeNumberArray(array)` | string | Serialize a nested array of finite numbers to a deterministic Lua literal string using the safe codec (never executes code). Sparse arrays, non-numeric entries and non-finite numbers raise. |
| `Utils.deserializeNumberArray(arrayBuffer)` | table | Parse and validate text produced by `serializeNumberArray`; returns a detached nested array. |
| `Utils.emptyFunction()` | — | Shared empty callback used internally for read-only proxies. |
| `Utils.emptyTable` | table | Shared empty table whose new keys are silently ignored (used by empty iterators). |

## 5. TLP2D.DynAABBTree

A dynamic bounding-volume hierarchy for 2D AABBs. Elements are addressed by monotonic integer IDs allocated by `addElement` or `insertElement`; IDs are never reused, including after `clearElements`. Query lists are freshly allocated.

```lua
local Tree = TLP2D.DynAABBTree
local tree = Tree.new()                    -- colon methods use the tree instance
local id = tree:insertElement(-1, -1, 1, 1, { name = "box" })
local hits = tree:queryAABB(-2, -2, 2, 2)  -- array of element records
for i = 1, #hits do print(hits[i].elementID, hits[i].customData.name) end
tree:removeElement(id)
```

| Method | Returns | Description |
|---|---|---|
| `DynAABBTree.new()` | tree | Create an empty dynamic AABB tree. |
| `tree:addElement(customData)` | integer | Allocate an unplaced element ID with arbitrary caller payload. `customData` is stored unchanged and never modified by the tree. |
| `tree:insertElement(minX, minY, maxX, maxY, customData)` | integer | Allocate and place an element. Bounds must be finite; min/max pairs are normalized when swapped. |
| `tree:updateElement(elementID, minX?, minY?, maxX?, maxY?)` | boolean | Move an existing element. Passing all four bounds as `nil` removes it from the hierarchy while keeping the ID allocated. Returns `false` if the ID does not exist. |
| `tree:removeElement(elementID)` | boolean | Remove the element from the hierarchy and free its ID. Returns `true` only if it existed. |
| `tree:containsElement(elementID)` | boolean | Whether the ID is currently allocated. |
| `tree:getElementBounds(elementID)` | `minX?, minY?, maxX?, maxY?` | Stored bounds of a placed element, or all `nil` when absent/unplaced. |
| `tree:getElementCount()` | integer | Total allocated elements, including unplaced ones. |
| `tree:getPlacedCount()` | integer | Number of placed elements. |
| `tree:getHeight()` | integer | Current hierarchy height in edges (0 when empty). |
| `tree:queryAABB(minX, minY, maxX, maxY)` | `DynAABBTreeElement[]` | Fresh list of placed elements whose bounds overlap the query AABB (inclusive touching); order is unspecified. |
| `tree:clearElements()` | — | Remove every element and reset the tree nodes; element IDs continue increasing from the previous maximum. |
| `tree:clearCaches()` | — | API-symmetry no-op; the dynamic tree keeps no lazy caches. |
| `DynAABBTree.query(tree, minX, minY, maxX, maxY)` | `DynAABBTreeElement[]` | Static alias for `tree:queryAABB(...)`, convenient for callbacks. |

Element records have fields `elementID`, `customData`, `placed`, and `minX/minY/maxX/maxY` (`nil` while unplaced).

## 6. TLP2D.SpatialHashMap

A uniform-grid spatial hash. Each element's AABB covers one or more grid cells; cell keys are exact strings derived from floored grid coordinates. Element IDs are monotonic and never reused (including after `clearElements`). A placement spanning more cells than the instance's configured `maximumCells` (default 100000) raises an error.

Public defaults `SpatialHashMap.DefaultGridSize = 50` and `SpatialHashMap.DefaultMaximumCells = 100000` are mutable: change them before creating hashes/worlds to set new defaults for that Lua state. Constructor arguments, `World.create(options)` and the per-instance setters override them without mutating the defaults; changing a default never changes existing instances.

```lua
local HashMap = TLP2D.SpatialHashMap
local map = HashMap.new(4, 5000)           -- optional grid size / maximum cells (defaults 50 / 100000)
local id = map:insertElement(0, 0, 3, 3, "crate")
for _, element in map:iteratePosition(1, 1) do print(element.customData) end
local found = map:queryAABB(-1, -1, 10, 10) -- deduplicated, fresh list
```

| Method | Returns | Description |
|---|---|---|
| `SpatialHashMap.new(gridSize?, maximumCells?)` | map | Create an empty hash. `gridSize` is a positive finite cell size in world units (default current `SpatialHashMap.DefaultGridSize`, initially 50); `maximumCells` is a positive integer footprint cap per element (default current `SpatialHashMap.DefaultMaximumCells`, initially 100000). Invalid arguments raise without creating a map. |
| `map:addElement(customData)` | integer | Allocate an element ID without placing it in any cell. |
| `map:insertElement(minX, minY, maxX, maxY, customData)` | integer | Allocate and place an element spanning the given world-space AABB (bounds are validated; min/max are normalized). |
| `map:updateElement(elementID, minX?, minY?, maxX?, maxY?)` | boolean | Update a placement. Passing all four bounds as `nil` removes only the placement while keeping the ID allocated. Invalid bounds raise without changing the existing placement. Returns `false` for an unknown ID. |
| `map:removeElement(elementID)` | boolean | Remove the element and erase it from every occupied cell. Returns `true` only if it existed. |
| `map:containsElement(elementID)` | boolean | Whether the ID is currently allocated. |
| `map:getElementBounds(elementID)` | `minX?, minY?, maxX?, maxY?` | Stored bounds of a placed element, or all `nil` when absent/unplaced. |
| `map:getElementCount()` | integer | Total allocated elements, including unplaced ones. |
| `map:queryAABB(minX, minY, maxX, maxY)` | `SpatialHashMapElement[]` | Fresh, deduplicated list of elements whose cells overlap the query AABB. |
| `map:iterateGrid(gridX, gridY)` | iterator, list, index | Generic-for triple (like `ipairs`) over elements in the floored grid cell. An empty cell returns an empty iterator and allocates nothing. |
| `map:iteratePosition(posX, posY)` | iterator, list, index | Same triple for the cell containing a world position. |
| `map:getGridSize()` | number | Current cell size in world units. |
| `map:setGridSize(gridSize)` | — | Change the cell size and re-bucket every placed element. The new footprint of every element is validated against the instance's `maximumCells` before any state changes, so errors leave the hash unchanged. |
| `map:getMaximumCells()` | integer | Current maximum number of cells one element may span. |
| `map:setMaximumCells(maximumCells)` | — | Set the per-element cell-footprint cap (positive integer). All existing placed footprints are validated first; if any exceeds the new cap the call raises `new maximumCells is smaller than an existing element footprint` and changes nothing. |
| `map:reducePosition(x, y)` | `gridX, gridY` | Integer cell coordinates: `floor(x / gridSize)`, `floor(y / gridSize)`. |
| `map:unwrapPosition(gridX, gridY)` | `posX, posY` | World-space cell origin: `gridX * gridSize`, `gridY * gridSize`. |
| `map:hashGrid(gridX, gridY)` | string | Exact collision-free key for the floored grid cell. Grid coordinates need not be pre-rounded. |
| `map:hashPosition(posX, posY)` | string | Key of the cell containing the world position. |
| `map:clearElements()` | — | Remove all elements and bucket entries; IDs stay monotonic. |
| `map:clearCaches()` | — | Remove empty grid buckets left in the internal cell map. |

Element records have fields `elementID`, `customData`, `minX`, `minY`, `maxX`, `maxY`.

Public default fields: `SpatialHashMap.DefaultGridSize` (positive finite number, initially 50) and `SpatialHashMap.DefaultMaximumCells` (positive integer, initially 100000). They are validated when read by `new`; invalid assigned values make construction fail rather than falling back silently.

## 7. TLP2D.Collision

Low-level collision helpers. All polygon helpers take world-space convex polygons as `Vertex[]` arrays and do not mutate their inputs. `check`/intersection tests use **strict overlap**: shapes that only touch at an edge or point are not colliding. Invalid polygons (fewer than 3 vertices, degenerate/zero area, non-finite coordinates) are treated as non-colliding by checks and return no hit from intersections; contact helpers return `count = 0`.

| Function | Returns | Description |
|---|---|---|
| `Collision.checkAABB(aabb1, aabb2)` | boolean | Strict overlap of two `{minX, minY, maxX, maxY}` boxes. Touching edges/corners are not an overlap. |
| `Collision.checkCircleWithCircle(x1, y1, r1, x2, y2, r2)` | boolean | True only for strict overlap of two circles with positive radii. |
| `Collision.intersectCircleWithCircle(x1, y1, r1, x2, y2, r2)` | `depth?, normalX, normalY` | Circle-circle penetration depth and unit normal pointing **from circle 1 to circle 2**. Returns `nil, 0, 0` when separated, touching or invalid. |
| `Collision.checkPolygonWithPolygon(vertices1, vertices2)` | boolean | SAT strict-overlap test for two convex world-space polygons. |
| `Collision.intersectPolygonWithPolygon(x1, y1, vertices1, x2, y2, vertices2)` | `depth?, normalX, normalY` | SAT overlap depth and unit normal from polygon 1 to polygon 2. `x1,y1,x2,y2` are reference positions used only as a deterministic direction tie-breaker when both polygon centers coincide. Returns `nil, 0, 0` when separated or invalid. |
| `Collision.intersectPolygonWithCircle(vertices1, x2, y2, r2)` | `depth?, normalX, normalY` | Polygon-circle overlap depth and unit normal **from polygon to circle**. A circle center inside the polygon is pushed out through the nearest boundary point. Returns `nil, 0, 0` when separated, touching, invalid or `r2 <= 0`. |
| `Collision.contactCircleWithCircle(x1, y1, r1, x2, y2)` | `PointContact` | Fresh point contact on circle 1's boundary toward circle 2's center: `{count = 1, list = {{x, y}, {0, 0}}}`. Overlap is not checked by this helper. |
| `Collision.contactPolygonWithPolygon(vertices1, vertices2)` | `PolygonContact` | Fresh reference/incident-face clipping contacts for two overlapping convex polygons. Each point is `{x, y, featureID, depth}`; `featureID` stays stable while the same clipped vertex/edge pair remains active. Count is 0 when separated/invalid. |
| `Collision.contactPolygonWithCircle(vertices1, x2, y2)` | `PointContact` | Closest point on the polygon boundary to the circle center, as `{count = 1, list = {{x, y}, {0, 0}}}`. Returns `count = 0` for malformed/empty polygons; overlap is not checked. |

See `World.getContacts` for debug snapshots of the persistent contacts actually used by the solver.
## 8. TLP2D.Material

Materials carry density, collision response parameters and damping. A body stores one material ID; new bodies receive the current default material when one is set (Wood initially after module load). Material references (`MaterialRef`) may be an ID, a registered name, or a material record table whose `id`/name resolves to a registered material. A body may legally exist without a material (material ID 0): creation succeeds, and Static/Kinematic or shapeless bodies can be simulated, but a Dynamic shaped body without a material raises an explicit error when its mass is requested, when the world is stepped/ticked, or when it is serialized. Assign a material with `World.setBodyMaterial` or set a default before stepping.

### Parameters and lists

| Property | Range | Meaning |
|---|---|---|
| `name` | unique non-empty string | Case-sensitive identifier; stored in snapshots. Numbers passed to `register` are converted with `tostring`. |
| `density` | finite `> 0` | Mass per unit area. Mass = density × shape area for Dynamic bodies. |
| `restitution` | `[0, 1]` | Bounciness. Effective restitution of a pair is `min(r1, r2)`. |
| `staticFriction` | `[0, 1]` | Static friction coefficient (used before the body starts sliding). |
| `dynamicFriction` | `[0, 1]` | Kinetic friction coefficient (used while sliding). |
| `frictionCombine` | `TLP2D.FrictionCombineMode` (1..4) | Rule used to combine the two materials' friction coefficients. |
| `linearDrag` | finite `>= 0` | Linear damping rate for Dynamic bodies. |
| `angularDrag` | finite `>= 0` | Angular damping rate for Dynamic bodies. |

`TLP2D.Material.FrictionCombine` contains `Average = 1`, `Minimum = 2`, `Maximum = 3`, `Multiply = 4`. Combining is order-independent: each pair compares both materials' `frictionCombine` values and applies the rule with the higher enum value (Multiply > Maximum > Minimum > Average). The selected rule is applied to both static and dynamic friction coefficients.

Damping is applied only to Dynamic bodies once per physics step as `exp(-drag × dt)` per component before integration. Kinematic bodies move at their prescribed velocities without drag. A body uses its own material's drag; drag values are not averaged with the other body in a contact.

### Built-in materials

`Material.reset()` (also run at module load) registers these eight materials with IDs 1–8 in this order and sets **Wood** as the default. With `Material.reset(true)` no built-in materials are registered, the registry becomes empty, there is no default material (`Material.getDefaultMaterial()` returns `nil`, `Material.count()` returns 0, `TLP2D.Body.DefaultMaterial` becomes 0) and material IDs restart at 1 when materials are registered again:

| Material | Density | Restitution | Static friction | Dynamic friction | Combine | Linear drag | Angular drag |
|---|---:|---:|---:|---:|---|---:|---:|
| Glass | 2.5 | 0.10 | 0.30 | 0.25 | Average | 0.06 | 0.02 |
| Ice | 0.9 | 0.05 | 0.05 | 0.01 | Average | 0.03 | 0.01 |
| Lead | 11.3 | 0.05 | 0.30 | 0.28 | Average | 0.03 | 0.05 |
| Plastic | 1.2 | 0.40 | 0.40 | 0.35 | Average | 0.12 | 0.06 |
| Rubber | 1.1 | 0.80 | 0.90 | 0.75 | Average | 0.30 | 0.20 |
| Steel | 7.8 | 0.03 | 0.35 | 0.30 | Average | 0.06 | 0.03 |
| Stone | 2.4 | 0.10 | 0.45 | 0.40 | Average | 0.15 | 0.04 |
| Wood | 0.6 | 0.30 | 0.50 | 0.45 | Average | 0.25 | 0.08 |

### Functions

| Function | Returns | Description |
|---|---|---|
| `Material.register(materialName, density, restitution, staticFriction, dynamicFriction, frictionCombine, linearDrag, angularDrag)` | `MaterialID` | Register a new material (validates name uniqueness and all parameter ranges). Duplicate names raise without consuming an ID. |
| `Material.contains(materialIDOrName)` | boolean | Whether a material reference is currently registered. |
| `Material.getDefaultMaterial()` | `MaterialData?` | Detached copy of the default material record, or `nil` when no default material is set (for example after `Material.reset(true)`). |
| `Material.setDefaultMaterial(materialIDOrName)` | `MaterialID` | Set the default material for new bodies and synchronize `TLP2D.Body.DefaultMaterial`. |
| `Material.getID(material)` | `MaterialID` | Resolve any material reference to its numeric ID; raises if unknown. |
| `Material.getName(material)` | string | Resolve any material reference to its registered name. |
| `Material.getDensity(material)` | number | Density (> 0). |
| `Material.getRestitution(material)` | number | Restitution in [0, 1]. |
| `Material.getStaticFriction(material)` | number | Static friction in [0, 1]. |
| `Material.getDynamicFriction(material)` | number | Dynamic friction in [0, 1]. |
| `Material.getFrictionCombine(material)` | `FrictionCombineMode` | Friction combine rule (1..4). |
| `Material.getLinearDrag(material)` | number | Non-negative linear drag coefficient. |
| `Material.getAngularDrag(material)` | number | Non-negative angular drag coefficient. |
| `Material.iterate()` | iterator, list, index | Generic-for triple over **detached copies** of all registered materials in registration order. |
| `Material.count()` | integer | Number of registered materials. |
| `Material.reset(withoutDefaultMaterials?)` | — | Rebuild the registry and reset material IDs to start at 1. When `withoutDefaultMaterials` is `false` or `nil`, register the eight built-in materials with IDs 1–8 and set Wood as default. When it is `true` (must be a boolean), register no built-in materials, leave the registry empty and clear the default (`Body.DefaultMaterial = 0`). Existing body material IDs are not remapped; bodies whose IDs no longer resolve make step/tick/serialize/mass fail with a clear error until a material is assigned again. |

### Guide: adding and using a custom material

1. **Check the parameters.** Density must be positive; restitution and both friction values are in `[0, 1]`; `frictionCombine` is one of the `Material.FrictionCombine` values; drags are non-negative finite numbers. All values must be finite.
2. **Register once and keep the returned ID.** The name must be unique; duplicate registration raises and does not consume an ID. `Material.register` accepts a numeric name and converts it with `tostring`.
3. **Assign the material to bodies.** After creating a body, call `World.setBodyMaterial(worldID, bodyID, ref)` with the returned ID, the registered name, or a material record. Before creating bodies you can instead call `Material.setDefaultMaterial(ref)` (new bodies use the current default). Changing a body's material invalidates its cached mass/contact data and wakes it.
4. **Tune for gameplay.** Restitution controls bounce; the pair uses the lower value. Restitution bias is applied only when a contact is new or re-activated after separation; a sustained resting contact is inelastic, so gravity cannot inject bounce energy every step. Friction combine uses the higher-priority rule between the two materials (Multiply > Maximum > Minimum > Average). Drag only affects Dynamic bodies and is applied every physics step; high drag helps resting bodies settle and sleep sooner but slows intentional motion. High density slows acceleration for the same force/impulse and increases collision resistance against lighter bodies.
5. **Serialize safely.** Snapshots store the material **name**. Register every custom material with the same name before calling `World.deserialize`; missing materials make deserialization fail without modifying the world. `Material.reset()` re-registers the eight built-ins with IDs 1–8 and does not migrate existing bodies, so avoid calling it while custom materials or existing worlds are in use.
6. **Materialless option.** `Material.reset(true)` is intended for applications that register exactly their own materials. If a body has no material (ID 0) and is Dynamic with a shape, mass queries, stepping/ticking and serialization raise a descriptive error until a material is assigned; Static/Kinematic bodies and shapeless bodies can still be stepped. `World.setBodyMaterial` requires a registered material; `Material.setDefaultMaterial` also requires one. See `tests/test_material.lua` for the full behavior matrix.

```lua
local TLP2D = require("TinyLuaPhysics2D")
local Material = TLP2D.Material

-- Register a heavy, low-bounce, high-friction material.
local clayID = Material.register(
	"Clay",                            -- name stored in snapshots
	1.8,                               -- density
	0.05,                              -- restitution
	0.6,                               -- static friction
	0.5,                               -- dynamic friction
	Material.FrictionCombine.Average,  -- combine rule
	0.2,                               -- linear drag
	0.1                                -- angular drag
)

local world = TLP2D.World.create()
local body = TLP2D.World.createDynamicBody(world)
TLP2D.World.setBodyShapeCircle(world, body, 1)
TLP2D.World.setBodyMaterial(world, body, clayID) -- "Clay", clayID and the returned record all work
TLP2D.World.setBodyPosition(world, body, 0, 3)

-- Change the default before creating bodies:
Material.setDefaultMaterial("Clay")
local another = TLP2D.World.createDynamicBody(world) -- uses "Clay" automatically
```

## 9. TLP2D.Shape

`TLP2D.Shape.Type` is the shape enum: `None = 0`, `Circle = 1`, `Rectangle = 2`, `Polygon = 3`. The module also keeps a registry of reusable named convex polygons. Predefined polygons store validated, normalized (counter-clockwise) **local-space** vertex lists; apply them to bodies with `World.setBodyShapePolygon(worldID, bodyID, Shape.getPredefinedPolygonVertices(name))` (the body stores its own copy).

| Function | Returns | Description |
|---|---|---|
| `Shape.reset()` | — | Remove all predefined polygons and reset predefined-polygon IDs. |
| `Shape.predefinePolygon(name, vertices)` | integer | Register a convex polygon under a unique non-empty string name and return its positive predefined ID. Input is validated (at least 3 vertices, each `{x, y}` with finite numbers, unique points, non-zero area, convex with consistent turn direction; collinear edges are allowed), cloned and normalized to counter-clockwise winding. Duplicate names raise without consuming an ID. |
| `Shape.getPredefinedPolygonVertices(predefPolygon)` | `Vertex[]` | Detached counter-clockwise vertex copy, looked up by registered name or numeric predefined ID. Raises if not found. |

```lua
local Shape = TLP2D.Shape
local triID = Shape.predefinePolygon("Wedge", { {0, 0}, {1, 0}, {0, 1} })
local verts = Shape.getPredefinedPolygonVertices("Wedge") -- or triID
TLP2D.World.setBodyShapePolygon(worldID, bodyID, verts)
```

Polygon rules in detail:

- At least three vertices; every coordinate must be finite; duplicate points are rejected.
- Signed area must be non-zero (degenerate/zero-area polygons are rejected). Non-finite vertices are rejected.
- The polygon must be convex: all non-collinear turns must have the same orientation. Collinear consecutive edges and clockwise input are accepted (winding is normalized to counter-clockwise).
- Vertices are local to the body; local `(0, 0)` is the body origin and rotational inertia is computed about that origin.
- Invalid polygons can never be assigned to a body; `World.setBodyShapePolygon` validates a fresh copy.

## 10. TLP2D.Body

`TLP2D.Body.Type` is the body type enum: `Static = 1`, `Kinematic = 2`, `Dynamic = 3`.

### Body types

- **Static** — infinite mass, never moves, is not affected by gravity, drag, collisions or boundary constraints. It collides with Dynamic and moving Kinematic bodies (as an immovable obstacle). Static bodies are never asleep and always participate in broadphase queries from moving bodies.
- **Kinematic** — infinite mass and moves only by its prescribed linear/angular velocity. It is not affected by gravity, drag, collision response or position correction, and never sleeps. A moving Kinematic body collides with and wakes Dynamic bodies; a stationary Kinematic body behaves like a static obstacle for contacts but still integrates position/rotation when velocity is nonzero. Kinematic bodies do not need a Dynamic body to exist, but contacts are kept only for pairs with at least one Dynamic body.
- **Dynamic** — finite mass/inverse mass and rotational inertia/inverse inertia from its current material density and shape. It is affected by world gravity, drag, collision impulses, position correction, boundary constraints and sleeping.

Mass and inertia formulas for Dynamic bodies (density `ρ`, mass `m = ρ × area`):

| Shape | Area | Rotational inertia about the body origin |
|---|---|---|
| Circle (radius `r`) | `π r²` | `0.5 × m × r²` |
| Rectangle (width `w`, height `h`) | `w × h` | `m × (w² + h²) / 12` |
| Convex polygon | `|signed area|` (computed from the normalized vertices) | Computed from `ρ × |area|` and the polygon vertices about the local origin `(0, 0)` (parallel-axis terms are included relative to the origin). |

Static and Kinematic bodies report mass, inverse mass, rotational inertia and inverse inertia as 0. New bodies have no shape (`None`, data `0`), position `(0, 0)`, rotation 0, velocity/angular velocity 0, the current default material and a fresh monotonic ID. Set state explicitly with World setters.

### Default material

`TLP2D.Body.DefaultMaterial` is the only default-state constant on `TLP2D.Body`. It holds the ID of the current default material (Wood's ID 8 initially, synchronized by `Material.setDefaultMaterial`) and is `0` when no default material exists (after `Material.reset(true)`). New bodies copy this ID at creation time. There are no other `Body.Default*` fields.

## 11. TLP2D.Serializer

`TLP2D.Serializer` encodes and decodes world-body snapshots. Most applications should use `World.serialize(worldID)` and `World.deserialize(worldID, buffer)`, which wrap these functions with full validation and atomic replacement of world state.

| Field / function | Returns | Description |
|---|---|---|
| `Serializer.type` | string | Active backend: `"Default"` or `"LJBuffer"`. |
| `Serializer.serialize(latestBodyID, bodiesData)` | string | Encode a snapshot from the world's latest body ID and its internal body-data map (the values held by a world). Raises on invalid IDs, materialless bodies (`has no material` error), unknown materials, invalid shapes or non-finite state. |
| `Serializer.deserialize(buffer)` | `latestBodyID, bodiesData` | Parse and validate a snapshot, returning a fresh body-data map keyed by body ID and the stored latest body ID. Raises on malformed, non-finite, semantically invalid or unknown-material data. |
| `Serializer.deserializeBodiesData(buffer)` | `bodiesData` | Same validation as `deserialize`, returning only the body-data map. |

### Backends

- **Default** — deterministic pure-Lua literal text format. It never loads or executes code (no `load`/`loadstring`). Dictionary keys are emitted in sorted order; numbers use a finite-only representation; malformed or out-of-range data is rejected during parsing. It works on every supported Lua runtime and is the recommended portable format.
- **LJBuffer** — selected automatically on LuaJIT 2.1 with `string.buffer` and on WOS with `system.utils.serial.LJBuffer`. It encodes a Lua value as a compact binary buffer. Binary buffers are runtime-specific: do not feed one backend's buffer to another runtime/backend. If the backends are unavailable, the module falls back to `"Default"`.

### Snapshot contents and safety

A snapshot stores the envelope fields `version = 1`, `latestBodyID` and a `bodies` array. Each body record stores ID, body type, position, linear velocity, rotation, angular velocity, material **name**, shape type and shape data (circle radius, rectangle width/height, or normalized convex polygon vertices). Persistent runtime data such as contacts, impulses, sleep timers, cached AABBs and world settings are not part of the snapshot; `World.deserialize` preserves the target world's settings (including broadphase mode, spatial-hash grid size and maximum cells), clears contacts, invalidates previous body IDs/wrappers on success and restores bodies awake with fresh caches.

Validation happens completely before any target world state changes: invalid envelopes, unsupported versions, non-integer/negative `latestBodyID`, duplicate or non-positive body IDs, non-finite numbers, invalid body types, unregistered material names, malformed shapes/vertices and a `latestBodyID` smaller than the largest body ID all raise an error and leave the world untouched. To restore custom-material bodies, register those materials (same names) first.
## 12. TLP2D.World

A world owns bodies, cached contacts, solver/timestep/sleep settings, gravity, an optional rectangular boundary, a `DynAABBTree` and a `SpatialHashMap` broadphase. The default broadphase mode is `'hybrid'`: static bodies are kept in the spatial hash and dynamic/kinematic bodies in the dynamic AABB tree; `'hash'` puts all bodies in the spatial hash and `'tree'` puts all bodies in the tree. World IDs are unique for the lifetime of the Lua state.

### Defaults and constants

`World.create()` initializes every world with these settings; the matching `Default*` constants are exported on `TLP2D.World`:

| Setting | Default | Constant / setter |
|---|---:|---|
| Gravity | `(0, 0)` | `setGravity` |
| Velocity solver iterations | 8 | `DefaultSolverIterations = 8`, `getSolverIterations` / `setSolverIterations` |
| Physics substeps per advance | 1 | `DefaultSubSteps = 1`, `setSubSteps` |
| Position iterations | 4 | `DefaultPositionIterations = 4`, `setPositionIterations` |
| Position correction fraction | 0.8 | `DefaultPositionCorrection = 0.8`, `setPositionCorrection` |
| Penetration slop | 0.005 | `DefaultPenetrationSlop = 0.005`, `setPenetrationSlop` |
| Restitution threshold | 0.5 | `DefaultRestitutionThreshold = 0.5`, `setRestitutionThreshold` |
| Fixed step | 1/60 s | `DefaultFixedTimeStep = 1/60`, `setFixedStep` |
| Max fixed steps per tick | 8 | `DefaultMaxSubSteps = 8`, `setFixedStep` |
| Sleeping | enabled | `setSleepingEnabled` |
| Sleep linear threshold | 0.05 | `DefaultSleepLinearThreshold = 0.05`, `setSleepSettings` |
| Sleep angular threshold | 0.05 | `DefaultSleepAngularThreshold = 0.05`, `setSleepSettings` |
| Sleep time threshold | 0.25 s | `DefaultSleepTimeThreshold = 0.25`, `setSleepSettings` |
| Spatial-hash grid size | current `SpatialHashMap.DefaultGridSize` (50) | `SpatialHashMap.DefaultGridSize`, `setGridSize`, `World.create({gridSize=...})` |
| Spatial-hash maximum cells per element | current `SpatialHashMap.DefaultMaximumCells` (100000) | `SpatialHashMap.DefaultMaximumCells`, `setSpatialHashMapMaximumCells`, `World.create({maximumCells=...})` |
| Broadphase mode | `'hybrid'` | `setBroadphase` / `getBroadphase` |
| Boundary | none | `setBoundary` |
| Body IDs / latest body ID | start at 0, first body is 1 | monotonic, never reused |
| Fixed-step accumulator | 0 | `getFixedStep` |

### Physics step pipeline

Before advancing, `tick`/`step` verify that every body references a registered material; otherwise the call raises without advancing. Each physics step (one fixed tick or one of the `subSteps` in `World.step`) then executes in this order:

1. Increment the persistent step counter; integrate awake Dynamic bodies (gravity acceleration, then exponential material drag, then velocity integration) and integrate Kinematic bodies by their prescribed velocities.
2. Enforce the world boundary on awake Dynamic bodies with a shape (frictionless position clamp on X then Y, zeroing corrected velocity components).
3. Refresh transforms/AABBs and broadphase placements (`setBroadphase`, `setGridSize` and dirty bodies are synced) for bodies that changed.
4. Broadphase: every awake Dynamic body and every moving Kinematic body with a shape queries the configured broadphase. In `'hybrid'` mode (default) static bodies live in the spatial hash and dynamic/kinematic bodies live in the dynamic AABB tree; active bodies query the tree, and when static bodies are few relative to active bodies each static AABB queries the tree once instead (buffered per active body before the active loop). Otherwise hybrid queries the hash for statics and the tree for dynamic/kinematic bodies. `'hash'` queries the spatial hash and `'tree'` queries the dynamic AABB tree. Unordered pairs are tested once per step and only pairs with at least one Dynamic body can form contacts.
5. Refresh or deactivate cached contacts: unseen contacts are deactivated when either endpoint's broadphase was active this step; sleeping/static cached contacts remain. New contacts use reference/incident polygon clipping with persistent feature IDs.
6. Rebuild islands from active Dynamic–Dynamic contacts, propagate wake state, and wake Dynamic bodies touched by moving Kinematic bodies.
7. Prepare contacts (combined friction/restitution, effective masses, velocity bias computed once for new or re-activated contacts, anchors; stale impulses are zeroed). Contacts that stay touching across steps receive no restitution bias.
8. Warm-start by applying cached normal/tangent impulses.
9. Run `iterations` velocity solver iterations over the active contacts (sequential impulses, static/dynamic friction, restitution above the threshold for new/re-activated contacts) and project the cached boundary planes as frictionless translational constraints (clamping the normal velocity components to zero).
10. Run `positionIterations` position-correction iterations with slop and the correction fraction; position correction includes angular correction through the effective mass at each contact point.
11. Update sleep timers and put low-motion islands to sleep (zeroing their velocities).

Disabled sleeping means Dynamic bodies are always awake; non-Dynamic bodies are always treated as awake. Calls to body setters, shape/material changes, gravity changes (when values differ), sleep setting changes, boundary changes and disabling sleep wake the affected Dynamic bodies or all Dynamic bodies as documented below.

### World lifecycle

| Function | Returns | Description |
|---|---|---|
| `World.create(options?)` | `WorldID` | Create an independent world and return its positive ID. Optional `options` table accepts only `gridSize` (positive finite cell size) and `maximumCells` (positive integer per-element cell cap); unknown options or invalid values raise before a world ID is allocated. |
| `World.exists(worldID)` | boolean | True when `worldID` is a live world. |
| `World.destroy(worldID)` | — | Destroy a world, all its bodies and cached contacts. Raises when the world does not exist (message distinguishes world 0 / never created or already destroyed). |
| `World.clearBodies(worldID)` | — | Remove every body and cached contact while keeping the world, its settings and the monotonic body-ID counter. OO body wrappers become invalid. |
| `World.hasBody(worldID, bodyID)` | boolean | True when the live world contains that body. Raises for an invalid world; a missing body returns false. |

### Bodies

| Function | Returns | Description |
|---|---|---|
| `World.createStaticBody(worldID)` | `BodyID` | Create a Static body at `(0, 0)`, rotation/velocity 0, shape None and the current default material ID (0 when no default material is set). |
| `World.createKinematicBody(worldID)` | `BodyID` | Create a Kinematic body with the same initial state. |
| `World.createDynamicBody(worldID)` | `BodyID` | Create a Dynamic body with the same initial state. |
| `World.destroyBody(worldID, bodyID)` | — | Remove a body, its spatial-hash and tree elements, and all of its cached contacts. Raises if the world or body is invalid. |
| `World.getBodyType(worldID, bodyID)` | `BodyType` | Static (1), Kinematic (2) or Dynamic (3). |
| `World.iterateBodyIDs(worldID)` | iterator, list, index | Generic-for triple over live body IDs in world creation order (like `ipairs`). Do not structurally modify the body list during iteration. |

### Pose and motion (setters wake bodies)

Position, rotation, velocity and angular velocity setters validate finite numbers and wake the target if it is Dynamic; when `bodyID` is Static/Kinematic, all Dynamic bodies in the world are woken instead. Body-shape/material changes also wake bodies (section below).

| Function | Returns | Description |
|---|---|---|
| `World.getBodyPosition(worldID, bodyID)` | `x, y` | Position in world units. |
| `World.setBodyPosition(worldID, bodyID, x, y)` | — | Teleport to `(x, y)`; marks transform/AABB dirty. |
| `World.changeBodyPosition(worldID, bodyID, dx, dy)` | — | Translate by `(dx, dy)`. |
| `World.getBodyRotation(worldID, bodyID)` | number | Rotation in radians. |
| `World.setBodyRotation(worldID, bodyID, rotation)` | — | Set rotation in radians; refreshes geometry. |
| `World.changeBodyRotation(worldID, bodyID, deltaRotation)` | — | Add `deltaRotation` radians. |
| `World.getBodyVelocity(worldID, bodyID)` | `vx, vy` | Linear velocity in units/s. |
| `World.setBodyVelocity(worldID, bodyID, vx, vy)` | — | Set linear velocity in units/s. |
| `World.changeBodyVelocity(worldID, bodyID, dvx, dvy)` | — | Add `(dvx, dvy)` to linear velocity. |
| `World.getBodyAngularVelocity(worldID, bodyID)` | number | Angular velocity in radians/s. |
| `World.setBodyAngularVelocity(worldID, bodyID, angularVelocity)` | — | Set angular velocity in radians/s. |
| `World.changeBodyAngularVelocity(worldID, bodyID, deltaAngularVelocity)` | — | Add angular velocity in radians/s. |
| `World.getBodyAABB(worldID, bodyID)` | `minX, minY, maxX, maxY` | Current world-space axis-aligned bounding box (updated from cached transform/mass data). For bodies without a shape the box is degenerate/zero-sized as computed by the engine. |

### Materials, shapes and mass

Changing a body's material or shape wakes it (or all Dynamic bodies when targeting a non-Dynamic body), invalidates cached mass/inertia/AABB data and clears cached contacts for that body.

| Function | Returns | Description |
|---|---|---|
| `World.getBodyMaterial(worldID, bodyID)` | `MaterialID` | ID of the body's material (0 when it has none). |
| `World.setBodyMaterial(worldID, bodyID, material)` | — | Assign a material by ID, registered name or record. Raises for an unknown material. |
| `World.getBodyShape(worldID, bodyID)` | `BodyShape` | None (0), Circle (1), Rectangle (2) or Polygon (3). |
| `World.getBodyData(worldID, bodyID)` | `ShapeData` | Detached shape payload copy: circle radius (number), rectangle `{width, height}` copy, polygon deep vertex copy, or `0` when shapeless. |
| `World.setBodyShapeCircle(worldID, bodyID, radius)` | — | Replace the shape with a circle. `radius` must be a finite number > 0. |
| `World.setBodyShapeRectangle(worldID, bodyID, width, height)` | — | Replace the shape with a rectangle centered on the body origin. Full `width`/`height` must be finite numbers > 0. |
| `World.setBodyShapePolygon(worldID, bodyID, vertices)` | — | Replace the shape with a convex polygon given in **body-local** space. Vertices are validated, cloned and normalized counter-clockwise (see section 9 rules). |
| `World.getBodyRadius(worldID, bodyID)` | number | Circle radius, or `0` for any other shape. |
| `World.getBodyVertices(worldID, bodyID)` | `Vertex[]` | Detached copies of transformed world-space vertices: 4 for rectangles, N for polygons, empty for circles/shapeless bodies. |
| `World.getBodyShapeRadiusOrVertices(worldID, bodyID)` | number or `Vertex[]` | Circle radius for circles; otherwise detached world-space vertex copies (empty for shapeless bodies). |
| `World.getBodyMass(worldID, bodyID)` | `mass, inverseMass` | Mass and inverse mass from density × area; both are `0, 0` for Static/Kinematic and shapeless bodies. Raises if a Dynamic shaped body has no material (or an unknown one). |
| `World.getBodyAngularMass(worldID, bodyID)` | `angularMass, inverseAngularMass` | Rotational inertia about the body origin and its inverse; `0, 0` for Static/Kinematic and shapeless bodies. Raises if a Dynamic shaped body has no material (or an unknown one). |

### Solver, timestep and gravity settings

| Function | Returns | Description |
|---|---|---|
| `World.getSolverIterations(worldID)` | integer | Velocity solver iterations per physics step. |
| `World.setSolverIterations(worldID, iterations)` | — | Set velocity solver iterations. Positive values are floored and clamped to at least 1; `<= 0` resets to `DefaultSolverIterations` (8). Non-numbers/non-finite values raise. |
| `World.getSubSteps(worldID)` | integer | Number of equal physics substeps per direct step or fixed tick. |
| `World.setSubSteps(worldID, subSteps)` | — | Positive values floored to at least 1; `<= 0` resets to `DefaultSubSteps` (1). |
| `World.getPositionIterations(worldID)` | integer | Position-correction iterations per physics step. |
| `World.setPositionIterations(worldID, iterations)` | — | Positive values floored to at least 1; `<= 0` resets to `DefaultPositionIterations` (4). |
| `World.getPositionCorrection(worldID)` | number | Fraction of remaining penetration corrected per position iteration, in [0, 1]. |
| `World.setPositionCorrection(worldID, correction)` | — | Finite number in [0, 1] inclusive. |
| `World.getPenetrationSlop(worldID)` | number | Penetration depth tolerated by the position solver. |
| `World.setPenetrationSlop(worldID, slop)` | — | Non-negative finite number. |
| `World.getRestitutionThreshold(worldID)` | number | Approach-speed threshold below which restitution is suppressed for new or re-activated contacts. |
| `World.setRestitutionThreshold(worldID, threshold)` | — | Non-negative finite number. |
| `World.setFixedStep(worldID, fixedDeltaTime, maxSubSteps?)` | — | Configure `World.tick`. `fixedDeltaTime` is a finite number > 0, or `nil` to disable fixed stepping and reset the accumulator. Optional `maxSubSteps` (default keeps the current value) is floored and must be >= 1. Validation is atomic: invalid input leaves all settings unchanged. |
| `World.getFixedStep(worldID)` | `fixedDeltaTime, maxSubSteps, accumulator` | Current fixed step in seconds (or `nil` when disabled), maximum fixed steps per tick, and unconsumed fractional accumulator time in seconds. |
| `World.setGravity(worldID, gx, gy)` | — | Set world gravity acceleration in units/s². Applied every physics step to awake Dynamic bodies before drag/integration. Changing either component wakes all Dynamic bodies; setting the same values does nothing. |
| `World.getGravity(worldID)` | `gx, gy` | Current gravity acceleration. |

### Sleeping

Static and Kinematic bodies always report awake and cannot sleep. Dynamic bodies connected through active Dynamic–Dynamic contacts form islands: an island sleeps only when every member's linear speed is at or below the linear threshold and its angular speed magnitude is at or below the angular threshold for at least `timeThreshold` continuous seconds. Sleeping zeroes velocities and skips integration, broadphase queries and solving for those bodies; their contacts stay cached with `solve = false`. Waking one member wakes its whole island through active contacts. A moving Kinematic body contacting a sleeping Dynamic body wakes it (and blocks sleeping while it keeps moving).

| Function | Returns | Description |
|---|---|---|
| `World.isBodyAwake(worldID, bodyID)` | boolean | Static/Kinematic always true; Dynamic reports false while sleeping. |
| `World.wakeBody(worldID, bodyID)` | — | Wake a sleeping Dynamic body (resets its sleep timer; the wake propagates through its island on the next step). Calling it with a Static/Kinematic body wakes all Dynamic bodies. |
| `World.sleepBody(worldID, bodyID)` | — | Put a Dynamic body to sleep immediately, zeroing its velocities. No effect on Static/Kinematic bodies. |
| `World.setSleepingEnabled(worldID, enabled)` | — | Boolean. Disabling sleep wakes every Dynamic body; enabling lets low-motion islands fall asleep over time. |
| `World.getSleepingEnabled(worldID)` | boolean | Current automatic sleeping flag. |
| `World.setSleepSettings(worldID, linearThreshold, angularThreshold, timeThreshold)` | — | Set non-negative finite sleep thresholds and wake all Dynamic bodies. Linear threshold compares speed (not squared); angular threshold compares angular speed magnitude; time threshold is in seconds. |
| `World.getSleepSettings(worldID)` | `linearThreshold, angularThreshold, timeThreshold` | Current sleep thresholds. |

### Boundary and broadphase configuration

| Function | Returns | Description |
|---|---|---|
| `World.getBoundary(worldID)` | `minX?, minY, maxX, maxY` | When disabled returns `nil, 0, 0, 0`; otherwise the four boundary numbers. |
| `World.setBoundary(worldID, minX?, minY?, maxX?, maxY?)` | — | Set the rectangular boundary (`minX < maxX`, `minY < maxY`, all finite) and wake all Dynamic bodies. Passing no arguments or all four `nil` removes the boundary and wakes all Dynamic bodies. Partial or invalid arguments raise. The boundary is a frictionless positional constraint for Dynamic bodies with a shape: bodies are clamped inside on X then Y using their AABB, corrected velocity components are zeroed, and the touched boundary planes are projected as frictionless translational constraints during each velocity solver iteration so resting stacks receive support and can sleep. Use a Static body when friction, bounce, rotation or contact forces are needed. |
| `World.getGridSize(worldID)` | number | Spatial-hash cell size in world units. |
| `World.setGridSize(worldID, size)` | — | Set a positive finite cell size and rebuild all placements. Invalid sizes (or an existing footprint exceeding the maximum cell cap) raise without changing the world. |
| `World.getSpatialHashMapMaximumCells(worldID)` | integer | Current per-element spatial-hash cell-footprint cap. |
| `World.setSpatialHashMapMaximumCells(worldID, maximumCells)` | — | Set the cap (positive integer). Existing placed footprints are validated against it before any state changes; errors leave the cap and placements untouched. |
| `World.getBroadphase(worldID)` | string | Current broadphase mode: `'hybrid'`, `'hash'` or `'tree'`. |
| `World.setBroadphase(worldID, mode)` | — | Switch broadphase mode (`'hybrid'` default, `'hash'`, `'tree'`). Moves existing shape placements to the new structure(s) without changing body positions, contacts or sleep state. Invalid modes raise `bad argument #2 'mode': 'hybrid', 'hash' or 'tree' expected got ...`. |

### Stepping

| Function | Returns | Description |
|---|---|---|
| `World.tick(worldID, deltaTime)` | integer | Fixed-timestep entry point. Validates `deltaTime` is a finite number (raises otherwise). Non-positive values do not advance and return 0. With fixed stepping enabled (default), adds `deltaTime` to the accumulator and runs up to `maxSubSteps` fixed steps through `subSteps` each. If whole steps remain after the cap, the backlog is dropped (only the fractional remainder is kept). Returns the number of fixed steps executed. If fixed stepping was disabled with `setFixedStep(worldID, nil)`, advances directly by `deltaTime` through `subSteps` and returns 1. |
| `World.step(worldID, deltaTime)` | — | Direct stepping entry point. Validates `deltaTime` as finite (non-positive does nothing and returns no value), bypasses the fixed-step accumulator and advances by `deltaTime` split into `subSteps` equal physics steps. Deterministic and suited to tests or your own fixed-step loop. |

Usage guidance:

- Call `World.tick(worldID, frameDeltaTime)` once per frame for real-time games; the accumulator absorbs variable frame times and runs fixed 1/60 s steps. Lower `maxSubSteps` or raise `fixedDeltaTime` if a slow frame causes catch-up spikes.
- Call `World.step(worldID, dt)` (or `tick` with fixed stepping disabled) when you own the timing loop or need exact deterministic stepping.
- Solver `iterations` (default 8, typical 8–12 for stacks) are iterations over cached contacts inside each physics step. `subSteps` splits one advance into multiple smaller physics steps (more expensive than raising iterations; useful when velocities are extreme or for very stiff interactions). For performance, prefer raising iterations/position correction quality before raising substeps.

### Contact debug access

| Function | Returns | Description |
|---|---|---|
| `World.getContactCount(worldID)` | integer | Number of active cached contacts, including sleeping contacts. |
| `World.getContacts(worldID)` | `ContactSnapshot[]` | Fresh detached debug snapshots of active contacts. Each has `bodyID1 < bodyID2`, `normalX, normalY` (unit normal from body 1 to body 2), `depth`, `pointCount`, `solve` (false for sleeping/inactive-solve contacts) and `points`. Each point has `x, y` (world-space contact position), `depth`, stable `featureID` and accumulated `normalImpulse` / `tangentImpulse`. Tables are newly allocated per call. |

```lua
for _, contact in ipairs(TLP2D.World.getContacts(worldID)) do
	print(contact.bodyID1, contact.bodyID2, contact.normalX, contact.normalY, contact.depth, contact.pointCount)
end
```

### Serialization

| Function | Returns | Description |
|---|---|---|
| `World.serialize(worldID)` | string | Serialize all bodies in the world to a snapshot string; materials are stored by name. Uses the active `Serializer` backend. Raises when body state is invalid. |
| `World.deserialize(worldID, bodiesBuffer)` | — | Decode and validate the snapshot completely, then atomically replace the world's bodies. Invalid input raises and leaves the world untouched. Settings (gravity, timestep/solver/sleep, boundary, broadphase mode, grid size, maximum cells) are preserved; contacts are rebuilt from scratch; previous body IDs and OO wrappers are invalidated on success; restored bodies start awake and awake/sleep state is not stored. |

```lua
local snapshot = TLP2D.World.serialize(worldID)
TLP2D.Material.register("Clay", 1.8, 0.05, 0.6, 0.5, TLP2D.Material.FrictionCombine.Average, 0.2, 0.1)
TLP2D.World.deserialize(worldID, snapshot) -- custom "Clay" materials must be registered first
```
## 13. Object-oriented API

When `TLP2D.Object` is true (all supported runtimes, including WOS and Luau), `TLP2D.WorldObject` and `TLP2D.BodyObject` provide lightweight table wrappers around the functional API. They hold a world/body ID and delegate every operation to `TLP2D.World`; behavior and errors are identical to the functional functions.

```lua
local w = TLP2D.WorldObject.new()
local floor = w:newStaticBody()
floor:setShapeRectangle(40, 2)
floor:setPosition(0, -1)

local ball = w:newDynamicBody()
ball:setShapeCircle(1)
ball:setMaterial("Rubber")
ball:setPosition(0, 5)

w:setGravity(0, -9.8)
w:tick(1 / 60)

for _, body in w:iterateBodies() do
	print(body:getID(), body:exists())
end
w:delete()
```

### Wrapper lifecycle and ownership

- `WorldObject.new(options?)` creates a fresh world with the same optional `{gridSize, maximumCells}` options as `World.create` and returns its wrapper. The wrapper exposes fields `_worldID` (0 after deletion) and `_bodies` (the body wrappers it owns). Body wrappers expose `_world` (owning WorldObject) and `_bodyID` (0 after deletion).
- A world strongly owns its body wrappers. A body wrapper stops referring to a live body when it is deleted, when `world:clearBodies()` is called, when `world:deserialize()` succeeds, when the body is destroyed through the functional API, or when the world is deleted/destroyed. Wrappers removed through the OO API or invalidated by clear/delete/deserialize report `getID() == 0`; a wrapper whose body was removed directly through the functional API keeps its old ID, reports `exists() == false`, and other methods raise. For invalid wrappers, `delete()` is a safe no-op returning `false` (WorldObject:delete returns nothing); other methods delegate to the World API and therefore raise.
- Finalizers make dropped wrappers clean up automatically: collecting a live WorldObject deletes its world, and collecting a live BodyObject deletes its body. Because worlds strongly own their body wrappers, a world and its bodies are normally collected together; object finalizers run when they become unreachable. On Lua 5.1/LuaJIT and Luau (when `newproxy` is available) this uses a tiny newproxy sentinel stored in the wrapper; on Lua 5.2+ (and Luau without `newproxy`) it uses table `__gc`; in WOS it uses `system.utils.Proxy.setMetatable`. Some embedded runtimes (including the `luau-web` WASM test runtime) never invoke finalizers; never rely on finalizer timing for gameplay logic — call `delete()` explicitly when you are done.

### BodyObject methods

| Method | Returns | Description |
|---|---|---|
| `body:delete()` | boolean | Destroy the live body in its world and remove this wrapper from the world's wrapper list. Safe to call repeatedly; true only when a live body was actually deleted. |
| `body:getID()` | `BodyID` | Body ID, or 0 after deletion. |
| `body:getWorld()` | `WorldObject` | Owning world wrapper. |
| `body:exists()` | boolean | Whether the underlying body is alive in a live world. |
| `body:getType()` | `BodyType` | Static, Kinematic or Dynamic. |
| `body:getPosition()` | `x, y` | Position. |
| `body:setPosition(x, y)` | — | Teleport (validates finite values, wakes). |
| `body:changePosition(dx, dy)` | — | Translate (validates finite deltas, wakes). |
| `body:getVelocity()` | `vx, vy` | Linear velocity. |
| `body:setVelocity(vx, vy)` | — | Set linear velocity (wakes). |
| `body:changeVelocity(dvx, dvy)` | — | Add velocity delta (wakes). |
| `body:getRotation()` | number | Rotation in radians. |
| `body:setRotation(rotation)` | — | Set rotation (wakes, refreshes geometry). |
| `body:changeRotation(deltaRotation)` | — | Add rotation delta (wakes). |
| `body:getAngularVelocity()` | number | Angular velocity in radians/s. |
| `body:setAngularVelocity(angularVelocity)` | — | Set angular velocity (wakes). |
| `body:changeAngularVelocity(deltaAngularVelocity)` | — | Add angular velocity delta (wakes). |
| `body:getMaterial()` | `MaterialID` | Current material ID. |
| `body:setMaterial(material)` | — | Assign material by ID, name or record (wakes, refreshes mass/contacts). |
| `body:getShape()` | `BodyShape` | Shape enum value. |
| `body:getShapeData()` | `ShapeData` | Detached copy of the shape payload. |
| `body:getRadius()` | number | Circle radius, or 0 for other shapes. |
| `body:getVertices()` | `Vertex[]` | Detached world-space vertex copies. |
| `body:getRadiusOrVertices()` | number or `Vertex[]` | Circle radius, otherwise world-space vertices. |
| `body:getAABB()` | `minX, minY, maxX, maxY` | World-space AABB. |
| `body:getMass()` | `mass, inverseMass` | Mass and inverse mass (0, 0 for non-dynamic). |
| `body:getAngularMass()` | `angularMass, inverseAngularMass` | Rotational inertia about the origin and its inverse. |
| `body:isAwake()` | boolean | True when awake (non-dynamic always true). |
| `body:wake()` | — | Wake the dynamic body and reset its sleep timer; wakes all dynamics when called on non-dynamic. |
| `body:sleep()` | — | Put the dynamic body to sleep immediately, zeroing velocities; no-op for non-dynamic. |
| `body:setShapeCircle(radius)` | — | Replace shape with a circle (radius > 0, finite). |
| `body:setShapePolygon(vertices)` | — | Replace shape with a convex local-space polygon (validated/normalized CCW). |
| `body:setShapeRectangle(width, height)` | — | Replace shape with a centered rectangle (full width/height > 0, finite). |

### WorldObject methods

| Method | Returns | Description |
|---|---|---|
| `TLP2D.WorldObject.new(options?)` | `WorldObject` | Create a wrapper around a new world; `options` accepts `{gridSize, maximumCells}` like `World.create`. (Called with a dot, not a colon.) |
| `world:delete()` | — | Destroy the underlying world and invalidate all owned body wrappers. Safe to call repeatedly (later calls are no-ops). |
| `world:getID()` | `WorldID` | Underlying world ID, or 0 after deletion. |
| `world:exists()` | boolean | Whether the underlying world is alive. |
| `world:newStaticBody()` | `BodyObject` | Create and wrap a Static body. |
| `world:newKinematicBody()` | `BodyObject` | Create and wrap a Kinematic body. |
| `world:newDynamicBody()` | `BodyObject` | Create and wrap a Dynamic body. |
| `world:getBodyCount()` | integer | Number of body wrappers currently in the world's list. Normally equals live bodies created through the wrapper; a body destroyed directly through the functional API keeps its wrapper in the list until it is deleted. |
| `world:iterateBodies()` | iterator, list, index | Generic-for triple over the world's body wrappers in creation order (like `ipairs`). Check `body:exists()` if bodies may have been destroyed through the functional API. |
| `world:clearBodies()` | — | Remove all bodies/contacts from the world and invalidate every owned wrapper. |
| `world:getBoundary()` | `minX?, minY, maxX, maxY` | Boundary numbers, or `nil, 0, 0, 0` when disabled. |
| `world:setBoundary(minX?, minY?, maxX?, maxY?)` | — | Set the boundary, or clear it with no arguments/all nil. |
| `world:getSolverIterations()` | integer | Velocity solver iterations. |
| `world:setSolverIterations(iterations)` | — | Set velocity solver iterations (`<= 0` resets to default). |
| `world:getSubSteps()` | integer | Physics substeps per advance. |
| `world:setSubSteps(subSteps)` | — | Set physics substeps (`<= 0` resets to default). |
| `world:getPositionIterations()` | integer | Position-correction iterations. |
| `world:setPositionIterations(iterations)` | — | Set position-correction iterations (`<= 0` resets to default). |
| `world:getPositionCorrection()` | number | Position-correction fraction in [0, 1]. |
| `world:setPositionCorrection(correction)` | — | Set correction fraction in [0, 1]. |
| `world:getPenetrationSlop()` | number | Penetration slop. |
| `world:setPenetrationSlop(slop)` | — | Set non-negative penetration slop. |
| `world:getRestitutionThreshold()` | number | Restitution velocity threshold. |
| `world:setRestitutionThreshold(threshold)` | — | Set non-negative restitution threshold. |
| `world:setFixedStep(fixedDeltaTime, maxSubSteps?)` | — | Configure fixed stepping; `fixedDeltaTime = nil` disables and resets the accumulator. |
| `world:getFixedStep()` | `fixedDeltaTime?, maxSubSteps, accumulator` | Fixed-step configuration and accumulator. |
| `world:setGravity(gx, gy)` | — | Set gravity acceleration. |
| `world:getGravity()` | `gx, gy` | Current gravity acceleration. |
| `world:setSleepingEnabled(enabled)` | — | Enable/disable automatic sleeping. |
| `world:getSleepingEnabled()` | boolean | Whether sleeping is enabled. |
| `world:setSleepSettings(linearThreshold, angularThreshold, timeThreshold)` | — | Set sleep thresholds (wakes all dynamics). |
| `world:getSleepSettings()` | `linearThreshold, angularThreshold, timeThreshold` | Current sleep thresholds. |
| `world:getContactCount()` | integer | Active cached contact count. |
| `world:getContacts()` | `ContactSnapshot[]` | Fresh detached contact debug snapshots. |
| `world:serialize()` | string | Serialize all bodies (materials by name). |
| `world:deserialize(bodiesBuffer)` | — | Validate and atomically replace all bodies; owned body wrappers are invalidated only on success. |
| `world:getGridSize()` | number | Spatial-hash cell size. |
| `world:setGridSize(size)` | — | Change cell size and rebuild placements. |
| `world:getSpatialHashMapMaximumCells()` | integer | Per-element spatial-hash cell-footprint cap. |
| `world:setSpatialHashMapMaximumCells(maximumCells)` | — | Set the cap (validated atomically against existing footprints). |
| `world:getBroadphase()` | string | Current broadphase mode. |
| `world:setBroadphase(mode)` | — | Set broadphase mode (`'hybrid'`, `'hash'`, `'tree'`). |
| `world:tick(deltaTime)` | integer | Fixed-timestep advance; returns fixed steps executed (see `World.tick`). |
| `world:step(deltaTime)` | — | Direct advance through substeps (see `World.step`). |

## 14. Tuning, runtime notes and limitations

### Performance and stability tuning

| Parameter | Default | Practical guidance |
|---|---:|---|
| `iterations` / `setSolverIterations` | 8 | 8–12 for stacks and rigid piles; higher values converge contacts better. Raise this before raising `subSteps`. |
| `subSteps` | 1 | Splits one advance into multiple smaller physics steps. Useful for very fast motion or external timing loops; costs roughly linearly in CPU. |
| `positionIterations` | 4 | 3–6 typically enough; each iteration re-evaluates penetration beyond slop. |
| `positionCorrection` | 0.8 | Fraction of penetration corrected per position iteration; 0.5–0.8 is common. 0 disables position correction. |
| `penetrationSlop` | 0.005 | Small allowed overlap that prevents jitter; reduce for tighter stacks at the cost of more correction work. |
| `restitutionThreshold` | 0.5 | New/re-activated contacts approaching faster than this bounce; slower contacts are inelastic. Sustained resting contacts never receive restitution. |
| `fixedStep` / `maxSubSteps` | 1/60 s / 8 | Tune `maxSubSteps` to bound catch-up work on slow frames; excessive backlog is dropped with the fractional remainder kept. |
| `gridSize` | 50 | Spatial-hash cell size (default from `TLP2D.SpatialHashMap.DefaultGridSize`). Choose similar to typical body size: too small creates many cells per body, too large scans many candidates. |
| `maximumCells` | 100000 | Per-element cell-footprint safety cap (default from `TLP2D.SpatialHashMap.DefaultMaximumCells`). Raise it if legitimate giant bodies span more cells; lower it to catch misconfigured grid sizes early. |
| `broadphase` | `'hybrid'` | `'hybrid'` keeps static bodies in the spatial hash and dynamic/kinematic bodies in the dynamic AABB tree; `'hash'` and `'tree'` force a single structure. |
| Sleep settings | 0.05 / 0.05 / 0.25 s | Raise thresholds/time for more aggressive sleeping; lower them for responsive stacks that must stay awake. |
| Materials | see section 8 | Restitution = min of the two materials; friction = rule with the highest-priority combine mode. Drag damps dynamic bodies every step (exponential), helping settling. |

### Deterministic stepping

- For reproducible simulations, use `World.step(worldID, fixedDt)` (or call `World.tick` after `World.setFixedStep(worldID, nil)`) and avoid relying on wall-clock frame times. Body IDs are monotonic, contact caches and feature IDs are deterministic, and material iteration is registration-ordered.
- `World.tick` with default fixed stepping is deterministic for the same sequence of `deltaTime` inputs.
- Snapshot buffers from `Serializer.type == "Default"` are deterministic text; `LJBuffer` buffers are runtime-specific binaries.

### Runtime and sandbox notes

- Environment detection inspects the explicit environment argument (when supplied), then probes WOS script markers through `pcall`, LuaJIT, `_VERSION` (Lua versions and `Luau`). No top-level global writes or privileged library reads are needed, so the engine loads cleanly in restricted sandboxes. The compiled engine is verified to have zero global writes and only sandbox-whitelisted global reads.
- WOS/NecroDancer: use `dist/TinyLuaPhysics2D.lua` (UTF-8, LF, no BOM; loadable with `require` on Lua 5.1–5.5 and LuaJIT) as a drop-in `TinyLuaPhysics2D.lua` mod script. The WOS serializer backend uses `system.utils.serial.LJBuffer` when available; object finalizers use `system.utils.Proxy`.
- LuaJIT 2.1 uses `string.buffer` for the `LJBuffer` serializer backend when available; all other runtimes use the portable `Default` backend.
- Luau: the library sources stay in the Lua 5.1-compatible subset and run in Luau (tested with the `luau-web` WASM runtime). Luau has no `load`, `require`, `collectgarbage` or `bit`; the library uses none of them at runtime (the bytecode audit checks both standard and minified builds), and `Serializer.type` is `"Default"`. `TLP2D.Object` is true; when `newproxy` is available it is used for wrapper finalizers, otherwise table `__gc` is installed (note that `luau-web` never runs finalizers, so call `delete()` explicitly).
- LuaLS (sumneko.lua) understands all public types, fields and methods through the annotations in `dist/TinyLuaPhysics2D.lua`; `TLP2D.WorldID`, `TLP2D.BodyID`, `TLP2D.MaterialRef`, `TLP2D.ShapeData`, `TLP2D.ContactSnapshot` and related aliases are defined in the file.

### Known limitations

- No joints/constraints beyond contacts, the frictionless world boundary and gravity; no continuous collision detection (use smaller fixed steps or substeps for fast/small bodies); no collision layers/masks, sensors or collision callbacks/events.
- Position correction is linear + angular impulse-style position correction; extreme mass ratios and deep initial penetration may require more position/solver iterations or smaller substeps.
- The world boundary is frictionless and translational only. Use Static bodies for floors/walls that need friction, rotation or bounce.
- Serialization covers bodies and their state/shape/material name; it does not store world settings, sleep/awake state, contact caches, impulses, joints or custom application data. Restored bodies start awake; re-register custom materials by name before restoring.
- World settings, materials and predefined shapes are global registries/module tables; `Material.reset()` / `Shape.reset()` do not migrate existing bodies/worlds.

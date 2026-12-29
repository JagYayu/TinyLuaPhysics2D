# TinyLuaPhysics2D API Reference

**English** | [简体中文](API_ZhCn.md) · [README](../README.md) · [Benchmarks](BENCHMARKS.md) · [Changelog](CHANGELOG.md)

Reference for TinyLuaPhysics2D **1.1.0**. The library is a single pure-Lua file with no external dependencies. Every public module lives on the table returned by `require` (or the global `TLP2D` when the file is loaded directly).

## 1. Conventions and types

### Coordinates, units and shapes

- World coordinates are 2D values `(x, y)`. Units are arbitrary as long as one convention is used consistently (for example metres or tiles).
- Rotations and angular velocities are in radians and radians per second. Positive rotation rotates local +X toward +Y (counter-clockwise when +Y is up).
- Gravity is an acceleration in units/s². The engine does not assume a direction; `World.setGravity(worldID, 0, -9.8)` is a common choice.
- Circle shapes store a positive `radius`. Rectangles store full `width` and `height` centered on the collider/trigger origin (not half-extents). Polygons store convex vertices; input winding is normalized to counter-clockwise.
- Vertices and points are two-element arrays `{x, y}` (`v[1]`, `v[2]`). Collision helpers take **world-space** vertices; `setColliderShapePolygon` / `setTriggerShapePolygon` take **collider-local / trigger-local** vertices, which are then placed by the collider/trigger pose and its body pose.
- A collider or trigger has its own pose: `world pose = body pose + rotate(local offset, body rotation)`, then its own `localRotation` is added. Circles ignore rotation. The local transform defaults to `(0, 0, 0)`.
- Dynamic mass is `density × area`; static and kinematic bodies have infinite mass (`0, 0` returned for mass and inverse mass / inertia and inverse inertia). Rotational inertia is computed about the body origin.
- A **body** holds pose, motion, CCD flag and a list of attached **colliders** and **triggers**. A body itself has no shape or material. Only attached, shaped colliders take part in collisions. Triggers produce events but never affect motion.
- At least one body in a colliding pair must be Dynamic. Two bodies connected by a collider contact participate in the same sleeping island. Colliders attached to the same body never collide with each other or with triggers on the same body.

### Public types

| Type | Definition / meaning |
|---|---|
| `TLP2D.WorldID` | Positive integer identifying a live world; 0 marks a deleted OO wrapper. |
| `TLP2D.BodyID` | Positive, monotonic ID within one world; 0 marks a deleted OO wrapper. |
| `TLP2D.ColliderID` | Positive, monotonic ID within one world, independent of body IDs. |
| `TLP2D.TriggerID` | Positive, monotonic ID within one world, independent of body/collider IDs. |
| `TLP2D.MaterialID` | Positive ID returned by `Material.register`. |
| `TLP2D.MaterialName` | Unique, case-sensitive registered material name. |
| `TLP2D.MaterialData` | `id, name, density, restitution, staticFriction, dynamicFriction, frictionCombine, linearDrag, angularDrag`. |
| `TLP2D.MaterialRef` | `MaterialID | MaterialName | MaterialData` accepted by material functions. |
| `TLP2D.Vertex` | Point/vertex array `{x, y}`. |
| `TLP2D.ShapeType` | `TLP2D.Shape.Type`: `None = 0`, `Circle = 1`, `Rectangle = 2`, `Polygon = 3`, `Point = 4`, `Line = 5`, `Grid = 6`. |
| `TLP2D.ShapeData` | Circle radius (number), rectangle `{width, height}`, polygon `Vertex[]`, or `0` for no shape. |
| `TLP2D.BodyType` | `TLP2D.Body.Type`: `Static = 1`, `Kinematic = 2`, `Dynamic = 3`. |
| `TLP2D.FrictionCombineMode` | `TLP2D.Material.FrictionCombine`: `Average = 1`, `Minimum = 2`, `Maximum = 3`, `Multiply = 4`. |
| `TLP2D.LayerMask` | Integer bitmask (bits 0–31), or hybrid table `{ [0] = bits, "LayerName", LayerName = true, ... }` for named layers (ID 33+). |
| `TLP2D.ContactPoint` | Debug point: `x, y, depth, featureID, normalImpulse, tangentImpulse`. |
| `TLP2D.ContactSnapshot` | Debug contact: `colliderID1, colliderID2, bodyID1, bodyID2, normalX, normalY, depth, pointCount, solve, points`. |
| `TLP2D.PointContact` | `{count, list}`; each slot `{x, y}`, `count` is 0 or 1. |
| `TLP2D.PolygonContact` | `{count, list}`; each point `{x, y, featureID, depth}`. |

### Validation and ownership

- Numeric setters validate finite numbers and documented domains (`> 0`, `[0, 1]`, ...). Invalid input raises and leaves state unchanged.
- Functions that operate on a world/body/collider/trigger/material raise if the ID or reference does not exist. Non-throwing checks: `World.exists`, `World.hasBody`, `World.containsCollider`, `World.containsTrigger`, `Material.contains`, `Layer.contains`, OO `:exists()`.
- Getters return numbers or detached copies of tables/vertices/masks; mutating returned data never changes engine state.
- IDs are monotonic within a world. `clearBodies` clears entities without resetting the latest-ID counters. Restoring a snapshot applies the snapshot's counters and IDs.
- Destroyed/cleared entities invalidate related OO wrappers on next access; their methods raise through the functional API.

## 2. TLP2D top-level fields

| Field | Type | Description |
|---|---|---|
| `TLP2D.version` | string | Library semantic version, currently `"0.11.3"`. |
| `TLP2D.Object` | boolean | True when the OO API is available (all supported runtimes). |
| `TLP2D.Vector` | table | Scalar vector math helpers (section 3). |
| `TLP2D.Utils` | table | Array/copy/codec utilities (section 4). |
| `TLP2D.DynAABBTree` | table | Dynamic AABB tree broadphase container (section 5). |
| `TLP2D.SpatialHashMap` | table | Uniform-grid spatial hash (section 6). |
| `TLP2D.Collision` | table | Low-level overlap, intersection and contact helpers (section 7). |
| `TLP2D.Material` | table | Material registry (section 8). |
| `TLP2D.Shape` | table | Shape enum and predefined polygon registry (section 9). |
| `TLP2D.Layer` | table | Collision/trigger layer registry (section 10). |
| `TLP2D.Body` | table | `Body.Type` enum (section 11). |
| `TLP2D.Joint` | table | `Joint.Type` enum (Distance/Revolute/Weld/Prismatic; section 14). |
| `TLP2D.Collider` | table | `Collider.DefaultMaterial` (section 11). |
| `TLP2D.Trigger` | table | Marker table for trigger types (section 11). |
| `TLP2D.Event` | table | Six global collision/trigger callbacks (section 12). |
| `TLP2D.Serializer` | table | `Serializer.type` and `Serializer.WorldFlags` (section 13). |
| `TLP2D.World` | table | Worlds, entities, forces, joints, solver settings, stepping, events support and serialization (section 14). |
| `TLP2D.WorldObject`, `BodyObject`, `ColliderObject`, `TriggerObject`, `JointObject` | tables | OO wrappers (section 15). |

## 3. TLP2D.Vector

Pure scalar helpers; none allocate tables. Vectors are passed as separate `x, y` numbers.

| Function | Returns | Description |
|---|---|---|
| `Vector.cross(x1, y1, x2, y2)` | number | 2D cross product z component `x1 * y2 - y1 * x2`. |
| `Vector.distance(x1, y1, x2, y2)` | number | Euclidean distance. |
| `Vector.dot(x1, y1, x2, y2)` | number | Dot product. |
| `Vector.magnitude(x, y)` | number | Euclidean length. |
| `Vector.normalize(x, y)` | `nx, ny` | Unit vector. Zero/non-finite input returns `Vector.normalizeFallback` (default `{1, 0}`). Rescaled to avoid overflow/underflow. |
| `Vector.squareDistance(x1, y1, x2, y2)` | number | Squared distance. |
| `Vector.squareMagnitude(x, y)` | number | Squared length. |
| `Vector.findClosestPointToSegment(x, y, x1, y1, x2, y2)` | `px, py, distSq` | Closest point on the segment and squared distance; zero-length segments return the endpoint. |

`TLP2D.Vector.normalizeFallback` is a `{x, y}` table returned for degenerate vectors; assign a new table to change it.

## 4. TLP2D.Utils

| Function | Returns | Description |
|---|---|---|
| `Utils.clamp(min, value, max)` | number | Clamp `value` into inclusive `[min, max]`. |
| `Utils.copyArray(list, depth?)` | table | Copy the array part; depth 0 (default) copies the outer array only, depth N copies nested tables up to N levels; shared references are preserved and cycles are handled. |
| `Utils.listFastRemoveFirst(list, value)` | integer? | Remove the first element `== value` in O(n) by moving the last element into its slot (order not preserved). |
| `Utils.serializeNumberArray(array)` | string | Encode a nested array of finite numbers as deterministic literal text (safe codec, never executes code). Sparse arrays, non-numbers and non-finite numbers raise. |
| `Utils.deserializeNumberArray(buffer)` | table | Parse and validate text from `serializeNumberArray`; returns a detached array. |
| `Utils.emptyFunction()` | — | Shared no-op callback. |
| `Utils.emptyTable` | table | Shared empty table whose new keys are ignored (used by empty iterators). |

## 5. TLP2D.DynAABBTree

Dynamic AABB tree (dynamic bounding-volume hierarchy) for 2D AABBs. Elements have monotonic integer IDs that are never reused, including after `clearElements`. Query lists are freshly allocated.

```lua
local Tree = TLP2D.DynAABBTree
local tree = Tree.new()
local id = tree:insertElement(-1, -1, 1, 1, { name = "box" })
local hits = tree:queryAABB(-2, -2, 2, 2)
for i = 1, #hits do print(hits[i].elementID, hits[i].customData.name) end
tree:removeElement(id)
```

| Method | Returns | Description |
|---|---|---|
| `DynAABBTree.new()` | tree | Create an empty tree. |
| `tree:addElement(customData)` | integer | Allocate an unplaced element ID with arbitrary payload. |
| `tree:insertElement(minX, minY, maxX, maxY, customData)` | integer | Allocate and place an element. Bounds must be finite; swapped min/max are normalized. |
| `tree:updateElement(elementID, minX?, minY?, maxX?, maxY?)` | boolean | Move an element; all four `nil` removes its placement while keeping the ID. `false` for an unknown ID. Invalid bounds raise atomically. |
| `tree:removeElement(elementID)` | boolean | Remove placement and free the ID. |
| `tree:containsElement(elementID)` | boolean | Whether the ID is allocated. |
| `tree:getElementBounds(elementID)` | `minX?, minY?, maxX?, maxY?` | Stored bounds, or all `nil` when absent/unplaced. |
| `tree:getElementCount()` | integer | Allocated elements, including unplaced. |
| `tree:getPlacedCount()` | integer | Placed elements. |
| `tree:getHeight()` | integer | Tree height in edges (0 when empty). |
| `tree:queryAABB(minX, minY, maxX, maxY)` | element[] | Fresh list of placed elements whose bounds overlap the query AABB (inclusive). Order unspecified. |
| `tree:clearElements()` | — | Remove all elements/nodes; IDs stay monotonic. |
| `tree:clearCaches()` | — | No-op for API symmetry. |
| `DynAABBTree.query(tree, minX, minY, maxX, maxY)` | element[] | Static alias for `tree:queryAABB(...)`. |

Element records have `elementID`, `customData`, `placed`, `minX/minY/maxX/maxY` (`nil` while unplaced). Worlds use this structure for dynamic/kinematic colliders in the default `hybrid` broadphase and for all colliders in `tree` mode.

## 6. TLP2D.SpatialHashMap

Uniform-grid spatial hash. Cell keys are exact strings derived from floored grid coordinates. Element IDs are monotonic and never reused (including after `clearElements`). A placement spanning more cells than the instance's `maximumCells` raises.

Public defaults `SpatialHashMap.DefaultGridSize = 50` and `SpatialHashMap.DefaultMaximumCells = 100000` are mutable; change them before creating hashes/worlds. Constructor arguments, `World.create(options)` and per-instance setters override them without mutating the defaults. Changing a default never changes existing instances.

| Method | Returns | Description |
|---|---|---|
| `SpatialHashMap.new(gridSize?, maximumCells?)` | map | Create an empty hash. `gridSize` positive finite; `maximumCells` positive integer. Defaults are read from the public defaults. |
| `map:addElement(customData)` | integer | Allocate an unplaced element ID. |
| `map:insertElement(minX, minY, maxX, maxY, customData)` | integer | Allocate and place an element (bounds validated, normalized). |
| `map:updateElement(elementID, minX?, minY?, maxX?, maxY?)` | boolean | Update placement; all four `nil` removes only the placement. Invalid bounds raise without changing state. |
| `map:removeElement(elementID)` | boolean | Remove the element and erase it from every occupied cell. |
| `map:containsElement(elementID)` | boolean | Whether the ID is allocated. |
| `map:getElementBounds(elementID)` | `minX?, minY?, maxX?, maxY?` | Stored bounds or all `nil`. |
| `map:getElementCount()` | integer | Allocated elements, including unplaced. |
| `map:queryAABB(minX, minY, maxX, maxY)` | element[] | Fresh deduplicated list of elements whose cells overlap the query. |
| `map:iterateGrid(gridX, gridY)` | iterator, list, index | Generic-for triple over elements in the given floored grid cell. |
| `map:iteratePosition(posX, posY)` | iterator, list, index | Same for the cell containing a world position. |
| `map:getGridSize()` | number | Current cell size. |
| `map:setGridSize(gridSize)` | — | Change cell size and re-bucket all placements; new footprints are validated before mutation. |
| `map:getMaximumCells()` | integer | Per-element cell-footprint cap. |
| `map:setMaximumCells(maximumCells)` | — | Set the cap (positive integer); existing footprints are validated first and errors change nothing. |
| `map:reducePosition(x, y)` | `gridX, gridY` | `floor(x / gridSize), floor(y / gridSize)`. |
| `map:unwrapPosition(gridX, gridY)` | `posX, posY` | `gridX * gridSize, gridY * gridSize`. |
| `map:hashGrid(gridX, gridY)` | string | Exact collision-free cell key (coordinates need not be pre-floored). |
| `map:hashPosition(posX, posY)` | string | Key of the cell containing the position. |
| `map:clearElements()` | — | Remove all elements/buckets; IDs stay monotonic. |
| `map:clearCaches()` | — | Remove empty grid buckets left in the cell map. |

Element records have `elementID`, `customData`, `minX`, `minY`, `maxX`, `maxY`. Worlds use this structure for static colliders in `hybrid` mode and all colliders in `hash` mode.

## 7. TLP2D.Collision

Low-level helpers. All polygon helpers take world-space convex polygons as `Vertex[]` arrays and do not mutate inputs. Checks/intersections use **strict overlap**: shapes that only touch at an edge or point are not colliding. Malformed polygons (fewer than 3 vertices, zero area, non-finite coordinates) are non-colliding and return `count = 0` from contact helpers.

| Function | Returns | Description |
|---|---|---|
| `Collision.checkAABB(aabb1, aabb2)` | boolean | Strict overlap of two `{minX, minY, maxX, maxY}` boxes. |
| `Collision.checkCircleWithCircle(x1, y1, r1, x2, y2, r2)` | boolean | Strict overlap of two circles with positive radii. |
| `Collision.intersectCircleWithCircle(x1, y1, r1, x2, y2, r2)` | `depth?, nx, ny` | Penetration depth and unit normal pointing **circle 1 -> circle 2**; `nil, 0, 0` when separated/touching/invalid. |
| `Collision.checkPolygonWithPolygon(vertices1, vertices2)` | boolean | SAT strict-overlap test for two convex polygons. |
| `Collision.intersectPolygonWithPolygon(x1, y1, vertices1, x2, y2, vertices2)` | `depth?, nx, ny` | SAT depth and normal **polygon 1 -> polygon 2**; reference positions break orientation ties. |
| `Collision.intersectPolygonWithCircle(vertices1, x2, y2, r2)` | `depth?, nx, ny` | Polygon-circle depth and normal **polygon -> circle**. A centre inside the polygon is pushed out through the nearest boundary point. |
| `Collision.contactCircleWithCircle(x1, y1, r1, x2, y2)` | `PointContact` | One point on circle 1's boundary toward circle 2's centre; overlap not checked. |
| `Collision.contactPolygonWithPolygon(vertices1, vertices2)` | `PolygonContact` | Fresh clipped contacts for two convex polygons (contained vertices + edge intersections, at most two tangent extremes). Points are `{x, y, featureID, depth}`; `depth` is the overlap along the separating normal and is computed for each point. |
| `Collision.contactPolygonWithCircle(vertices1, x2, y2)` | `PointContact` | Closest polygon boundary point to the circle centre; `count = 0` for malformed/empty polygons; overlap not checked. |

## 8. TLP2D.Material

Registers physical materials. Registration order determines IDs. Eight built-ins are created by `Material.reset()` at load time:

| ID | Name | Density | Restitution | Static friction | Dynamic friction | Combine | Linear drag | Angular drag |
|---|---|---|---|---|---|---|---|---|
| 1 | Glass | 2.5 | 0.1 | 0.3 | 0.25 | Average | 0.06 | 0.02 |
| 2 | Ice | 0.9 | 0.05 | 0.05 | 0.01 | Average | 0.03 | 0.01 |
| 3 | Lead | 11.3 | 0.05 | 0.3 | 0.28 | Average | 0.03 | 0.05 |
| 4 | Plastic | 1.2 | 0.4 | 0.4 | 0.35 | Average | 0.12 | 0.06 |
| 5 | Rubber | 1.1 | 0.8 | 0.9 | 0.75 | Average | 0.3 | 0.2 |
| 6 | Steel | 7.8 | 0.03 | 0.35 | 0.30 | Average | 0.06 | 0.03 |
| 7 | Stone | 2.4 | 0.1 | 0.45 | 0.40 | Average | 0.15 | 0.04 |
| 8 | Wood | 0.6 | 0.3 | 0.5 | 0.45 | Average | 0.25 | 0.08 |

Wood (ID 8) is the initial default material. `TLP2D.Collider.DefaultMaterial` mirrors the default material ID (0 when no default exists) and is used when a collider with a shape is created. Exact built-in values can be inspected with the getters; read them at runtime if a value matters.

| Function | Returns | Description |
|---|---|---|
| `Material.register(name, density, restitution, staticFriction, dynamicFriction, frictionCombine, linearDrag, angularDrag)` | `MaterialID` | Validate and register a material; duplicate names raise. `density > 0`; restitution/frictions in `[0, 1]`; `frictionCombine` one of 1–4; drags finite `>= 0`. |
| `Material.contains(materialRef)` | boolean | Whether the ID, name or record refers to a registered material. |
| `Material.getDefaultMaterial()` | `MaterialData?` | Copy of the current default material, or `nil`. |
| `Material.setDefaultMaterial(material)` | — | Set the default (ID/name/record), validating first; updates `Collider.DefaultMaterial`. |
| `Material.getID(materialRef)` / `getName` / `getDensity` / `getRestitution` / `getStaticFriction` / `getDynamicFriction` / `getFrictionCombine` / `getLinearDrag` / `getAngularDrag` | value | Property accessors; each accepts a material reference and raises for unknown materials. |
| `Material.iterate()` | iterator, list, index | Generic-for triple over detached copies of all registered material records. |
| `Material.count()` | integer | Number of registered materials. |
| `Material.reset(withoutDefaultMaterials?)` | — | Re-register the eight built-ins and reset the registry. When `withoutDefaultMaterials == true`, register nothing: registry is empty, default material becomes nil, `Collider.DefaultMaterial` becomes 0, IDs restart at 1 on later registration. |
| `Material.serialize()` | string | Versioned literal `{version = 1, materials = {...}, defaultMaterial = name | false}` containing all materials in registration order and the current default name. |
| `Material.deserialize(buffer)` | — | Parse and **merge** a material snapshot: existing IDs/names must agree (including properties) or the call raises without changes; new IDs/names are added preserving their snapshot IDs/properties and `latestID` advances. If the current world has no default material and the snapshot carries one, it is adopted (and `Collider.DefaultMaterial` updated); otherwise the current default is kept. Identical records are idempotent. Errors start with `cannot deserialize materials:`. |

Friction combine rule between two materials uses the highest enum priority: `Multiply (4) > Maximum (3) > Minimum (2) > Average (1)`; restitution uses the larger value. Changing the default material does not retrofit existing colliders.

```lua
local clayID = TLP2D.Material.register("Clay", 1.8, 0.05, 0.6, 0.5, TLP2D.Material.FrictionCombine.Average, 0.2, 0.1)
TLP2D.Material.getDefaultMaterial()
```

**Worlds without materials**　After `Material.reset(true)`, new shaped colliders can have material ID 0. Every attached, shaped collider needs a valid material before stepping, including Static and Kinematic colliders. Register a material and assign it to each existing collider with `World.setColliderMaterial(w, colliderID, material)`. Changing the default affects future creation only. Coordinate resets across worlds sharing a registry because reused numeric IDs can refer to different materials.

## 9. TLP2D.Shape

| Field / function | Returns | Description |
|---|---|---|
| `Shape.Type` | `ShapeType` enum | `None = 0`, `Circle = 1`, `Rectangle = 2`, `Polygon = 3`, `Point = 4`, `Line = 5`, `Grid = 6`. |
| `Shape.predefinePolygon(name, vertices)` | `integer` | Register a named reusable convex polygon. `name` must be a unique non-empty string; vertices are validated (at least 3 distinct points, finite, non-zero area, convex, collinear allowed), cloned and normalized counter-clockwise. Returns a monotonic predefined-polygon ID. |
| `Shape.getPredefinedPolygonVertices(predefPolygon)` | `Vertex[]` | Detached copy of the vertices for a predefined ID or name. |
| `Shape.predefineGrid(name, rows, cols, cells)` | `integer` | Register a named reusable solid/empty grid. `name` unique non-empty string; `rows`/`cols` positive integers with `rows * cols <= 65536`; `cells` is a contiguous array of `rows * cols` booleans in row-major order, top row first. Returns a monotonic predefined-grid ID. |
| `Shape.getPredefinedGridDimensions(predefGrid)` | `rows, cols` | Dimensions for a predefined grid ID or name. |
| `Shape.getPredefinedGridCells(predefGrid)` | `boolean[]` | Detached copy of the row-major solid flags. |
| `Shape.reset()` | — | Clear all predefined polygons and grids and reset both ID counters. |
| `Shape.serialize()` | string | Versioned literal `{version = 1, polygons = {{id, name, vertices}, ...}, grids = {{id, name, rows, cols, cells}, ...}}` sorted by ID; `grids` is optional in older snapshots. |
| `Shape.deserialize(buffer)` | — | Parse and validate the whole snapshot (predefined polygons and Grid definitions), then **merge**; existing IDs/names must agree with identical normalized data or the call raises atomically without changing the registry (`cannot deserialize shapes: ...`); new entries are appended preserving IDs. |

Predefined polygons can be passed directly as the polygon argument to `setColliderShapePolygon` / `setTriggerShapePolygon` (by name or ID), as well as to `Shape.getPredefinedPolygonVertices`.

Predefined grids can be passed by name or ID to `setColliderShapePredefinedGrid` / `setTriggerShapePredefinedGrid`. Inline grid payloads are `{width, height, rows, cols, cells}`; every cell has size `width / cols` × `height / rows`. `true` cells collide/trigger, `false` cells are empty. Mass = material density × solid cell area; inertia sums each solid cell's area moment about the collider origin. Each solid cell behaves as an independent convex block; a Grid is axis-aligned in collider-local space.

## 10. TLP2D.Layer

Named collision/trigger layers. The first 32 registered layers map to bits 0–31 (mask `2^(id-1)`). Layers ID 33 and above are named-only layers stored in hybrid masks. Registration is global per Lua state; layer IDs are assigned sequentially and are not reset by `Layer.reset` until that function is called (which restarts IDs at 1).

| Function | Returns | Description |
|---|---|---|
| `Layer.register(layerName)` | `integer` | Register a unique non-empty layer name; returns its positive ID. Duplicate names raise. |
| `Layer.getCount()` | integer | Number of registered layers. |
| `Layer.getNames()` | `string[]` | Detached array of names in ID order. |
| `Layer.contains(layerIDOrName)` | boolean | Whether a layer ID or name exists. |
| `Layer.getMask(layerIDOrName)` | `LayerMask` | Fresh layer mask: an integer for layers 1–32, or `{ [0] = 0, name, [name] = true }` for layers 33+. |
| `Layer.reset()` | — | Clear the registry (IDs restart at 1). Existing collider/trigger masks are left untouched and may become stale; hybrid filtering state is retained. |
| `Layer.serialize()` | string | Versioned literal `{version = 1, layers = {name1, ...}}`. |
| `Layer.deserialize(buffer)` | — | Parse and **merge** layer names: existing IDs/names must agree or it raises atomically; new trailing layers are appended in order preserving IDs. |

Layer masks can be assigned to colliders and triggers with `setColliderLayerMask` / `setTriggerLayerMask` (or `setColliderLayer` / `setTriggerLayer` for a layer's default mask). Two colliders can contact only when their masks overlap: collider A's mask contains at least one of collider B's layers and vice versa (`A` contains a layer of `B` and `B` contains a layer of `A`). The default mask is the integer `0xFFFFFFFF` (all 32 bit layers). As long as every mask is an integer and no string layer has been used, dispatch uses a pure integer fast path; once any hybrid mask/string layer is used, all filtering uses the hybrid path.

```lua
local ground = TLP2D.Layer.register("Ground")   -- ID 1
local player = TLP2D.Layer.register("Player")   -- ID 2
TLP2D.World.setColliderLayerMask(worldID, floorCollider, TLP2D.Layer.getMask(ground))
TLP2D.World.setColliderLayer(worldID, playerCollider, player)
```

Bit operations use `bit32` when available (including Luau), then LuaJIT/5.2 `bit`, with a pure-Lua fallback; no global bit libraries are required.

## 11. Bodies, Colliders and Triggers

- `Body.Type`: `Static = 1`, `Kinematic = 2`, `Dynamic = 3`.
- Static and Kinematic bodies have infinite mass; Kinematic integrates its prescribed velocity/angular velocity without drag and is never moved by collisions/gravity; Static never integrates. Dynamic bodies apply gravity, drag, collisions and sleep.
- Creating a body creates only a body: pose `(0, 0)`, rotation `0`, velocity `(0, 0)`, angular velocity `0`, CCD `false`, awake. Add colliders/triggers and attach them to bodies with `setColliderBody` / `setTriggerBody`.
- Collider/trigger poses are body-local. `setColliderShape*`: circle radius > 0; rectangle full width/height > 0; polygon accepts a collider-local/trigger-local vertex list, a predefined polygon name, or a predefined polygon ID; vertices are validated (same rules as `Shape.predefinePolygon`), cloned and normalized counter-clockwise.
- An unbound collider/trigger does not take part in collisions, events, mass, AABBs (returns 0,0,0,0) or broadphase placement. Attaching/rebinding, local transform changes and shape changes recompute transforms/caches; collider changes clear contacts involving that collider and wake relevant bodies.
- Moving or rotating a body updates attached colliders/triggers on the next transform refresh. `World.setBodyPosition/Rotation` clear cached contacts for that body.
- Attached colliders on one body do not self-collide. Colliders of different bodies collide when at least one body is Dynamic and layer masks allow it. Triggers never collide with bodies/colliders physically.
- `TLP2D.Collider.DefaultMaterial` is the material ID used for new shaped colliders (0 when none). Set collider material with `World.setColliderMaterial` (ID, name or record).

## 12. TLP2D.Event

Eight global callbacks (shared by every world) with no-op defaults. Assign a function to enable; assign `nil`, a non-function or `TLP2D.Event`'s original no-op to disable. Callbacks run after each physics substep finishes (after sleeping update), once per substep, from `World.step`/`World.tick`.

| Field | Signature | Fired when |
|---|---|---|
| `Event.colliderBegin` | `(worldID, bodyID1, colliderID1, bodyID2, colliderID2)` | A collider pair becomes active (persistent contact exists). |
| `Event.collider` | same | Pair remains active (stay); once per substep. |
| `Event.colliderEnd` | same | Pair was active previously and is no longer colliding. |
| `Event.triggerBegin` | `(worldID, triggerBodyID, triggerID, otherBodyID, colliderID)` | A collider starts overlapping a trigger. |
| `Event.trigger` | same | Overlap remains active (stay); once per substep. |
| `Event.triggerEnd` | same | Overlap ended. |
| `Event.bodyAwake` | `(worldID, bodyID)` | A Dynamic body transitions from asleep to awake. |
| `Event.bodySleep` | `(worldID, bodyID)` | A Dynamic body transitions from awake to asleep. |

- Collider event pairs use canonical order `colliderID1 < colliderID2`; arguments identify the bodies owning each collider (`bodyID1, colliderID1, bodyID2, colliderID2`).
- Trigger events identify the trigger's owning body first (`triggerBodyID, triggerID`) and the other body/collider second. Only trigger-vs-collider pairs generate trigger events: trigger-trigger and same-body pairs are ignored.
- Overlaps are persistent: begin fires once when the pair starts, stay each substep while it persists, end once when it stops. Detection uses collider/trigger layer masks and strict shape overlap. Sleeping bodies are still tested.
- By default `collider` and `trigger` stay callbacks are suppressed for a pair when no Dynamic body involved is awake (begin/end and pair tracking are unchanged); stay resumes after wake without a duplicate begin. Call `World.setSleepingStayEvents(worldID, true)` to receive stay events for sleeping pairs as well (pre-0.12 behavior). `bodyAwake`/`bodySleep` are queued on the transition and dispatched at the same end-of-substep point as collision events (visible on the next `step`/`tick`), before collider/trigger events; transitions queued inside callbacks are drained in the same substep. Only Dynamic bodies emit these two events.
- Callback queues are snapshots for the current substep. Callbacks may safely mutate worlds (destroy entities, clear, reset event state, deserialize); queued entries for entities that no longer exist or no longer match their recorded bindings are skipped, and resetting the world's event state stops remaining dispatches of that step. Errors raised by callbacks propagate to the caller of `step`/`tick`.
- `World.clearBodies` and `World.deserialize` reset per-world event pair state silently (no end events); previously active pairs will fire `begin` again if they re-form.
- Trigger detection uses attached, shaped triggers against attached, shaped colliders. Unbound/shapeless entities and entities attached to the same body never fire.

```lua
TLP2D.Event.colliderBegin = function(worldID, body1, collider1, body2, collider2)
	print("hit", worldID, body1, collider1, body2, collider2)
end
TLP2D.Event.colliderEnd = function(worldID, body1, collider1, body2, collider2)
	print("separated", collider1, collider2)
end
```

## 13. TLP2D.Serializer

`TLP2D.Serializer` exposes two public fields:

- `Serializer.type`: `"LJBuffer"` on LuaJIT 2.1 when `string.buffer` is available, on LuaJIT-WOS with `require("system.utils.serial.LJBuffer")`, and otherwise `"Default"`. The Default backend is a safe deterministic Lua-literal codec that never calls `load`/`loadstring`; it parses with depth limits and validates the whole snapshot.
- `Serializer.WorldFlags`: `{ World = 1, Bodies = 2, Colliders = 4, Triggers = 8, Joints = 16, All = 31 }`, used by `World.serialize`/`World.deserialize`; the default is `All` (31).

World snapshot format (version 3; both backends encode the same logical structure, and version-2 snapshots without joints are still accepted):

```lua
{
	version = 3, flags = 31,
	latestBodyID = 0, latestColliderID = 0, latestTriggerID = 0, latestJointID = 0,
	world = { velocityIterations, positionIterations, positionCorrection, penetrationSlop,
		restitutionThreshold, subSteps, fixedStep = true/false, maxSubSteps, accumulator,
		gravityX, gravityY, sleepingEnabled, sleepLinearThreshold, sleepAngularThreshold,
		sleepTimeThreshold, boundary = {minX, minY, maxX, maxY} or omitted,
		gridSize, maximumCells, broadphase = "hybrid" },
	bodies = { { id, bodyType, x, y, vx, vy, rotation, angularVelocity, ccd, awake, sleepTime }, ... },
	colliders = { { id, bodyID, localX, localY, localRotation, shape, shapeData,
		material = "Wood" or 0, layerMask = integer|hybrid table, serializable = true }, ... },
	triggers = { { id, bodyID, localX, localY, localRotation, shape, shapeData,
		layerMask = ..., serializable = true }, ... },
	joints = { { id, type, bodyID1, bodyID2, collideConnected,
		localAnchor1X, localAnchor1Y, localAnchor2X, localAnchor2Y,
		minLength, maxLength, referenceAngle, limitEnabled, lowerAngle, upperAngle,
		motorEnabled, motorSpeed, maxMotorTorque, localAxisX, localAxisY,
		referenceTranslation, lowerTranslation, upperTranslation, maxMotorForce }, ... },
}
```

- Only serializable entities (default true; `serializable = false` excludes them) are written. Colliders/triggers are stored by material **name** (0 only for a shapeless collider). Custom materials, predefined polygon names and layer names are not embedded inside the world snapshot: register/merge them first (`Material.deserialize`, `Shape.deserialize`, `Layer.deserialize` or their registration APIs).
- When exporting bodies together with dependent sections, `World.serialize` rejects colliders, triggers and joints referencing excluded bodies. Exclude those dependents as well. When exporting child sections alone, the destination must already contain matching bodies.
- `World.serialize(worldID, flags?)` writes only the sections selected by `flags` (default 31, all). `World.deserialize(worldID, buffer, flags?)` requires the snapshot to contain every bit requested in `flags`; omitted `flags` uses the snapshot's own flags. If `Joints` (16) is omitted from a restore, existing live joints are preserved and validated against the restored bodies (following the collider/trigger convention); if the bodies they reference were removed the restore fails atomically. Pending forces and torques are transient and are never serialized. Joint IDs remain monotonic across restore.

## 14. TLP2D.World

### Defaults and constants

| Constant | Default | Meaning |
|---|---|---|
| `World.DefaultVelocityIterations` | 8 | Velocity solver iterations per physics substep (8–12 recommended for stacks). |
| `World.DefaultSubSteps` | 1 | Physics substeps per `step`/fixed tick. |
| `World.DefaultFixedTimeStep` | 1/60 | Default fixed tick length (seconds). |
| `World.DefaultMaxSubSteps` | 8 | Maximum fixed steps per `tick` call. |
| `World.DefaultSleepLinearThreshold` | 0.05 | Linear speed threshold (units/s). |
| `World.DefaultSleepAngularThreshold` | 0.05 | Angular speed threshold (rad/s). |
| `World.DefaultSleepTimeThreshold` | 0.25 | Continuous low-motion time (seconds). |
| `World.DefaultPositionIterations` | 4 | Position correction iterations per substep. |
| `World.DefaultPositionCorrection` | 0.8 | Fraction of corrected penetration per position iteration. |
| `World.DefaultPenetrationSlop` | 0.005 | Tolerated penetration depth. |
| `World.DefaultRestitutionThreshold` | 0.5 | Minimum approach speed for restitution. |

### Lifecycle and options

| Function | Returns | Description |
|---|---|---|
| `World.create(options?)` | `WorldID` | Create a world. `options` may contain `gridSize` (positive finite) and/or `maximumCells` (positive integer); unknown keys or invalid values raise before a world ID is allocated. Defaults come from the `SpatialHashMap` public defaults. Defaults: velocity iterations 8, subSteps 1, fixedStep 1/60, maxSubSteps 8, accumulator 0, gravity 0,0, sleeping enabled with 0.05/0.05/0.25, position iterations 4, correction 0.8, slop 0.005, restitution threshold 0.5, broadphase `'hybrid'`, no boundary. |
| `World.destroy(worldID)` | — | Destroy a world. Raises if the world was never created or already destroyed. |
| `World.exists(worldID)` | boolean | Whether the world ID is live. |
| `World.clearBodies(worldID)` | — | Destroy all bodies, colliders, triggers, contacts, event pair state and broadphase placements. Latest IDs are kept monotonic. |

### Bodies

| Function | Returns | Description |
|---|---|---|
| `World.createStaticBody(worldID)` / `createKinematicBody` / `createDynamicBody` | `BodyID` | Create an empty body at `(0, 0)`, rotation 0, velocities 0, CCD false, awake. Add colliders/triggers separately. |
| `World.destroyBody(worldID, bodyID)` | — | Destroy a body and cascade-destroy its attached colliders and triggers. |
| `World.hasBody(worldID, bodyID)` | boolean | Whether a live body exists. |
| `World.getBodyType(worldID, bodyID)` | `BodyType` | Static (1), Kinematic (2), Dynamic (3). |
| `World.iterateBodyIDs(worldID)` | iterator, list, index | Generic-for triple over live body IDs in creation order. Use `for _, bodyID in World.iterateBodyIDs(worldID) do` (the second value is the ID). |
| `World.iterateBodyPoses(worldID)` | iterator, worldID, 0 | Yields `index, bodyID, x, y, rotation, bodyType` in creation order. Positions use world units and angles use radians. Keep the list intact during iteration. |
| `World.getBodyPosition(worldID, bodyID)` | `x, y` | Position. |
| `World.setBodyPosition(worldID, bodyID, x, y)` | — | Teleport; clears cached contacts for that body and wakes bodies. |
| `World.changeBodyPosition(worldID, bodyID, dx, dy)` | — | Translate by `(dx, dy)`. |
| `World.getBodyRotation(worldID, bodyID)` | number | Rotation in radians. |
| `World.setBodyRotation(worldID, bodyID, rotation)` | — | Set rotation; clears cached contacts for that body. |
| `World.changeBodyRotation(worldID, bodyID, delta)` | — | Add rotation. |
| `World.getBodyVelocity(worldID, bodyID)` | `vx, vy` | Linear velocity. |
| `World.setBodyVelocity(worldID, bodyID, vx, vy)` | — | Set linear velocity. |
| `World.changeBodyVelocity(worldID, bodyID, dvx, dvy)` | — | Add to linear velocity. |
| `World.getBodyAngularVelocity(worldID, bodyID)` | number | Angular velocity. |
| `World.setBodyAngularVelocity(worldID, bodyID, av)` | — | Set angular velocity. |
| `World.changeBodyAngularVelocity(worldID, bodyID, delta)` | — | Add angular velocity. |
| `World.getBodyCCD(worldID, bodyID)` | boolean | CCD flag. |
| `World.setBodyCCD(worldID, bodyID, enabled)` | — | Enable/disable CCD for this body (boolean, default false). Effective for Dynamic and Kinematic bodies and applies to all attached shaped colliders; Static bodies do not use CCD and the setter raises `static bodies cannot use CCD`. |
| `World.getBodyAABB(worldID, bodyID)` | `minX, minY, maxX, maxY` | Union world-space AABB of attached shaped colliders; `0, 0, 0, 0` when there are none. |
| `World.getBodyMass(worldID, bodyID)` | `mass, inverseMass` | Dynamic mass from collider densities × areas; `0, 0` for Static/Kinematic or bodies without shaped colliders. Raises for a Dynamic shaped collider without a valid material. |
| `World.getBodyAngularMass(worldID, bodyID)` | `angularMass, inverseAngularMass` | Rotational inertia about the body origin; `0, 0` for Static/Kinematic. |
| `World.getBodySerializable(worldID, bodyID)` / `setBodySerializable(worldID, bodyID, serializable)` | boolean / — | Whether the body is included in `World.serialize`. |

Position/rotation/velocity/CCD/material/shape/body-binding setters wake the affected Dynamic body (or all Dynamic bodies when applied to a Static/Kinematic body).

### Forces and impulses

| Function | Returns | Description |
|---|---|---|
| `World.applyForce(worldID, bodyID, forceX, forceY)` | — | Accumulate a world-space force on a Dynamic body (no-op after validation for Static/Kinematic). Nonzero force wakes the body and blocks sleep while pending. |
| `World.applyTorque(worldID, bodyID, torque)` | — | Accumulate a torque (angular impulse per second). Nonzero torque wakes the body. |
| `World.applyForceAtPoint(worldID, bodyID, forceX, forceY, pointX, pointY)` | — | Accumulate force and the torque from its world-space application point: `(pointX - x) * forceY - (pointY - y) * forceX`. |
| `World.applyImpulse(worldID, bodyID, impulseX, impulseY)` | — | Immediately add linear impulse (`dv = impulse * inverseMass`). Nonzero impulse wakes the body. |
| `World.applyAngularImpulse(worldID, bodyID, angularImpulse)` | — | Immediately add angular velocity (`dw = angularImpulse * inverseAngularMass`). Nonzero impulse wakes the body. |
| `World.applyImpulseAtPoint(worldID, bodyID, impulseX, impulseY, pointX, pointY)` | — | Apply linear and angular impulse immediately at a world-space point. |
| `World.clearBodyForces(worldID, bodyID)` | — | Clear pending force and torque on one body. |
| `World.clearForces(worldID)` | — | Clear pending force and torque on every body in the world. |
| `World.getBodyForce(worldID, bodyID)` | `forceX, forceY` | Pending accumulated force (zero for Static/Kinematic). |
| `World.getBodyTorque(worldID, bodyID)` | number | Pending accumulated torque. |

Every physics substep integrates accumulated forces and torques. Ordinary `tick` retains them through its last fixed step. Passing `beforeStep` consumes inputs separately per fixed step. `step` consumes inputs once. Calls that do not advance retain pending inputs. Consumed forces clear before final substep events, so forces added by an event reach the next integration. Impulses act immediately. Snapshots omit pending forces and torques. Arguments must be finite. Non-Dynamic bodies ignore forces.

### Joints and constraints

`TLP2D.Joint.Type` contains `Distance = 1` (rigid rod or min/max rope), `Revolute = 2` (hinge with limits and motor), `Weld = 3` (locks relative position and angle) and `Prismatic = 4` (slider along one axis with limits and motor). Joints connect two distinct bodies, or one body to a fixed world anchor when the other body ID is `nil` or `0`.

| Function | Returns | Description |
|---|---|---|
| `World.createJoint(worldID, jointType, bodyID1, bodyID2, options?)` | `jointID` | Create a joint with a monotonic ID. At least one endpoint must be a body; endpoints must be distinct; both `nil`/`0` is rejected. Anchors are supplied in **world coordinates** and converted to body-local coordinates; body-side anchors default to the body origin, world-side anchors are required. `collideConnected` defaults to `false`. |
| `World.destroyJoint(worldID, jointID)` | — | Destroy a joint; wakes connected bodies. |
| `World.hasJoint(worldID, jointID)` | boolean | Whether a live joint exists. |
| `World.getJointType(worldID, jointID)` | `JointType` | Joint type enum. |
| `World.iterateJointIDs(worldID)` | iterator, list, index | Generic-for triple over live joint IDs (`for _, jointID in World.iterateJointIDs(worldID) do`). |
| `World.getJointBodies(worldID, jointID)` | `bodyID1, bodyID2` | Connected body IDs; `0` denotes the world. |
| `World.getJointAnchor1/2(worldID, jointID)` | `x, y` | Current world-space anchor positions. |
| `World.getJointCollideConnected(worldID, jointID)` / `setJointCollideConnected(worldID, jointID, boolean)` | boolean / — | Whether colliders of the two connected bodies may still collide. Setting `false` drops cached contacts for the pair. |

Options accepted by `World.createJoint`:

- Common: `anchor1X`, `anchor1Y`, `anchor2X`, `anchor2Y` (finite world coordinates; paired), `collideConnected` (boolean, default `false`).
- **Distance**: `length` (non-negative fixed rod length) OR `minLength`/`maxLength` (non-negative; `maxLength` required when `minLength` is given, `minLength <= maxLength`); supplying `length` together with `minLength`/`maxLength` is rejected. With no length options the current anchor distance is used. Give only `maxLength` for a rope (`minLength` defaults to 0).
- **Revolute**: `enableLimit` (default false), `lowerAngle`/`upperAngle` (radians relative to the creation pose, `lowerAngle <= upperAngle`, defaults 0), `enableMotor` (default false), `motorSpeed` (rad/s, default 0), `maxMotorTorque` (non-negative, default 0).
- **Weld**: locks both relative translation and relative angle at the creation pose.
- **Prismatic**: `axisX`/`axisY` (world-space direction, both or none; normalized; default `1, 0`; zero length rejected; stored in body1's local frame), `enableLimit` (default false), `lowerTranslation`/`upperTranslation` (defaults 0, `lowerTranslation <= upperTranslation`), `enableMotor` (default false), `motorSpeed` (default 0), `maxMotorForce` (non-negative, default 0). Translation is 0 at creation.

| Function | Returns | Description |
|---|---|---|
| `World.getDistanceJointLimits(worldID, jointID)` / `setDistanceJointLimits(worldID, jointID, minLength, maxLength)` | `minLength, maxLength` / — | Distance constraints; equal values form a rigid rod, a range forms a rope/limit. |
| `World.getRevoluteJointReferenceAngle(worldID, jointID)` | number | Relative reference angle captured at creation. |
| `World.getRevoluteJointAngle(worldID, jointID)` | number | Current joint angle relative to the reference angle. |
| `World.getRevoluteJointLimitEnabled` / `setRevoluteJointLimitEnabled(worldID, jointID, boolean)` | boolean / — | Angle-limit switch. |
| `World.getRevoluteJointLimits` / `setRevoluteJointLimits(worldID, jointID, lowerAngle, upperAngle)` | `lowerAngle, upperAngle` / — | Angle limits in radians (relative); `lowerAngle <= upperAngle`. |
| `World.getRevoluteJointMotorEnabled` / `setRevoluteJointMotorEnabled(worldID, jointID, boolean)` | boolean / — | Revolute motor switch. |
| `World.getRevoluteJointMotor` / `setRevoluteJointMotor(worldID, jointID, motorSpeed, maxMotorTorque)` | `motorSpeed, maxMotorTorque` / — | Motor target angular speed (rad/s) and non-negative torque limit. |
| `World.getPrismaticJointAxis(worldID, jointID)` | `axisX, axisY` | Current world-space slider axis. |
| `World.getPrismaticJointTranslation(worldID, jointID)` | number | Current translation along the axis relative to the creation pose. |
| `World.getPrismaticJointLimitEnabled` / `setPrismaticJointLimitEnabled(worldID, jointID, boolean)` | boolean / — | Translation-limit switch. |
| `World.getPrismaticJointLimits` / `setPrismaticJointLimits(worldID, jointID, lowerTranslation, upperTranslation)` | `lowerTranslation, upperTranslation` / — | Translation limits; `lowerTranslation <= upperTranslation`. |
| `World.getPrismaticJointMotorEnabled` / `setPrismaticJointMotorEnabled(worldID, jointID, boolean)` | boolean / — | Prismatic motor switch. |
| `World.getPrismaticJointMotor` / `setPrismaticJointMotor(worldID, jointID, motorSpeed, maxMotorForce)` | `motorSpeed, maxMotorForce` / — | Motor target linear speed and non-negative force limit. |

All setters validate their arguments before mutating the joint, wake connected Dynamic bodies and reset accumulated joint impulses. Type-specific accessors raise for the wrong joint type (for example `joint 3 is not a prismatic joint`). Joints participate in island connectivity and wake propagation; active motors block sleep, and moving Kinematic bodies wake jointed Dynamic bodies. Jointed pairs suppress collider-vs-collider contacts while `collideConnected` is false (triggers are unaffected). Destroying a body or clearing bodies cascades to its joints; joint IDs stay monotonic. See section 13 for the `Joints` serialization flag.


### Colliders

| Function | Returns | Description |
|---|---|---|
| `World.createCollider(worldID)` | `ColliderID` | Create an unbound, shapeless collider with local transform `(0,0,0)`, material `Collider.DefaultMaterial`, layer mask all bits (`0xFFFFFFFF`), serializable true. |
| `World.containsCollider(worldID, colliderID)` / `destroyCollider(worldID, colliderID)` | boolean / — | Existence check / remove collider and its contacts. |
| `World.iterateColliderIDs(worldID)` | iterator, list, index | Creation-order iteration (`for _, id in ...`). |
| `World.iterateColliderBounds(worldID)` | iterator, worldID, 0 | Yields `index, colliderID, minX, minY, maxX, maxY, bodyID, bodyType, shape, rotation` in creation order. Bounds and angle use world units and radians. Unattached colliders yield `nil` for body ID and type. Bounds and angle are zero for unattached or unshaped colliders. Keep the list intact during iteration. |
| `World.getColliderBody(worldID, colliderID)` | `BodyID?` | Attached body ID, or `nil` when unbound. |
| `World.setColliderBody(worldID, colliderID, bodyID?, localX?, localY?, localRotation?)` | — | Attach, rebind (nil detaches) and optionally update local transform; omitted transform components keep their values; all arguments validated before mutation. |
| `World.getColliderLocalPosition(worldID, colliderID)` / `setColliderLocalPosition(worldID, colliderID, x, y)` | `x, y` / — | Local offset. |
| `World.getColliderLocalRotation(worldID, colliderID)` / `setColliderLocalRotation(worldID, colliderID, rotation)` | number / — | Local rotation in radians. |
| `World.getColliderShape(worldID, colliderID)` | `ShapeType` | Shape type enum. |
| `World.getColliderShapeData(worldID, colliderID)` | `ShapeData` | Detached payload copy (radius number, `{width, height}`, vertex list, or `0`). |
| `World.setColliderShape(worldID, colliderID, shapeType, shapeData?)` | — | Set shape from `Shape.Type` + payload (radius, `{width, height}`, or vertices; omit payload for None). |
| `World.setColliderShapeCircle(worldID, colliderID, radius)` | — | Circle with radius > 0. |
| `World.setColliderShapeRectangle(worldID, colliderID, width, height)` | — | Centered rectangle, full width/height > 0. |
| `World.setColliderShapePolygon(worldID, colliderID, vertices)` | — | Convex polygon from collider-local vertices or a predefined polygon name/ID. |
| `World.setColliderShapeGrid(worldID, colliderID, width, height, rows, cols, cells)` | — | Centered grid block `width` × `height` with `rows` × `cols` equal cells (positive numbers/integers, `rows * cols <= 65536`, contiguous booleans); `cells` is copied. |
| `World.setColliderShapePredefinedGrid(worldID, colliderID, width, height, predefGrid)` | — | Grid using a predefined grid by name or ID and the given footprint size. |
| `World.getColliderGrid(worldID, colliderID)` | `width, height, rows, cols, cells` or `nil` | Detached grid payload when the shape is Grid. |
| `World.getColliderRadius(worldID, colliderID)` | number | Circle radius, else 0. |
| `World.getColliderVertices(worldID, colliderID)` | `Vertex[]` | Detached world-space vertices (4 rectangle, N polygon, 2 line endpoints, empty circle/point/shapeless/unbound). |
| `World.setColliderShapePoint(worldID, colliderID)` | — | Point shape (point mass) with payload `0`. |
| `World.setColliderShapeLine(worldID, colliderID, x1, y1, x2, y2)` | — | Zero-thickness line with collider-local endpoints and nonzero length. |
| `World.getColliderPoint(worldID, colliderID)` | `x, y` or `nil` | World-space point position when the shape is Point. |
| `World.getColliderLineEndpoints(worldID, colliderID)` | `x1, y1, x2, y2` or `nil` | World-space line endpoints when the shape is Line. |
| `World.getColliderShapeRadiusOrVertices(worldID, colliderID)` | number or `Vertex[]` | Radius for circles, else world-space vertices. |
| `World.getColliderAABB(worldID, colliderID)` | `minX, minY, maxX, maxY` | World-space AABB; `0, 0, 0, 0` when unbound/shapeless. |
| `World.getColliderMaterial(worldID, colliderID)` | `MaterialID` | Material ID (0 when none). |
| `World.setColliderMaterial(worldID, colliderID, materialRef)` | — | Set material by ID/name/record; unknown materials raise. |
| `World.getColliderLayer(worldID, colliderID)` | `LayerID?` | Registered layer whose default mask equals the current mask, or nil for a custom mask. |
| `World.setColliderLayer(worldID, colliderID, layerIDOrName)` | — | Set the mask to that layer's default mask. |
| `World.getColliderLayerMask(worldID, colliderID)` | `LayerMask` | Detached mask copy (integer or hybrid table). |
| `World.setColliderLayerMask(worldID, colliderID, layerMask)` | — | Validate and clone an integer or hybrid mask; clears contacts for the collider. |
| `World.getColliderSerializable(worldID, colliderID)` / `setColliderSerializable(worldID, colliderID, serializable)` | boolean / — | Snapshot inclusion. |

`World.setColliderShape` accepts the shape enum and a payload (circle radius, `{width, height}`, vertices, `0` for Point, `{x1, y1, x2, y2}` for Line, or `{width, height, rows, cols, cells}` for Grid); invalid type/payload raises and the existing shape stays. Shape, local position/rotation and collider-body changes clear contacts for the collider and wake affected sleeping Dynamic bodies (old/new AABB overlap and contact/joint islands) so stacked bodies cannot remain asleep after geometry edits. Point and Line are movable shapes: Point mass = density (inertia = mass × offset²), Line mass = density × length (inertia includes L²/12 plus center offset²). Point–Point, Point–Line and Line–Line never collide or trigger. Line-polygon contacts use a strict supporting-line separation test, per-contact depths relative to the selected polygon face and hysteresis on the prior normal to avoid corner false hits and jitter. CCD sweeping supports Point, Line and Grid colliders (zero-area Point/Line pairs still never collide). Triggers mirror the setters/getters as `setTriggerShapePoint`, `setTriggerShapeLine`, `getTriggerPoint`, `getTriggerLineEndpoints`, `setTriggerShapeGrid`, `setTriggerShapePredefinedGrid`, `getTriggerGrid`; trigger shapes use the same strict overlap rules.

### Triggers

Triggers mirror colliders without material or physics response. They support `createTrigger`, `containsTrigger`, `destroyTrigger`, `iterateTriggerIDs`, `getTriggerBody`/`setTriggerBody`, `getTriggerLocalPosition`/`setTriggerLocalPosition`, `getTriggerLocalRotation`/`setTriggerLocalRotation`, `getTriggerShape`, `getTriggerShapeData`, `setTriggerShape`, `setTriggerShapeCircle`, `setTriggerShapeRectangle`, `setTriggerShapePolygon`, `getTriggerRadius`, `getTriggerVertices`, `getTriggerShapeRadiusOrVertices`, `getTriggerAABB`, `getTriggerLayer`/`setTriggerLayer`, `getTriggerLayerMask`/`setTriggerLayerMask`, `getTriggerSerializable`/`setTriggerSerializable`, with identical semantics, validation and defaults (unbound, shapeless, all-bits mask); `setTriggerShapePolygon` accepts trigger-local vertices. Triggers generate `TLP2D.Event.trigger*` callbacks against colliders allowed by both masks. Trigger–trigger and same-body pairs are ignored. Destroying a body cascades to its triggers.

### Solver, timestep and gravity settings

| Function | Returns | Description |
|---|---|---|
| `World.getVelocityIterations(worldID)` | integer | Sequential-impulse velocity iterations per physics substep. |
| `World.setVelocityIterations(worldID, iterations)` | — | Positive values floored to >= 1; `<= 0` resets to 8; non-number/non-finite raises. |
| `World.getSubSteps(worldID)` / `setSubSteps(worldID, subSteps)` | integer / — | Equal physics substeps per `step` or fixed tick; positive floored >= 1; `<= 0` resets to 1. |
| `World.getPositionIterations(worldID)` / `setPositionIterations(worldID, iterations)` | integer / — | Position-correction iterations per substep; `<= 0` resets to 4. |
| `World.getPositionCorrection(worldID)` / `setPositionCorrection(worldID, correction)` | number / — | Fraction of penetration corrected per position iteration, `[0, 1]`. |
| `World.getPenetrationSlop(worldID)` / `setPenetrationSlop(worldID, slop)` | number / — | Tolerated penetration, finite `>= 0`. |
| `World.getRestitutionThreshold(worldID)` / `setRestitutionThreshold(worldID, threshold)` | number / — | Approach-speed threshold for restitution, finite `>= 0`. |
| `World.setFixedStep(worldID, fixedDeltaTime, maxSubSteps?)` | — | Configure `tick`. `fixedDeltaTime` finite > 0, or `nil` to disable fixed stepping and reset the accumulator. Optional `maxSubSteps` (floored, `>= 1`) defaults to `DefaultMaxSubSteps` (8) whenever omitted. Validation is atomic. |
| `World.getFixedStep(worldID)` | `fixedDeltaTime?, maxSubSteps, accumulator` | Fixed step (nil if disabled), maximum fixed steps per tick, pending accumulator seconds. |
| `World.setGravity(worldID, gx, gy)` | — | Gravity acceleration (units/s²), applied to awake Dynamic bodies once per physics substep before drag/integration. Changing values wakes all Dynamic bodies. |
| `World.getGravity(worldID)` | `gx, gy` | Current gravity acceleration. |

### Sleeping and islands

Static and Kinematic bodies always report awake. Dynamic bodies connected through active Dynamic–Dynamic contacts form islands. An island sleeps when every member stays at or below the linear speed and angular speed magnitudes for `timeThreshold` continuous seconds (and is not held awake by contact with a moving Kinematic body). Sleeping zeroes velocities, skips integration/broadphase queries/solver, and retains cached contacts with `solve = false`. Waking one member wakes its island on the next step. Moving Kinematic bodies wake sleeping Dynamics they touch.

| Function | Returns | Description |
|---|---|---|
| `World.isBodyAwake(worldID, bodyID)` | boolean | False only for sleeping Dynamic bodies. |
| `World.wakeBody(worldID, bodyID)` | — | Wake the body (resets its sleep timer; propagates through contacts on the next step). Applied to Static/Kinematic, wakes all Dynamic bodies. |
| `World.sleepBody(worldID, bodyID)` | — | Put a Dynamic body to sleep immediately, zeroing velocities; no effect on Static/Kinematic. |
| `World.setSleepingEnabled(worldID, enabled)` / `getSleepingEnabled(worldID)` | — / boolean | Automatic sleeping toggle; disabling wakes all Dynamic bodies. |
| `World.setSleepSettings(worldID, linearThreshold, angularThreshold, timeThreshold)` / `getSleepSettings(worldID)` | — / 3 numbers | Non-negative finite thresholds (linear speed, angular speed, seconds); setting wakes all Dynamic bodies. |
| `World.getSleepingStayEvents(worldID)` / `setSleepingStayEvents(worldID, enabled)` | boolean / — | Per-world opt-in for stay events on sleeping pairs (default false = skip while no Dynamic member is awake). |
| `World.getBodySleepTime(worldID, bodyID)` | number | Seconds the body has been below the motion thresholds (0 immediately after waking). |
| `World.getBodyLinearDrag(worldID, bodyID)` / `getBodyAngularDrag(worldID, bodyID)` | number / number | Effective area-weighted drag for the body's current colliders/materials. |
| `World.getBodyColliderIDs(worldID, bodyID)` / `getBodyTriggerIDs(worldID, bodyID)` / `getBodyJointIDs(worldID, bodyID)` | `ID[]` | Detached copies of the attached collider, trigger and joint ID lists. |

Moving, rotating, scaling, applying forces/impulses to a sleeping Dynamic body, moving a Static/Kinematic body or editing collider geometry wakes only affected connected sleeping contact/joint islands (old/new overlaps included); unrelated sleepers remain asleep. Pose/velocity/force edits on an already-awake Dynamic body do not need a full island scan; Static/Kinematic edits always wake touching or joint-connected sleepers. Snapshots include the `sleepingStayEvents` world flag.

### Boundary, broadphase and spatial hash

| Function | Returns | Description |
|---|---|---|
| `World.getBoundary(worldID)` | `minX?, minY, maxX, maxY` | `nil, 0, 0, 0` when disabled; otherwise the four values. |
| `World.setBoundary(worldID, minX?, minY?, maxX?, maxY?)` | — | Set a rectangular boundary (`minX < maxX`, `minY < maxY`, finite) and wake all Dynamic bodies. No arguments / all nil clears it. Partial/invalid arguments raise. The boundary is a frictionless positional constraint for attached shaped Dynamic colliders, clamped via their AABB on X then Y with corrected velocity zeroed, and projected during each velocity iteration. Use Static bodies for friction, bounce or rotation. |
| `World.getGridSize(worldID)` / `setGridSize(worldID, size)` | number / — | Spatial-hash cell size (positive finite); rebuilding validates every footprint before mutation. |
| `World.getSpatialHashMapMaximumCells(worldID)` / `setSpatialHashMapMaximumCells(worldID, maximumCells)` | integer / — | Per-element cell-footprint cap (positive integer); validated atomically. |
| `World.getBroadphase(worldID)` | string | `'hybrid'` (default), `'hash'` or `'tree'`. |
| `World.setBroadphase(worldID, mode)` | — | Switch broadphase mode and migrate existing collider placements without changing poses, contacts, feature IDs, impulses or sleep state. Hybrid places static-body colliders in the `SpatialHashMap` and dynamic/kinematic-body colliders in the `DynAABBTree`. |

### Stepping

| Function | Returns | Description |
|---|---|---|
| `World.tick(worldID, deltaTime, beforeStep?)` | integer | Fixed-timestep entry point (for frame loops). Validates `deltaTime` finite; `<= 0` returns 0 without advancing. With fixed stepping enabled (default), adds `deltaTime` to the accumulator and runs up to `maxSubSteps` fixed steps (each split into `subSteps` physics substeps). Excess whole fixed steps beyond the cap are dropped; the fractional remainder is kept. Returns the number of fixed steps executed. If fixed stepping is disabled, advances directly by `deltaTime` through `subSteps` and returns 1. |
| `World.setCollisionFilter(worldID, filter?)` | — | `filter(worldID, kind, id, colliderID)` applies to collider pairs, CCD and triggers. The first ID has kind `"collider"` or `"trigger"`. Return a boolean to override the mask test or `nil` for shared mask bits. Pass `nil` to remove the filter. This read-only callback is world-local, excluded from snapshots and independent of joint exclusions and rays. The discrete pass checks a pair with overlapping bounds at most once per substep. CCD and triggers check independently. |
| `World.step(worldID, deltaTime)` | — | Direct stepping entry point: validates finite `deltaTime`; `<= 0` does nothing; bypasses the accumulator and advances by `deltaTime` split into `subSteps` equal physics substeps. Deterministic and suited to tests or custom loops. |

Each physics substep runs: increment step index → gravity, drag and integration for awake bodies → CCD exact sweep (bodies with CCD) → boundary constraint → broadphase synchronization and queries → narrowphase, persistent manifold update and feature-ID refresh → contact pruning → island union-find and wake → combined material/friction/restitution preparation, feature-anchored warm starting → velocity solver iterations with boundary projection → position solver iterations (slop + angular correction) → sleeping update → `TLP2D.Event` dispatch.

`beforeStep(worldID, dt)` runs once before each actual fixed step, zero times if no step runs, or once per positive advance when fixed stepping is disabled. Submit inputs here. Avoid recursively advancing, replacing or destroying the current world inside this callback. The same conventions apply to `world:tick(dt, beforeStep)` and `world:setCollisionFilter(filter)`.

Guidance: call `World.tick(worldID, frameDeltaTime)` once per frame for real time; call `World.step` for deterministic loops. `velocityIterations` (8 default, 8–12 for stacks) runs over cached contacts within one physics substep; `subSteps` splits an advance into multiple complete physics substeps (more expensive, useful for extreme velocities).

### Ray casting

| Function | Returns | Description |
|---|---|---|
| `World.testRay(worldID, x, y, directionX, directionY, distance?, layerMask?, collideColliders?, collideTriggers?)` | boolean | True when any eligible collider (or trigger when `collideTriggers` is true) is hit. |
| `World.castRayClosest(worldID, x, y, directionX, directionY, distance?, layerMask?, collideColliders?, collideTriggers?)` | `false` on miss, else `true, hitDistance, fraction, hitX, hitY, normalX, normalY, kind, hitID` | Nearest hit. `directionX, directionY` need not be unit length; `hitDistance` is measured in world units along the normalized direction. `fraction = hitDistance / distance`, or 0 for zero or omitted (infinite) distance. `normalX, normalY` is the unit surface normal facing the ray origin, `kind` is `'collider'` or `'trigger'`, and `hitID` is the collider/trigger ID. |
| `World.castRay(worldID, x, y, directionX, directionY, distance?, layerMask?, collideColliders?, collideTriggers?, results?)` | `results` | Each `(kind, id)` occurs once. Colliders and triggers can share numeric IDs. Appends eligible hit IDs in nearest-first order (ties broken by smaller ID) to `results` (or a new table when omitted) without clearing existing entries. |
| `World.castRayHits(worldID, x, y, directionX, directionY, distance?, layerMask?, collideColliders?, collideTriggers?, results?)` | `results` table | Detailed variant of `castRay`: appends one table per hit `{ kind, id, fraction, distance, x, y, nx, ny }` in nearest-first order (ties by ID, then kind) without clearing `results`, and returns `results`. `fraction` is 0 for zero or infinite query distance. |
| `World.castRayToPoint(worldID, startX, startY, endX, endY, layerMask?, collideColliders?, collideTriggers?)` | same as `castRayClosest` | Convenience finite segment cast from start to end; zero-length segments always miss. |

Defaults: `distance` nil means infinite; `layerMask` nil means all layers; `collideColliders` defaults to true; `collideTriggers` defaults to false. `layerMask` accepts an integer bit mask or a hybrid layer mask table and uses the engine's symmetric layer-overlap rule. Directions must be finite and non-zero, distance finite and non-negative, and layer bits valid integers. Circle, Rectangle/Polygon, Point, Line and Grid solid cells are supported (Grid uses its solid cells only). A ray starting inside a shape hits at distance 0. Queries use both world broadphases together (DynAABBTree and SpatialHashMap colliders are deduplicated) with a collider-ID fallback and a reusable per-world workspace; steady-state `testRay` / `castRayClosest` / `castRay` calls allocate no per-call tables on runtimes with `collectgarbage` (only `castRayHits` creates per-hit result tables).

### Contact debug access

| Function | Returns | Description |
|---|---|---|
| `World.getContactCount(worldID)` | integer | Number of active cached contacts, including sleeping contacts. |
| `World.getContacts(worldID)` | `ContactSnapshot[]` | Fresh detached snapshots. `colliderID1 < colliderID2`; `bodyID1`/`bodyID2` are the owning body IDs. `normalX, normalY` is the unit normal from collider 1 to collider 2; `depth` is the manifold reference depth; `solve` is false for sleeping/disabled contacts. Each point has world-space `x, y`, `depth`, stable `featureID` and accumulated `normalImpulse`/`tangentImpulse`. |
| `World.getContactsInto(worldID, out)` | `ContactSnapshot[]` | Same data as `getContacts`, copied into the caller-supplied destination table. Existing entries and point tables are reused in place and stale trailing entries are removed; returns `out`. Use this from per-frame renderers and debug views to avoid allocating fresh snapshots every frame. |

```lua
for _, contact in ipairs(TLP2D.World.getContacts(worldID)) do
	print(contact.colliderID1, contact.colliderID2, contact.normalX, contact.normalY, contact.depth, contact.pointCount)
end
```

### Serialization

| Function | Returns | Description |
|---|---|---|
| `World.serialize(worldID, flags?)` | string | Encode the selected sections (default all flags 31; see `Serializer.WorldFlags`) using the active backend. Format details are in section 13. Custom material names must exist on the collider; shaped colliders without material error. |
| `World.deserialize(worldID, buffer, flags?)` | integer | Decode, validate completely, then atomically restore the selected sections; any error leaves the world untouched. `flags` must be a subset of the snapshot's saved flags (otherwise raises `cannot deserialize world: snapshot was not saved with requested flags <missing> (saved flags <n>)`). Omitted `flags` uses the snapshot's flags. Returns the effective section mask. |

Partial restore rules:

- **World bit set:** all world settings are restored from the snapshot (solver, fixed step/accumulator, gravity, sleeping, boundary, grid size/max cells, broadphase). **World bit unset:** target settings are preserved.
- **Section bit set:** the snapshot's list replaces the target's list for that entity kind, restoring records, flags (`serializable`, layer masks, CCD, sleep state) and the snapshot's latest ID for that kind.
- **Section bit unset:** the target's entities of that kind are kept and recreated with fresh caches; if a kept collider/trigger references a body ID that is absent after the selected body restore, deserialization fails atomically.
- Latest ID counters: restored from the snapshot when the corresponding section or World bit is present (raised to the maximum restored ID if needed); otherwise target counters are kept for untouched sections.
- On success, cached contacts, broadphase placements/hashes, contact event pair state and the step index are rebuilt/reset; sleeping Dynamic bodies keep their restored awake/sleepTime state; Static/Kinematic bodies are awake. Previous OO wrappers for the restored sections become invalid.
- Registries (`Material`, `Shape`, `Layer`) are **not** part of world snapshots and are never modified by `deserialize`; use their own `serialize`/`deserialize` or registration functions before restoring a world.

```lua
local registry = {
	materials = TLP2D.Material.serialize(),
	shapes = TLP2D.Shape.serialize(),
	layers = TLP2D.Layer.serialize(),
}
local snapshot = TLP2D.World.serialize(worldID)
-- later, in a fresh Lua state with the same registries loaded/merged:
TLP2D.World.deserialize(worldID, snapshot)
-- or only selected sections:
local bodiesOnly = TLP2D.World.serialize(worldID, TLP2D.Serializer.WorldFlags.Bodies)
TLP2D.World.deserialize(worldID, bodiesOnly)
```

## 15. Object-oriented API

`TLP2D.Object` is true on every supported runtime. `WorldObject`, `BodyObject`, `ColliderObject`, `TriggerObject` and `JointObject` are lightweight tables holding IDs that delegate to `TLP2D.World`; behavior and errors are identical to the functional API. Use `:method(...)` syntax.

```lua
local world = TLP2D.WorldObject.new({ gridSize = 2 })
local ground = world:newStaticBody()
local floor = world:newCollider(ground)
floor:setShapeRectangle(40, 2)
local box = world:newDynamicBody()
local collider = box:createCollider()
collider:setShapeRectangle(2, 2)
box:setPosition(0, 4)
world:setGravity(0, -10)
for _ = 1, 240 do world:step(1 / 60) end
print(box:isAwake(), box:getMass())
world:delete()
```

### Wrapper lifecycle

- `WorldObject.new(options?)` creates a new world and returns its wrapper. `world:getID()` returns the world ID; `world:exists()`; `world:delete()` destroys the world and marks it invalid.
- A `WorldObject` owns lists of its `BodyObject`, `ColliderObject`, `TriggerObject` and `JointObject` wrappers. `world:newStaticBody()`, `newKinematicBody()`, `newDynamicBody()`, `newCollider(bodyObject?)`, and `newTrigger(bodyObject?)` return wrappers. Passing a `bodyObject` attaches the new collider/trigger (must be a live `BodyObject` of the same world). `body:createCollider()` / `body:createTrigger()` create and attach in one call.
- `world:deserialize(buffer, flags?)` returns the effective section mask. It replaces wrappers for restored sections only. Obtain their replacements through `iterateBodies`, `iterateColliders`, `iterateTriggers` and `iterateJoints`.
- Destroyed wrappers report `:exists() == false` and raise through subsequent operations. `iterateColliders`/`iterateTriggers` prune dead wrappers. On Lua 5.2+ and Lua 5.1/LuaJIT/WOS, unused wrappers are finalized safely where the runtime supports finalizers; Luau does not run finalizers, so call `:delete()`/`world:delete()` deterministically.

### Shared WorldObject methods

Bound explicitly to the functional API (same arguments after the implicit `self`): `tick`, `setCollisionFilter`, `step`, `getID`, `exists`, `delete`, `clearBodies`, `getVelocityIterations`, `setVelocityIterations`, `getSubSteps`, `setSubSteps`, `getPositionIterations`, `setPositionIterations`, `getPositionCorrection`, `setPositionCorrection`, `getPenetrationSlop`, `setPenetrationSlop`, `getRestitutionThreshold`, `setRestitutionThreshold`, `setFixedStep`, `getFixedStep`, `getGravity`, `setGravity`, `getSleepingEnabled`, `setSleepingEnabled`, `getSleepSettings`, `setSleepSettings`, `getBoundary`, `setBoundary`, `getGridSize`, `setGridSize`, `getSpatialHashMapMaximumCells`, `setSpatialHashMapMaximumCells`, `getBroadphase`, `setBroadphase`, `getContactCount`, `getContacts`, `getContactsInto`, `serialize`, `deserialize`, `getBodyCount`, `iterateBodyPoses`, `iterateColliderBounds`, `iterateBodies`, `getColliderCount`, `iterateColliders`, `getTriggerCount`, `iterateTriggers`, `newStaticBody`, `newKinematicBody`, `newDynamicBody`, `newCollider`, `newTrigger`, `createJoint`, `testRay`, `castRay`, `castRayClosest`, `castRayHits`, `castRayToPoint`, `hasJoint`, `getJointCount`, `iterateJoints`, `clearForces`, `getSleepingStayEvents`, `setSleepingStayEvents`.

`world:iterateBodyPoses()` and `world:iterateColliderBounds()` yield the scalar values and IDs listed above. Use `world:iterateBodies()` or `world:iterateColliders()` for wrapper objects.

### BodyObject methods

`getID`, `getWorld`, `exists`, `delete`, `getType`, `getPosition`, `setPosition`, `changePosition`, `getVelocity`, `setVelocity`, `changeVelocity`, `getRotation`, `setRotation`, `changeRotation`, `getAngularVelocity`, `setAngularVelocity`, `changeAngularVelocity`, `applyForce`, `applyTorque`, `applyForceAtPoint`, `applyImpulse`, `applyAngularImpulse`, `applyImpulseAtPoint`, `clearForces`, `getForce`, `getTorque`, `getAABB`, `getMass`, `getAngularMass`, `isAwake`, `wake`, `sleep`, `getSleepTime`, `getLinearDrag`, `getAngularDrag`, `getColliderIDs`, `getTriggerIDs`, `getJointIDs`, `getCCD`, `setCCD`, `isSerializable`, `setSerializable`, `createCollider`, `createTrigger`.

`getWorld()` returns the owning `WorldObject`; `createCollider`/`createTrigger` return collider/trigger wrappers attached to this body.

### ColliderObject and TriggerObject methods

ColliderObject: `getID`, `getWorld`, `exists`, `delete`, `getBody`, `setBody(bodyObject?, localX?, localY?, localRotation?)`, `getLocalPosition`, `setLocalPosition`, `getLocalRotation`, `setLocalRotation`, `getShape`, `setShape`, `getShapeData`, `setShapeCircle`, `setShapeRectangle`, `setShapePolygon`, `setShapePoint`, `setShapeLine`, `setShapeGrid`, `setShapePredefinedGrid`, `getPoint`, `getLineEndpoints`, `getGrid`, `getRadius`, `getVertices`, `getRadiusOrVertices`, `getAABB`, `getMaterial`, `setMaterial`, `getLayer`, `setLayer`, `getLayerMask`, `setLayerMask`, `isSerializable`, `setSerializable`.

TriggerObject: the same except material methods: `getID`, `getWorld`, `exists`, `delete`, `getBody`, `setBody`, `getLocalPosition`, `setLocalPosition`, `getLocalRotation`, `setLocalRotation`, `getShape`, `setShape`, `getShapeData`, `setShapeCircle`, `setShapeRectangle`, `setShapePolygon`, `setShapePoint`, `setShapeLine`, `setShapeGrid`, `setShapePredefinedGrid`, `getPoint`, `getLineEndpoints`, `getGrid`, `getRadius`, `getVertices`, `getRadiusOrVertices`, `getAABB`, `getLayer`, `setLayer`, `getLayerMask`, `setLayerMask`, `isSerializable`, `setSerializable`.

### JointObject methods

`getID`, `getWorld`, `exists`, `delete`, `getType`, `getBody1`, `getBody2`, `getAnchor1`, `getAnchor2`, `getCollideConnected`, `setCollideConnected`, `getLimits`, `setLimits`, `isLimitEnabled`, `setLimitEnabled`, `isMotorEnabled`, `setMotorEnabled`, `getMotor`, `setMotor`, `getAngle`, `getReferenceAngle`, `getTranslation`, `getAxis`.

`world:createJoint(jointType, bodyObject1, bodyObject2, options?)` accepts a live `BodyObject` of the same world or `nil` for a world endpoint (both nil rejected); invalid wrappers raise `bad argument #2 'bodyObject': BodyObject of the same world or nil expected`. `world:iterateJoints()` returns an `ipairs` list of `JointObject` wrappers (`for _, joint in world:iterateJoints() do`); `world:hasJoint(jointID)`, `world:getJointCount()` and `joint:delete()` mirror the functional API. `joint:getBody1/2()` return the cached wrapper or nil for a world endpoint. `getLimits/setLimits`, `isLimitEnabled/setLimitEnabled`, `isMotorEnabled/setMotorEnabled` and `getMotor/setMotor` dispatch by joint type; weld joints raise for limits and non-motor joints raise for motor accessors.

`getBody()` returns the owning `BodyObject` or nil; `setBody` accepts a `BodyObject` of the same world or nil (detach); invalid type/world raises `bad argument #1 'bodyObject': BodyObject of the same world or nil expected`. `ColliderObject:setBody` forwards optional local transform values. `WorldObject:newCollider(bodyObject?)` and `WorldObject:newTrigger(bodyObject?)` validate the body argument before creating anything and are the only world-level collider/trigger factories (`WorldObject.createCollider` and `WorldObject.createTrigger` do not exist).

## 16. Tuning, runtime notes and limitations

### Solver and timestep tuning

- `velocityIterations`: 8 default; 8–12 is recommended for taller stacks. Very low values (1–4) may leave stacks soft or jittery.
- `positionIterations` / `positionCorrection` / `penetrationSlop`: position correction solves residual overlap after velocity solving. `correction = 0.8`, `slop = 0.005` leave small resting penetration. Setting `positionCorrection = 0` disables positional correction.
- `restitutionThreshold`: restitution is applied only when a new or re-activated contact's approach speed exceeds it; sustained resting contacts do not re-inject restitution energy.
- Fixed stepping: `World.tick` accumulates real time and runs fixed steps of `fixedStep` (1/60 default, at most `maxSubSteps` = 8 per tick; extra whole steps are dropped, fractional time kept). Disable with `setFixedStep(worldID, nil)` to make `tick` advance directly, or call `World.step` directly.
- `subSteps`: splits one `step`/fixed tick into N smaller complete physics steps (integration + solve + events each). Prefer iterations for stiffness; use substeps for extreme speeds or when events need finer timing.

### CCD

- Enable per body: `World.setBodyCCD(worldID, bodyID, true)` (default false). Applies to Dynamic and Kinematic bodies and all attached shaped colliders. Static bodies cannot use CCD; the setter rejects them and `getBodyCCD` returns false.
- Exact conservative advancement over piecewise phases: swept AABBs prune pairs, signed-distance/SAT distance functions drive earliest time-of-impact, and rotation is handled with arc-length substeps (maximum 0.5 rad arc per sub-sweep, capped at 128 sub-sweeps per phase). Layers are respected. Dynamic-involved TOI pairs stop with a tiny overlap (skin) so the regular discrete solver resolves the contact; pairs without a Dynamic body (Kinematic moving into Static) stop at a positive gap.
- CCD supports every shape: Circle, Polygon/Rectangle, Point, Line and Grid (Grid-vs-Grid sweeps each solid cell pair). Point/Point, Point/Line and Line/Line pairs never collide and never generate a TOI. CCD can prevent high-speed tunnelling through walls and rods, but it is not a full solution for every rotational corner case; extreme angular velocities remain capped by the sub-sweep budget. CCD-off costs nothing beyond one flag check; CCD-enabled bodies pay the sweep cost.
- Grid corner sweeps use an exact cell-to-convex distance when separated, and at a time of impact the inward normal velocity component of a Dynamic body is removed, so a rotated box hitting a Grid corner rolls off instead of freezing or accumulating unbounded velocity.

### Runtime and sandbox compatibility

- Tested on Lua 5.1, 5.2, 5.3, 5.4, 5.5, LuaJIT 2.0/2.1, Luau and a strict LuaJIT-WOS (NecroDancer) mod sandbox, on both the standard and minified builds.
- Environment detection works with an explicit recognized environment name vararg, or automatically (`_G.script`/log probe → `LuaJIT-WOS`, `_G.jit` → `LuaJIT`, `_G._VERSION` → Lua version, fallback Lua 5.1). All privileged probes are pcall-guarded.
- WOS mod compatibility: default mod permissions expose no `newproxy`, `getmetatable`, `rawget`, `collectgarbage`, `os`, `debug`, `jit`, `string.buffer`, `load`; the engine loads without them, uses `require("system.utils.serial.LJBuffer")` and `require("system.utils.Proxy")` when available, never assigns undeclared globals, and passes a bytecode audit (zero global writes, only whitelisted global reads).
- Serializer backend: `LJBuffer` on LuaJIT 2.1/WOS with buffer support, else `Default` safe literal. `Serializer.type` reports the active backend.
- Luau: no `load`, `require`, `collectgarbage` or `bit`; OO wrappers use sentinel/`newproxy` when available with table `__gc` fallback; Luau does not run `__gc`, use explicit delete.

### Known limitations

- 2D only; convex polygons only (no concave polygon decomposition); shapes are circle, rectangle, convex polygon, Point, Line and Grid. A Grid is axis-aligned in collider-local space and limited to 65536 cells; each solid cell is handled as an independent convex block, so mass/inertia and contacts are exact for solid cells.
- Joints are rigid constraints (Distance/Revolute/Weld/Prismatic), not breakable or soft springs/soft bodies; there is no gear/rack-and-pinion/pulley joint, no collision sensors beyond triggers (triggers create events, not forces), no per-collider sleep/CCD overrides, and no friction against the world boundary (boundary is frictionless).
- Joint options are world-space anchors at creation; changing body position/rotation afterwards moves the connected anchors as expected (use the joint accessors to query current world anchors). Joint motors and limits use sequential impulses with warm starting and participate in island sleeping.
- Events are global eight-callback hooks (not per-world/per-pair subscriptions); trigger overlap uses strict shape tests and collider/trigger layer masks, and triggers do not collide with each other. Stay events skip sleeping pairs unless the world opts in with `setSleepingStayEvents(true)`.
- No continuous collision between two bodies unless at least one involved body has CCD enabled; CCD sweep uses body motion from the last integration and stops at first impact per substep.
- World snapshots store materials by name and do not embed material/shape/layer registries; restore requires those registries to contain the referenced entries first.
- Serializer.Default encodes finite numbers/booleans/strings/tables only; arbitrary userdata/functions cannot be serialized.

- 0.13.0 leaves World/Shape/Event APIs and the serialized format unchanged; adds an optional native accelerator (LuaJIT FFI `TLP2D.Native`: spatial grid and collision kernels) and Playground `--engine=native`. That accelerator was removed again in 1.0.0.
- 0.14.0 adds broadphase ray casting (`World.testRay`, `castRayClosest`, `castRay`, `castRayToPoint`) with a reusable per-world workspace, fixes Grid-corner CCD freeze/runaway velocity, and makes Select the default first Playground tool. The serialized format is unchanged. Presets no longer change debug overlay states; the Playground adds a Raycast preset with the `ray_sensors` sample script, dynamic joint creation in the Objects tab and Clone Body.
- 1.0.0 removes the experimental native accelerator completely: `TLP2D.Native`, `dist/TinyLuaPhysics2DNative.dll`, `dist/TinyLuaPhysics2DNative.lua`, the `native/` sources and Playground `--engine=native`/`--native` are gone. Only the standard and minified pure-Lua builds remain; legacy profiles and custom presets with engine `native` migrate to `standard`. Engine API and the serialized format are unchanged.

## 17. Migration notes (0.6.x → 1.1.0)

- **1.1.0**　`World.tick` accepts an optional `beforeStep` callback. The new `setCollisionFilter`, `iterateBodyPoses` and `iterateColliderBounds` functions also have object methods. When excluding a body from a snapshot, exclude its dependent colliders, triggers and joints. The friction fix can change replay trajectories across versions.
- **1.0.3 Playground JIT switch.** The engine library API is unchanged. The LOVE Playground adds a **JIT compiler** toggle in **Debug → Performance** that turns LuaJIT compilation on/off immediately and flushes compiled traces; the choice is persisted as `jitEnabled` in `profile.json` and restored on startup. Non-LuaJIT runtimes show a notice instead.
- **1.0.2 performance patch.** No public API changes. Runtime active-body lists (awake dynamics, moving kinematics, pending-force bodies), per-collider contact adjacency and active/solve contact/joint record lists make per-step work scale with awake bodies and moving kinematics instead of all bodies/contacts. Sleeping bodies are skipped by integration, CCD, islands, solver iterations, event stays and force clearing; wake/sleep helpers and destroy/restore keep the lists consistent. Event delivery and serialization output are unchanged. `DynAABBTree` now performs local AVL-style rotations on insertion so repeated descending-order updates cannot degenerate into repeated full rebuilds. See `docs/CHANGELOG.md` and `benchmarks/RESULTS.md`.
- **1.0.1 performance patch.** Additive: `World.getContactsInto` / `WorldObject:getContactsInto` for reusable contact snapshots. The Playground renderer now reuses the per-frame layout viewport table (avoiding `Layout.compute` allocations from every `worldToScreen` call), polygon scratch buffers and reusable contact snapshots; engine hot paths avoid grid-only contact work for ordinary contacts and reuse CCD scratch storage between steps. Engine API semantics and the serialized format are unchanged.
- **1.0.0 audit release.** The engine API is backward-compatible with 0.14.1. Additive: `World.castRayHits` / `WorldObject:castRayHits`; `World.deserialize` additionally returns the effective flags bitmask (existing callers that ignore extra returns are unaffected). Behaviour hardenings: `World.setBodyCCD(worldID, bodyID, true)` on a Static body now raises instead of being a no-op; `Shape.deserialize` validates every polygon and Grid record before committing; OO `Distance` limit getters report limits as enabled and `setLimitEnabled` asks you to call `setLimits`, while Weld reports that it has no limits/motor; grid-grid contact feature IDs now include the cell tuple for stable matching; ray casts deduplicate all broadphases and allocate nothing per call after warm-up (except `castRayHits` result tables). Serialized snapshot format remains v3 with the same `WorldFlags`. The repository source now lives in `src/`, tests in `tests/`, tooling in `tools/` and benchmark data in `benchmarks/` (previously hidden under `.tools/dev/`). See [CHANGELOG.md](CHANGELOG.md) and [AUDIT.md](AUDIT.md).

- Bodies no longer carry shapes or materials. Create a collider (`World.createCollider(worldID)`), set its shape/material/layer, and attach it with `World.setColliderBody(worldID, colliderID, bodyID, ...)`. Body factories take only `worldID` and create the body at `(0, 0)`; set pose via `setBodyPosition`/`setBodyRotation`. Old `setBodyShape*`, `getBodyShape*`, `setBodyMaterial`, `getBodyMaterial`, `getBodyData`, `getBodyRadius`, `getBodyVertices`, `getBodyShapeRadiusOrVertices` were removed.
- `TLP2D.Body.DefaultMaterial` → `TLP2D.Collider.DefaultMaterial`. `Material.reset(true)` removes built-in materials and makes the default material nil (create/register materials before stepping shaped Dynamic colliders).
- `World.getSolverIterations` / `setSolverIterations` → `World.getVelocityIterations` / `setVelocityIterations`; `World.DefaultSolverIterations` removed (use `World.DefaultVelocityIterations` / `World.setVelocityIterations`).
- `World.serialize(worldID)` / `deserialize(worldID, buffer)` now use version-2 envelope with flags and include bodies, colliders, triggers, settings, CCD, sleep state and layer masks. `TLP2D.Serializer.serialize` / `deserialize` public functions were removed; use `Serializer.type` / `Serializer.WorldFlags` and the registry `serialize`/`deserialize` functions.
- `World.getBodyShapeData` was removed; use `World.getColliderShapeData(worldID, colliderID)`. `getBodyAABB` now returns the union AABB of the body's attached shaped colliders.
- OO API: `BodyObject` shape/material methods were replaced by `ColliderObject` / `TriggerObject` wrappers and body `createCollider`/`createTrigger`. `WorldObject:deserialize(buffer, flags)` supports flags.
- Trigger and layer APIs, `TLP2D.Event` callbacks, hybrid broadphase (`hybrid` default) and per-body CCD (`getCCD`/`setCCD`) are new. See [CHANGELOG.md](CHANGELOG.md) for 0.7.0–0.10.0 details.
- In 0.10.1, `WorldObject:createCollider` / `createTrigger` were removed; use `WorldObject:newCollider` / `newTrigger` (BodyObject keeps `createCollider` / `createTrigger`). OO methods are now explicitly defined instead of generated at load time, nested `physicsInternal.*` helper tables were flattened, and the standard distribution file is formatted by StyLua.
- In 0.10.2, the Physics Playground UI was rebuilt on a DPI-aware design-token system and the active-field double-click crash was fixed; the engine physics API is unchanged. See [CHANGELOG.md](CHANGELOG.md) and [love-playground/DESIGN.md](../love-playground/DESIGN.md).
- In 0.11.0, bodies and joints expose forces/impulses (`World.applyForce`, `applyTorque`, `applyForceAtPoint`, `applyImpulse`, `applyAngularImpulse`, `applyImpulseAtPoint`, `clearBodyForces`, `clearForces`, `getBodyForce`, `getBodyTorque`) and four joints (`TLP2D.Joint.Type`: Distance, Revolute, Weld, Prismatic) with `World.createJoint`/`destroyJoint`/accessors, `JointObject` and BodyObject force methods. Snapshots are now version 3 with `WorldFlags.Joints = 16` (default flags 31 = all); old v2 snapshots are accepted. `World.clearBodies` and `destroyBody` cascade to joints. The headline for 0.11.0 is additive; the Physics Playground adds a Joints preset, joint overlay, push/spin controls and joint save/duplicate support. See [CHANGELOG.md](CHANGELOG.md).
- In 0.11.4 the Physics Playground stops rescanning every body and collider each step: Dynamic and Kinematic bodies, shaped Static colliders, boundary hits, dirty colliders and active broadphase colliders are tracked in maintained index lists; trigger sync runs only for dirty colliders; material validation and static broadcast lists are cached/incremental. Behaviour and the public API are unchanged, but large worlds (for example the 10,000-static Performance preset) run much faster when bodies rest or sleep. Engine tests: 5130 across 30 files.
- In 0.11.3 the engine adds Point (point mass) and Line (zero-thickness segment) shapes (`Shape.Type.Point = 4`, `Shape.Type.Line = 5`) with collider/trigger setters, getters, OO wrappers, script facade, serializer support (still snapshot v3) and strict zero-area collision rules. Geometry edits (shape, local position/rotation, collider-body binding) now wake sleeping Dynamic neighbours via old/new AABB and contact/joint islands. Playground: fixed Open save/scripts folder via loaded `shell32.ShellExecuteW`, new Performance preset (10,000 static + 240 dynamic bodies) with viewport culling and virtualized lists, Point/Line shape editing. The generated package folder remains ignored. The engine API is otherwise additive and unchanged.
- In 0.11.2 the engine API is unchanged from 0.11.1; the release focuses on the Physics Playground: joint list/filter, viewport joint picking, joint inspector editing, custom joint names and slot persistence, folder-opening fixes that create missing directories, and an embedded application icon in the standalone executable. The generated standalone folder `dist/TinyLuaPhysics2D-Playground-win64/` is ignored by git; release ZIPs remain tracked.
- In 0.11.1 the engine API is unchanged from 0.11.0; the release focuses on the Physics Playground (SemiBold default font, preset gravity −9.81, Move/Rotate/Push/Torque/Scale tools, hold-to-apply forces, collider/trigger filters, custom layer and collision matrix editing, sandboxed scripts with an editor, fixed nested save-directory creation, and a standalone Windows package under `dist/`).
- In 0.10.4, combined contact restitution is the **maximum** of the two collider materials (previously the minimum), so Bouncy (`0.95`) rebounds strongly off Stone (`0.1`) in either order; update tests or gameplay expectations that relied on the minimum rule. The Physics Playground gained larger default typography, theme typography/scale and global UI scale, font discovery from `fonts/`, configurable save directories with slot/bulk deletion, and the Bounce preset fix. See [CHANGELOG.md](CHANGELOG.md).
- In 0.10.3, the engine layer-mask fast path falls back to hybrid handling for table masks (fixing a crash when hybrid masks were enabled with only integer layers), and the Physics Playground gained themes, localization, icons, multi-world sessions, object naming/search and debug material labels. The engine API is unchanged. See [CHANGELOG.md](CHANGELOG.md).

- In 0.12.0 the engine adds the **Grid** shape (`Shape.Type.Grid = 6`) with predefined/inline solid-cell grids, collider/trigger setters and getters, OO/script facades and serializer support (snapshot v3 unchanged); sleep events `Event.bodyAwake`/`Event.bodySleep`; per-world `get/setSleepingStayEvents`; read-only body getters (`getBodySleepTime`, `getBodyLinearDrag`, `getBodyAngularDrag`, `getBodyColliderIDs`, `getBodyTriggerIDs`, `getBodyJointIDs`); and restricted island wake propagation for pose/velocity/force/joint/static/kinematic edits. Line-polygon contacts were reworked (strict supporting-line separation, per-contact depths, normal hysteresis) to stop corner/45-degree jitter. The Playground adds Grid editing/preset, Dynamic-only Awake HUD, mouse world coordinates, a Performance Monitor overlay, editable tool strength/damping, Kinematic drag velocity, body summaries in collider/trigger/joint inspectors, and stay-event skipping with a sleep_watch sample script. Engine tests: 5544 across 33 files.
- In 0.13.0 the engine API and serialized format are unchanged; the playground adds left-panel Worlds/Presets/Objects tabs, an eight-chart Performance Monitor overlay with Min/Avg/Max/All modes and sampling interval, a validated `profile.json` that auto-saves UI/session preferences every 60 s and on exit, reset-to-defaults buttons, bold headings and a clearer Inspector divider. `World.setSleepingStayEvents` is stored in world snapshots and affects callbacks only (not physics). See `love-playground/SCRIPTING.md` for the script editor and API reference.

### Current API quick map

| Need | Use |
|---|---|
| Create colliding box | `body = World.createDynamicBody(w); c = World.createCollider(w); World.setColliderShapeRectangle(w, c, 2, 2); World.setColliderBody(w, c, body); World.setBodyPosition(w, body, 0, 4)` |
| Change body shape after creation | `World.getColliderBody` → `World.setColliderShape*(worldID, colliderID, ...)` |
| Read mass / inertia | `World.getBodyMass(worldID, bodyID)` / `getBodyAngularMass` |
| Listen for collisions | `TLP2D.Event.colliderBegin/collider/colliderEnd` |
| Sensor volume | `tr = World.createTrigger(w); setTriggerShape*; setTriggerBody; Event.trigger*` |
| Layer filtering | `Layer.register`, `World.setColliderLayer/LayerMask`, `setTriggerLayer/LayerMask` |
| CCD bullet | `World.setBodyCCD(worldID, bodyID, true)` |
| Raycast all hits | `World.castRayHits(worldID, x, y, dx, dy, distance, mask, true, false, results)` |
| Registry migration | `Material/Shape/Layer.serialize` + `.deserialize` before `World.deserialize` |
| Push / rotate a dynamic body | `World.applyImpulse(w, body, ix, iy)` / `World.applyAngularImpulse(w, body, ai)` (or BodyObject methods) |
| Continuous force per step | `World.applyForce` / `applyTorque` before `World.step` (cleared after the step) |
| Connect two bodies | `World.createJoint(w, TLP2D.Joint.Type.Revolute, bodyA, bodyB, { anchor1X=..., anchor1Y=..., anchor2X=..., anchor2Y=..., enableMotor=true, motorSpeed=2, maxMotorTorque=10 })` |

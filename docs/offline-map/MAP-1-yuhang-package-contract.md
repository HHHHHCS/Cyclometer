# MAP-1 Yuhang Pilot Package Contract (MAP-1C)

## Status

- Docs-only contract for the first Yuhang pilot offline map slice.
- This document now locks the package location, small-file layout, minimum manifest defaults, capacity budget, one reviewer-checkable lookup example, failure behavior, and the minimal `OfflineMapService -> HMI` handoff boundary needed before runtime implementation begins.
- Runtime parser code, rendering integration, partition changes, and package-install workflows remain out of scope.

## 1. Purpose and Scope

`MAP-1C` extends the earlier `MAP-1A` / `MAP-1B` contract into a reviewer-checkable spec for the first Yuhang pilot offline map package.

This contract covers only:

- the fixed package root under the existing `/data` FATFS mount;
- the very small file set used by the first slice;
- the rule that tile data is consolidated instead of stored as one file per tile;
- the minimum manifest field set that `MAP-2` can later load;
- the capacity budget that keeps the package comfortably below the locked `<= 8 MiB` cap;
- one worked WGS84 lat/lon lookup walkthrough; and
- the service boundary, package-status vocabulary, viewport request/response semantics, and failure behavior that keep HMI independent from on-disk layout details.

This contract does **not** define runtime parser code, rendering code, partition changes, install/update flows, or broad storage-stack changes.

## 2. Locked Constraints

The following constraints are locked for `MAP-1` and must not change inside this task:

- storage stays on the existing `/data` FATFS mount only;
- no new partition, mount point, or storage-stack change is allowed;
- exactly one active offline package is supported;
- the package is only for the Yuhang pilot region;
- exactly one resolution is supported;
- road data is `1bpp` road skeleton tile data;
- landmarks are sparse and stored separately from road tiles;
- package coordinates are world-coordinate and north-up;
- renderer/service code owns runtime orientation behavior;
- if heading is invalid, renderer behavior falls back to north-up;
- filenames and directory names must remain `8.3`-safe;
- the layout must use very few files and avoid one-file-per-tile fanout; and
- package planning stays under the conservative `<= 8 MiB` target so the current FATFS volume keeps roughly `~2 MiB` headroom.

## 3. Non-Goals

The following items remain explicitly out of scope for `MAP-1C`:

- compression, delta updates, or package encryption;
- multi-region or multi-package selection;
- multi-resolution or multi-zoom packaging;
- directory scanning, package catalogs, or package install workflows;
- HMI-side file access or manifest parsing;
- runtime cache policy, parser code, or async loading code;
- build/config/partition-file changes; and
- concrete C++ API signatures, async/cache design, and advanced UI behavior beyond the minimal viewport contract locked here.

## 4. Fixed Package Root and Discovery Rule

The single active package root for the first slice is:

`/data/YHMAP/`

Discovery rules for later implementation:

1. `OfflineMapService` opens exactly this fixed root.
2. `MAP-1` does **not** allow directory scanning or choosing between multiple installed packages.
3. The root is valid only when the required files below exist:
   - `MANIFEST.JSN`
   - `TILES.BIN`
   - `LMARK.BIN`
4. The filenames above are part of the contract and remain `8.3`-safe.
5. Path normalization rule:
   - path examples in this document use `/data/YHMAP/` with a trailing slash;
   - `storage_root` in `MANIFEST.JSN` stores `"/data/YHMAP"` without the trailing slash; and
   - later implementation must treat both spellings as the same directory while keeping HMI unaware of either form.

This fixed-root approach keeps the first slice simple, keeps file count low, and avoids adding a package catalog before the service boundary exists.

## 5. Sample Package Tree

The first-slice package tree is intentionally tiny:

```text
/data/
└── YHMAP/
    ├── MANIFEST.JSN
    ├── TILES.BIN
    └── LMARK.BIN
```

File responsibilities:

- `MANIFEST.JSN`
  - UTF-8 JSON manifest for package identity, coverage, grid metadata, and file references.
- `TILES.BIN`
  - single consolidated road-tile store for the one supported resolution;
  - avoids one-file-per-tile fanout; and
  - uses a small tile directory so later code can seek directly to a tile payload.
- `LMARK.BIN`
  - single consolidated sparse-landmark store for the same package coverage; and
  - uses a small tile-aligned bucket directory so later code can seek directly to the relevant landmark bucket.

The contract choice here is the consolidation rule: tiles and landmarks are each stored in one file, not exploded into many small per-tile files.

## 6. Minimum Manifest Field Set

`MANIFEST.JSN` must provide at least the following fields so later implementation can discover the package, verify the first-slice assumptions, and resolve the correct backing files.

| Field | Type | Default / Required Value | Purpose |
| --- | --- | --- | --- |
| `schema_ver` | integer | `1` | Manifest schema version for the first contract. |
| `region_id` | string | `"YH_PILOT"` | Locks the package to the Yuhang pilot region only. |
| `package_id` | string | `"YHMAP01"` | Stable package identifier for the first active package. |
| `package_rev` | string | packager-provided | Package revision token for later validation/logging. |
| `storage_root` | string | `"/data/YHMAP"` | Explicit fixed root path for this contract without trailing slash. |
| `coord_ref` | string | `"WGS84"` | Declares world-coordinate reference. |
| `resolution_id` | string | `"R1"` | Declares the single supported resolution. |
| `grid_origin` | string | `"NW"` | Grid indexing starts from the north-west corner. |
| `bbox_wgs84` | object | `{"north":30.3400,"south":30.2320,"west":119.9300,"east":120.0548}` | Fixed WGS84 pilot coverage for the first slice. |
| `grid_rows` | integer | `12` | Number of tile rows in the single-resolution grid. |
| `grid_cols` | integer | `12` | Number of tile columns in the single-resolution grid. |
| `tile_px` | integer | `256` | Tile edge length in pixels for the `1bpp` road grid. |
| `tile_index_order` | string | `"ROW_MAJOR"` | Tile directory order in `TILES.BIN`. |
| `tile_store` | string | `"TILES.BIN"` | Filename of the consolidated tile store. |
| `tile_store_fmt` | string | `"1BPP_TILESET_V1"` | Declares the first tile payload/container format family. |
| `landmark_bucket_key` | string | `"TILE_ID"` | Landmark lookup uses the same tile ID as the tile grid. |
| `landmark_store` | string | `"LMARK.BIN"` | Filename of the consolidated landmark store. |
| `landmark_store_fmt` | string | `"LANDMARK_V1"` | Declares the first landmark payload/container format family. |
| `data_orientation` | string | `"NORTH_UP"` | Confirms north-up package data. |
| `orientation_owner` | string | `"RENDERER"` | Confirms runtime orientation is not an on-disk concern. |
| `heading_fallback` | string | `"NORTH_UP"` | Confirms fallback behavior when heading is invalid. |

Notes:

- `grid_rows * grid_cols = 144`, so the first-slice package exposes exactly 144 tile IDs (`0..143`).
- The fixed `bbox_wgs84` above is the reviewer-checkable pilot coverage used by the worked example in Section 9.
- The manifest is the only text file in the package; tile and landmark payloads stay consolidated in binary files.

## 7. Lookup Notes for `TILES.BIN` and `LMARK.BIN`

The contract stays docs-level, but the worked lookup example needs one stable indexing rule for each binary file family:

- `TILES.BIN` with format `1BPP_TILESET_V1` uses:
  - a `64` byte file header;
  - `144` fixed-size directory entries in `ROW_MAJOR` tile order;
  - `16` bytes per directory entry; and
  - raw `1bpp` tile payload blocks after the directory.
- `LMARK.BIN` with format `LANDMARK_V1` uses:
  - a `64` byte file header;
  - `144` fixed-size tile-aligned bucket entries keyed by the same `tile_id` used for tiles; and
  - `16` bytes per bucket entry before the landmark record area.

The directory/bucket entry contents may be refined later, but the following lookup rules are now part of the contract:

1. `tile_id = row * grid_cols + col`
2. directory/bucket entry index = `tile_id`
3. entry byte offset = `64 + (tile_id * 16)`

This is enough for reviewers to trace one lookup without forcing HMI to know file details.

## 8. Capacity Budget

Budget numbers below use binary units (`1 KiB = 1024 bytes`, `1 MiB = 1024 KiB`).

| File | Budget contributors | Budget cap |
| --- | --- | --- |
| `MANIFEST.JSN` | UTF-8 JSON manifest with fixed fields, bbox, grid metadata, and filenames | `4 KiB` |
| `TILES.BIN` | `64 B` header + `144 * 16 B = 2304 B` directory + `144 * (256 * 256 / 8) = 1,179,648 B` raw tile payload ceiling | `1216 KiB` |
| `LMARK.BIN` | `64 B` header + `144 * 16 B = 2304 B` bucket directory + up to `512 * 64 B = 32 KiB` sparse landmark records + `16 KiB` label/string slack + remaining format/integrity slack | `128 KiB` |
| **Package total** | sum of the three file caps above | **`1348 KiB` (`~1.32 MiB`)** |
| **Remaining room before locked `8 MiB` cap** | `8192 KiB - 1348 KiB` | **`6844 KiB` (`~6.68 MiB`)** |

Headroom check against the current storage intent:

- planning FATFS volume: `~10 MiB` (`10240 KiB`)
- `MAP-1C` package total: `1348 KiB`
- approximate remaining volume after one active package: `8892 KiB` (`~8.68 MiB`)

Result: the first-slice package stays well below the locked `<= 8 MiB` package cap, so the earlier `~2 MiB` headroom intent is preserved with wide margin.

## 9. Worked WGS84 Lookup Example

The following single example is the reviewer-checkable lookup path for this contract.

### 9.1 Grid math and coverage rule

From Section 6:

- `north = 30.3400`
- `south = 30.2320`
- `west = 119.9300`
- `east = 120.0548`
- `grid_rows = 12`
- `grid_cols = 12`

Derived steps:

- `lat_step = (north - south) / grid_rows = 0.1080 / 12 = 0.0090`
- `lon_step = (east - west) / grid_cols = 0.1248 / 12 = 0.0104`

Coverage rule for the first slice:

- latitude must satisfy `south < lat <= north`
- longitude must satisfy `west <= lon < east`

This north/west-inclusive and south/east-exclusive rule avoids row/column overflow when the origin is the north-west corner.

Tile lookup formulas:

- `row = floor((north - lat) / lat_step)`
- `col = floor((lon - west) / lon_step)`
- `tile_id = row * grid_cols + col`

### 9.2 Example point

Use this one WGS84 point:

- `lat = 30.2940`
- `lon = 119.9860`

Coverage check:

- `30.2320 < 30.2940 <= 30.3400` -> inside latitude coverage
- `119.9300 <= 119.9860 < 120.0548` -> inside longitude coverage

Tile selection:

- `row = floor((30.3400 - 30.2940) / 0.0090) = floor(5.111...) = 5`
- `col = floor((119.9860 - 119.9300) / 0.0104) = floor(5.384...) = 5`
- `tile_id = 5 * 12 + 5 = 65`

This point therefore resolves to tile `row=5`, `col=5`, `tile_id=65`.

### 9.3 Binary lookup targets

Using the lookup notes from Section 7:

- `TILES.BIN` directory entry byte offset = `64 + (65 * 16) = 1104`
- `LMARK.BIN` bucket entry byte offset = `64 + (65 * 16) = 1104`

Reviewer-checkable result:

1. `OfflineMapService` confirms the point is within the manifest bbox.
2. It resolves `tile_id=65` from the single-resolution grid.
3. It seeks to `TILES.BIN` directory entry `65` at byte offset `1104` to obtain the road-tile payload offset/length.
4. It seeks to `LMARK.BIN` bucket entry `65` at byte offset `1104` to obtain the sparse landmark record offset/count for anchors that fall inside the same tile.
5. If the landmark bucket count is `0`, the service still returns the tile result and an empty landmark list for that query.

HMI still does not know or care about `/data/YHMAP/`, file names, entry sizes, or byte offsets; only the service owns this lookup path.

## 10. Failure Behavior

All failure handling is service-owned. HMI receives package status, per-request viewport status, and optional ready-to-render data, never raw file-path or parser details.

| Failure case | Detection rule | Service behavior | HMI-visible behavior |
| --- | --- | --- | --- |
| Missing package | `/data/YHMAP/` absent, or any of `MANIFEST.JSN`, `TILES.BIN`, `LMARK.BIN` missing | Expose `package_status=PACKAGE_MISSING`; return `viewport_status=VIEW_UNAVAILABLE`, `road_overlay_state=EMPTY`, and `landmarks=[]`; do not attempt tile/landmark reads for this discovery cycle | Show offline map unavailable / no overlay; keep existing live-track or blank-canvas behavior without disk-layout knowledge |
| Invalid manifest/version | `MANIFEST.JSN` parse failure, missing required field, `schema_ver != 1`, fixed filenames/root mismatch, or unsupported format token | Expose `package_status=PACKAGE_INVALID`; return `viewport_status=VIEW_UNAVAILABLE`, `road_overlay_state=EMPTY`, and `landmarks=[]`; reject package before opening data files | Show offline map unavailable; do not surface raw manifest/path details to HMI |
| Out of coverage | Current query fails the bbox rule in Section 9.1 | Keep `package_status=READY` when discovery/validation succeeded, but return `viewport_status=OUT_OF_COVERAGE`, `road_overlay_state=EMPTY`, and `landmarks=[]` for that request | Clear/skip offline map overlay for the current view while keeping heading-invalid => north-up fallback and other UI behavior unchanged |
| Corrupt data | Directory entry points outside file, short read, impossible count/size, or integrity check fails while reading tile or landmark data | Fail closed, expose `package_status=PACKAGE_CORRUPT`, and return `viewport_status=VIEW_UNAVAILABLE`, `road_overlay_state=EMPTY`, and `landmarks=[]`; suppress further offline payload use until a later successful reload/restart | Show offline map unavailable / no overlay; never render partial or known-corrupt offline tile/landmark data |

Failure-behavior rules that remain locked:

- HMI never constructs paths or opens files in any failure case.
- Missing/invalid/corrupt package states degrade to "no offline map data" rather than undefined rendering.
- Out-of-coverage is not a disk error; it is a valid query result with no tile/landmark payload.
- Out-of-coverage never changes package health away from `READY`; it is only a per-request / per-viewport result.
- Heading-invalid fallback remains `NORTH_UP` and is independent from package status.

## 11. OfflineMapService -> HMI Handoff Boundary

The names in this section are contract vocabulary only. They define what HMI can observe from the future `OfflineMapService`, but they do **not** force final C++ type names or method signatures.

### 11.1 HMI-visible package status vocabulary

`OfflineMapService` exposes exactly one HMI-visible package-health field:

| `package_status` | Meaning | HMI implication |
| --- | --- | --- |
| `READY` | The fixed root and required file set were discovered, the manifest/schema checks passed, and the service may evaluate viewport requests. | Offline map package is usable for viewport requests. |
| `PACKAGE_MISSING` | The fixed root or one or more required files are absent for the current discovery cycle. | Offline map is unavailable until a valid package appears. |
| `PACKAGE_INVALID` | The package was discovered but rejected during manifest/schema/format validation before any viewport data may be used. | Offline map is unavailable until the package is replaced or corrected. |
| `PACKAGE_CORRUPT` | The package initially looked valid, but later tile/landmark reads or integrity checks failed and the service must fail closed. | Offline map is unavailable until a later successful reload or restart. |

Rule: `OUT_OF_COVERAGE` is **not** a package-health state. It appears only in the per-request `viewport_status` field below.

### 11.2 Viewport request semantics

The minimal request contract for one viewport evaluation is:

| Request field | Type | Meaning |
| --- | --- | --- |
| `center_lat_wgs84` | number | Viewport center latitude in WGS84 decimal degrees. |
| `center_lon_wgs84` | number | Viewport center longitude in WGS84 decimal degrees. |
| `viewport_width_px` | integer | Target viewport width in pixels for the returned overlay payload. |
| `viewport_height_px` | integer | Target viewport height in pixels for the returned overlay payload. |
| `heading_valid` | boolean | Declares whether the current heading is trustworthy for orientation handling. |
| `heading_deg` | number | Current heading in degrees; only meaningful when `heading_valid=true`. |

Request rules:

1. The request is for exactly one current viewport; batch queries, multi-resolution requests, and cache hints remain out of scope.
2. `center_lat_wgs84` / `center_lon_wgs84` use the WGS84 coverage and lookup rules already locked in Sections 6 and 9.
3. When `heading_valid=false`, the service must ignore any stale `heading_deg` value and treat the request as north-up.
4. When `heading_valid=true`, the service may use `heading_deg` to produce a heading-aware viewport, but it must report the actually applied orientation back to HMI via the response field `orientation_mode`.

### 11.3 Viewport response semantics

The minimal response contract returned to HMI is:

| Response field | Type / values | Meaning |
| --- | --- | --- |
| `package_status` | `READY` \| `PACKAGE_MISSING` \| `PACKAGE_INVALID` \| `PACKAGE_CORRUPT` | Current package-health result for the fixed Yuhang package contract. |
| `viewport_status` | `VIEW_READY` \| `VIEW_UNAVAILABLE` \| `OUT_OF_COVERAGE` | Per-request result distinct from package health. |
| `orientation_mode` | `NORTH_UP` \| `HEADING_UP` | Orientation actually applied to the returned viewport payload. |
| `road_overlay_state` | `READY` \| `EMPTY` | Whether a viewport-scoped road overlay payload is present for this response. |
| `road_overlay_width_px` | integer | Returned road overlay width; present only when `road_overlay_state=READY`. |
| `road_overlay_height_px` | integer | Returned road overlay height; present only when `road_overlay_state=READY`. |
| `road_overlay_format` | string | Returned road overlay format token; first slice uses `"1BPP_VIEW"` when `road_overlay_state=READY`. |
| `road_overlay_payload` | opaque bytes | Viewport-scoped road overlay payload; present only when `road_overlay_state=READY`. |
| `landmarks` | list | Zero or more viewport-scoped landmark items; explicit empty list when no landmarks are available for the response. |

Each `landmarks` entry is display-ready and carries only:

- `label_text`
- `anchor_x_px`
- `anchor_y_px`

Response rules:

1. `viewport_status=VIEW_UNAVAILABLE` is used when `package_status != READY`. In that case the response must also set `orientation_mode=NORTH_UP`, `road_overlay_state=EMPTY`, and `landmarks=[]`.
2. `viewport_status=OUT_OF_COVERAGE` is used only when `package_status=READY` but the current viewport center falls outside the locked WGS84 bbox. In that case the response must also set `orientation_mode=NORTH_UP`, `road_overlay_state=EMPTY`, and `landmarks=[]`.
3. `viewport_status=VIEW_READY` means the service successfully evaluated the request against a usable package. `road_overlay_state` may still be `EMPTY` for a blank road result, and `landmarks` may still be `[]`; those are explicit empty results, not parser failures.
4. `orientation_mode=NORTH_UP` is mandatory whenever `heading_valid=false`.
5. `orientation_mode=HEADING_UP` is allowed only when `heading_valid=true` and the service actually applied heading-aware orientation to the returned viewport payload.
6. HMI renders only the returned `road_overlay_*` payload and `landmarks` list for the current response; it does not reconstruct tile IDs, byte offsets, or disk paths.

### 11.4 Non-leak rule and responsibility split

HMI must **not** see or depend on any of the following:

- `/data/YHMAP/`
- `MANIFEST.JSN`, `TILES.BIN`, or `LMARK.BIN`
- manifest keys such as `schema_ver`, `bbox_wgs84`, `tile_store`, or `landmark_store`
- tile IDs, row/column math, directory-entry sizes, or byte offsets
- parser-internal file errors such as short reads, seek failures, or integrity-check implementation details

Instead, the responsibility split is locked as:

- `OfflineMapService` owns fixed-root discovery, manifest parsing, bbox evaluation, tile lookup, landmark lookup, and translation into viewport-scoped payloads;
- HMI consumes only `package_status`, `viewport_status`, `orientation_mode`, the optional road overlay payload, and the optional landmark list;
- HMI must not construct file paths, parse package files, inspect manifest fields, or infer package internals from service failures.

This keeps the HMI contract stable even if later tasks refine the internal binary file structure.

## 12. Reviewer Checkpoints for MAP-1C

After this document exists, a reviewer should be able to answer the following without guessing:

- Where does the first offline package live?
  - `/data/YHMAP/`
- How many active packages are supported in the first slice?
  - exactly one
- What is the minimum file set?
  - `MANIFEST.JSN`, `TILES.BIN`, `LMARK.BIN`
- How does the layout avoid small-file fanout?
  - all tiles are consolidated into `TILES.BIN`; all landmarks are consolidated into `LMARK.BIN`
- What minimum manifest fields exist?
  - the fields listed in Section 6, including fixed bbox/grid defaults used by the example lookup
- What is the package budget?
  - `1348 KiB` (`~1.32 MiB`), comfortably below the locked `8192 KiB` (`8 MiB`) cap
- Can one lat/lon point be traced to a tile and landmark bucket?
  - yes; the example point in Section 9 resolves to `tile_id=65` and byte offset `1104` in both binary directory areas
- What package-health states can HMI observe?
  - `READY`, `PACKAGE_MISSING`, `PACKAGE_INVALID`, `PACKAGE_CORRUPT`
- What viewport request fields are required at the handoff boundary?
  - `center_lat_wgs84`, `center_lon_wgs84`, `viewport_width_px`, `viewport_height_px`, `heading_valid`, `heading_deg`
- What viewport response fields are required at the handoff boundary?
  - `package_status`, `viewport_status`, `orientation_mode`, `road_overlay_state`, `road_overlay_width_px`, `road_overlay_height_px`, `road_overlay_format`, `road_overlay_payload`, `landmarks`
- Is `OUT_OF_COVERAGE` a package-health state?
  - no; it is only a per-request / per-viewport result while `package_status` remains `READY`
- Does HMI depend on file names, manifest keys, tile IDs, byte offsets, or parser-internal file errors?
  - no; only the future service layer does
- How do missing/invalid/out-of-coverage/corrupt states degrade?
  - through service-owned `package_status` plus per-request `viewport_status`, with HMI falling back to explicit empty overlay/landmark results rather than raw disk access

## 13. Deferred Beyond MAP-1C

The following items are still intentionally deferred beyond this task:

- exact runtime parser implementation and memory-management policy;
- cache/eviction strategy for viewport tile loading;
- final concrete C++ class/function signatures and async execution details for `MAP-2`;
- HMI rendering integration and label-decluttering behavior for `MAP-3`; and
- compression, multi-package support, multi-resolution support, or package-install workflows.

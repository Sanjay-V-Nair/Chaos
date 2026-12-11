# `.chaos` container format, version 1.0

This is the byte-level contract between the Chaos Engine writer and every reader, including the Unity plugin. The container layout is frozen: version 1.x readers must accept every file described here. Only chunk payloads evolve, and each payload records its own version.

All integers are little-endian and unsigned.

## File header (16 bytes)

| Offset | Size | Field |
|---|---|---|
| 0 | 8 | signature `89 43 48 41 4F 53 0D 0A` (`\x89CHAOS\r\n`) |
| 8 | 2 | u16 major = 1 |
| 10 | 2 | u16 minor = 0 |
| 12 | 4 | u32 file flags = 0 |
| 16 | … | chunks, back to back; the last one is always `END ` |

## Chunk

| Offset | Size | Field |
|---|---|---|
| 0 | 4 | u32 payload length in bytes (unpadded) |
| 4 | 4 | type, 4 ASCII characters |
| 8 | 4 | u32 flags; bit 0 = critical, other bits 0 |
| 12 | 4 | u32 reserved = 0 |
| 16 | len | payload |
| 16 + len | pad | zero bytes up to a multiple of 16 |
| … | 8 | u64 XXH64 (seed 0) of the 16-byte chunk header followed by the unpadded payload |
| … | 8 | u64 reserved = 0 |

A chunk takes `16 + round_up(len, 16) + 16` bytes. Readers ignore flag bits 1–31 and accept any byte values in the type. Because the file header is 16 bytes, every payload starts on a 16-byte boundary in the file.

## End of file

Every file ends with an `END ` chunk: payload length 0, flags = critical, 32 bytes in total. It must be the last thing in the file. A file without it was cut short, even if it was cut exactly between two chunks.

## Reader rules

Checked in this order. The first failure rejects the whole file.

1. File shorter than 16 bytes → `truncated`.
2. Signature differs → `bad_signature`.
3. Major ≠ 1 → `unsupported_version`. A higher minor is accepted.
4. For each chunk:
   1. Fewer than 16 bytes remain for the chunk header → `truncated`.
   2. `len` is larger than the whole file → `out_of_range`. Otherwise, `16 + round_up(len, 16) + 16` (computed in 64 bits) is larger than the bytes remaining → `truncated`.
   3. Hash differs → `hash_mismatch`.
   4. Type is `END `: any bytes after it → `out_of_range`; otherwise parsing is done.
   5. The type already appeared earlier in the file → `duplicate_chunk`.
   6. Unknown type with the critical bit set → `unknown_critical_chunk`.
   7. Unknown type without the critical bit → skipped.
5. The file ends before an `END ` chunk → `truncated`.

Reserved fields and padding are written as zero. Readers do not check them, so later minor versions may use them.

Payloads are 16-byte aligned relative to the start of the file. A reader that wants aligned in-memory access must load the file into a 16-byte-aligned buffer.

## Chunks

Payloads are defined in later versions; this table fixes only names and criticality.

| Type | Critical | Contents |
|---|---|---|
| `END ` | yes | Empty; marks the end of the file |
| `SKEL` | yes | Canonical capture skeleton: bone-name hashes, parents, bind pose |
| `TRAK` | yes | Track classes (default / constant / animated) and constant values |
| `SEGM` | yes | Codec version, per-segment bit-rate tables, ranges, packed samples |
| `CNTC` | no | Per-frame foot and hand contact bits |
| `CONF` | no | Per-frame, per-bone confidence (u8) |
| `EVNT` | no | Timeline events (prop attach/detach, VFX, SFX ids) |
| `META` | no | Source timebase and per-frame timestamps, tool version, settings hash |
| `RIGS` | no | The user's FBX rig, the motion re-solved in that rig's bone space, and the bone map to the canonical skeleton |

## v1 payloads (codec v1)

Codec v1 is the first released payload version; every later reader decodes it. Files with `SEGM` codec 0 (the
development-only v0 raw floats) fail with `unsupported_version`: re-bake them from their projects. All integers and
floats little-endian.

`SKEL` (critical): unchanged from v0.

| Size | Field |
|---|---|
| 2 | u16 layout = 1 |
| 2 | u16 bone count B, 1..1024 |
| per bone | u16 name length, name bytes (UTF-8), i16 parent (-1 = root), 3 × f32 bind offset from the parent, metres |

Every parent is -1 or an earlier bone. Bone 0's translation per frame is the root track; any other root bone sits
at its bind offset.

`TRAK` (critical): track classes. Tracks are each bone's rotation (0..B−1), then the root translation (B).

| Size | Field |
|---|---|
| 2 | u16 layout = 1 |
| 2 | u16 bone count, equal to SKEL's |
| per track | u8 class: 0 default (identity rotation / zero translation), 1 constant, 2 animated; class 1 adds 4 × f32 quaternion x, y, z, w (a reader normalizes it) for a rotation, 3 × f32 x, y, z for the root translation |

An animated rotation is stored per segment as three of its four components (x, y, z, w order) with one dropped,
the sign chosen so the dropped component is ≥ 0. A reader rebuilds the dropped one as
sqrt(max(0, 1 − a² − b² − c²)) and normalizes. The encoder drops the component whose smallest magnitude over the
segment is largest, so the rebuild stays accurate when a rotation nears a half turn.

`SEGM` (critical):

| Size | Field |
|---|---|
| 2 | u16 codec version = 1 |
| 4 | u32 frame count F; F × B ≤ 2^24 |
| 8 | f64 sample rate, Hz (> 0) |
| 8 | f64 time of frame 0, seconds |
| 2 | u16 animated track count A, equal to TRAK's class-2 count |
| 4 | u32 segment count S = ceil(F / 16) |
| 32 or 24 per animated track | per animated track (TRAK order): f32 clip-range min and f32 extent (≥ 0) per component, x, y, z, w for a rotation (32 bytes), x, y, z for the root translation (24 bytes). A component's range covers the frames where it is stored |
| S × 4 | u32 segment offsets from the start of segment data, non-decreasing, each ≤ the data size |
| rest | segment data |

Segment k covers frames [16k, min(16k + 16, F)). It holds:

1. ceil(A / 2) bytes of bit-rate indices, 4 bits per animated track, low nibble first.
2. ceil(A / 4) bytes of dropped components, 2 bits per animated track (0 x, 1 y, 2 z, 3 w), lowest bits first.
   The root translation's entry is 3 and ignored.
3. Per animated track: rate index 0 → 3 × u16 values; index 1..14 → 3 × u8 segment-range min then 3 × u8 extent;
   index 15 → nothing.
4. Bit-packed samples, least-significant bit first, track-major then frame then the three stored components,
   padded to a byte. Index 0
   tracks have no samples.

Bit-rate index → bits: 0, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 23.

- Segment range (indices 1..14): min = clip min + q_min / 255 × clip extent; extent = q_ext / 255 × clip extent.
- Index 0: the whole segment takes value = clip min + q / 65535 × clip extent.
- Index 15: samples quantize within the clip range.
- A sample q of b bits decodes to range min + q / (2^b − 1) × range extent.

The encoder chooses indices so every bone's three virtual vertices (0.03 m along its local axes) stay within
0.0001 m (0.01 cm) of their raw object-space positions, and checks the decoded result before writing.

`CONF` (ancillary): u32 F, u16 B, then F × B u8 confidences (value × 255, rounded; 0..1). Absent: confidence 1.

`CNTC` (ancillary): u32 frame count (must equal SEGM's F), then one byte per frame: bit 0 left foot planted, bit 1
right foot planted.

`META` (ancillary): UTF-8 `key=value` lines: `tool`, `source_hash`, `subject_height`, `rate_hz`, `solver`, `body`,
`hold_deg`.

`RIGS` (ancillary, phase 4a): the same motion on the user's FBX rig.

| Size | Field |
|---|---|
| 2 | u16 layout = 1 |
| 2 | u16 map count M (≤ 1024; 22 for the current canonical skeleton) |
| M × 2 | i16 rig bone per canonical bone, in canonical order; −1 = unmapped |
| 4 | u32 inner size, equal to the rest of the payload |
| rest | a complete v1 `.chaos` file of the rig clip (its own SKEL with rig names, parents and bind offsets; TRAK, SEGM, CONF, CNTC, META) |

The rig clip's bone 0 carries the root motion. A reader that ignores `RIGS` gets the canonical clip; a malformed
`RIGS` never stops the canonical clip from decoding.

## Reference files

`tests/codec/golden/clip_v1.chaos` (896 bytes) is a codec v1 clip (4 bones, 20 frames) written by the test "v1 golden decodes and re-encodes byte-for-byte"; every reader must decode it.


`tests/codec/golden/two_chunks.chaos` (160 bytes) holds a critical `SKEL` chunk with payload `abc`, an ancillary `META` chunk with payload bytes 0–19, and the `END ` chunk.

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
| `EVNT` | no | Timeline events (prop attach/detach, VFX, SFX ids) |
| `META` | no | Source timebase and per-frame timestamps, tool version, settings hash |
| `RIGS` | no | The user's FBX rig, the motion re-solved in that rig's bone space, and the bone map to the canonical skeleton |

## v0 payloads (development only)

Phase 2 stores a skeleton, a root track and local bone rotations. These payloads are not supported by any released reader; phase 3 replaces them with codec v1 and its own version number. Phase 1 files (SKEL layout 0, joint positions) fail with `unsupported_version`: re-bake them. All integers and floats little-endian.

`SKEL` (critical):

| Size | Field |
|---|---|
| 2 | u16 layout = 1 |
| 2 | u16 bone count B |
| per bone | u16 name length, name bytes (UTF-8), i16 parent (-1 = root), 3 × f32 bind offset from the parent, metres |

Every parent is -1 or an earlier bone (parents come before children), else `invalid_argument`. The Phase 2 solver writes 22 bones with Unity Humanoid names (Hips first); a root bone's offset is its bind-pose position.

`SEGM` (critical):

| Size | Field |
|---|---|
| 2 | u16 codec version = 0 (raw floats) |
| 4 | u32 frame count F |
| 8 | f64 sample rate, Hz (> 0) |
| 8 | f64 time of frame 0, seconds |
| per frame | 3 × f32 root position (metres, Y up), then per bone 4 × f32 local rotation (w, x, y, z) + f32 confidence |

The payload is exactly 22 + F·(12 + 20·B) bytes. Every float is finite and every quaternion has |1 − ‖q‖| ≤ 0.001, else `invalid_argument`. Frame f is at start + f / rate.

`CNTC` (ancillary): u32 frame count (must equal SEGM's F), then one byte per frame: bit 0 left foot planted, bit 1 right foot planted.

`META` (ancillary): UTF-8 `key=value` lines. The Phase 2 bake writes `tool`, `source_hash`, `subject_height`, `rate_hz` and `solver=phase2`.

## Reference file

`tests/codec/golden/two_chunks.chaos` (160 bytes) holds a critical `SKEL` chunk with payload `abc`, an ancillary `META` chunk with payload bytes 0–19, and the `END ` chunk.

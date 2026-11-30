# SHA-256 Hardware Accelerator (Verilog)

A SHA-256 implementation in Verilog-2001 that takes the message **one byte per
clock** and does its own padding. Most open SHA-256 cores accept a pre-padded
512-bit block and leave padding to software; this one does the whole job in
hardware, from a byte stream to a 256-bit digest.

All RTL is in [`sha256.v`](sha256.v).

---

## Module hierarchy

```
sha256_top        byte input, length capture, padding, block forming,
                  two 512-bit buffers          -- ONE always block
  main            message schedule + 64 compression rounds
    sigma         small sigma0 / sigma1
    T1            h + Sigma1(e) + Ch(e,f,g) + K + W
    T2            Sigma0(a) + Maj(a,b,c)
    sha256_k_rom  the 64 round constants
```

`main` is a self-contained block compressor: give it a padded 512-bit block and
a `start` pulse, it returns `done` 65 clocks later. `H0..H7` persist across
blocks of the same message, so chaining is automatic.

---

## Interface

```verilog
module sha256_top(
    input  wire         clk,
    input  wire         rst,       // async, active high
    input  wire         start,     // 1-cycle pulse, begins a new message
    input  wire [7:0]   data_in,
    output wire         ready,     // top accepts data_in this cycle
    output reg          done,      // 1-cycle pulse, digest valid
    output reg  [255:0] out
);
```

### Input protocol

1. Pulse `start` for one cycle while the core is idle.
2. Starting the **next** cycle, present 8 bytes of **message length in bytes**,
   big-endian (MSB first). `ready` is high for all eight.
3. `ready` drops for one cycle while the padding arithmetic is computed.
4. Present the message bytes. **Hold the current byte whenever `ready == 0`** —
   the sender must not advance.
5. `done` pulses for one cycle with the digest on `out`.

```
clk     __|‾|__|‾|__|‾|__|‾|__|‾|__|‾|__ ...
start   __|‾‾‾|______________________________
data_in  X  X | L7 | L6 | ... | L0 | X | M0 | M1 ...
ready   ______|‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾|___|‾‾‾‾‾‾‾ ...
                 8 length bytes      ^ CALC
```

`ready` is not optional. The compression core needs 67 clocks per block while a
block is only 64 bytes, so the input side is permanently faster than the core
and must be throttled — roughly 3 stall cycles per 64 bytes in steady state.

---

## How the padding works

All of the padding arithmetic is done **once**, in the `CALC` state, from two
quantities:

```
tail  = msg_len[5:0]          byte position of the 0x80 marker in its block
N     = (msg_len + 72) >> 6   total number of padded blocks

zeros = tail <= 55  ?  55 - tail      padding fits in the current block
                    : 119 - tail      padding spills into one more block
```

The `119 - tail` case is `(63 - tail)` zeros to finish the current block plus 56
more at the start of the next one.

The correctness invariant, which holds in both branches:

```
msg_len + 1 + zeros + 8  ==  64 * N
```

Because `zeros` is precomputed, the padding states are plain countdowns — the
spill into a second block needs no special case, the counter simply runs past
the block boundary. Worked examples:

| `msg_len` | `N` | `zeros` | marker lands at |
|---:|---:|---:|---|
| 0 | 1 | 55 | block 0, byte 0 |
| 3 (`"abc"`) | 1 | 52 | block 0, byte 3 |
| 55 | 1 | **0** | block 0, byte 55 |
| 56 | 2 | 63 | block 0, byte 56 |
| 64 | 2 | 55 | block 1, byte 0 |
| 120 | 3 | 63 | block 1, byte 56 |
| 128 | 3 | 55 | block 2, byte 0 |

`msg_len == 55` is the edge case worth remembering: zero zero-bytes, so
`FILL_MARK` jumps straight to `FILL_LEN`.

---

## Top-level FSM

```
IDLE -> READ_LEN -> CALC -+-> FILL_DATA -> FILL_MARK -+-> FILL_ZERO -+-> FILL_LEN -> WAIT_LAST
                          |                           |              |                  |
                          +---------------------------+   (zeros==0) +------------------+
                             (msg_len == 0)                                             |
                                                                                        v
                                                                                      IDLE
```

Everything lives in a single `always @(posedge clk or posedge rst)` block,
organised top to bottom as:

1. **byte select** — `take` / `nxt_byte` (blocking assignments; wires in disguise)
2. **core completion** — release the buffer, capture the digest if it was the last block
3. **input FSM** — `case (state)`, transitions gated on `take`
4. **buffer write** — one shift-register write shared by all four fill states

Section 1 exists so that section 4 is written once instead of four times.

---

## Double buffering

Two 512-bit buffers, `msg1` and `msg2`. `buf_ready[k]` means buffer `k` holds a
finished block that `main` has not consumed yet.

The key rule: **`buf_ready[dispatch_sel]` is cleared on `core_done`, not at
dispatch.** Holding the flag for the whole compression makes it structurally
impossible for `fill_sel` to collide with the buffer the core is reading, so no
extra guard logic is needed. When both buffers are occupied, `take` simply goes
to 0 and the FSM stands still — there is no separate wait state.

Sections 2 and 4 both write `buf_ready`, but never the same bit in the same
cycle: if `core_done` fires then `buf_ready[dispatch_sel] == 1`, and if
`fill_sel == dispatch_sel` then `fill_free == 0`, so `take == 0`.

---

## Timing

| | clocks |
|---|---:|
| `main`: accept `start` | 1 |
| `main`: 64 compression rounds | 64 |
| `main`: update `H0..H7` (`done` asserted here) | 1 |
| `sha256_top`: release buffer, flip `dispatch_sel` | 1 |
| **total per 512-bit block** | **67** |

Input reception and compression fully overlap — while `main` works on one
buffer, `sha256_top` fills the other.

Total latency for a message is roughly `10 + 64*N + 67` clocks plus stall
cycles: about 145 for `"abc"`, about 340 for a 128-byte message.

The message schedule uses the `W_current` bypass: for rounds 16–63 the new word
is computed combinationally and fed into the round in the same cycle it is
produced, never read back from the register. This is what keeps the design at
one round per clock.

---

## Verification

Reference digests. The 0-byte and `"abc"` values are the published FIPS-180-4
vectors; for the sized cases the message is the bytes `'a','b','c',…` cycling
through a–z.

| bytes | SHA-256 |
|---:|---|
| 0 | `e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855` |
| 3 (`"abc"`) | `ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad` |
| 55 | `595615dbe4f0f407ae397d08b4c2cb870cb9b0e11937416f950c5160acf9c005` |
| 56 | `784f623b787495078e93ff28a25b581df0584055a7e71d8cd90c454716b92f51` |
| 64 | `2fcd5a0d60e4c941381fcc4e00a4bf8be422c3ddfafb93c809e8d1e2bfffae8e` |
| 120 | `c9512b08619c19fbb503c7da6b46ef20301e5f7a7a5f43989182398536f5c5c8` |
| 128 | `6c05be2c4268843ae47e68e611277ce62c02153f2f4d2e1e2a1a4b44f766cf74` |

Regenerate for other content with:

```sh
python -c "import hashlib; print(hashlib.sha256(b'a'*55).hexdigest())"
```

Beyond the digests, the cases worth covering directly are:

- Block count `N` and padding at block boundaries (55 / 56 / 64 are the edges).
- The 120- and 128-byte cases, where block 3 reuses buffer 0 — this exercises
  the stall path when both buffers are occupied.
- Two messages back to back through a single `rst`, which exercises `core_rst`
  and would expose a stale `H0..H7`.
- A sender that deliberately pauses mid-message, to confirm no bytes are lost.

### Status

**Not yet simulated.** The RTL has been reviewed statically — block balance,
multi-driver hazards in the single always block, and the padding arithmetic
hand-traced against all seven vectors above — but it has not been elaborated by
a compiler or run against a testbench. Testbenches are the next step.

---

## Known limitations and possible improvements

- **`W` is a 64-entry array (2048 bits) where 16 would do.** Nothing ever reads
  further back than `W[i-16]`, so a 16-entry sliding window would cut the
  storage by 75% and replace four variable-index reads (four 64-to-1 muxes) with
  fixed taps. Smaller and faster, purely internal to `main`.
- **`block_reg` in `main` is redundant.** Because `sha256_top` holds the buffer
  until `core_done`, the block is already frozen and `main` could read `data`
  directly. Dropping it saves 512 flops. Alternatively, release the buffer at
  dispatch and flip `dispatch_sel` there, which buys one clock per block
  (67 → 66). Do one or the other, not half of each.
- **`core_rst` is reset abuse.** A new message is signalled by pulsing the
  core's reset to clear `H0..H7`. An explicit `init` / `next` pair (as in
  secworks/sha256) would be cleaner and would allow back-to-back messages with
  no dead cycles.
- `start` is only sampled in `IDLE`; there is no mid-message abort.
- SHA-224 is not supported.

## License

Not yet specified.

thankyou...

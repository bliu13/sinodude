# Known issues

Open findings from the hardening audit of the firmware and host tool. The audit
reviewed both sides line by line and fixed what it could prove wrong — bounded
command I/O, the CDC configure request, a short-payload write guard, Intel HEX
above 64 KiB, and several host-side panic paths (see the git history). The
items below were confirmed against the code but deliberately left open: each
needs information the project does not have yet (vendor ICP spec, bench
measurement), or a fix that changes the wire protocol or shared behavior rather
than hardening it.

Items marked **[code TODO]** carry a `TODO(KI-n)` comment at the affected site.
This is a living document: update or close entries as they are resolved.

**Severity** — **High**: can wedge the programmer, corrupt target data, or
require recovery hardware. **Medium**: wrong or ambiguous behavior in conditions
the current test matrix does not exercise. **Low**: strictness or design nit, no
known impact.

## KI-1 — Serial-host reads block forever (Medium)

**Where:** `read_byte` / `read_bytes` in `src/programmer/sinodude_serial.rs`.

**What happens:** responses are read with `read_exact`, which blocks until the
requested bytes arrive — there is no read timeout. The Ctrl+C cancellation token
is only consulted between operation chunks, so if the programmer goes silent
mid-command (firmware crash, unplugged cable, USB reset) the process sits inside
`read_exact` and only `kill -9` frees it. The sinolink backend already caps its
transfers (`BULK_TIMEOUT`, 10 s, in `src/programmer/sinolink.rs`), so the serial
backend is the outlier.

**Impact:** a hung `sinodude` process after any link loss mid-command. No
protocol state is corrupted, but the user must force-kill.

**Why open:** the natural fix changes I/O behavior shared by every
sinodude-serial operation, and slightly changes the error surface; it deserves
a dedicated change with its own review rather than riding along with hardening.

**Proposed fix:** follow the sinolink precedent — bound the read, and check the
cancellation token per poll so Ctrl+C is always responsive:

```rust
// in SinodudeSerialProgrammer::new
port.set_read_timeout(Some(Duration::from_millis(100)))?;

// read_byte / read_bytes: read_exact cannot be kept as-is (it propagates the
// timeout error instead of letting a retry loop absorb it), so poll instead:
let mut buf = [0u8; 1];
loop {
    self.check_cancelled()?; // Ctrl+C now interrupts
    match self.port.read(&mut buf) {
        Ok(1) => return Ok(buf[0]),
        Ok(_) => continue,
        Err(ref e) if e.kind() == std::io::ErrorKind::TimedOut => continue,
        Err(e) => return Err(e.into()),
    }
}
```

Optionally add an overall deadline so a permanently dead link becomes an error
instead of an endless poll.

## KI-2 — `CMD_SEND_KEY` marker byte cannot carry failure (Low, protocol design)

**Where:** the `CMD_SEND_KEY` arm of the firmware command loop and
`IcpController::icp_send_key` (`firmware/src/main.rs`); consumed by
`send_unlock_key_if_present` in `src/programmer/sinodude_serial.rs`.

**What happens:** unlocking a protected chip writes an 8-byte key; the firmware
then reads one verification byte back from the customer-option area and answers
`RSP_DATA` plus that byte. On failure the read yields `0`, so the marker is
ambiguous — `0` can mean "write failed" or a legitimate read-back of `0x00`. The
response carries no failure signal.

**Impact:** none today — the host discards the marker and re-verifies with a
follow-up `CMD_GET_ID` (`0xffff` ⇒ `UnlockKeyRejected`). The hazard is a future
host implementation that trusts the marker byte.

**Why open:** changing the response format is a wire-protocol change; old and new
host/firmware pairs would disagree, so it needs a versioned change.

**Proposed fix:** bump `VERSION_MINOR` and make failure explicit.

- Firmware: have `icp_send_key` report failure (e.g. return `Option<u8>`); the
  command arm answers `RSP_ERR` instead of `RSP_DATA` + `0`.
- Host: `send_unlock_key_if_present` maps `RSP_ERR` to `UnlockKeyRejected`; keep
  the `CMD_GET_ID` re-check as defense in depth.
- Compatibility: an old host paired with new firmware reads `RSP_ERR` (0xFF)
  where it expects `RSP_DATA` and fails loudly with `InvalidResponse` — a visible
  error rather than silent ambiguity, which is the right direction for a
  programming tool.

## KI-3 — Read space-select byte unverified for chip types 2/4/6/7 (Medium, needs verification) [code TODO]

**Where:** `IcpController::icp_read_flash` in `firmware/src/main.rs`.

**Context:** ICP command `0x46` selects which memory space subsequent reads or
writes apply to. The constants differ per space and, apparently, per chip type:
`icp_select_program_space` uses `0xFE` for type 0 and `0xF0` for types 2/4/6/7,
`icp_select_erase_space` uses `0xF0` for all types, but the read path hardcodes
`0x46 0xFE 0xFF` for every type except 1.

**What happens:** either read space legitimately uses a different constant than
program space, or reads on types 2/4/6/7 address the wrong space. There is no
evidence either way in the repo and no public spec was found. Inference, clearly
labeled: those chip types are supported by the host tool, so if reads were broken
on them the failure would presumably have been noticed — which weakly favors
"`0xFE` is correct for reads", but that is not proof.

**Why open:** changing the constant on a guess could break chip types that work
today. Evidence first.

**Proposed fix:**

1. Settle the constant: check the SinoWealth ICP documentation (including any
   ICP sequences recoverable from the vendor updater), or bench-test — patch the
   firmware to send `0xF0` for a type 2/4/6/7 chip and compare the read-back
   against a known-good dump.
2. If per-type values are needed, replace the hardcoded bytes with a helper
   mirroring `icp_select_program_space`'s match (e.g. `fn read_space_select(chip_type: u8) -> u8`)
   used by `icp_read_flash`, and audit the erase path for the same question.
3. Record the outcome here and in the affected part definitions.

## KI-4 — Control-transfer ZLP heuristic (Low, latent) [code TODO]

**Where:** `Cdc::send_control` in `firmware/src/usb_cdc.rs`.

**Context:** a USB control transfer's data stage must end with a short packet
(fewer bytes than the endpoint's max packet size) or, when the payload is an
exact multiple of that size, with a zero-length packet (ZLP) so the host knows
the stage is over. This endpoint's max packet size is 64 bytes.

**What happens:** `send_control` releases a trailing short packet when
`sent % 64 != 0`, and otherwise sends a ZLP only when `len < length` — i.e. only
when the device had less data than the host asked for. When the host asks for
exactly a multiple of 64 bytes and the device has exactly that much, the last
packet is full and no ZLP is emitted; the host waits for more data until the
transfer times out.

**Impact:** none today — every control request this firmware answers is smaller
than 64 bytes or not a multiple of it (descriptors are 8/18/25 bytes,
configuration is 1 byte). Latent for any future request that crosses the line.

**Why open:** no known trigger, and the path is timing-sensitive USB that works
against real hosts; the fix should land with a test.

**Proposed fix:** make the ZLP condition the packet-boundary condition:

```rust
if sent % EP_FIFO_SIZE != 0 {
    // trailing partial packet already released by the send loop
    self.ueintx_write(UEINTX_CLEAR_IN);
} else if self.wait_ueintx(UEINTX_TXINI) {
    // last packet was full: end the data stage with a ZLP
    self.ueintx_write(UEINTX_CLEAR_IN);
}
```

A ZLP for `sent == 0` falls out of this too (0 is a multiple of 64). Verify with
a host that requests a 64-byte-multiple control IN transfer — e.g. a temporary
debug descriptor of exactly 64/128 bytes — before removing the TODO.

## KI-5 — CDC strictness minors (Low)

**Where:** `firmware/src/usb_cdc.rs`. Three independent gaps, none with a known
impact:

- **ALLOC wait:** `configure_endpoint` writes the endpoint configuration but
  does not wait for the endpoint's allocation bits (RXALC/TXALC in UEINTX)
  before the endpoint is used. Benign at current clock speeds; the existing
  bounded `wait_ueintx` helper could be reused if strictness is wanted.
- **bmAttributes:** the device descriptor says `0x80` (bus-powered). Cross-check
  the power-source bits against the documented board power scheme and the
  Arduino Leonardo convention; change descriptor or comment, whichever is
  wrong. No code change expected.
- **REQUEST_RECIPIENT_MASK:** `0x03` masks out the recipient field's reserved
  bits, so a malformed request with reserved bits set is accepted; `0x1F` would
  stall it at the mask check. One-constant change, low value.

## KI-6 — License metadata contradicts the LICENSE file (licensing)

Not a runtime finding — the severity scale above covers firmware/host behavior
— but recorded here because it affects whether and on what terms others may use
the tool.

**Where:** `Cargo.toml` declares `license = "MIT"`; the `LICENSE` file is the
verbatim GNU GPL version 3 text.

**What happens:** the two declarations disagree. Manifest-reading tooling
(`cargo publish`, crates.io, license auditors) reports MIT, while anyone reading
the repository sees GPL-3.0.

**Impact:** none on the tool's behavior. The impact is legal and practical: the
terms for use, modification, and redistribution are ambiguous, a real barrier to
adoption, forking, packaging, and upstream acceptance.

**Why open:** which license is intended is the maintainer's call, not something
to settle unilaterally in a hardening branch. The GPL-3.0 `LICENSE` file
suggests GPL was intended and the manifest field is a metadata error, but that
is an inference, not a confirmation.

**Proposed fix:** confirm the intended license upstream, then make the two
agree. If GPL-3.0 is intended (as the `LICENSE` file indicates), set the
manifest to the matching SPDX identifier — `license = "GPL-3.0-only"` (or
`GPL-3.0-or-later` if "or later" is meant). If MIT was intended, replace the
`LICENSE` file with the MIT text. Until resolved, treat the repository
`LICENSE` file (GPL-3.0) as controlling, since it is the legal document.

## Testing limitations

- The firmware is a `#![no_std] #![no_main]` bare-metal AVR binary: there is no
  on-target test harness, so unit tests do not apply; verification is the bench
  checklist below. Host-side testing of pure logic (the `HostIo` budget
  accounting, protocol framing) would require splitting the crate into a
  platform-independent library plus a thin AVR binary — worth it only if the
  firmware grows substantially more logic.
- The programmer wire protocols need real hardware or a virtual serial port;
  the logic around them — Intel HEX parsing, sector-range arithmetic, CLI
  parsing and formatting — is unit-tested (`cargo test`).
- `src/parts/*.rs` is auto-generated part data and is not hand-tested.

## Bench-test checklist

- [ ] Flash the `sinodude-serial` 32U4 build to a Leonardo; confirm it
      enumerates as CDC and that Caterina is intact (reset button → programming
      mode still works).
- [ ] `ping`, `get_version`, `get_id`, `get_config` against a connected target.
- [ ] Full flash read of a known board; compare against a known-good dump.
- [ ] Write/erase round-trip on a sacrificial board.
- [ ] Host-death recovery: kill the host tool during a long flash write; the
      programmer should return to idle and accept a new command after reconnect
      (bounded command I/O), not hang.
- [ ] KI-1 (after fix): unplug the programmer mid-operation; Ctrl+C should exit
      the host tool instead of hanging.
- [ ] KI-3: bench-test a chip type other than 1 (2/4/6/7) to settle the
      space-select constant.

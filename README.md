# OnePlus-2-Emulator

A from-scratch ARMv8 (AArch64) emulator written in C11 that runs the
OnePlus 2 XNU kernel payload (`xnu-8020.140.41`, iOS 15.6, MSM8994)
entirely in software — no phone, no hardware, no shim execution.

The emulator reads the kernel directly from an Android boot image
(`out/xnu-boot.img`), locates the `OP2XNU01` payload inside the ramdisk,
reproduces the loader's segment copies, installs the ADT and `boot_args`,
and starts the guest at the computed entry physical address.

## Layout

| File | Role |
|---|---|
| `main.c` | CLI, execution loop, progress sampler, self-test suite (64 tests) |
| `loader.c/.h` | Android boot-image + OP2XNU01 payload parsing, boot_args/ADT setup |
| `mem.c/.h` | Lazy guest-RAM pages, MMIO dispatch, ramoops/panic console capture |
| `mmu.c/.h` | Software ARMv8 S1 page-table walks (TTBR0_EL1/TTBR1_EL1) |
| `cpu.c/.h` | AArch64 interpreter: integer/SIMD ISA, exceptions, sysregs |
| `gic.c/.h` | Minimal GICv2 model (distributor + CPU interface) |
| `timer.c/.h` | Deterministic 19.2 MHz virtual timer (CNTP/CNTV) |
| `Makefile` | builds `./op2emu` with the system C compiler |

## Build & run

```sh
make
./op2emu --selftest
./op2emu --boot-img /path/to/xnu-boot.img --load-only
./op2emu --boot-img /path/to/xnu-boot.img --max-insns 500000000
```

`--boot-img` is required for anything beyond `--selftest`; the boot image
is not included in this repository.

## Implemented

- Integer core: add/sub/logic/shift/mul/div, flags, all branch forms,
  bitfield, moves, variable shifts, data-processing (1/2 source).
- Memory: load/store all addressing modes (incl. register-offset with
  extend), pairs, exclusives, literal, PC-relative.
- Exceptions: EL1 sync/IRQ/FIQ entry with architecturally correct
  SPSel handling, SVC, ERET, SPSel, DAIF.
- MMU: full S1 translation via TTBR0/TTBR1, translation faults, DC ZVA,
  `AT S1E*` translation instructions.
- ASIMD/NEON: three-same ops, mul/mla/mls/pmul/pmull, shifts, ext, rev,
  cnt, addv, xtn, dup, compare, bit-select, multi-structure ld/st.
- System: sysreg backing store, CNT* timers, GICv2, PS_HOLD reset.
- Devices: ramoops ring buffer → panic log capture, serial console hook.

## Status

The kernel boots over two billion instructions deep with real output:
DRBG (HMAC-DRBG/SHA-256) produces genuine digests, all CPUs come online,
AMFI/Sandbox/Quarantine policies load, platform drivers probe, and
execution passes `vm_init_before_launchd` into late driver/IOKit
bring-up. An SDHCI eMMC device model (`sdhci.c`, MSM8994 SDCC registers
+ block-image backing via `--emmc-img`) is wired in for the custom
`op2_emmc` `rd=emmcroot0` root-device path; work is ongoing on the
remaining device models needed for `mountroot`.

Notable bugs found and fixed along the way: `MOVN` width, `TST` flag
handling, SPSel/DAIF immediates, `AT S1E*` returning real translations,
SIMD multi-structure element widths, `EXTR` mask width (6-bit LSB),
missing AdvSIMD multiply group, integer `rev` misdecoded as `udiv`
(corrupted SHA-256 → HMAC-DRBG `V == Vprev` → `cc_try_abort` panic),
missing AdvSIMD `rev16/32/64`, and SPSel being incorrectly forced to 1
on exception entry/ERET (SPSel is *not* part of SPSR — this corrupted
the stack pointer after the first timer IRQ and sent the guest to PC 0).
Later SIMD gaps filled during bring-up: compare-with-zero immediates
(CMEQ/CMGE/CMGT/CMLE/CMLT), `bsl`, scalar `addp`, single-structure
`st1/ld1` multi-register forms, and the pairwise-long group
(`sadalp/uadalp/saddlp/uaddlp`), scalar-FP converts (`scvtf/ucvtf/fcvt`),
AdvSIMD ORR/BIC vector-immediate and `movi d*` byte-mask forms, and
cache-ID sysregs `CLIDR/CCSIDR/CSSELR` (Kryo 64-byte lines — the missing
CCSIDR had made the kernel compute 16-byte lines, which broke
per-CPU page-queue alignment and panicked in `vm_init_before_launchd`).

stderr carries `[bracketed]` diagnostic traces from PC-gated watches
used during bring-up; they are harmless and can be ignored (or removed).

## License

See repository for details. The kernel payload itself is not part of
this project.

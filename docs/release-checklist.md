# Controller release checklist

Use this checklist for the `fantuznet/OpenTheremin_V4_with_MIDI` controller releases. [Product PR #1](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/pull/1) established the controller baseline. [PR #11](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/pull/11) merged the calibration, EEPROM and MIDI scheduling follow-up. GaudiLabs and `fantuz/OpenThereminV4` provide hardware references and selected firmware fixes.

## Historical v2.2.0 controller release

[v2.2.0](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/releases/tag/v2.2.0) is the stable muted 31,250-baud USB MIDI controller build. Its sketch is identical to the one in `36233e6`. It pairs with [OpenTheremin Bridge v0.2.1](https://github.com/fantuz/OpenTheremin-Bridge/releases/tag/v0.2.1), which retains the forwarding code previously tested with v0.2.0. The release uses the same sketch-only HEX that passed calibration, the settings-save gesture, EEPROM retention after power removal and USB MIDI on a physical V4. The bench also observed legacy migration on an earlier build and confirmed the release image preserved the legacy bytes. [Calibration evidence](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/pull/11#issuecomment-7625152735) · [Settings and USB evidence](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/pull/11#issuecomment-7625333760)

The 12-byte limit passed AVR simulation. [MCU TX timing on the physical board](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/issues/12) and [the add-on DIN output](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/issues/6) remain open. Hardware claims for either feature require its own physical verification.

## 1. Source and lineage

- [ ] The release commit is in the GaudiLabs -> MrDham -> fantuznet product ancestry.
- [ ] Any selected change from GaudiLabs/fantuz reference code has its behavior reviewed as a port, not accepted through a wholesale history merge.
- [ ] The candidate commit is named in the release notes: ____________________.
- [ ] `git status --short` is empty before the release build.
- [ ] The version tag points at the reviewed release commit. If documentation changed after hardware testing, confirm the sketch and build inputs match and the rebuilt HEX has the same SHA-256.
- [ ] The release notes state whether the image has completed the physical-board worksheet.

Use a pre-release for an image with only emulator evidence and identify the physical checks still needed. A stable controller release requires the physical USB checks for the published profile.

## 2. Declared defaults

The following defaults apply to the opt-in controller. For the standard instrument, verify the [musical settings](../README.md#default-startup-configuration) and [Audio jack](audio.md) separately.

- [ ] Controller build definitions are `OT_CONTROLLER_PROFILE=1`, `OT_MIDI_BAUD=31250`, `OT_MIDI_THREE_BYTE_ONLY=1`, `OT_MUTE_AUDIO=1`, `OT_MIDI_SCHEDULER_TICKS=141` and `OT_MIDI_WINDOW_BYTES=12`.
- [ ] Fresh settings produce channel 2, loop CC7, rod CC18, trigger 127, lifecycle flags off, bend range 48, center register and first wavetable.
- [ ] Documentation explains that a valid controller-settings v2 record overrides those runtime defaults.
- [ ] The eight-position MrDham menu remains documented; the two lower menu knobs do not participate in calibration-save detection.
- [ ] Calibration-only behavior covers center/center and every other upper-pot position except the deliberate opposing endpoint bands.
- [ ] The settings-save gesture uses nine samples per upper pot and requires medians of Volume 0–7 and Pitch 1016–1023.
- [ ] Calibration integrity is described separately from controller settings: versioned `OTC1` slots are at EEPROM 96 and 128, while bytes 0–11 remain an unchanged, semantically checked legacy migration source.
- [ ] The default MIDI scheduler admits at most 12 complete bytes per 141-tick visit, prioritizes lifecycle safety traffic, coalesces continuous controllers and may replace only a not-yet-emitted legato target deferred for paired-rod fairness; Note Off and panic are never coalesced.

## 3. Reproducible build record

Record these in a text manifest distributed with the release:

| Field | Required value |
|---|---|
| Repository / source commit | |
| Tag | |
| Build date in UTC | |
| FQBN | `arduino:avr:uno` |
| Arduino CLI or IDE version | |
| Arduino AVR Boards version | `1.8.8` for comparison with the recorded candidate measurements, or the newly verified version |
| Compiler version | |
| Build definitions per image | |
| Flash / static RAM per image | |
| Regression command and result | |
| Physical board / test worksheet | |
| Paired bridge repository / tag / commit | |
| Bridge executable SHA-256 and command line | |
| Windows / CH340 driver / loopMIDI versions | |
| MIDI capture / evidence reference | |
| SHA-256 per published file | |

- [ ] Build in a new empty output directory.
- [ ] Capture the complete compile command and warnings.
- [ ] Compile every published profile from the same clean commit.
- [ ] Rebuild once in another empty directory and compare outputs or explain any non-deterministic metadata.
- [ ] Generate `SHA256SUMS` after final filenames are chosen.

## 4. Build and test matrix

| Image | Required for normal release | Required verification |
|---|:---:|---|
| Bridge-safe controller, 31,250, audio muted | Yes | Full emulator matrix and physical USB worksheet; DIN rows only when DIN support is claimed |
| Standards-aware, 31,250, variable-length MIDI | Optional | Emulator variable-length framing plus OpenTheremin Bridge test; separate physical DIN/Channel Pressure test when claimed |
| USB-only diagnostic, 115,200, audio muted | Optional | Emulator profile and physical USB/host-bridge comparison; label **not DIN-compatible** |
| Bridge-safe, 31,250, audio enabled | Optional | Audio-enabled ISR/LDAC phase sweep and physical audio regression |

- [ ] The regression matrix in [verification.md](verification.md) is complete for every published image.
- [ ] Sample-edge phase sweeps show no overlapping sample ISR and record the maximum cycles used.
- [ ] Mute, old-channel panic, CC reassignment refresh and lifecycle transitions are covered.
- [ ] Controller-settings records cover fresh, valid, corrupt, semantically invalid, torn, dual-slot and sequence-wrap EEPROM boot states.
- [ ] Controller-settings save/readback failure and the red-only failure latch are either demonstrated with physical fault evidence or explicitly listed as residual/source-reviewed rather than automated fault-injection coverage.
- [ ] Calibration records cover valid/corrupt slots, semantic bounds, torn writes, equal/newer/wrapped sequences, unchanged legacy migration and failed-migration retry.
- [ ] The bounded calibration solver covers success plus invalid, flat, unbracketed, non-monotonic and exhausted responses without committing a partial calibration.
- [ ] Calibration-only and opposing-rail settings-save paths cover the nine-sample median in simulation and on hardware where ADC endpoints matter.
- [ ] MIDI stress tests prove the 12-byte ceiling, complete-message framing, panic/Note-Off priority, note/bend order, atomic 14-bit rod pairs, latest-value coalescing, round-robin progress and a forced rod-reservation visit with no deferred-target bend leaking against the old note.
- [ ] The [physical smoke-test worksheet](hardware-smoke-test.md) is attached or linked from the release evidence.

## 5. Documentation and follow-ups

- [ ] README lineage points to GaudiLabs -> fantuz for reference and GaudiLabs -> MrDham -> fantuznet for the product.
- [ ] README defaults match the source definitions and static initializers.
- [ ] Timing figures match the compiler/core used for the release or are clearly labelled as earlier measurements.
- [ ] USB serial 31,250, physical DIN 31,250 and USB-only 115,200 are not described as interchangeable.
- [ ] Release notes name the exact compatible OpenTheremin Bridge tag and commit; they do not depend on `latest`.
- [ ] Known hardware limitations and unverified claims are listed in the release notes.
- [ ] Release notes distinguish the implemented nine-sample endpoint qualification from endpoint snapping, which is not implemented.
- [ ] The dual-slot calibration store, legacy migration and bounded 12-byte MIDI scheduler are described as release features only after their automated cases pass.
- [ ] Hardware claims identify whether the median endpoint gesture, calibration power-cycle, MCU-TX scheduler trace, legacy migration and physical DIN rows passed or remain explicitly unverified.

## 6. Artifact policy

Keep generated artifacts out of normal source commits. Source history should contain code, human-maintained documentation, schematics and deliberately maintained test fixtures. It should not accumulate local outputs whose provenance cannot be inferred from Git.

Exclude these from source commits:

- Arduino build directories, object files, dependency files, archives, maps and temporary preprocessed sources;
- local AVR8js/npm dependency trees such as `node_modules/`, package-manager caches and coverage output;
- IDE state, editor workspaces, OS metadata and serial-port preferences;
- MIDI-OX logs, logic-analyzer sessions, screenshots and ad-hoc EEPROM dumps unless a small, anonymized file is deliberately added as a named test fixture;
- automatically generated HEX, ELF, EEPROM and with-bootloader images outside a release staging directory.

The reasons are review clarity, repository size, avoidance of machine-specific data and prevention of stale binaries being mistaken for the current source. A generated file belongs in Git only when a test consumes it as a stable fixture and its generation/provenance are documented.

Publish selected binaries as GitHub Release assets instead:

- the default bridge-safe controller `.hex`;
- each optional profile `.hex` only if it passed its profile-specific tests;
- `SHA256SUMS`;
- a plain-text build/test manifest;
- optionally the `.elf` for symbolized debugging, clearly matched to the same commit and flags.

Do not publish an `.eep` as a normal controller artifact: flashing it can overwrite legacy calibration, either versioned calibration slot or saved controller settings. Do not publish a with-bootloader image unless there is a documented programmer workflow that requires it; name it unmistakably and keep it separate from the normal sketch-only HEX.

Suggested unambiguous filenames are:

```text
OpenThereminV4-controller-31250-bridge3-muted-<version>.hex
OpenThereminV4-controller-31250-variable-midi-muted-<version>.hex
OpenThereminV4-controller-115200-usb3-muted-<version>.hex
OpenThereminV4-controller-31250-bridge3-audio-<version>.hex
OpenThereminV4-controller-<version>-manifest.txt
SHA256SUMS
```

## 7. Merge and publish gate

- [ ] Product PR review is complete and required checks pass.
- [ ] No unresolved correctness issue can leave a note active on the wrong channel, corrupt MIDI framing, invalidate calibration recovery or exceed the 32-microsecond sample window.
- [ ] At least one representative OpenTheremin V4 passes the default 31,250 USB serial test through the paired bridge.
- [ ] A hardware timing claim requires a wire-level MCU TX trace for the 12-byte scheduled-visit limit. Use the trace to verify the UART budget.
- [ ] A physical DIN support claim requires the independent DIN bench checks.
- [ ] The nine-sample endpoint gesture, transactional controller-settings save, transactional calibration save and power-cycle reload pass on hardware without changing the intended user's configuration unexpectedly.
- [ ] A final upgrade/migration claim has a backed-up physical legacy-to-`OTC1` result; otherwise migration is labelled emulator-verified only.
- [ ] Release assets are rebuilt from the tagged clean commit and their checksums match the manifest.
- [ ] The tag and release notes are reviewed before publication.

Final decision options are **stable within the verified scope**, **pre-release only**, or **hold**.

Approver and evidence:

```text

```

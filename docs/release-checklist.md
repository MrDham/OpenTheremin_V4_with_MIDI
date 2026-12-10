# Controller release checklist

Use this checklist for the `fantuznet/OpenTheremin_V4_with_MIDI` product line. The active candidate is [product PR #1](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/pull/1). GaudiLabs and `fantuz/OpenThereminV4` remain references for hardware and selected fixes; they are not alternate product release branches.

## 1. Source and lineage

- [ ] The release commit is in the GaudiLabs -> MrDham -> fantuznet product ancestry.
- [ ] Any selected change from GaudiLabs/fantuz reference code has its behavior reviewed as a port, not accepted through a wholesale history merge.
- [ ] The candidate commit is named in the release notes: ____________________.
- [ ] `git status --short` is empty before the release build.
- [ ] The version tag points at the reviewed commit, not a later documentation or rebuild commit.
- [ ] The release notes state whether the image has completed the physical-board worksheet.

Do not label an emulator-only image as a final hardware release. If useful for testing, publish it as a pre-release and identify the missing gate explicitly.

## 2. Declared defaults

- [ ] Default build definitions are `OT_MIDI_BAUD=31250`, `OT_MIDI_THREE_BYTE_ONLY=1`, `OT_MUTE_AUDIO=1`.
- [ ] Fresh settings produce channel 2, loop CC7, rod CC18, trigger 127, lifecycle flags off, bend range 48, center register and first wavetable.
- [ ] Documentation explains that a valid v2 EEPROM record overrides those runtime defaults.
- [ ] The eight-position MrDham menu and center/center no-save calibration gesture remain documented.
- [ ] The exact save gesture remains Volume ADC `< 8` and Pitch ADC `> 1015` unless a separately reviewed hardware-tested change says otherwise.
- [ ] The v2 settings guarantee is not presented as validation of the unversioned calibration block at EEPROM 0–11.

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
- [ ] Fresh, valid, corrupt, semantically invalid, torn, dual-slot and sequence-wrap EEPROM states are covered.
- [ ] Center/no-save and opposing-rail save paths are covered in simulation and on hardware where ADC endpoints matter.
- [ ] The [physical smoke-test worksheet](hardware-smoke-test.md) is attached or linked from the release evidence.

## 5. Documentation and follow-ups

- [ ] README lineage points to GaudiLabs -> fantuz for reference and GaudiLabs -> MrDham -> fantuznet for the product.
- [ ] README defaults match the source definitions and static initializers.
- [ ] Timing figures match the compiler/core used for the release or are clearly labelled as earlier measurements.
- [ ] USB serial 31,250, physical DIN 31,250 and USB-only 115,200 are not described as interchangeable.
- [ ] Release notes name the exact compatible OpenTheremin Bridge tag and commit; they do not depend on `latest`.
- [ ] Known hardware limitations and unverified claims are listed in the release notes.
- [ ] Endpoint tolerance, calibration-block integrity and output-budget improvements remain tracked as follow-up work unless they were implemented and physically verified in this release.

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

Do not publish an `.eep` as a normal controller artifact: flashing it can overwrite per-instrument calibration or saved user settings. Do not publish a with-bootloader image unless there is a documented programmer workflow that requires it; name it unmistakably and keep it separate from the normal sketch-only HEX.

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
- [ ] Physical DIN passes its independent rows before release notes claim DIN support; otherwise the pre-release explicitly marks it unverified.
- [ ] A save/power-cycle test passes on hardware without changing the intended user's configuration unexpectedly.
- [ ] Release assets are rebuilt from the tagged clean commit and their checksums match the manifest.
- [ ] The tag and release notes are reviewed before publication.

Final decision: **MERGE / PRE-RELEASE ONLY / HOLD**

Approver and evidence:

```text

```

# The frozen policy (parity2's oracle)

`epd-policy.c` / `epd-policy.h` here are copies of `../../epd-policy.{c,h}` at the last
approved behaviour. `wrap.c` renames their symbols and translates to `ref-api.h`'s plain
types; `../epd-policy-parity2.c` compares the live policy against them.

Rules:
- A refactor must stay bit-exact: parity2 shows 0 divergences. Never edit these copies to
  make it pass.
- A deliberate behaviour change comes with a scenario that fails on the frozen copy and
  passes on the new code, a check that parity2's divergences are confined to what changed,
  and then a re-freeze: copy the new files here (through the same renames) in the same
  commit.

# The device configuration's reference values

`unified-ref.txt` holds hashes of the engine's and the stagger's output in the device
configuration (packed state, lanes, ctl 4, 4 bands), recorded from one commit; its header
says which. run.sh recomputes them and fails on any line that differs. Changes that delete
code paths (the arrays' state, the runs layout, staging buffers) must keep every value.
A deliberate change of output regenerates the file (`UNIFIED_REF_WRITE=1`, on a host with a
GPU) in the same commit, with the reason in the commit message.

# The target phase's frozen body

`ln-place-ref.c` is `epd_line_place` as it was before the vector forms (renamed
`epd_line_place_ref`, with the helpers it used). `../epd-place-test.c` compares the live body
against it byte for byte over random maps; `../epd-place-bench.c` times both. Never edit it to
make the test pass; a deliberate change of the phase's output re-freezes it in the same commit.

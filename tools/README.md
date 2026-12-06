# Lock Generator

`tools/gen_lock.py` generates `src/lock.v` (`lock_core`) as structural gate-level Verilog using only the Python 3 standard library. Running it with the same arguments always produces the exact same file.

## Regenerating the lock

Run from the repository root:

```bash
python3 tools/gen_lock.py --secret <SECRET> --flag <FLAG> --seed <N>
```

Arguments:

- `--secret <SECRET>`: 4-character 7-bit ASCII code (case-sensitive).
- `--flag <FLAG>`: 4-character 7-bit ASCII word displayed in `TEXT` mode after unlocking.
- `--seed <N>`: integer seed controlling gate masks, polarities, and wire ordering.

The script writes:

- `src/lock.v`: the `lock_core` RTL module (committed to the repository).
- `test/lock_params.vh`: git-ignored hex defines read by `test/run_eink.sh` and `test/tb_eink.v`.

After regenerating, verify with:

```bash
bash test/run_eink.sh
```

# Lock Generator

`tools/gen_lock.py` generates `src/lock.v` (`lock_core`) as structural gate-level Verilog using only the Python 3 standard library. Running it with the same arguments always produces the exact same file.

## Regenerating the lock

Run from the repository root:

```bash
python3 tools/gen_lock.py --secret <SECRET> --flag <FLAG> --seed <N>
```

Arguments:

- `--secret <SECRET>`: 4 to 8-character 7-bit ASCII code (case-sensitive). The tile uses a 5-character code: `src/project.v` keeps a history of the last `LOCK_LEN = 5` typed characters and wires them to `lock_core` ports `c0` (oldest) to `c4` (newest). A code of another length also needs `LOCK_LEN` and those ports changed in `src/project.v`; the script warns when they do not match.
- `--flag <FLAG>`: exactly 4-character 7-bit ASCII word displayed in `TEXT` mode after unlocking (the panel shows 4 characters).
- `--seed <N>`: integer seed controlling gate masks, polarities, and wire ordering.

The script writes:

- `src/lock.v`: the `lock_core` RTL module (committed to the repository).
- `test/lock_params.vh`: git-ignored defines (`LOCK_N` = code length, hex codes `LOCK_S0..`, `LOCK_F0..3`) read by `test/run_eink.sh` and `test/tb_eink.v`, which type the code, a wrong code and the code after other characters.

After regenerating, verify with:

```bash
bash test/run_eink.sh
```

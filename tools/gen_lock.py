#!/usr/bin/env python3
"""Generate structural gate-level Verilog for lock_core.

Writes src/lock.v (or --out) with no literal secret or flag constants,
and optionally writes a git-ignored Verilog header of hex codes for simulation.
"""

import argparse
import os
import random
import re
import sys


SECRET_MIN = 4
SECRET_MAX = 8
FLAG_LEN = 4


def parse_word(value, name, min_len, max_len):
    if not (min_len <= len(value) <= max_len):
        if min_len == max_len:
            raise argparse.ArgumentTypeError(f"{name} must be exactly {min_len} characters")
        raise argparse.ArgumentTypeError(
            f"{name} must be {min_len} to {max_len} characters"
        )
    codes = [ord(ch) for ch in value]
    for ch, code in zip(value, codes):
        if code < 0 or code > 127:
            raise argparse.ArgumentTypeError(
                f"{name} contains non-7-bit ASCII character {ch!r}"
            )
    return codes


def word_to_bits(codes):
    bits = []
    for code in codes:
        for b in range(7):
            bits.append((code >> b) & 1)
    return bits


def build_circuit(secret_codes, flag_codes, seed):
    rng = random.Random(seed)
    n_chars = len(secret_codes)
    n_bits = 7 * n_chars
    secret_bits = word_to_bits(secret_codes)
    flag_bits = word_to_bits(flag_codes)

    # Nodes are dicts: {"id": str, "deps": [node_ids], "op": str, "args": tuple, "const": int|None}
    nodes = {}
    node_order = []

    def add_node(nid, op, args, deps, const_val=None):
        nodes[nid] = {
            "id": nid,
            "op": op,
            "args": args,
            "deps": list(deps),
            "const": const_val,
        }
        node_order.append(nid)
        return nid

    # 1. Small constant pool (8 wires) built from 1'b0 / 1'b1 and earlier pool wires
    const_pool = []

    def add_const_seed(idx, target):
        nid = f"k{idx}"
        if idx == 0:
            if target == 1:
                op = rng.choice(["xor", "or", "nand"])
                if op == "xor":
                    add_node(nid, "xor", ("1'b1", "1'b0"), [], 1)
                elif op == "or":
                    add_node(nid, "or", ("1'b1", "1'b0"), [], 1)
                else:
                    add_node(nid, "nand", ("1'b0", "1'b1"), [], 1)
            else:
                op = rng.choice(["xor", "and", "nor"])
                if op == "xor":
                    add_node(nid, "xor", ("1'b1", "1'b1"), [], 0)
                elif op == "and":
                    add_node(nid, "and", ("1'b1", "1'b0"), [], 0)
                else:
                    add_node(nid, "nor", ("1'b1", "1'b0"), [], 0)
        elif idx == 1:
            p0, v0 = const_pool[0]
            if v0 != target:
                add_node(nid, "not", (p0,), [p0], target)
            else:
                if target == 1:
                    add_node(nid, "xor", (p0, "1'b0"), [p0], 1)
                else:
                    add_node(nid, "and", (p0, "1'b0"), [p0], 0)
        else:
            p_a, v_a = rng.choice(const_pool)
            candidates = [(p, v) for p, v in const_pool if p != p_a]
            p_b, v_b = rng.choice(candidates)
            if (v_a ^ v_b) == target:
                add_node(nid, "xor", (p_a, p_b), [p_a, p_b], target)
            else:
                add_node(nid, "xnor", (p_a, p_b), [p_a, p_b], target)
        const_pool.append((nid, target))

    # Ensure balanced mix of 0s and 1s in the 8-wire constant pool
    pool_targets = [0, 1, 0, 1, 0, 1, rng.randint(0, 1), rng.randint(0, 1)]
    rng.shuffle(pool_targets)
    for i, t in enumerate(pool_targets):
        add_const_seed(i, t)

    def pick_const(val, pool=None):
        src = pool if pool is not None else const_pool
        opts = [p for p, v in src if v == val]
        return rng.choice(opts)

    # 2. Input bit references
    input_exprs = [f"c{ch}[{b}]" for ch in range(n_chars) for b in range(7)]

    # Random permutation of the 7*N input bits
    perm = list(range(n_bits))
    rng.shuffle(perm)

    # Step 2a: Masked / linearly mixed input wires u_k (7*N gates)
    # Using invertible triangular GF(2) mixing + random constant mask
    u_nodes = []
    for k, bit_idx in enumerate(perm):
        nid = f"u{k}"
        use_chain = (k > 0) and (rng.random() < 0.5)
        if use_chain:
            prev_bit = perm[rng.randrange(0, k)]
            add_node(nid, "xor", (input_exprs[bit_idx], input_exprs[prev_bit]), [])
            target_val = secret_bits[bit_idx] ^ secret_bits[prev_bit]
        else:
            mask_val = rng.randint(0, 1)
            mask_wire = pick_const(mask_val)
            add_node(nid, "xor", (input_exprs[bit_idx], mask_wire), [mask_wire])
            target_val = secret_bits[bit_idx] ^ mask_val
        u_nodes.append((nid, target_val))

    # Step 2b: Compare each u_k against target_val via constant pool with random polarity (7*N gates)
    # leaf_pol == 1 means leaf evaluates to 1 when matched; 0 means leaf evaluates to 0 when matched.
    leaves = []
    for k, (u_id, t_val) in enumerate(u_nodes):
        nid = f"v{k}"
        pol = rng.randint(0, 1)
        use_xnor = rng.randint(0, 1)
        # Want: (u == t_val) -> value == pol
        # For xor:  (t_val ^ c) == pol  => c = t_val ^ pol
        # For xnor: ~(t_val ^ c) == pol => c = t_val ^ pol ^ 1
        c_val = t_val ^ pol ^ use_xnor
        c_wire = pick_const(c_val)
        op = "xnor" if use_xnor else "xor"
        add_node(nid, op, (u_id, c_wire), [u_id, c_wire])
        leaves.append((nid, pol))

    # Step 2c: Fold the 7*N leaves into a single active-high match signal (7*N-1 gates)
    # Randomly pair active frontier nodes with randomized De Morgan polarities.
    frontier = list(leaves)
    tree_idx = 0
    while len(frontier) > 1:
        rng.shuffle(frontier)
        a_id, a_pol = frontier.pop()
        b_id, b_pol = frontier.pop()
        is_root = len(frontier) == 0
        out_pol = 1 if is_root else rng.randint(0, 1)
        nid = f"t{tree_idx}"
        tree_idx += 1

        # Match condition: (a == a_pol) AND (b == b_pol)
        # Map to single-operator / single-inversion gate expression
        if a_pol == 1 and b_pol == 1:
            op = "and" if out_pol == 1 else "nand"
        elif a_pol == 0 and b_pol == 0:
            op = "nor" if out_pol == 1 else "or"
        elif a_pol == 1 and b_pol == 0:
            op = "and_nb" if out_pol == 1 else "or_na"
        else:  # a_pol == 0 and b_pol == 1
            op = "and_na" if out_pol == 1 else "or_nb"

        add_node(nid, op, (a_id, b_id), [a_id, b_id])
        frontier.append((nid, out_pol))

    match_node_id, match_pol = frontier[0]
    assert match_pol == 1

    # 3. Flag bits (28 gates) from random XOR/XNOR pairs of constant wires
    flag_pool = list(const_pool)
    flag_perm = list(range(7 * FLAG_LEN))
    rng.shuffle(flag_perm)
    flag_node_ids = [None] * (7 * FLAG_LEN)

    for f_idx in flag_perm:
        target = flag_bits[f_idx]
        nid = f"f{f_idx}"
        use_xnor = rng.randint(0, 1)
        # Pick random first wire A, then random distinct wire B matching target
        a_id, a_val = rng.choice(flag_pool)
        need_b = target ^ a_val ^ use_xnor
        b_candidates = [p for p, v in flag_pool if p != a_id and v == need_b]
        if not b_candidates:
            # Flip op if no distinct partner of needed polarity exists
            use_xnor ^= 1
            need_b = target ^ a_val ^ use_xnor
            b_candidates = [p for p, v in flag_pool if p != a_id and v == need_b]
        b_id = rng.choice(b_candidates)
        op = "xnor" if use_xnor else "xor"
        add_node(nid, op, (a_id, b_id), [a_id, b_id])
        flag_pool.append((nid, target))
        flag_node_ids[f_idx] = nid

    # 4. Randomized topological sort (Kahn's algorithm with RNG tie-breaking)
    # Interleaves constant pool, mask, compare, tree, and flag wires.
    in_deg = {nid: 0 for nid in node_order}
    children = {nid: [] for nid in node_order}
    for nid in node_order:
        for dep in nodes[nid]["deps"]:
            in_deg[nid] += 1
            children[dep].append(nid)

    ready = [nid for nid in node_order if in_deg[nid] == 0]
    topo = []
    while ready:
        idx = rng.randrange(len(ready))
        cur = ready.pop(idx)
        topo.append(cur)
        for ch in children[cur]:
            in_deg[ch] -= 1
            if in_deg[ch] == 0:
                ready.append(ch)

    assert len(topo) == len(node_order)

    # Rename all internal nodes sequentially w0, w1, ...
    wire_map = {nid: f"w{i}" for i, nid in enumerate(topo)}

    return nodes, topo, wire_map, match_node_id, flag_node_ids


def eval_circuit(nodes, topo, match_node_id, flag_node_ids, codes):
    bits = word_to_bits(codes)
    in_map = {f"c{ch}[{b}]": bits[ch * 7 + b] for ch in range(len(codes)) for b in range(7)}
    in_map["1'b0"] = 0
    in_map["1'b1"] = 1

    vals = {}
    for nid in topo:
        n = nodes[nid]
        op = n["op"]
        args = [vals[a] if a in vals else in_map[a] for a in n["args"]]
        if op == "not":
            res = 1 ^ args[0]
        elif op == "and":
            res = args[0] & args[1]
        elif op == "nand":
            res = 1 ^ (args[0] & args[1])
        elif op == "or":
            res = args[0] | args[1]
        elif op == "nor":
            res = 1 ^ (args[0] | args[1])
        elif op == "xor":
            res = args[0] ^ args[1]
        elif op == "xnor":
            res = 1 ^ (args[0] ^ args[1])
        elif op == "and_nb":
            res = args[0] & (1 ^ args[1])
        elif op == "and_na":
            res = (1 ^ args[0]) & args[1]
        elif op == "or_na":
            res = (1 ^ args[0]) | args[1]
        elif op == "or_nb":
            res = args[0] | (1 ^ args[1])
        else:
            raise ValueError(f"Unknown op {op}")
        vals[nid] = res

    match_val = vals[match_node_id]
    out_flags = []
    for ch in range(FLAG_LEN):
        code = 0
        for b in range(7):
            code |= vals[flag_node_ids[ch * 7 + b]] << b
        out_flags.append(code)
    return match_val, out_flags


def verify_circuit(nodes, topo, match_node_id, flag_node_ids, secret_codes, flag_codes, seed):
    # Exact secret must match and return exact flag
    m, f = eval_circuit(nodes, topo, match_node_id, flag_node_ids, secret_codes)
    if m != 1 or f != flag_codes:
        raise RuntimeError("Self-check failed on exact secret")

    # Every single-bit flip of the secret must fail to match
    n_chars = len(secret_codes)
    for ch in range(n_chars):
        for b in range(7):
            alt = list(secret_codes)
            alt[ch] ^= 1 << b
            m_alt, f_alt = eval_circuit(nodes, topo, match_node_id, flag_node_ids, alt)
            if m_alt != 0 or f_alt != flag_codes:
                raise RuntimeError(f"Self-check failed on 1-bit flip ch={ch} b={b}")

    # Random non-secret inputs must not match
    check_rng = random.Random(seed ^ 0x5A5A5A5A)
    for _ in range(100):
        cand = [check_rng.randrange(128) for _ in range(n_chars)]
        if cand == secret_codes:
            continue
        m_c, f_c = eval_circuit(nodes, topo, match_node_id, flag_node_ids, cand)
        if m_c != 0 or f_c != flag_codes:
            raise RuntimeError("Self-check failed on random non-secret input")

    # Every rotation of the secret (other than itself) must fail to match
    for r in range(1, n_chars):
        cand = secret_codes[r:] + secret_codes[:r]
        if cand == secret_codes:
            continue
        m_c, f_c = eval_circuit(nodes, topo, match_node_id, flag_node_ids, cand)
        if m_c != 0 or f_c != flag_codes:
            raise RuntimeError("Self-check failed on rotated secret")


def format_expr(op, args):
    if op == "not":
        return f"~{args[0]}"
    if op == "and":
        return f"{args[0]} & {args[1]}"
    if op == "nand":
        return f"~({args[0]} & {args[1]})"
    if op == "or":
        return f"{args[0]} | {args[1]}"
    if op == "nor":
        return f"~({args[0]} | {args[1]})"
    if op == "xor":
        return f"{args[0]} ^ {args[1]}"
    if op == "xnor":
        return f"~({args[0]} ^ {args[1]})"
    if op == "and_nb":
        return f"{args[0]} & ~{args[1]}"
    if op == "and_na":
        return f"~{args[0]} & {args[1]}"
    if op == "or_na":
        return f"~{args[0]} | {args[1]}"
    if op == "or_nb":
        return f"{args[0]} | ~{args[1]}"
    raise ValueError(f"Unknown op {op}")


def render_verilog(nodes, topo, wire_map, match_node_id, flag_node_ids, n_chars):
    lines = [
        "/*",
        " * Copyright (c) 2026 cider",
        " * SPDX-License-Identifier: Apache-2.0",
        " *",
        " * Generated by tools/gen_lock.py. Do not edit by hand.",
        " */",
        "",
        "`default_nettype none",
        "`timescale 1ns / 1ps",
        "",
        f"// c0 is the oldest of the last {n_chars} typed characters, c{n_chars - 1} the newest.",
        "module lock_core (",
    ]
    lines += [f"    input  wire [6:0] c{ch}," for ch in range(n_chars)]
    lines += [
        "    output wire       match,",
        "    output wire [6:0] flag0,",
        "    output wire [6:0] flag1,",
        "    output wire [6:0] flag2,",
        "    output wire [6:0] flag3",
        ");",
        "",
    ]

    for nid in topo:
        lines.append(f"    wire {wire_map[nid]};")
    lines.append("")

    for nid in topo:
        n = nodes[nid]
        wname = wire_map[nid]
        mapped_args = [wire_map.get(a, a) for a in n["args"]]
        expr = format_expr(n["op"], mapped_args)
        lines.append(f"    assign {wname} = {expr};")

    lines.append("")
    lines.append(f"    assign match = {wire_map[match_node_id]};")
    for ch in range(FLAG_LEN):
        bit_wires = [wire_map[flag_node_ids[ch * 7 + b]] for b in range(6, -1, -1)]
        lines.append(f"    assign flag{ch} = {{{', '.join(bit_wires)}}};")
    lines.append("")
    lines.append("endmodule")
    lines.append("")
    return "\n".join(lines)


def render_test_header(secret_codes, flag_codes):
    lines = [
        "// Auto-generated by tools/gen_lock.py (git-ignored).",
        "// Hex ASCII codes only.",
        f"`define LOCK_N {len(secret_codes)}",
    ]
    for i, code in enumerate(secret_codes):
        lines.append(f"`define LOCK_S{i} 7'h{code:02x}")
    for i, code in enumerate(flag_codes):
        lines.append(f"`define LOCK_F{i} 7'h{code:02x}")
    lines.append("")
    return "\n".join(lines)


def check_project_len(n_chars, path="src/project.v"):
    # src/project.v keeps a typed-character history sized by LOCK_LEN; warn on mismatch
    if not os.path.exists(path):
        return
    with open(path, encoding="utf-8") as f:
        m = re.search(r"localparam\s+integer\s+LOCK_LEN\s*=\s*(\d+)", f.read())
    if m and int(m.group(1)) != n_chars:
        sys.stderr.write(
            f"WARNING: {path} has LOCK_LEN = {m.group(1)} but the code has {n_chars} "
            "characters; update LOCK_LEN and the lock_core ports in project.v.\n"
        )


def main():
    parser = argparse.ArgumentParser(
        description="Generate structural Verilog for lock_core."
    )
    parser.add_argument(
        "--secret",
        required=True,
        help=f"{SECRET_MIN} to {SECRET_MAX}-character 7-bit ASCII secret code",
    )
    parser.add_argument(
        "--flag", required=True, help=f"{FLAG_LEN}-character 7-bit ASCII flag word"
    )
    parser.add_argument(
        "--seed", required=True, type=int, help="Deterministic integer RNG seed"
    )
    parser.add_argument(
        "--out", default="src/lock.v", help="Output Verilog path (default: src/lock.v)"
    )
    parser.add_argument(
        "--test-out",
        default="test/lock_params.vh",
        help="Output git-ignored test header path (default: test/lock_params.vh; empty to skip)",
    )
    args = parser.parse_args()

    try:
        secret_codes = parse_word(args.secret, "--secret", SECRET_MIN, SECRET_MAX)
        flag_codes = parse_word(args.flag, "--flag", FLAG_LEN, FLAG_LEN)
    except argparse.ArgumentTypeError as exc:
        parser.error(str(exc))

    nodes, topo, wire_map, match_node_id, flag_node_ids = build_circuit(
        secret_codes, flag_codes, args.seed
    )
    verify_circuit(
        nodes, topo, match_node_id, flag_node_ids, secret_codes, flag_codes, args.seed
    )

    verilog_text = render_verilog(
        nodes, topo, wire_map, match_node_id, flag_node_ids, len(secret_codes)
    )
    out_dir = os.path.dirname(args.out)
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)
    with open(args.out, "w", encoding="utf-8") as f:
        f.write(verilog_text)

    if args.test_out:
        test_dir = os.path.dirname(args.test_out)
        if test_dir:
            os.makedirs(test_dir, exist_ok=True)
        with open(args.test_out, "w", encoding="utf-8") as f:
            f.write(render_test_header(secret_codes, flag_codes))

    print(f"Wrote {args.out} ({len(topo)} gates, {len(secret_codes)}-character code)")
    check_project_len(len(secret_codes))
    if args.test_out:
        print(f"Wrote {args.test_out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

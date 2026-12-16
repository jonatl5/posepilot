"""Compare our driver's initialisation with the manufacturer's, write by write.

    python check_against_reference.py --reference <RMTT_Libs>/RMTT_TOF.cpp --header <RMTT_Libs>/RMTT_TOF.h --trace out/init_trace.txt

The reference source is read as text and never compiled or run. Its Init(),
GetSpadInfo() and PerformSingleRefCalibration() are flattened into the ordered list
of register writes they make; a value that depends on the device (a register read
back, the SPAD map, a timing-budget result) is matched by register only. The trace
is what our driver wrote to the register model in host_test (run_tests.bat writes
it). Ours makes one more write pair at the end: the timing budget the caller chose.
"""
import argparse
import re
import sys
from pathlib import Path


def body(source, name):
    """Text between the braces of RMTT_TOF::<name>."""
    start = source.index("RMTT_TOF::"+name+"(")
    open_brace = source.index("{", start)
    depth = 0
    for i in range(open_brace, len(source)):
        depth += {"{": 1, "}": -1}.get(source[i], 0)
        if depth == 0:
            return source[open_brace+1:i]
    raise ValueError("unbalanced braces in "+name)


def literal(text, names):
    text = text.strip()
    if text in names:
        return names[text]
    try:
        return int(text, 0)
    except ValueError:
        return None


def flatten(source, names, function, argument=None):
    """[(register, value or None), ...] for one reference function, calls expanded."""
    text = re.sub(r"//[^\n]*", "", body(source, function))
    writes = []
    call = re.compile(r"\b(WriteReg16Bit|WriteReg|WriteMulti|SetSignalRateLimit|GetSpadInfo|"
                      r"SetMeasurementTimingBudget|PerformSingleRefCalibration)\s*\(")
    position = 0
    while True:
        match = call.search(text, position)
        if not match:
            return writes
        depth, end = 1, match.end()
        while depth:
            depth += {"(": 1, ")": -1}.get(text[end], 0)
            end += 1
        arguments = [a.strip() for a in re.split(r",(?![^()]*\))", text[match.end():end-1])]
        position = end
        what = match[1]
        if what == "WriteReg":
            value = arguments[1]
            if argument is not None:
                value = value.replace("vhv_init_byte", hex(argument))
            parts = [literal(v, names) for v in value.split("|")]
            known = None if any(v is None for v in parts) else 0
            for v in parts if known is not None else []:
                known |= v
            writes.append((literal(arguments[0], names), known))
        elif what == "WriteReg16Bit":
            register = literal(arguments[0], names)
            writes += [(register, None), (register+1, None)]
        elif what == "WriteMulti":
            register = literal(arguments[0], names)
            writes += [(register+i, None) for i in range(int(arguments[2]))]
        elif what == "SetSignalRateLimit":
            fixed = int(float(arguments[0])*(1 << 7))
            register = names["FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT"]
            writes += [(register, fixed >> 8), (register+1, fixed & 0xFF)]
        elif what == "GetSpadInfo":
            writes += flatten(source, names, "GetSpadInfo")
        elif what == "SetMeasurementTimingBudget":
            register = names["FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI"]
            writes += [(register, None), (register+1, None)]
        elif what == "PerformSingleRefCalibration":
            writes += flatten(source, names, "PerformSingleRefCalibration", literal(arguments[0], names))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--reference", required=True, help="RMTT_TOF.cpp of RoboMaster/RMTT_Libs")
    parser.add_argument("--header", required=True, help="RMTT_TOF.h of RoboMaster/RMTT_Libs")
    parser.add_argument("--trace", required=True, help="init_trace.txt written by the host tests")
    a = parser.parse_args(argv)
    names = {m[1]: int(m[2], 16) for m in
             re.finditer(r"\b([A-Z][A-Z0-9_]+)\s*=\s*(0x[0-9A-Fa-f]+)", Path(a.header).read_text(encoding="utf-8", errors="replace"))}
    reference = flatten(Path(a.reference).read_text(encoding="utf-8", errors="replace"), names, "Init")
    ours = [tuple(int(v, 0) for v in line.split()[1:]) for line in Path(a.trace).read_text().splitlines() if line.strip()]
    fixed = sum(1 for _, value in reference if value is not None)
    print(f"reference Init(): {len(reference)} register writes, {fixed} with a fixed value")
    print(f"our begin():      {len(ours)} register writes")
    problems = []
    for i, (register, value) in enumerate(reference):
        if i >= len(ours):
            problems.append(f"write {i}: ours ends early")
            break
        if ours[i][0] != register or (value is not None and ours[i][1] != value):
            want = "any" if value is None else f"0x{value:02X}"
            problems.append(f"write {i}: reference 0x{register:02X} = {want}, ours 0x{ours[i][0]:02X} = 0x{ours[i][1]:02X}")
    extra = ours[len(reference):]
    if [r for r, _ in extra] != [0x71, 0x72]:
        problems.append(f"after the reference sequence ours writes {extra}, expected the final timing budget at 0x71, 0x72")
    for line in problems[:20]:
        print("DIFF", line)
    if problems:
        return 1
    print(f"identical: all {len(reference)} writes in the same order, {fixed} values equal; "
          f"then ours sets the caller's timing budget (0x71 0x72 = 0x{extra[0][1]:02X}{extra[1][1]:02X})")
    return 0


if __name__ == "__main__":
    sys.exit(main())

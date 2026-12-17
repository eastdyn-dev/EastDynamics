"""Checks that a Windows EastDynamicsChrono.dll matches the source, without loading it (CI runs on Linux).

    python3 native/chrono/check_abi.py [path/to/EastDynamicsChrono.dll ...]

Reads each DLL's export table and the constant returned by edc_abi_version and edc_model_abi_version (each compiles to
`mov eax, imm32; ret`), and compares them with EDC_ABI_VERSION (native/chrono/include/edchrono.h), ED_ABI_VERSION
(native/include/edcore.h) and the versions the app checks (ChronoEngine.AbiVersion, NativeCore.AbiVersion). A mismatch is
what makes the app report "EastDynamicsChrono reads model ABI 4, this build writes 5" and switch the multibody engine off.
With no argument it checks native/prebuilt/win64/EastDynamicsChrono.dll.
"""
import os
import re
import struct
import sys

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))


def source_const(rel, pattern):
    with open(os.path.join(ROOT, rel), encoding="utf-8") as f:
        m = re.search(pattern, f.read())
    if not m:
        sys.exit(f"check_abi: no match for {pattern!r} in {rel}")
    return int(m.group(1))


def exports(data):
    """name -> file offset of each exported function of a PE32+ image."""
    pe = struct.unpack_from("<I", data, 0x3C)[0]
    if data[pe:pe + 4] != b"PE\0\0":
        raise ValueError("not a PE file")
    nsec, = struct.unpack_from("<H", data, pe + 6)
    optsz, = struct.unpack_from("<H", data, pe + 20)
    opt = pe + 24
    if struct.unpack_from("<H", data, opt)[0] != 0x20B:
        raise ValueError("not a 64-bit (PE32+) image")
    exp_rva, = struct.unpack_from("<I", data, opt + 112)
    secs = []
    for i in range(nsec):
        s = opt + optsz + 40 * i
        vsize, va, rawsize, raw = struct.unpack_from("<IIII", data, s + 8)
        secs.append((va, max(vsize, rawsize), raw))

    def off(rva):
        for va, size, raw in secs:
            if va <= rva < va + size:
                return rva - va + raw
        raise ValueError(f"RVA {rva:#x} is in no section")

    e = off(exp_rva)
    nfun, nname, afun, aname, aord = struct.unpack_from("<IIIII", data, e + 20)
    out = {}
    for i in range(nname):
        nrva, = struct.unpack_from("<I", data, off(aname) + 4 * i)
        ordinal, = struct.unpack_from("<H", data, off(aord) + 2 * i)
        frva, = struct.unpack_from("<I", data, off(afun) + 4 * ordinal)
        n = off(nrva)
        name = data[n:data.index(b"\0", n)].decode("ascii")
        out[name] = off(frva)
    return out


def returned_const(data, at, name):
    # mov eax, imm32 (B8 xx xx xx xx) then ret (C3)
    if data[at] != 0xB8 or data[at + 5] != 0xC3:
        raise ValueError(f"{name} is not `mov eax, imm32; ret` (bytes {data[at:at + 8].hex()})")
    return struct.unpack_from("<i", data, at + 1)[0]


def main(paths):
    edc = source_const("native/chrono/include/edchrono.h", r"#define\s+EDC_ABI_VERSION\s+(\d+)")
    model = source_const("native/include/edcore.h", r"#define\s+ED_ABI_VERSION\s+(\d+)")
    app_edc = source_const("src/Chrono/ChronoEngine.cs", r"public const int AbiVersion\s*=\s*(\d+)")
    app_model = source_const("src/Native/NativeCore.cs", r"public const int AbiVersion\s*=\s*(\d+)")
    bad = []
    if app_edc != edc:
        bad.append(f"ChronoEngine.AbiVersion is {app_edc} but edchrono.h has EDC_ABI_VERSION {edc}")
    if app_model != model:
        bad.append(f"NativeCore.AbiVersion is {app_model} but edcore.h has ED_ABI_VERSION {model}")
    for p in paths:
        with open(p, "rb") as f:
            data = f.read()
        try:
            ex = exports(data)
            got_edc = returned_const(data, ex["edc_abi_version"], "edc_abi_version")
            got_model = returned_const(data, ex["edc_model_abi_version"], "edc_model_abi_version")
        except (ValueError, KeyError, IndexError, struct.error) as err:
            bad.append(f"{p}: cannot read its versions ({err})")
            continue
        print(f"{p}: interface {got_edc}, model ABI {got_model} (source: interface {edc}, model ABI {model})")
        if got_edc != edc:
            bad.append(f"{p}: interface {got_edc}, the source is {edc}")
        if got_model != model:
            bad.append(f"{p}: reads model ABI {got_model}, the app writes {model}")
    for b in bad:
        print("::error::" + b if os.environ.get("GITHUB_ACTIONS") else "error: " + b)
    if bad:
        print("Rebuild the multibody engine: native/chrono/build_mingw.sh --prebuilt, and commit the DLL.")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:] or [os.path.join(ROOT, "native/prebuilt/win64/EastDynamicsChrono.dll")]))

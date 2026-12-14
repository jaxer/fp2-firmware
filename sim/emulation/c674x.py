"""C674x instruction interpreter for DSP code built from this repository.

`read_c674x_packets` turns a GNU objdump listing of a linked DSS image into
execute packets; `NativeReplay` runs them in a compiled engine (c674x.cpp).
Memory is mapped explicitly; unsupported instructions and unmapped loads fail.
A Python boundary callback may stand in for a peripheral, never for a kernel.
"""

from collections.abc import MutableMapping
import ctypes as C
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile

OPS = """NOP MV MVK MVKH MVD MVC ADD SUB AND OR XOR ANDN SHL SHR SHRU
CMPEQ CMPLT CMPGT CMPLTU CMPGTU ADDAW ADDAH ADDAD ADDAB SUBAW SUBAH
ADDK B BNOP BDEC CALL CALLP ADDKPC RINT DINT
LDW LDH LDHU LDB LDBU LDDW LDNW LDNDW STW STH STB STDW STNW STNDW
ADDSP SUBSP MPYSP CMPLTSP CMPEQSP CMPGTSP ADDDP SUBDP MPYDP
CMPLTDP CMPEQDP CMPGTDP MPYSPDP MPYSP2DP SPDP DPSP ABSSP ABSDP
RCPSP RSQRSP RCPDP RSQRDP INTSP INTSPU INTDP INTDPU SPTRUNC SPINT DPTRUNC DPINT
MPY32 MPYU MPYHL MPYLI MPY32U MPYUS MPYSU MPY SMPY32 MPY2IR
ROTL SET CLR EXTU EXT NORM LMBD BITR DEAL SHFL SADD ABS
ADD2 SUB2 SADD2 SSUB2 AVG2 ADDSUB2 ADDSUB DPACKX2 PACK2 PACKH2 PACKHL2 PACKLH2
CMPY CMPYR CMPYR1 DOTP2 DMV ADDU SUBU SUBC
SPLOOP SPLOOPD SPLOOPW SPMASK SPKERNEL UNKNOWN MPYID SSUB SAT SHR2 MPY32US BITC4 PACKL4 CMPEQ2 MAX2 MIN2""".lower().split()
OP_IDS = {name: i for i, name in enumerate(OPS)}
MEM = re.compile(
    r"\*(\+\+|--|\+|-)?([ab]\d+)(\+\+|--)?(?:\((-?(?:0x[0-9a-f]+|\d+)|[ab]\d+)\)|\[([ab]\d+|[-]?\d+)\])?"
)
REG = re.compile(r"[ab]\d+$")
# Known control registers; decoded typos must fail rather than create phantom
# general registers (notably compact RS predicates).
CONTROL_REGISTERS = frozenset(
    """ilc rilc csr efr ecr nrp ntsr tscl ierr irp
ier amr gplya tsr gplyb itsr ssr istp icr fadcr fmcr""".split()
)
PYTHON_SOURCE_SHA256 = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()


class Arg(C.Structure):
    _fields_ = [
        (name, C.c_int32)
        for name in ("kind", "r", "hi", "pre", "post", "delta", "index")
    ] + [("imm", C.c_uint32)]


class Ins(C.Structure):
    _fields_ = (
        [("pc", C.c_uint32)]
        + [(n, C.c_int32) for n in ("op", "pred", "invert", "unit", "protect", "nargs")]
        + [("a", Arg * 5)]
    )


class Packet(C.Structure):
    _fields_ = [(n, C.c_uint32) for n in ("pc", "next", "first", "count")]


class Registers(MutableMapping):
    def __init__(self, owner):
        self.owner = owner

    def __getitem__(self, name):
        return self.owner.regs[self.owner.reg_id(name)]

    def __setitem__(self, name, value):
        self.owner.regs[self.owner.reg_id(name)] = int(value) & 0xFFFFFFFF

    def __delitem__(self, name):
        self[name] = 0

    def __iter__(self):
        return iter(self.owner.register_names)

    def __len__(self):
        return len(self.owner.register_names)


class Memory(MutableMapping):
    def __init__(self, owner):
        self.owner = owner

    def __getitem__(self, addr):
        try:
            return self.owner.read(addr, 1)[0]
        except ValueError as exc:
            raise KeyError(addr) from exc

    def __setitem__(self, addr, value):
        self.owner.write(addr, bytes([value & 255]))

    def __delitem__(self, addr):
        raise TypeError("mapped replay memory cannot be deleted")

    def __iter__(self):
        raise TypeError("use explicit mapped memory ranges")

    def __len__(self):
        raise TypeError("use explicit mapped memory ranges")

    def update(self, other=(), **kwargs):
        if kwargs:
            raise TypeError("memory addresses must be integers")
        items = other.items() if hasattr(other, "items") else other
        start = None
        data = bytearray()
        for addr, value in items:
            if start is not None and addr != start + len(data):
                self.owner.write(start, data)
                data.clear()
                start = None
            if start is None:
                start = int(addr)
            data.append(int(value) & 255)
        if data:
            self.owner.write(start, data)


class NativeReplay:
    """Execute the packet dictionaries produced by ``read_c674x_packets``.

    ``run(start, end, handlers={pc: callback})`` invokes a boundary callback
    before that packet. The callback receives this object and returns the next
    PC. Registers and delayed pipeline events persist across this boundary.
    Caller-owned RAM must be initialized with ``write``/``map_zero``.
    """

    cycle_limit = 1_000_000_000
    pipeline_launch_limit = 65536
    _compiled_library = None
    _compiled_source_sha256 = None
    _compiled_cpp_sha256 = None

    def __init__(self, packets, *, table_seeds=False):
        if sys.byteorder != "little":
            raise ValueError("the C674x engine requires a little-endian host")
        self.packets = dict(sorted(packets.items()))
        self.nxt = dict(zip(self.packets, list(self.packets)[1:]))
        self.register_names = {
            f"{c}{i}": 32 * (c == "b") + i for c in "ab" for i in range(32)
        }
        self.register_names["ilc"] = 64
        units = {}

        def unit_id(name):
            name = name.lower().lstrip(".") if name else ""
            return units.setdefault(name, len(units))

        def operand(text, *, mask=False):
            text = text.strip().lower()
            if mask:
                return Arg(4, 0, 0, 0, 0, 0, -1, unit_id(text))
            if text.startswith("*"):
                match = MEM.fullmatch(text)
                if not match:
                    raise ValueError(f"Unsupported address operand: {text}")
                pre, base, post, disp, index = match.groups()
                scale_index = (
                    self.reg_id(index)
                    if index and REG.fullmatch(index)
                    else -2
                    if index
                    else -1
                    if disp
                    else -3
                )
                byte_index = bool(disp and REG.fullmatch(disp))
                if byte_index:
                    scale_index = self.reg_id(disp)
                delta = (
                    int(disp, 0)
                    if disp and not byte_index
                    else (0 if index or byte_index else 1)
                )
                pre_code = 0 if not pre else len(pre) * (-1 if pre[0] == "-" else 1)
                post_code = 0 if not post else (-1 if post == "--" else 1)
                return Arg(
                    3,
                    self.reg_id(base),
                    int(byte_index),
                    pre_code,
                    post_code,
                    delta,
                    scale_index,
                    int(index) & 0xFFFFFFFF if scale_index == -2 else 0,
                )
            if ":" in text:
                hi, lo = text.split(":")
                return Arg(2, self.reg_id(lo), self.reg_id(hi), 0, 0, 0, -1, 0)
            try:
                return Arg(0, 0, 0, 0, 0, 0, -1, int(text, 0) & 0xFFFFFFFF)
            except ValueError:
                return Arg(1, self.reg_id(text), 0, 0, 0, 0, -1, 0)

        flat, rows = [], []
        for pc, packet in self.packets.items():
            rows.append(Packet(pc, self.nxt.get(pc, 0), len(flat), len(packet)))
            for address, predicate, op, unit, args, protected in packet:
                cond = predicate.strip()[1:-1] if predicate else ""
                entry = Ins()
                entry.pc = address
                entry.op = OP_IDS.get(op, OP_IDS["unknown"])
                entry.pred = self.reg_id(cond.lstrip("!")) if cond else -1
                entry.invert = cond.startswith("!")
                entry.unit = unit_id(unit)
                entry.protect = protected
                entry.nargs = len(args)
                if len(args) > 5:
                    raise ValueError(f"Too many operands at {address:#x}: {args}")
                for i, arg in enumerate(args):
                    # No-operand NOPs occasionally have an empty parser field.
                    entry.a[i] = operand(arg or "1", mask=op == "spmask")
                flat.append(entry)
        self._temporary = None
        if NativeReplay._compiled_library is None:
            self._temporary = tempfile.TemporaryDirectory(prefix="c674x-replay-")
            library = Path(self._temporary.name) / "replay.so"
            source = Path(__file__).with_suffix(".cpp")
            command = [
                os.environ.get("CXX", "c++"),
                "-std=c++17",
                "-O2",
                "-ffp-contract=off",
                "-fPIC",
                "-shared",
                str(source),
                "-o",
                str(library),
            ]
            source_bytes = source.read_bytes()
            subprocess.run(command, check=True)
            NativeReplay._compiled_library = C.CDLL(str(library))
            NativeReplay._compiled_cpp_sha256 = hashlib.sha256(source_bytes).hexdigest()
            NativeReplay._compiled_source_sha256 = hashlib.sha256(
                source_bytes + b"\0" + json.dumps(command).encode()
            ).hexdigest()
        self.source_fingerprint = dict(
            cpp_sha256=NativeReplay._compiled_cpp_sha256,
            build_sha256=NativeReplay._compiled_source_sha256,
            decoder_sha256=PYTHON_SOURCE_SHA256,
            packets_sha256=hashlib.sha256(repr(self.packets).encode()).hexdigest(),
        )
        self.lib = NativeReplay._compiled_library
        self.lib.replay_create.argtypes = [
            C.POINTER(Packet),
            C.c_size_t,
            C.POINTER(Ins),
            C.c_size_t,
            C.c_int,
        ]
        self.lib.replay_create.restype = C.c_void_p
        self.lib.replay_destroy.argtypes = [C.c_void_p]
        self.lib.replay_regs.argtypes = [C.c_void_p]
        self.lib.replay_regs.restype = C.POINTER(C.c_uint32)
        self.lib.replay_zero.argtypes = [C.c_void_p, C.c_uint32, C.c_size_t]
        self.lib.replay_read.argtypes = [C.c_void_p, C.c_uint32, C.c_void_p, C.c_size_t]
        self.lib.replay_read.restype = C.c_int
        self.lib.replay_write.argtypes = [
            C.c_void_p,
            C.c_uint32,
            C.c_void_p,
            C.c_size_t,
        ]
        self.lib.replay_copy_strided.argtypes = [
            C.c_void_p,
            C.c_uint32,
            C.c_uint32,
            C.c_size_t,
            C.c_size_t,
            C.c_int32,
            C.c_int32,
        ]
        self.lib.replay_copy_strided.restype = C.c_int
        self.lib.replay_begin.argtypes = [C.c_void_p, C.c_uint32, C.c_uint32]
        self.lib.replay_limit.argtypes = [C.c_void_p, C.c_uint64]
        self.lib.replay_traps.argtypes = [C.c_void_p, C.POINTER(C.c_uint32), C.c_size_t]
        self.lib.replay_run.argtypes = [C.c_void_p]
        self.lib.replay_run.restype = C.c_int
        self.lib.replay_resume.argtypes = [C.c_void_p, C.c_uint32]
        self.lib.replay_continue.argtypes = [C.c_void_p]
        for name in ("cycles", "issued"):
            fn = getattr(self.lib, "replay_" + name)
            fn.argtypes = [C.c_void_p]
            fn.restype = C.c_uint64
        self.lib.replay_pc.argtypes = [C.c_void_p]
        self.lib.replay_pc.restype = C.c_uint32
        self.lib.replay_error.argtypes = [C.c_void_p]
        self.lib.replay_error.restype = C.c_char_p
        self.handle = self.lib.replay_create(
            (Packet * len(rows))(*rows),
            len(rows),
            (Ins * len(flat))(*flat),
            len(flat),
            self.reg_id("ilc"),
        )
        if not self.handle:
            raise MemoryError("Unable to allocate replay engine")
        self.lib.replay_table_seeds.argtypes = [C.c_void_p, C.c_int]
        self.lib.replay_table_seeds(self.handle, int(table_seeds))
        self.source_fingerprint["seed_model"] = (
            "c674x-table" if table_seeds else "truncated-quotient"
        )
        self.regs = self.lib.replay_regs(self.handle)
        self.R, self.M = Registers(self), Memory(self)

    def reg_id(self, name):
        name = name.strip().lower()
        if name not in self.register_names:
            if name not in CONTROL_REGISTERS:
                raise ValueError(f"Invalid decoded register name: {name}")
            if len(self.register_names) == 256:
                raise ValueError("too many decoded register names")
            self.register_names[name] = len(self.register_names)
        return self.register_names[name]

    def map_zero(self, address, size):
        self._range(address, size)
        self.lib.replay_zero(self.handle, address, size)

    def write(self, address, data):
        data = bytes(data)
        self._range(address, len(data))
        self.lib.replay_write(self.handle, address, data, len(data))

    def read(self, address, size):
        self._range(address, size)
        data = C.create_string_buffer(size)
        if self.lib.replay_read(self.handle, address, data, size):
            raise ValueError(self.lib.replay_error(self.handle).decode())
        return data.raw

    @staticmethod
    def _range(address, size):
        if address < 0 or size < 0 or address + size > 1 << 32:
            raise ValueError("replay memory range is outside the 32-bit address space")

    def access(self, address, size, val=None):
        if val is None:
            return int.from_bytes(self.read(address, size), "little")
        self.write(
            address, (int(val) & ((1 << (size * 8)) - 1)).to_bytes(size, "little")
        )

    def copy_strided(self, source, dest, a_count, b_count, source_b, destination_b):
        if self.lib.replay_copy_strided(
            self.handle, source, dest, a_count, b_count, source_b, destination_b
        ):
            raise ValueError(self.lib.replay_error(self.handle).decode())

    def copy(self, source, dest, count):
        self.copy_strided(source, dest, count, 1, 0, 0)

    @property
    def cycles(self):
        return self.lib.replay_cycles(self.handle)

    @property
    def issued(self):
        return self.lib.replay_issued(self.handle)

    @property
    def pc(self):
        return self.lib.replay_pc(self.handle)

    def run(self, start, end, handlers=None, observers=None):
        """Run with modeled call boundaries and optional timing-neutral observers.

        Observers inspect state before the packet and return nothing; the same
        packet then executes without an extra cycle or pipeline reset.
        """
        handlers = {} if handlers is None else handlers
        observers = {} if observers is None else observers
        addresses = set(handlers) | set(observers)
        keys = (C.c_uint32 * len(addresses))(*addresses)
        self.lib.replay_traps(self.handle, keys, len(addresses))
        self.lib.replay_limit(self.handle, self.cycle_limit)
        self.lib.replay_begin(self.handle, start, end)
        while True:
            status = self.lib.replay_run(self.handle)
            if status < 0:
                raise ValueError(self.lib.replay_error(self.handle).decode())
            if status == 0:
                return self.R["a4"]
            if self.pc in observers:
                observers[self.pc](self)
            if self.pc not in handlers:
                self.lib.replay_continue(self.handle)
                continue
            target = handlers[self.pc](self)
            if target is None:
                target = self.R["b3"]
            self.lib.replay_resume(self.handle, int(target))

    def close(self):
        if getattr(self, "handle", None):
            self.lib.replay_destroy(self.handle)
            self.handle = None
        if self._temporary is not None:
            self._temporary.cleanup()

    def __del__(self):
        if hasattr(self, "_temporary"):
            self.close()


LISTING_ROW = re.compile(r"^\s*([0-9a-f]{6,8}):\s+([0-9a-f]+)\s+(.*)")
OPCODE = re.compile(r"(\[[^]]+\] )?(\w+)(?: \.([A-Z][12])\w*)? *(.*)")


def read_dsp_listing(dss_prefix, elf, start, end):
    """Disassemble [start, end) of a C674x ELF with GNU objdump."""
    return subprocess.check_output(
        [
            dss_prefix + "objdump",
            "-D",
            "-m",
            "tic6x",
            "-EL",
            f"--start-address={start:#x}",
            f"--stop-address={end:#x}",
            elf,
        ],
        text=True,
    )


def read_c674x_packets(dss_prefix, elf, start, end):
    """Return {pc: [(pc, predicate, opcode, unit, operands, protected), ...]}."""
    rows = [
        match.groups()
        for row in read_dsp_listing(dss_prefix, elf, start, end).splitlines()
        if (match := LISTING_ROW.match(row))
    ]
    headers = {
        int(pc, 16) // 32: int(word, 16)
        for pc, word, assembly in rows
        if assembly.startswith("<")
    }
    packets = {}
    for address, word, assembly in rows:
        pc = int(address, 16)
        if assembly.startswith("<"):
            continue
        if not assembly.startswith("||"):
            packet = packets[pc] = []
        predicate, opcode, unit, operands = OPCODE.fullmatch(
            assembly.removeprefix("||").strip().removesuffix(" || nop 5")
        ).groups()
        args = operands.split(",")
        compact = len(word) == 4
        header = headers.get(pc // 32, 0)
        if compact and header & (1 << 19):
            explicit = None
            if opcode == "mv":
                explicit = {0x0006: 0, 0x0046: 1}[int(word, 16) & 0x0066]
            elif opcode in {"cmpeq", "cmplt", "cmpgt", "cmpltu", "cmpgtu"}:
                explicit = 2
            if explicit is not None:
                # The explicit register or fixed predicate is independent of RS.
                reg = args[explicit]
                number = int(reg[1:])
                # GNU already prints fixed low predicate registers without RS.
                # Only undo the bank offset when it was actually applied.
                if number >= 16:
                    args[explicit] = reg[0] + str(number - 16)
        protected = bool(header & (1 << 20))
        packet.append((pc, predicate, opcode, unit, args, protected))
    return packets

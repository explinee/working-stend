# Runs the built STEND.hex on a Cortex-M3 model.
# Peripheral blocks answer the ready bits the Keil model never raises.
# Nothing is programmed into the stand.

import struct
import sys
from pathlib import Path

from unicorn import (
    Uc,
    UC_ARCH_ARM,
    UC_MODE_THUMB,
    UC_MODE_MCLASS,
    UC_HOOK_MEM_READ,
    UC_HOOK_MEM_WRITE,
    UC_HOOK_MEM_UNMAPPED,
    UcError,
)
from unicorn.arm_const import UC_ARM_REG_PC, UC_ARM_REG_SP, UC_ARM_REG_LR

ROOT = Path(__file__).resolve().parents[1]
HEX_PATH = ROOT / "STEND3" / "Objects" / "STEND.hex"

FLASH_BASE = 0x08000000
FLASH_SIZE = 0x00100000
SRAM_BASE = 0x20000000
SRAM_SIZE = 0x00018000
PERIPH_BASE = 0x40000000
PERIPH_SIZE = 0x00030000
SCB_BASE = 0xE000E000
SCB_SIZE = 0x00010000

CAN1 = 0x40006400
RCC = 0x40021000
FLASH_R = 0x40022000
SPI1 = 0x40013000
GPIOA = 0x40010800
LINK_PAGE = 0x080FF800

OD_BASE = 0x20000030
NODE_ADDR = 0x2000005C
BITRATE_ADDR = 0x2000005E
READY_ADDR = 0x20000000
BTR_ADDR = 0x2000000C
TICK_ADDR = 0x20000004
RETURN_AT = 0x20017F00

EXPECT_BTR_125 = 0x01270017
EXPECT_BTR_250 = 0x0127000B


def load_hex(path):
    mem = bytearray(b"\xFF" * FLASH_SIZE)
    upper = 0
    for line in Path(path).read_text(encoding="ascii", errors="replace").splitlines():
        line = line.strip()
        if not line.startswith(":"):
            continue
        count = int(line[1:3], 16)
        addr = int(line[3:7], 16)
        kind = int(line[7:9], 16)
        data = bytes.fromhex(line[9:9 + count * 2])
        if kind == 0:
            off = (upper + addr) - FLASH_BASE
            mem[off:off + len(data)] = data
        elif kind == 4:
            upper = int.from_bytes(data, "big") << 16
        elif kind == 1:
            break
    return mem


def crc8(can_id, payload):
    crc = 0xFF
    for byte in [can_id & 0xFF, *payload]:
        crc ^= byte
        for _ in range(8):
            crc = ((crc >> 1) ^ 0x9B) if (crc & 1) else (crc >> 1)
    return crc & 0xFF


def crc32(data):
    crc = 0xFFFFFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc >> 1) ^ 0xEDB88320) if (crc & 1) else (crc >> 1)
    return (~crc) & 0xFFFFFFFF


class Chip:
    def __init__(self, flash):
        self.mu = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        self.flash = bytearray(flash)
        self.tx = []
        self.spi = []
        self.pc2_edges = 0
        self.gpioc_writes = 0
        self.unmapped = []
        self.nested = False
        self.trace = []
        self.trace_on = False
        self.mu.mem_map(FLASH_BASE, FLASH_SIZE)
        self.mu.mem_map(SRAM_BASE, SRAM_SIZE)
        self.mu.mem_map(PERIPH_BASE, PERIPH_SIZE)
        self.mu.mem_map(SCB_BASE, SCB_SIZE)
        self.mu.mem_write(FLASH_BASE, bytes(self.flash))
        self.mu.mem_write(RETURN_AT, b"\x00\xbf")  # nop, used as a return stop
        self.mu.mem_write(SPI1 + 0x08, struct.pack("<I", 0x00000002))
        self.mu.mem_write(CAN1 + 0x08, struct.pack("<I", 0x1C000000))
        self.mu.hook_add(UC_HOOK_MEM_WRITE, self.on_write, begin=PERIPH_BASE, end=PERIPH_BASE + PERIPH_SIZE - 1)
        self.mu.hook_add(UC_HOOK_MEM_READ, self.on_read, begin=PERIPH_BASE, end=PERIPH_BASE + PERIPH_SIZE - 1)
        self.mu.hook_add(UC_HOOK_MEM_UNMAPPED, self.on_unmapped)

    def r32(self, addr):
        return struct.unpack("<I", self.mu.mem_read(addr, 4))[0]

    def w32(self, addr, value):
        self.mu.mem_write(addr, struct.pack("<I", value & 0xFFFFFFFF))

    def on_unmapped(self, uc, access, address, size, value, user):
        page = address & ~0xFFF
        if len(self.unmapped) < 12:
            self.unmapped.append(address)
        try:
            uc.mem_map(page, 0x1000)
        except UcError:
            return False
        return True

    def merged(self, address, size, value):
        aligned = address & ~3
        old = self.r32(aligned)
        shift = (address & 3) * 8
        mask = (1 << (size * 8)) - 1
        return aligned, (old & ~(mask << shift)) | ((value & mask) << shift)

    def sync_can_status(self):
        mcr = self.r32(CAN1)
        if mcr & 0x00008000:
            mcr &= ~0x00008000
            self.w32(CAN1, mcr)
        msr = self.r32(CAN1 + 0x04)
        if mcr & 1:
            msr |= 1
        else:
            msr &= ~1
        if (mcr & 2) and not (mcr & 1):
            msr |= 2
        else:
            msr &= ~2
        self.w32(CAN1 + 0x04, msr)
        tsr = self.r32(CAN1 + 0x08) | 0x1C000000
        self.w32(CAN1 + 0x08, tsr)

    def on_read(self, uc, access, address, size, value, user):
        if self.nested:
            return
        self.nested = True
        try:
            aligned = address & ~3
            if aligned == CAN1 + 0x04 or aligned == CAN1 + 0x08 or aligned == CAN1:
                self.sync_can_status()
            elif aligned == SPI1 + 0x08:
                self.w32(SPI1 + 0x08, 0x00000002)
            elif GPIOA <= aligned < GPIOA + 0x1C00 and ((aligned - GPIOA) & 0x3FF) in (0x10, 0x14):
                self.w32(aligned, 0)
        finally:
            self.nested = False

    def on_write(self, uc, access, address, size, value, user):
        if self.nested:
            return
        self.nested = True
        try:
            self.react(address, size, value)
        finally:
            self.nested = False

    def react(self, address, size, value):
        if address == RCC + 0x00:
            cr = self.r32(RCC)
            if cr & 0x00000001:
                cr |= 0x00000002
            if cr & 0x00010000:
                cr |= 0x00020000
            if cr & 0x01000000:
                cr |= 0x02000000
            self.w32(RCC, cr)
        elif address == RCC + 0x04:
            cfgr = self.r32(RCC + 0x04)
            cfgr = (cfgr & ~0xC) | ((cfgr & 0x3) << 2)
            self.w32(RCC + 0x04, cfgr)
        elif address == RCC + 0x10:
            rst = self.r32(RCC + 0x10)
            if rst & (1 << 25):
                self.w32(CAN1 + 0x00, 0x00010002)
                self.w32(CAN1 + 0x04, 0x00000C02)
                self.w32(CAN1 + 0x08, 0x1C000000)
                for off in range(0x0C, 0x20, 4):
                    self.w32(CAN1 + off, 0)
                for off in range(0x180, 0x1D0, 4):
                    self.w32(CAN1 + off, 0)
                self.w32(0x40006600, 0x0E01)  # filters in init, all inactive
                for off in (0x04, 0x0C, 0x14, 0x1C):
                    self.w32(0x40006600 + off, 0)
        elif CAN1 <= address < CAN1 + 0x20 and (address & ~3) == CAN1:
            _aligned, mcr = self.merged(address, size, value)
            msr = self.r32(CAN1 + 0x04)
            if mcr & 1:
                msr |= 1
            else:
                msr &= ~1
            if (mcr & 2) and not (mcr & 1):
                msr |= 2
            else:
                msr &= ~2
            self.w32(CAN1 + 0x04, msr)
        elif address == CAN1 + 0x08:
            self.w32(CAN1 + 0x08, self.r32(CAN1 + 0x08) | 0x1C000000)
        elif CAN1 + 0x180 <= address < CAN1 + 0x1B0 and ((address - CAN1) & 0xF) == 0:
            _aligned, tir = self.merged(address, size, value)
            if tir & 1:
                box = (address - (CAN1 + 0x180)) // 0x10
                base = CAN1 + 0x180 + box * 0x10
                self.tx.append({
                    "id": (tir >> 21) & 0x7FF,
                    "dlc": self.r32(base + 4) & 0x0F,
                    "data": self.r32(base + 8) | (self.r32(base + 0x0C) << 32),
                })
                tsr = self.r32(CAN1 + 0x08) | 0x1C000000
                self.w32(CAN1 + 0x08, tsr)
        elif SPI1 <= address < SPI1 + 0x10:
            self.w32(SPI1 + 0x08, 0x00000002)
            if (address & ~3) == SPI1 + 0x0C:
                self.spi.append(value & 0xFF)
        elif address == FLASH_R + 0x10:
            cr = self.r32(FLASH_R + 0x10)
            if (cr & 0x40) and (cr & 0x02):
                page = self.r32(FLASH_R + 0x14) & ~0x7FF
                if FLASH_BASE <= page < FLASH_BASE + FLASH_SIZE:
                    self.mu.mem_write(page, b"\xFF" * 2048)
                    self.flash[page - FLASH_BASE:page - FLASH_BASE + 2048] = b"\xFF" * 2048
        elif GPIOA <= address < GPIOA + 0x1C00:
            base = GPIOA + ((address - GPIOA) // 0x400) * 0x400
            off = address - base
            if base == GPIOA + 0x800:
                self.gpioc_writes += 1
            if off in (0x10, 0x14):
                _aligned, written = self.merged(address, size, value)
                odr = self.r32(base + 0x0C) & 0xFFFF
                if off == 0x10:
                    odr |= written & 0xFFFF
                    odr &= ~(written >> 16) & 0xFFFF
                else:
                    odr &= ~(written & 0xFFFF)
                if base == GPIOA + 0x800 and (written & ((1 << 2) | (1 << 18))):
                    self.pc2_edges += 1
                self.w32(base + 0x0C, odr)
                self.w32(base + off, 0)
        if self.trace_on and len(self.trace) < 30 and (CAN1 <= address < CAN1 + 0x20 or address == RCC + 0x10):
            self.trace.append((address - CAN1, self.r32(CAN1), self.r32(CAN1 + 4), self.r32(CAN1 + 0x1C)))

    def boot(self, limit=12_000_000):
        sp = self.r32(FLASH_BASE)
        reset = self.r32(FLASH_BASE + 4)
        self.mu.reg_write(UC_ARM_REG_SP, sp)
        self.mu.reg_write(UC_ARM_REG_PC, reset | 1)
        done = False
        reason = "лимит команд"
        total = 0
        try:
            while total < limit:
                pc = self.mu.reg_read(UC_ARM_REG_PC)
                self.mu.emu_start(pc | 1, 0, timeout=0, count=250000)
                total += 250000
                pc = self.mu.reg_read(UC_ARM_REG_PC) & ~1
                ready = self.mu.mem_read(READY_ADDR, 1)[0]
                if ready == 1:
                    done = True
                    reason = "основной цикл"
                    break
        except UcError as exc:
            reason = "ошибка модели: %s" % exc
        return done, reason, total

    def call_irq(self, irq):
        saved_pc = self.mu.reg_read(UC_ARM_REG_PC)
        saved_sp = self.mu.reg_read(UC_ARM_REG_SP)
        handler = self.r32(FLASH_BASE + (16 + irq) * 4)
        self.mu.reg_write(UC_ARM_REG_LR, RETURN_AT | 1)
        try:
            self.mu.emu_start(handler | 1, RETURN_AT, timeout=0, count=3_000_000)
        except UcError as exc:
            self.mu.reg_write(UC_ARM_REG_PC, saved_pc | 1)
            self.mu.reg_write(UC_ARM_REG_SP, saved_sp)
            return "сбой %s PC=%08X" % (exc, self.mu.reg_read(UC_ARM_REG_PC))
        pc = self.mu.reg_read(UC_ARM_REG_PC) & ~1
        self.mu.reg_write(UC_ARM_REG_PC, saved_pc | 1)
        self.mu.reg_write(UC_ARM_REG_SP, saved_sp)
        if pc != RETURN_AT:
            return "не вернулся PC=%08X" % pc
        return ""

    def cont(self, count):
        pc = self.mu.reg_read(UC_ARM_REG_PC)
        self.mu.emu_start(pc | 1, 0, timeout=0, count=count)


def u16(mu, addr):
    return struct.unpack("<H", mu.mem_read(addr, 2))[0]


def check(name, ok, detail):
    mark = "да" if ok else "нет"
    print("%-28s %s  %s" % (name, mark, detail))
    return ok


def snapshot(chip):
    mu = chip.mu
    btr = chip.r32(CAN1 + 0x1C)
    fa1 = chip.r32(0x4000661C)
    ffa = chip.r32(0x40006614)
    fr1 = chip.r32(0x40006640)
    fr2 = chip.r32(0x40006644)
    ier = chip.r32(CAN1 + 0x14)
    crh = chip.r32(GPIOA + 0x04)
    crl = chip.r32(GPIOA + 0x00)
    spi = chip.r32(SPI1)
    node = mu.mem_read(NODE_ADDR, 1)[0]
    rate = u16(mu, BITRATE_ADDR)
    bcode = mu.mem_read(BTR_ADDR, 1)[0]
    ready = mu.mem_read(READY_ADDR, 1)[0]
    name = bytes(mu.mem_read(OD_BASE + 4, 6))
    ver = bytes(mu.mem_read(OD_BASE + 10, 6))
    return {
        "btr": btr, "fa1": fa1, "ffa": ffa, "fr1": fr1, "fr2": fr2,
        "ier": ier, "crh": crh, "crl": crl, "spi": spi,
        "node": node, "rate": rate, "bcode": bcode, "ready": ready,
        "name": name, "ver": ver,
    }


def plant_fifo(chip, ident, data):
    raw = bytes(data) + bytes(8 - len(data))
    low = int.from_bytes(raw[:4], "little")
    high = int.from_bytes(raw[4:], "little")
    chip.w32(CAN1 + 0x1C0, (ident & 0x7FF) << 21)
    chip.w32(CAN1 + 0x1C4, len(data) & 0x0F)
    chip.w32(CAN1 + 0x1C8, low)
    chip.w32(CAN1 + 0x1CC, high)
    chip.w32(CAN1 + 0x10, 1)


def plant_fifo0(chip, ident, data):
    raw = bytes(data) + bytes(8 - len(data))
    low = int.from_bytes(raw[:4], "little")
    high = int.from_bytes(raw[4:], "little")
    chip.w32(CAN1 + 0x1B0, (ident & 0x7FF) << 21)
    chip.w32(CAN1 + 0x1B4, len(data) & 0x0F)
    chip.w32(CAN1 + 0x1B8, low)
    chip.w32(CAN1 + 0x1BC, high)
    chip.w32(CAN1 + 0x0C, 1)


def advance(chip, ticks):
    chip.w32(TICK_ADDR, chip.r32(TICK_ADDR) + ticks)
    chip.cont(200000)


def ack_frames(chip):
    return [f for f in chip.tx if f["id"] == 0x7F and (f["data"] & 0xFF) == 0xC3 and f["dlc"] == 1]


def main():
    flash = load_hex(HEX_PATH)
    chip = Chip(flash)
    print("файл", HEX_PATH.name)
    reached, why, steps = chip.boot()
    snap = snapshot(chip)
    print("останов:", why, "команд около", steps)
    if chip.unmapped:
        print("чужие адреса:", ", ".join("0x%08X" % a for a in chip.unmapped))
    ok = []
    ok.append(check("узел после сброса", snap["node"] == 1 and snap["rate"] == 125,
                    "узел %d, скорость %d" % (snap["node"], snap["rate"])))
    ok.append(check("код скорости", snap["bcode"] == 40, "BtR=%d" % snap["bcode"]))
    ok.append(check("регистр скорости CAN", snap["btr"] == EXPECT_BTR_125,
                    "BTR=0x%08X" % snap["btr"]))
    ok.append(check("старый фильтр",
                    snap["fr1"] == 0x0FC00000 and snap["fr2"] == 0xFE000000
                    and (snap["fa1"] & 1) and (snap["ffa"] & 1),
                    "FR1=0x%08X FR2=0x%08X FIFO1=%d" % (snap["fr1"], snap["fr2"], snap["ffa"] & 1)))
    ok.append(check("фильтр CANopen", (snap["fa1"] & 2) != 0 and (snap["ffa"] & 2) == 0,
                    "банк 1 включён=%d, в FIFO0=%d" % ((snap["fa1"] >> 1) & 1, ((snap["ffa"] >> 1) & 1) == 0)))
    ok.append(check("CANopen запущен", snap["ready"] == 1, "готовность %d" % snap["ready"]))
    ok.append(check("выводы CAN",
                    ((snap["crh"] >> 12) & 0xF) == 0x8 and ((snap["crh"] >> 16) & 0xF) == 0xB,
                    "CRH=0x%08X" % snap["crh"]))
    ok.append(check("выводы SPI",
                    ((snap["crl"] >> 20) & 0xF) == 0xB and ((snap["crl"] >> 24) & 0xF) == 0x8
                    and ((snap["crl"] >> 28) & 0xF) == 0xB and (snap["spi"] & 0x40) != 0,
                    "CRL=0x%08X CR1=0x%08X" % (snap["crl"], snap["spi"])))
    ok.append(check("имя и версия", snap["name"].startswith(b"STAND") and snap["ver"].startswith(b"1.0.0"),
                    "%s / %s" % (snap["name"].split(b"\x00")[0], snap["ver"].split(b"\x00")[0])))

    if snap["ready"] == 1:
        chip.tx.clear()
        try:
            advance(chip, 1)
        except UcError as exc:
            print("ход после старта:", exc)
        bootup = [f for f in chip.tx if f["id"] == 0x701]
        ok.append(check("кадр включения",
                        len(bootup) >= 1 and bootup[0]["dlc"] == 1 and (bootup[0]["data"] & 0xFF) == 0,
                        "кадров 0x701: %d" % len(bootup)))
        chip.tx.clear()
        plant_fifo0(chip, 0x601, [0x40, 0x18, 0x10, 0x01, 0, 0, 0, 0])
        err = chip.call_irq(20)
        try:
            advance(chip, 1)
        except UcError as exc:
            err = str(exc)
        reply = [f for f in chip.tx if f["id"] == 0x581]
        want = 0x43 | (0x18 << 8) | (0x10 << 16) | (0x01 << 24) | (1 << 32)
        got = reply[0]["data"] if reply else 0
        ok.append(check("ответ SDO на паспорт",
                        len(reply) == 1 and got == want and err == "",
                        "данные 0x%X %s" % (got, err)))
    else:
        ok.append(check("кадр включения", False, "узел не запустился"))
        ok.append(check("ответ SDO на паспорт", False, "узел не запустился"))

    # Old relay command, good CRC, then a bad CRC that would clear the pin.
    chip.tx.clear()
    payload = [0x01, 0, 0, 0, 0, 0, 0]
    payload.append(crc8(0x7E, payload))
    plant_fifo(chip, 0x7E, payload)
    err = chip.call_irq(21)
    pa2 = (chip.r32(GPIOA + 0x0C) >> 2) & 1
    ok.append(check("команда реле 0x7E", len(ack_frames(chip)) == 1 and pa2 == 1 and err == "",
                    "ответ %d, PA2=%d %s" % (len(ack_frames(chip)), pa2, err)))
    before = len(chip.tx)
    plant_fifo(chip, 0x7E, [0x00, 0, 0, 0, 0, 0, 0, 0x00])
    chip.call_irq(21)
    pa2b = (chip.r32(GPIOA + 0x0C) >> 2) & 1
    ok.append(check("чужой CRC отклонён", len(chip.tx) == before and pa2b == 1,
                    "новых ответов %d, PA2 остался %d" % (len(chip.tx) - before, pa2b)))

    chip.spi.clear()
    dac = [0x34, 0x12]
    dac.append(crc8(0x7B, dac))
    before = len(ack_frames(chip))
    plant_fifo(chip, 0x7B, dac)
    chip.call_irq(21)
    ok.append(check("команда ЦАП 0x7B",
                    len(ack_frames(chip)) == before + 1 and chip.spi[:2] == [0x12, 0x34],
                    "SPI %s" % " ".join("%02X" % b for b in chip.spi[:4])))

    chip.pc2_edges = 0
    pot = [0xC0]
    pot.append(crc8(0x7A, pot))
    before = len(ack_frames(chip))
    plant_fifo(chip, 0x7A, pot)
    chip.call_irq(21)
    ok.append(check("потенциометр 0x7A",
                    len(ack_frames(chip)) == before + 1 and chip.pc2_edges >= 64,
                    "шаги по PC2: %d" % chip.pc2_edges))

    rate = [0x32]
    rate.append(crc8(0x79, rate))
    plant_fifo(chip, 0x79, rate)
    chip.call_irq(21)
    ok.append(check("смена скорости 0x079",
                    chip.mu.mem_read(BTR_ADDR, 1)[0] == 50 and chip.r32(CAN1 + 0x1C) == EXPECT_BTR_250
                    and chip.r32(0x40006640) == 0x0FC00000,
                    "BtR=%d BTR=0x%08X" % (chip.mu.mem_read(BTR_ADDR, 1)[0], chip.r32(CAN1 + 0x1C))))

    # Second power-up with a saved node and bitrate.
    image = bytearray(chip.mu.mem_read(OD_BASE, 48))
    image[0x2C] = 7
    image[0x2E] = 250 & 0xFF
    image[0x2F] = 250 >> 8
    hdr = struct.pack("<IIII", 0x314E4F43, 1, 48, crc32(image))
    page = hdr + bytes(image)
    chip.mu.mem_write(LINK_PAGE, page + b"\xFF" * (2048 - len(page)))
    chip.mu.mem_write(SRAM_BASE, b"\x00" * SRAM_SIZE)
    chip.mu.mem_write(PERIPH_BASE, b"\x00" * PERIPH_SIZE)
    chip.mu.mem_write(SPI1 + 0x08, struct.pack("<I", 2))
    chip.mu.mem_write(CAN1 + 0x08, struct.pack("<I", 0x1C000000))
    chip.boot()
    node = chip.mu.mem_read(NODE_ADDR, 1)[0]
    rate = u16(chip.mu, BITRATE_ADDR)
    bcode = chip.mu.mem_read(BTR_ADDR, 1)[0]
    btr = chip.r32(CAN1 + 0x1C)
    ok.append(check("настройки после сброса",
                    node == 7 and rate == 250 and bcode == 50 and btr == EXPECT_BTR_250,
                    "узел %d, скорость %d, BtR=%d, BTR=0x%08X" % (node, rate, bcode, btr)))

    passed = sum(1 for item in ok if item)
    print("итог: %d из %d" % (passed, len(ok)))
    return 0 if passed == len(ok) else 1


if __name__ == "__main__":
    sys.exit(main())

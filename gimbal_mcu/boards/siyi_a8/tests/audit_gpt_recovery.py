"""Offline witnesses. Build gimbal-mcu-port, set A8_MCU_IMAGE, run one named case with -B.

Each case asserts the observed outcome, including the defect. No serial module or device.
"""
import argparse
import os
from pathlib import Path
import struct
import sys
import tempfile

import machine as m
from usb_machine import UID, UsbMachine

ROOT = Path(__file__).resolve().parents[4]
BUILD = ROOT / "build/siyi_a8/locked"
sys.path.insert(0, str(ROOT / "gimbal_mcu/tools"))
import a8_original as original
import a8_loader_protocol as protocol
import a8_package as package
import a8_sim_unit as sim
import a8_update as up


def need(ok, detail):
    if not ok:
        raise AssertionError(detail)


def locked():
    app = (BUILD / "app.bin").read_bytes()
    names = m.symbols(BUILD / "app.elf")
    vectors = struct.unpack_from("<128I", app)
    need(vectors[0] == names["_stack_top"] and vectors[0] + 16 <= 0x200107C8, "MSP")
    handlers = {1: "reset_handler", 14: "control_irq", 15: "tick_irq", 30: "spi_dma_irq", 36: "usb_irq"}
    for i in range(1, 128):
        need(vectors[i] == names[handlers.get(i, "fault_entry")] | 1, i)
    need(m.APP + len(app) == names["_image_end"] <= m.SETTINGS, "binary length")
    return app, names


class Board(sim.Unit):
    """Use the factory loader's rings and the actual locked firmware's emulated USB driver."""
    def boot(self, flash=None):
        flash = flash or self.flash()
        self.boots += 1
        self.cpu = sim.SimLoader(flash)
        self.mode = self.cpu.start()
        need(not self.cpu.faults, self.cpu.faults)
        if self.mode == "application":
            self.cpu = UsbMachine(flash, self.names)
            need(self.cpu.boot(power_loss=True) == "application", "handoff")
            need(self.cpu.run(0.7) is None, "startup failed")
            self.cpu.host.enumerate()
            self.mode = "replacement"

    def flash(self):
        return bytes(self.cpu.uc.mem_read(m.FLASH, 0x80000))


class Bus(sim.Bus):
    def sleep(self, seconds):
        super().sleep(seconds)
        for unit in self.units:
            if unit.present and unit.mode == "replacement":
                need(unit.cpu.run(seconds) is None, "unexpected reset")


def loader_image():
    return original.patch(original.load_image(), m.STATE, b"\xff" * 4)


def changed_image():
    app, Board.names = locked()
    unit = Board(loader_image(), uid=UID)
    bus = Bus(unit)
    owner = sim.Owner(bus)
    # Model a buffer transposition after file validation, in the stamped data copy.
    pos = app.index(up.BLOCK_MAGIC) + 16
    need(app[pos] != app[pos+1], "transposition would be invisible")
    changed = app[:pos] + app[pos:pos+2][::-1] + app[pos+2:]
    need(sum(changed) == sum(app) and changed != app, "bad fixture")
    sent = []

    def transpose(data):
        if data[10:11] == bytes([protocol.CMD_DATA]):
            index = int.from_bytes(data[11:13], "little")
            sent.append(index)
            if index == pos // 128:
                return protocol.data_frame(index, changed[index*128:index*128+128])
        return data

    bus.on_write = transpose
    with tempfile.TemporaryDirectory(dir=BUILD) as folder:
        package.make(app, folder)
        args = up.parser().parse_args(["install", folder, "--stock", os.environ["A8_MCU_IMAGE"],
                                       "--allow-diagnostic", "--write"])
        code = up.run(args, lambda: bus, owner)
    need(code == 0 and "SUCCESS." in owner.text, owner.text)
    need(sent == list(range((len(app)+127)//128)), len(sent))
    flash = unit.flash()
    need(flash[0x3800:0x3800+len(app)] == changed, "wrong bytes did not persist")
    need(flash[sim.SAVED] == original.load_image()[sim.SAVED], "calibration")
    need(not unit.cpu.violations, unit.cpu.violations)
    print(len(sent), "blocks, two differing flash bytes,", owner.lines[-2])


def calibration():
    # A bit lost in the version alone leaves all factory IMU data intact before restore.
    page = 0x0807E800
    original_flash = loader_image()
    need(original_flash[page-m.FLASH] == 5, "unexpected factory record")
    damaged = original.patch(original_flash, page, b"\x04")
    unit = sim.Unit(damaged)
    bus = sim.Bus(unit)
    owner = sim.Owner(bus)
    images = []

    def cycle():
        images.append(unit.flash())
        owner.cycle()

    owner.on_power_cycle = cycle
    args = up.parser().parse_args(["restore", os.environ["A8_MCU_IMAGE"], "--write"])
    code = up.run(args, lambda: bus, owner)
    need(code == 0 and "SUCCESS." in owner.text, owner.text)
    need(len(images) == 2 and images[-1][sim.SAVED] == damaged[sim.SAVED], "loader changed data")
    need(unit.mode == "0.4.9" and page in unit.cpu.erased, (unit.mode, unit.cpu.erased))
    cut = original.StockApplication(images[-1])
    cut.cut_after_erase = page
    cut.reset(60_000_000)
    need(cut.power_lost and bytes(cut.uc.mem_read(page, 2048)) == b"\xff"*2048, "no cut")
    reboot = sim.Stock049(cut.flash(), UID)
    need(not reboot.faults and page in reboot.erased, reboot.faults)
    for board in (unit.cpu, reboot):
        actual = bytes(board.uc.mem_read(page+1, 0x35F))
        diff = sum(a != b for a, b in zip(actual, original_flash[0x7E801:0x7EB60]))
        need(diff > 0, "only version changed")
        print("with cut" if board is reboot else "no cut", diff, "payload bytes changed")
    print(owner.lines[-2:])


CASES = {"changed": changed_image, "calibration": calibration}

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("case", choices=CASES)
    CASES[parser.parse_args().case]()
